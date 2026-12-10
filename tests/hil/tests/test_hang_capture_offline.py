"""No-reply capture: probe, capture, persistence and reset ordering. No board or debugger needed."""
import contextlib
import json
import threading
import time

import pytest
from tinyg_hil import hang_capture as hc

REG_VALUES = {0x003F: 0x00, 0x00A2: 0x01, 0x00A0: 0x02, 0x08A3: 0x14, 0x0080: 0x03}


class FakeBoard:
    data = {"ice": {"run_timers_when_halted": True}}


class FakeIce:
    """Enough of tinyg_hil.ice.Ice for a capture; logs every call."""

    def __init__(self, events, *, pc_errors=(), reg_error=None, block=None, running=True):
        self.events, self.board = events, FakeBoard()
        self.pc_errors, self.reg_error, self.block = set(pc_errors), reg_error, block
        self.running, self._halt_depth, self._pcs = running, 0, 0

    @contextlib.contextmanager
    def halted(self):
        self.events.append("halt")
        self._halt_depth += 1
        try:
            yield self
        finally:
            self._halt_depth -= 1
            self.events.append("resume")

    def target_running(self):
        self.events.append("state")
        return self.running and self._halt_depth == 0

    def pc(self):
        n = self._pcs
        self._pcs += 1
        if self.block is not None:
            self.block.wait()
        if n in self.pc_errors:
            raise RuntimeError("probe lost")
        return 0x1234

    def where(self):
        return "hw_hard_reset+0x1c"

    def stack_pointer(self):
        return 0x5FF0

    def read(self, addr, n):
        assert self._halt_depth, "register read with the CPU running"
        if addr == self.reg_error:
            raise RuntimeError("read failed")
        return bytes([REG_VALUES[addr]])

    def close(self):
        self.events.append("close")


class FakeSerial:
    def __init__(self, reply=b"", write_error=None):
        self.reply, self.write_error, self.written, self.closed = reply, write_error, b"", False
        self.fd = None

    def __call__(self, port, baud, **kw):
        assert kw["rtscts"] is False and kw["xonxoff"] is False
        return self

    def reset_input_buffer(self):
        pass

    def write(self, data):
        if self.write_error:
            raise self.write_error
        self.written += data

    def read(self, n):
        out, self.reply = self.reply, b""
        if not out:
            time.sleep(0.01)
        return out

    def close(self):
        self.closed = True


@pytest.fixture(autouse=True)
def no_marker(monkeypatch):
    monkeypatch.setattr("tinyg_hil.bootloader.require_application", lambda port: None)
    monkeypatch.setattr("tinyg_hil.transport.restart_output", lambda ser: None)    # FakeSerial has no tty


def on_disk(path):
    return json.loads(path.read_text())


# ---- probe ---------------------------------------------------------------------------------

def test_probe_reply_sends_only_one_json_get():
    ser = FakeSerial(reply=b'{"r":{"fb":450.06},"f":[1,0,11]}\n')
    p = hc.probe("/dev/fake", timeout=1.0, serial_factory=ser)
    assert p["replied"] is True
    assert ser.written == b'{"fb":null}\n'
    assert ser.closed


def test_probe_silence_is_no_reply_and_never_sends_reset_or_xon():
    ser = FakeSerial()
    p = hc.probe("/dev/fake", timeout=0.1, serial_factory=ser)
    assert p["replied"] is False and p["error"] is None
    assert b"\x18" not in ser.written and b"\x11" not in ser.written
    assert ser.written == b'{"fb":null}\n'


def test_probe_garbage_is_no_reply():
    p = hc.probe("/dev/fake", timeout=0.1, serial_factory=FakeSerial(reply=b"\x00\xff"))
    assert p["replied"] is False and p["received"]


def test_probe_write_timeout_is_no_reply_with_error():
    import serial
    ser = FakeSerial(write_error=serial.SerialTimeoutException("Write timeout"))
    p = hc.probe("/dev/fake", timeout=0.1, serial_factory=ser)
    assert p["replied"] is False
    assert "Write timeout" in p["error"]


def test_probe_sends_nothing_with_unsafe_flash_marker(monkeypatch):
    def refuse(port):
        raise RuntimeError("unsafe-flash marker")
    monkeypatch.setattr("tinyg_hil.bootloader.require_application", refuse)
    ser = FakeSerial()
    p = hc.probe("/dev/fake", timeout=0.1, serial_factory=ser)
    assert p["replied"] is False and "not sent" in p["error"]
    assert ser.written == b""


# ---- orchestration -------------------------------------------------------------------------

def test_reply_triggers_no_capture_no_record_no_reset(tmp_path):
    calls = []
    code, record = hc.recover(lambda: {"replied": True},
                              lambda: calls.append("record") or hc.Record(tmp_path / "r.json"),
                              lambda r: calls.append("capture"),
                              lambda: calls.append("reset"), "ctrlx")
    assert code == hc.EXIT_REPLIED and record is None
    assert calls == []
    assert list(tmp_path.iterdir()) == []


def test_capture_and_persistence_precede_reset(tmp_path):
    events, path = [], tmp_path / "hang.json"
    seen_at_reset = {}

    def reset():
        events.append("reset")
        seen_at_reset.update(on_disk(path))      # what a power loss at this instant would leave
        return "sent ^X"

    code, record = hc.recover(lambda: {"replied": False, "received": ""}, lambda: hc.Record(path),
                              lambda r: hc.capture(r, lambda: FakeIce(events), samples=3, interval=0),
                              reset, "ctrlx")
    assert code == hc.EXIT_CAPTURED
    assert events.index("reset") > max(i for i, e in enumerate(events) if e in ("halt", "resume", "close"))
    assert seen_at_reset["complete"] is True
    assert len(seen_at_reset["capture"]["samples"]) == 3
    assert seen_at_reset["reset"] == [{"kind": "ctrlx", "started_utc": seen_at_reset["reset"][0]["started_utc"],
                                       "record_sealed_before_reset": True}]
    final = on_disk(path)
    assert final["reset"][0]["result"] == "sent ^X" and "finished_utc" in final["reset"][0]
    assert final["probe"]["replied"] is False


def test_complete_record_contents(tmp_path):
    events, rec = [], hc.Record(tmp_path / "hang.json")
    assert hc.capture(rec, lambda: FakeIce(events), samples=2, interval=0) is True
    d = on_disk(rec.path)
    s = d["capture"]["samples"][0]
    assert s["pc"] == "0x1234" and s["where"] == "hw_hard_reset+0x1c" and s["sp"] == "0x5ff0"
    assert s["registers"] == {"SREG": "0x00", "PMIC.CTRL": "0x01", "PMIC.STATUS": "0x02",
                              "USARTC0.CTRLA": "0x14", "WDT.CTRL": "0x03"}
    assert d["capture"]["running_before"] is True and d["capture"]["running_after"] is True
    halt = d["halt_effect"]
    assert halt["attach_halts_cpu"] is False and halt["run_timers_when_halted"] is True
    assert halt["run_state_changed"] is False and len(halt["halt_ms"]) == 2
    assert d["errors"] == [] and d["timed_out"] is False
    # every register read happened inside a halt, and the CPU was resumed after each sample
    assert events.count("halt") == events.count("resume") and events[-1] == "close"


def test_attach_failure_still_persists_and_reset_follows(tmp_path):
    path, events = tmp_path / "hang.json", []

    def no_ice():
        raise RuntimeError("Atmel-ICE J41800036583 not found on USB")

    def reset():
        events.append(("reset", path.exists() and on_disk(path)["complete"]))
    code, record = hc.recover(lambda: {"replied": False}, lambda: hc.Record(path),
                              lambda r: hc.capture(r, no_ice, interval=0), reset, "ice")
    assert code == hc.EXIT_PARTIAL
    d = on_disk(path)
    assert d["complete"] is False
    assert d["errors"][0]["step"] == "attach" and "not found on USB" in d["errors"][0]["error"]
    assert events == [("reset", False)]           # record on disk (incomplete) before the reset


def test_failed_sample_keeps_the_others(tmp_path):
    rec = hc.Record(tmp_path / "hang.json")
    assert hc.capture(rec, lambda: FakeIce([], pc_errors={1}), samples=3, interval=0) is False
    d = on_disk(rec.path)
    assert [s["i"] for s in d["capture"]["samples"]] == [0, 2]
    assert d["errors"] == [{"step": "sample 1", "error": "RuntimeError: probe lost"}]


def test_failed_register_keeps_the_others(tmp_path):
    rec = hc.Record(tmp_path / "hang.json")
    hc.capture(rec, lambda: FakeIce([], reg_error=0x08A3), samples=1, interval=0)
    regs = on_disk(rec.path)["capture"]["samples"][0]["registers"]
    assert regs["USARTC0.CTRLA"].startswith("error:") and regs["SREG"] == "0x00"


def test_probe_hang_is_bounded_and_partial_result_kept(tmp_path):
    block = threading.Event()
    rec = hc.Record(tmp_path / "hang.json")
    ice = FakeIce([], block=block)
    t0 = time.monotonic()
    assert hc.capture(rec, lambda: ice, samples=3, interval=0, timeout=0.3) is False
    assert time.monotonic() - t0 < 2
    d = on_disk(rec.path)
    assert d["timed_out"] is True and d["complete"] is False
    assert d["cpu_may_be_left_halted"] is True
    assert d["errors"][-1] == {"step": "sample 0", "error": "capture exceeded 0.3 s"}
    assert d["capture"]["running_before"] is True        # the step before the hang is kept
    before = rec.path.read_text()
    block.set()                                           # the stuck thread finishes late
    time.sleep(0.2)
    assert rec.path.read_text() == before                 # its late writes do not change the sealed record


def test_record_write_is_atomic(tmp_path):
    rec = hc.Record(tmp_path / "hang.json")
    rec.update(a=1)
    rec.update(b=2)
    assert on_disk(rec.path)["b"] == 2
    assert not list(tmp_path.glob("*.tmp"))


# ---- CLI -----------------------------------------------------------------------------------

def test_cli_reply_exits_0_without_record(tmp_path, monkeypatch, capsys):
    monkeypatch.setenv("TINYG_HIL_STATE", str(tmp_path / "state"))
    monkeypatch.setattr(hc, "probe", lambda port, timeout: {"replied": True})
    assert hc.main(["--port", "/dev/fake-hangcap", "--out-dir", str(tmp_path / "out"), "--lock-wait", "1"]) == 0
    assert not (tmp_path / "out").exists()
    assert json.loads(capsys.readouterr().out) == {"hang_capture": "replied"}


def test_cli_no_reply_records_revisions(tmp_path, monkeypatch, capsys):
    monkeypatch.setenv("TINYG_HIL_STATE", str(tmp_path / "state"))
    monkeypatch.setattr(hc, "probe", lambda port, timeout: {"replied": False, "received": ""})
    monkeypatch.setattr(hc, "firmware_revision", lambda port: {"commit": "781206e1", "fb": 450.06})
    monkeypatch.setattr("tinyg_hil.ice.Ice", lambda **kw: type("I", (), {"open": lambda self: FakeIce([])})())
    monkeypatch.setattr("tinyg_hil.ice.flashed_elf", lambda port: None)
    code = hc.main(["--port", "/dev/fake-hangcap", "--out-dir", str(tmp_path / "out"), "--lock-wait", "1"])
    assert code == hc.EXIT_CAPTURED
    out = json.loads(capsys.readouterr().out)
    d = on_disk(tmp_path / "out" / out["record"].rsplit("/", 1)[1])
    assert d["firmware"] == {"commit": "781206e1", "fb": 450.06}
    assert "commit" in d["harness"] and d["started_utc"] and d["finished_utc"]
    assert d["reset_performed_by_capture"] is False and "reset" not in d
    assert out["where"] == ["hw_hard_reset+0x1c"]
