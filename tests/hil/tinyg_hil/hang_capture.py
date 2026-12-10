"""No-reply capture: save where a silent board's CPU is before anything resets it.

    uv run python -m tinyg_hil.hang_capture --port P --out-dir DIR [--reset none|ctrlx|ice]

1. Probe: one JSON GET ({"fb":null}) on a raw serial port. Nothing else is sent: no XON, no ^X.
   (TinyG.connect() is not used: on a silent board its _wake() sends ^X, which is the reset this tool must precede.)
2. A reply ends the run: no capture, no reset, no record. Exit 0.
3. No reply: the Atmel-ICE attaches without stopping the CPU and takes `samples` halt -> read -> resume samples of
   the PC (ice.where()), SP, SREG, PMIC.CTRL, PMIC.STATUS, USARTC0.CTRLA and WDT.CTRL. The record is written to
   disk (fsync) after every step, so a probe fault or a timeout still leaves the partial result.
   The whole capture has a time limit; on expiry the record says how far it got.
4. Only after the record is sealed on disk does --reset run (default none: the caller resets). The reset attempt
   and its result are appended to the same record.

Exit codes: 0 board replied; 10 no reply, capture complete; 11 no reply, capture incomplete (see "errors");
2 board lock busy (nothing sent).
"""
import argparse
import datetime
import json
import os
import pathlib
import subprocess
import sys
import threading
import time

SCHEMA = "tinyg-hil.hang-capture/1"
PROBE_LINE = b'{"fb":null}\n'

# ATxmega192A3 data-space addresses (avr-libc iox192a3.h). All are side-effect-free reads.
# USARTC0 is the USB serial port; its DATA register is never read (a read pops the receive FIFO).
REGISTERS = (
    ("SREG", 0x003F),
    ("PMIC.CTRL", 0x00A2),
    ("PMIC.STATUS", 0x00A0),
    ("USARTC0.CTRLA", 0x08A3),
    ("WDT.CTRL", 0x0080),
)

EXIT_REPLIED, EXIT_CAPTURED, EXIT_PARTIAL, EXIT_BUSY = 0, 10, 11, 2

HALT_NOTE = ("The ICE attaches with do_break=False, so attaching does not stop the CPU. Each sample stops the CPU "
             "for halt_ms, reads, then resumes. Values are read while stopped. Nothing is written to the target. "
             "With run_timers_when_halted, peripheral timers keep running while the CPU is stopped.")


def utc_now():
    return datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="milliseconds")


class Record:
    """A JSON record on disk, rewritten atomically (tmp, fsync, rename) after every change.

    seal() writes the final state and stops later writes from a capture thread that outlived its time limit."""

    def __init__(self, path):
        self.path = pathlib.Path(path)
        self.data = {"schema": SCHEMA, "complete": False, "errors": []}
        self._lock = threading.Lock()
        self.sealed = False

    def change(self, fn, _force=False):
        """Apply fn(data) and write, under the lock. After seal() only _force changes are kept."""
        with self._lock:
            if self.sealed and not _force:
                return False
            fn(self.data)
            self._write()
            return True

    def update(self, _force=False, **values):
        return self.change(lambda d: d.update(values), _force)

    def error(self, step, exc):
        self.change(lambda d: d["errors"].append({"step": step, "error": f"{type(exc).__name__}: {exc}"[:500]}))

    def seal(self, **values):
        with self._lock:
            self.data.update(values)
            self._write()
            self.sealed = True

    def _write(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.path.with_name(self.path.name + ".tmp")
        with open(tmp, "w") as f:
            json.dump(self.data, f, indent=1, default=str)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, self.path)
        dir_fd = os.open(self.path.parent, os.O_RDONLY)
        try:
            os.fsync(dir_fd)
        finally:
            os.close(dir_fd)


# ---- probe ----------------------------------------------------------------------------------

def replied(data: bytes) -> bool:
    """A JSON reply to {"fb":null}: the value ("fb") or, at low verbosity, a footer ("f")."""
    return b'"fb"' in data or b'"f":' in data


def probe(port, timeout=2.0, serial_factory=None):
    """Send one {"fb":null} and wait up to `timeout` s for a reply. Never sends XON or ^X."""
    from . import bootloader
    from .transport import restart_output
    out = {"sent": PROBE_LINE.decode().strip(), "timeout_s": timeout, "replied": False, "received": "",
           "error": None, "started_utc": utc_now()}
    try:
        bootloader.require_application(port)        # an unsafe-flash marker: send nothing
    except Exception as exc:  # noqa: BLE001
        out["error"] = f"not sent: {exc}"[:300]
        return out
    if serial_factory is None:
        import serial
        serial_factory = serial.Serial
    got = b""
    try:
        ser = serial_factory(port, 115200, timeout=0.05, xonxoff=False, rtscts=False, write_timeout=1)
        try:
            restart_output(ser)                     # local tty state only; sends nothing
            ser.reset_input_buffer()
            ser.write(PROBE_LINE)
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                got += ser.read(256)
                if replied(got) and got.endswith(b"\n"):
                    break
        finally:
            ser.close()
    except Exception as exc:  # noqa: BLE001 - a write timeout (stalled host output) is a no-reply too
        out["error"] = f"{type(exc).__name__}: {exc}"[:300]
    out["received"] = got[:512].decode("latin-1")
    out["replied"] = replied(got)
    return out


# ---- capture --------------------------------------------------------------------------------

def _sample(ice, index):
    s = {"i": index, "utc": utc_now()}
    t0 = time.monotonic()
    with ice.halted():
        s["pc"] = hex(ice.pc())
        s["where"] = ice.where()
        try:
            s["sp"] = hex(ice.stack_pointer())
        except Exception as exc:  # noqa: BLE001
            s["sp_error"] = f"{type(exc).__name__}: {exc}"[:200]
        regs = {}
        for name, addr in REGISTERS:
            try:
                regs[name] = f"0x{ice.read(addr, 1)[0]:02x}"
            except Exception as exc:  # noqa: BLE001 - keep the other registers
                regs[name] = f"error: {type(exc).__name__}: {exc}"[:200]
        s["registers"] = regs
    s["halt_ms"] = round((time.monotonic() - t0) * 1000, 1)
    return s


def capture(record, ice_factory, samples=3, interval=0.05, timeout=20.0):
    """Fill `record` with PC/register samples within `timeout` s. Returns True if complete.

    The record is on disk after every step. The capture runs on a worker thread; if it overruns, the record
    is sealed with what it has (the thread's late writes are ignored) and a possibly halted CPU is flagged."""
    state = {"ice": None, "step": "attach", "timed_out": False}
    record.update(capture={"samples": [], "running_before": None, "running_after": None},
                  halt_effect={"note": HALT_NOTE, "attach_halts_cpu": False})

    def put(section, key, value):
        record.change(lambda d: d[section].__setitem__(key, value))

    def work():
        ice = state["ice"] = ice_factory()
        put("capture", "attached_utc", utc_now())
        board = getattr(ice, "board", None)
        put("halt_effect", "run_timers_when_halted",
            bool(board and board.data.get("ice", {}).get("run_timers_when_halted")))
        state["step"] = "running_before"
        try:
            put("capture", "running_before", ice.target_running())
        except Exception as exc:  # noqa: BLE001
            record.error("running_before", exc)
        for i in range(samples):
            state["step"] = f"sample {i}"
            try:
                s = _sample(ice, i)
                record.change(lambda d: d["capture"]["samples"].append(s))
            except Exception as exc:  # noqa: BLE001 - keep earlier samples, try the next one
                record.error(f"sample {i}", exc)
            if i + 1 < samples:
                time.sleep(interval)
        state["step"] = "running_after"
        try:
            put("capture", "running_after", ice.target_running())
        except Exception as exc:  # noqa: BLE001
            record.error("running_after", exc)

        def summarize(d):
            cap, halt = d["capture"], d["halt_effect"]
            halt["halt_ms"] = [s["halt_ms"] for s in cap["samples"]]
            if cap["running_before"] is not None and cap["running_after"] is not None:
                halt["run_state_changed"] = cap["running_before"] != cap["running_after"]
        record.change(summarize)
        state["step"] = "done"

    def runner():
        try:
            work()
        except BaseException as exc:  # noqa: BLE001
            record.error(state["step"], exc)
        finally:
            if state["ice"] is not None:
                try:
                    state["ice"].close()
                except Exception:  # noqa: BLE001
                    pass

    t = threading.Thread(target=runner, name="hang-capture", daemon=True)
    started = time.monotonic()
    t.start()
    t.join(timeout)
    if t.is_alive():
        state["timed_out"] = True
        ice = state["ice"]

        def expire(d):
            d["errors"].append({"step": state["step"], "error": f"capture exceeded {timeout} s"})
            d.update(timed_out=True, complete=False, capture_s=round(time.monotonic() - started, 2),
                     cpu_may_be_left_halted=bool(ice is not None and getattr(ice, "_halt_depth", 0)))
        record.change(expire)
        record.seal()
        return False
    complete = (state["step"] == "done" and len(record.data["capture"]["samples"]) == samples
                and not record.data["errors"])
    record.seal(timed_out=False, complete=complete, capture_s=round(time.monotonic() - started, 2))
    return complete


# ---- orchestration --------------------------------------------------------------------------

def recover(probe_fn, record_factory, capture_fn, reset_fn=None, reset_name="none"):
    """Probe; on no reply, capture and seal the record, and only then reset.

    Returns (exit code, record or None). A reply returns at once: no record, no capture, no reset."""
    p = probe_fn()
    if p.get("replied"):
        return EXIT_REPLIED, None
    record = record_factory()
    record.update(probe=p)
    complete = capture_fn(record)
    code = EXIT_CAPTURED if complete else EXIT_PARTIAL
    if reset_fn is not None:
        entry = {"kind": reset_name, "started_utc": utc_now(), "record_sealed_before_reset": record.sealed}
        record.change(lambda d: d.setdefault("reset", []).append(entry), _force=True)   # on disk before the reset
        try:
            result = {"result": reset_fn()}
        except Exception as exc:  # noqa: BLE001
            result = {"error": f"{type(exc).__name__}: {exc}"[:300]}
        record.change(lambda d: entry.update(result, finished_utc=utc_now()), _force=True)
    return code, record


def harness_revision():
    here = pathlib.Path(__file__).resolve().parent.parent
    try:
        commit = subprocess.run(["git", "-C", str(here), "rev-parse", "HEAD"], capture_output=True, text=True,
                                timeout=5).stdout.strip()
        dirty = subprocess.run(["git", "-C", str(here), "status", "--porcelain", "--", "."], capture_output=True,
                               text=True, timeout=5).stdout.strip()
        return {"commit": commit or None, "dirty": bool(dirty)}
    except Exception as exc:  # noqa: BLE001
        return {"error": f"{type(exc).__name__}: {exc}"[:200]}


def firmware_revision(port):
    from .flash import read_provenance
    try:
        return read_provenance(port) or {"error": "no flash record for this port"}
    except Exception as exc:  # noqa: BLE001
        return {"error": f"{type(exc).__name__}: {exc}"[:200]}


def _ctrlx(port):
    import serial
    ser = serial.Serial(port, 115200, timeout=0.05, xonxoff=False, rtscts=False, write_timeout=1)
    try:
        ser.write(b"\x18")
        ser.flush()
    finally:
        ser.close()
    return "sent ^X"


def _ice_reset(port, timeout=10.0):
    from .ice import Ice
    result = {}

    def run():
        with Ice(port=port) as ice:
            ice.reset()
        result["ok"] = True
    t = threading.Thread(target=run, daemon=True)
    t.start()
    t.join(timeout)
    if t.is_alive():
        raise TimeoutError(f"ICE reset did not finish in {timeout} s")
    if not result.get("ok"):
        raise RuntimeError("ICE reset failed")
    return "ICE reset"


def main(argv=None):
    from .lock import BoardBusy, BoardLock
    p = argparse.ArgumentParser(prog="tinyg_hil.hang_capture", description=__doc__.splitlines()[0])
    p.add_argument("--port", default=os.environ.get("TINYG_PORT"), required=not os.environ.get("TINYG_PORT"))
    p.add_argument("--out-dir", required=True, help="directory for hang-<UTC>-<port>.json records")
    p.add_argument("--elf", help="ELF of the flashed build (default: the one recorded at flash time)")
    p.add_argument("--probe-timeout", type=float, default=2.0)
    p.add_argument("--timeout", type=float, default=20.0, help="time limit for the ICE capture, s")
    p.add_argument("--samples", type=int, default=3)
    p.add_argument("--reset", choices=["none", "ctrlx", "ice"], default="none",
                   help="reset to send after the record is sealed (default none: the caller resets)")
    p.add_argument("--lock-wait", type=float, default=60.0)
    a = p.parse_args(argv)

    try:
        lock = BoardLock(a.port).acquire("hang_capture", wait=a.lock_wait)
    except BoardBusy as exc:
        print(json.dumps({"hang_capture": "lock busy", "error": str(exc)}))
        return EXIT_BUSY
    try:
        stamp = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        path = pathlib.Path(a.out_dir) / f"hang-{stamp}-{pathlib.Path(a.port).name}.json"

        def record_factory():
            r = Record(path)
            bench = None
            try:
                from . import benches
                bench = benches.bench(a.port)
            except Exception:  # noqa: BLE001
                pass
            r.update(started_utc=utc_now(), port=a.port, bench=bench, firmware=firmware_revision(a.port),
                     harness=harness_revision(), reset_performed_by_capture=False)
            return r

        def ice_factory():
            from .ice import Ice, flashed_elf
            elf = a.elf
            if elf is None:
                try:
                    elf = flashed_elf(a.port)
                except Exception as exc:  # noqa: BLE001 - symbols are optional; a raw PC still counts
                    elf = None
                    print(f"hang_capture: no symbols: {exc}", file=sys.stderr)
            return Ice(elf=elf, port=a.port).open()

        reset_fn = {"none": None, "ctrlx": lambda: _ctrlx(a.port), "ice": lambda: _ice_reset(a.port)}[a.reset]
        code, record = recover(lambda: probe(a.port, a.probe_timeout), record_factory,
                               lambda r: capture(r, ice_factory, a.samples, timeout=a.timeout),
                               reset_fn, a.reset)
        if record is None:
            print(json.dumps({"hang_capture": "replied"}))
        else:
            record.update(_force=True, finished_utc=utc_now())
            samples = record.data.get("capture", {}).get("samples", [])
            print(json.dumps({"hang_capture": "no reply", "record": str(record.path),
                              "complete": record.data.get("complete"),
                              "where": sorted({s.get("where") for s in samples}),
                              "registers": samples[0]["registers"] if samples else None,
                              "errors": len(record.data.get("errors", []))}))
        sys.stdout.flush()
        return code
    finally:
        lock.release()


if __name__ == "__main__":
    code = main()
    sys.stdout.flush()
    os._exit(code)          # a capture thread stuck in a USB read must not keep the process alive
