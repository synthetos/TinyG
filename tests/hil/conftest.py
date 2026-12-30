import math
import os
import pathlib
import time

import pytest

from tinyg_hil import Guard, TinyG, snapshot
from tinyg_hil.lock import BoardLock
from tinyg_hil.record import RunRecorder

HERE = pathlib.Path(__file__).parent
# Response format the tests are written against; applied for the session and restored afterwards.
BASELINE = {"js": 1, "jv": 4, "ee": 0, "ec": 0, "tv": 1, "sv": 1, "qv": 0}


def pytest_addoption(parser):
    g = parser.getgroup("tinyg")
    g.addoption("--port", default=os.environ.get("TINYG_PORT"),
                help="TinyG serial port, e.g. /dev/cu.usbserial-XXXX [TINYG_PORT]. Never guessed.")
    g.addoption("--baud", type=int, default=115200)
    g.addoption("--allow-motion", action="store_true", default=os.environ.get("TINYG_ALLOW_MOTION") == "1",
                help="allow tests that move axes or switch outputs [TINYG_ALLOW_MOTION=1]")
    g.addoption("--allow-destructive", action="store_true", help="allow flashing and $defa")
    g.addoption("--no-reset", action="store_true", help="skip tests that reset the board")
    g.addoption("--transcript", default=None, help="write a timestamped raw serial transcript here")
    g.addoption("--snapshot-dir", default=str(HERE / ".snapshots"))
    g.addoption("--runs-dir", default=str(HERE / ".runs"), help="where run records for the dashboard go")
    g.addoption("--no-record", action="store_true", help="do not write run records")
    g.addoption("--run-purpose", default=None, choices=["stock-baseline", "fix-verify", "regression", "adhoc"],
                help="recorded with the run (default: stock-baseline if the flashed firmware is stock edge, else fix-verify)")
    g.addoption("--board", default=None, help="board description in tests/hil/boards (default tinyg-v8) [TINYG_BOARD]")
    g.addoption("--profile", action="append", default=[], help="config profile layered onto every hardware test (repeatable)")
    g.addoption("--matrix", action="append", default=[], help="config matrix expanded for every hardware test (repeatable)")
    g.addoption("--list-configs", action="store_true", help="print the configurations each test would run under, then exit")
    g.addoption("--ice", action="store_true", help="enable Atmel-ICE tests (peek/poke over PDI)")
    g.addoption("--diagnostics", action="store_true", help="run investigation tests marked diagnostic")
    g.addoption("--streaming", action="store_true", help="run the G-code file streaming tests (several minutes)")
    g.addoption("--large-travel", action="store_true", help="the bench has ~110 mm of free X/Y travel (braid stream)")
    g.addoption("--elf", default=None, help="ELF of the flashed build for --ice (default: recorded at flash time)")
    g.addoption("--lock-wait", type=float, default=600.0,
                help="seconds to wait for another user of the board to finish [default 600]")
    g.addoption("--keep-captures", action="store_true",
                help="keep raw analog traces (*.npy) of passing tests; by default they are deleted when a test passes "
                     "(the parsed edges, PWM windows and the run record stay)")
    g.addoption("--switchbox", action="store_true",
                help="enable switchbox tests (ESP8266 driving the switch inputs electrically)")
    g.addoption("--switchbox-port", default=os.environ.get("TINYG_SWITCHBOX_PORT"),
                help="switchbox serial port [TINYG_SWITCHBOX_PORT]; default: the switchbox entry of --port's "
                     "bench in the bench file (tinyg_hil.benches), or its top-level one without --port. Never guessed.")


def pytest_configure(config):
    config._tinyg_recorder = None
    if not config.getoption("--no-record") and not config.getoption("--collect-only"):
        config._tinyg_recorder = RunRecorder(config.getoption("--runs-dir"), HERE)


_CONFIG = {}


@pytest.hookimpl(trylast=True)
def pytest_sessionstart(session):
    _CONFIG["config"] = session.config


def pytest_runtest_logreport(report):
    config = _CONFIG.get("config")
    if config is not None and config._tinyg_recorder:
        config._tinyg_recorder.report(report)
    _prune_captures(config, report)


_TEST_START = {}


def pytest_runtest_setup(item):
    _TEST_START[item.nodeid] = time.time()


def _prune_captures(config, report):
    """A passing test's raw analog traces are ~hundreds of MB each and add nothing to its record: delete them.
    Failures (any phase) keep theirs as evidence; --keep-captures keeps everything."""
    if config is None or not config._tinyg_recorder or config.getoption("--keep-captures"):
        return
    if report.when != "teardown" or report.nodeid not in _TEST_START:
        return
    start = _TEST_START.pop(report.nodeid)
    if _FAILED.pop(report.nodeid, False) or not report.passed:
        return
    for f in pathlib.Path(config._tinyg_recorder.dir).glob("*.npy"):
        try:
            if f.stat().st_mtime >= start - 1:
                f.unlink()
        except OSError:
            pass


_FAILED = {}


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_makereport(item, call):
    outcome = yield
    rep = outcome.get_result()
    if rep.failed or (rep.when == "call" and not rep.passed and not getattr(rep, "wasxfail", None)):
        _FAILED[item.nodeid] = True


def pytest_unconfigure(config):
    if getattr(config, "_tinyg_recorder", None):
        config._tinyg_recorder.finish()


def pytest_generate_tests(metafunc):
    """One `machine` parameter per configuration a hardware test must run under (see tinyg_hil/config.py)."""
    if "machine" not in metafunc.fixturenames or "tg" not in metafunc.fixturenames:
        return
    from tinyg_hil.config import specs_for_test
    node = metafunc.definition
    profiles = [p for m in node.iter_markers("profile") for p in m.args]
    matrices = [x for m in node.iter_markers("matrix") for x in m.args] + metafunc.config.getoption("--matrix")
    inline = {}
    for m in node.iter_markers("settings"):
        inline.update(m.kwargs)
    specs = specs_for_test(metafunc.config.getoption("--profile"), profiles, matrices, inline)
    metafunc.parametrize("machine", specs, indirect=True, ids=[s.label for s in specs], scope="session")


def pytest_collection_modifyitems(config, items):
    if config.getoption("--list-configs"):
        from tinyg_hil.config import describe
        seen = {}
        for item in items:
            spec = getattr(getattr(item, "callspec", None), "params", {}).get("machine")
            if spec is not None:
                seen.setdefault(spec, []).append(item.nodeid)
        for spec, nodes in seen.items():
            print(f"\n{describe(spec)}\n    {len(nodes)} tests, e.g. {nodes[0]}")
        pytest.exit("listed configurations", returncode=0)
    for item in items:
        if "tg" in getattr(item, "fixturenames", ()):
            item.add_marker(pytest.mark.hardware)
        if item.get_closest_marker("motion") and not config.getoption("--allow-motion"):
            item.add_marker(pytest.mark.skip(reason="moves axes; pass --allow-motion"))
        if item.get_closest_marker("destructive") and not config.getoption("--allow-destructive"):
            item.add_marker(pytest.mark.skip(reason="destructive; pass --allow-destructive"))
        if item.get_closest_marker("diagnostic") and not config.getoption("--diagnostics"):
            item.add_marker(pytest.mark.skip(reason="investigation test; pass --diagnostics"))
        if item.get_closest_marker("streaming") and not config.getoption("--streaming"):
            item.add_marker(pytest.mark.skip(reason="file streaming test; pass --streaming"))
        if item.get_closest_marker("ice") and not config.getoption("--ice"):
            item.add_marker(pytest.mark.skip(reason="needs the Atmel-ICE; pass --ice"))
        if item.get_closest_marker("switchbox") and not config.getoption("--switchbox"):
            item.add_marker(pytest.mark.skip(reason="needs the switchbox; pass --switchbox"))
        if item.get_closest_marker("resets_board") and config.getoption("--no-reset"):
            item.add_marker(pytest.mark.skip(reason="--no-reset"))


@pytest.fixture(scope="session")
def tg(request):
    """The board, in the BASELINE response format, with all settings restored at the end."""
    config = request.config
    port = config.getoption("--port")
    if not port:
        pytest.skip("no TinyG: pass --port or set TINYG_PORT")
    lock = BoardLock(port).acquire(f"pytest {' '.join(config.invocation_params.args)[:200]}",
                                   wait=config.getoption("--lock-wait"))
    request.addfinalizer(lock.release)
    transcript_path = config.getoption("--transcript")
    transcript = open(transcript_path, "w") if transcript_path else None
    board = TinyG(port, config.getoption("--baud"), transcript=transcript,
                  guard=Guard(allow_motion=config.getoption("--allow-motion")))
    board.connect()
    if config._tinyg_recorder:
        config._tinyg_recorder.board(board, config.getoption("--run-purpose"))
    # Text mode reads work at any jv, so the user's own comm settings are captured before changing them.
    original = {t: board.get_text(t) for t in BASELINE}
    for token, value in BASELINE.items():
        board.set(token, value)
    snap = snapshot.take(board)
    snap["values"].update({t: v for t, v in original.items() if v is not None})
    board.snapshot = snap
    board.snapshot_path = snapshot.save(snap, config.getoption("--snapshot-dir"))
    bad = _broken_geometry(snap["values"])
    if bad:     # a defaulted/zeroed config makes every motion result meaningless; stop before testing
        board.close()
        pytest.exit(f"board settings look reset (motor geometry {bad}); restore a good snapshot first "
                    f"(this session's: {board.snapshot_path})", returncode=3)
    yield board
    board.drain()
    recover(board)
    result = snapshot.restore(board, snap)
    board.close()
    if transcript:
        transcript.close()
    if result["failed"]:
        pytest.fail(f"settings restore failed: {result['failed']} (snapshot {board.snapshot_path})")


def _broken_geometry(values):
    """Motor 1-4 geometry tokens that are missing, non-numeric, non-finite or not positive, as {token: value}."""
    def ok(v):
        return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) and v > 0
    return {f"{m}{t}": values.get(f"{m}{t}") for m in range(1, 5) for t in ("sa", "tr", "mi")
            if not ok(values.get(f"{m}{t}"))}


def recover(board):
    """Get the board back to idle, ready and unalarmed, whatever the last test left behind."""
    try:
        stat, qr = board.stat(), board.get("qr")
    except Exception:  # noqa: BLE001 - silent board: only a reset helps
        stat, qr = None, None
    if stat is None or stat in board.dialect.stats("SHUTDOWN", "PANIC") \
            or qr != board.planner_buffers:
        board.reset()       # stale queue (E069), unrecoverable state, or no answer
    if board.stat() == board.dialect.stat("ALARM"):
        board.clear_alarm()


@pytest.fixture
def record(request):
    """record(key, value): attach an observation to this test's run record (shown on the dashboard)."""
    recorder = request.config._tinyg_recorder

    def _record(key, value):
        if recorder:
            recorder.note(request.node.nodeid, key, value)
    return _record


@pytest.fixture
def steps(ice):
    """Hardware step counter / pulse-width capture on the spare timer (needs --ice)."""
    from tinyg_hil.stepcount import StepCounter
    counter = StepCounter(ice)
    yield counter
    counter.disarm()


@pytest.fixture(scope="session")
def board(request):
    from tinyg_hil.board import load_board
    return load_board(request.config.getoption("--board"))


@pytest.fixture(scope="session", autouse=True)
def machine(request):
    """The machine configuration this test runs under (applied as a diff, read back, recorded).

    Autouse so --profile/--matrix reach every hardware test; offline tests get None and never touch tg.
    """
    from tinyg_hil.config import ConfigError, apply
    spec = getattr(request, "param", None)
    if spec is None:
        return None
    tg = request.getfixturevalue("tg")
    try:
        m = apply(tg, spec, tg.snapshot["values"])
    except ConfigError as e:
        pytest.skip(str(e))
    tg.config_info = m.info()
    return m


@pytest.fixture(scope="session")
def ice(request, tg, board):
    """Atmel-ICE debug session on the same board (the tg session already holds the board lock)."""
    from tinyg_hil.ice import Ice, flashed_elf
    elf = request.config.getoption("--elf") or flashed_elf(tg.transport.port)
    if not elf:
        pytest.skip("no ELF for the flashed build: pass --elf or flash through tinyg_hil")
    session = Ice(elf=elf, board=board, wire=tg.transport.wire, port=tg.transport.port).open()
    tg.transport.wire_margin = 0.012          # a halt must not start while bytes sit in the FT230X
    yield session
    tg.transport.wire_margin = 0.0
    session.close()


@pytest.fixture
def switches(tg, ice):
    """Software switches on the unwired inputs (needs --ice); everything released after the test."""
    from tinyg_hil.switches import SoftSwitches
    def geometry(axis):
        """First motor mapped to the axis and its steps per unit, from the board's settings."""
        index = "xyzabc".index(axis)
        for m in range(1, 7):
            if f"{m}ma" in tg.dialect.tokens and tg.get(f"{m}ma") == index:
                return m - 1, 360.0 / tg.get(f"{m}sa") * tg.get(f"{m}mi") / tg.get(f"{m}tr")
        raise LookupError(f"no motor mapped to {axis}")
    soft = SoftSwitches(ice, normally_closed=(tg.get("st") == 1), geometry=geometry)
    soft.idle()
    time.sleep(0.1)                         # let the firmware's switch lockout expire
    yield soft
    soft.release_all()


@pytest.fixture(scope="session")
def switchbox_session(request):
    """The ESP8266 switchbox (needs --switchbox), connected once per session under its own board lock.
    A box with an incompatible API major version fails here, before any contact is touched."""
    from tinyg_hil import benches
    from tinyg_hil.switchbox import resolve_lines, resolve_port, session_box
    config = request.config
    if not config.getoption("--switchbox"):
        pytest.skip("needs the switchbox; pass --switchbox")
    port = resolve_port(config.getoption("--switchbox-port"), config.getoption("--port"))
    if not port:
        pytest.skip(f"no switchbox port: pass --switchbox-port or add a switchbox entry to {benches.path()}")
    if not os.path.exists(port):
        pytest.skip(f"switchbox port {port} is not present")
    recorder = config._tinyg_recorder
    identity = (lambda ident: recorder.instrument("switchbox", ident)) if recorder else None
    with session_box(port, identity=identity, lines=resolve_lines(config.getoption("--port"), port=port),
                     lock_wait=config.getoption("--lock-wait"),
                     purpose=f"pytest {' '.join(config.invocation_params.args)[:200]}") as sb:
        yield sb


@pytest.fixture
def switchbox(switchbox_session, record):
    """SwitchBox with every contact released before and after the test, and every channel idle
    (untripped for its type) at the start. Its traffic and board events go into the run record."""
    from tinyg_hil.switchbox import prepared
    with prepared(switchbox_session, record) as sb:
        yield sb


@pytest.fixture
def dialect(tg):
    return tg.dialect


@pytest.fixture
def keep(tg):
    """keep("si", "jv") saves those settings now and writes them back after the test."""
    saved = {}

    def _keep(*tokens):
        for token in tokens:
            saved.setdefault(token, tg.get(token))
    yield _keep
    tg.drain(quiet=0.05)
    for token, value in saved.items():
        if not tg.values_equal(token, tg.get(token), value):
            tg.set(token, value, allow="restore after test")


@pytest.fixture(autouse=True)
def _per_test(request):
    """Apply dialect/bug markers, then put the board in a known state before each hardware test."""
    if "tg" not in request.fixturenames:
        yield
        return
    board = request.getfixturevalue("tg")
    marker = request.node.get_closest_marker("dialect")
    if marker and board.dialect.name not in marker.args:
        pytest.skip(f"only on {marker.args}; board is {board.dialect.name}")
    for bug in request.node.iter_markers("bug"):
        if board.dialect.name in bug.kwargs.get("on", ("d440", "d449")):
            request.node.add_marker(pytest.mark.xfail(strict=True, reason=f"known bug {bug.args[0]}"))
    board.drain(quiet=0.05)
    recover(board)
    board.send_gcode("M2", check=True)     # resets G92, coordinate system, plane, distance mode, M5, M9
    board.send_gcode("G21", check=True)    # M2 does not reset units
    board.send_gcode("G91.1")              # ...nor the arc distance mode: IJK incremental, the default
    board.drain(quiet=0.05)
    recorder = request.config._tinyg_recorder
    if recorder:
        recorder.begin(request.node.nodeid, board, [m.args[0] for m in request.node.iter_markers("bug")],
                       sorted({m.name for m in request.node.iter_markers()}))
    yield
    if recorder:
        recorder.end(request.node.nodeid, board)
