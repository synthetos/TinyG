# TinyG hardware-in-the-loop tests

pytest suite that drives a real TinyG over its USB serial port, optionally with an Atmel-ICE on the PDI header, a
Saleae logic analyzer and the switchbox. It speaks both the 440.x (master) and 449.x/450.x (edge) protocols.
Hardware-free parts of the suite (the "offline" tests) run anywhere, including CI.

Related: [firmware host tests](../host/README.md) (desktop tests of the C code) and the
[pinned AVR toolchain](../../tools/avr-toolchain/README.md) (the compiler every tested and released build uses).

## Set up a bench machine

Linux (Ubuntu) is the reference bench. macOS works the same way with `/dev/cu.usbserial-*` ports.

1. **Python and uv.** Install [uv](https://docs.astral.sh/uv/), then `cd tests/hil && uv sync`. Run `uv sync` again
   after switching branches. `uv sync --extra mso` adds numpy for the MSO analysis tests; `--extra evidence` adds
   matplotlib for evidence plots.
2. **Device access (Linux).** Add yourself to `dialout` (serial ports) and `plugdev`, and give `plugdev` the
   Atmel-ICE (USB `03eb:2141`) and Saleae (`0925:3881`, `21a9:*`) with udev rules, for example in
   `/etc/udev/rules.d/60-tinyg-bench.rules`:
   ```
   SUBSYSTEM=="usb", ATTR{idVendor}=="03eb", ATTR{idProduct}=="2141", MODE="0660", GROUP="plugdev"
   KERNEL=="hidraw*", ATTRS{idVendor}=="03eb", ATTRS{idProduct}=="2141", MODE="0660", GROUP="plugdev"
   SUBSYSTEM=="usb", ATTR{idVendor}=="0925", ATTR{idProduct}=="3881", MODE="0660", GROUP="plugdev"
   SUBSYSTEM=="usb", ATTR{idVendor}=="21a9", MODE="0660", GROUP="plugdev"
   ```
   Then `sudo udevadm control --reload && sudo udevadm trigger`, and log in again for the groups.
3. **Firmware toolchain.** Build the `tinyg-avr-ci` container ([how](../../tools/avr-toolchain/README.md)) and
   `export TINYG_BUILD_IMAGE=tinyg-avr-ci`, so `flash --build` uses the pinned compiler.
4. **Bench file.** Describe the bench in `~/.config/tinyg-hil/benches.json` (or `$TINYG_BENCHES`); copy
   `config/benches.json` as a template. It is keyed by the TinyG's serial port and names the ICE serial number,
   the Saleae device ID and its channel map, and the switchbox. On Linux use the stable `/dev/serial/by-id/...`
   paths, never `/dev/ttyUSB0`, which change with plug order. `ls -l /dev/serial/by-id/` lists them.
5. **State directory.** The harness keeps flash records, failed-flash guards and avrdude logs in
   `$TINYG_HIL_STATE`: an absolute path, or one that starts with `~/`. Unset, that is
   `$XDG_STATE_HOME/tinyg-hil` (normally `~/.local/state/tinyg-hil`). On a bench that several users or
   checkouts share, set it to one persistent directory (not `/tmp`), for example
   `export TINYG_HIL_STATE=$HOME/tinyg-hil-state`. The failed-flash guard of a board is read from this
   directory only, and its flash record from here or from a newer legacy `/tmp` record. So every checkout
   that drives the board, old or new, must use the same directory: set the variable to a single absolute
   path before mixing checkouts from before and after the default changed. An installation that still has
   the earlier default directory keeps using it while the variable is unset.
6. **Saleae (optional).** The harness drives Logic 2 through its MCP server at http://127.0.0.1:10530/mcp. Logic 2.4.50
   started with `--automation` serves it (and the automation API on port 10430), for example on Linux:
   `systemd-run --user --unit=logic2 --setenv=DISPLAY=:0 ~/apps/logic2/Logic-2.4.50-linux-x64.AppImage --no-sandbox --automation`.
   Check with `curl -s -o /dev/null -w '%{http_code}\n' -X POST http://127.0.0.1:10530/mcp` (any HTTP answer means it is up).
   The harness can restart a hung Logic 2 by itself only on macOS; on Linux restart the unit
   (`systemctl --user restart logic2`).

Environment variables:

| Variable | Meaning |
|---|---|
| `TINYG_PORT` | the TinyG's serial port: the default for pytest's `--port` and the ICE CLI (`python -m tinyg_hil.ice`); `python -m tinyg_hil` commands still need `--port` |
| `TINYG_OWNER` | your name or agent name, shown to anyone waiting for the board lock |
| `TINYG_BENCHES` | bench file path (default `~/.config/tinyg-hil/benches.json`) |
| `TINYG_BUILD_IMAGE` | container image for `flash --build` (use `tinyg-avr-ci`) |
| `TINYG_HIL_STATE` | persistent harness state directory (default `~/.local/state/tinyg-hil`) |
| `TINYG_SWITCHBOX_PORT` | switchbox port, instead of `--switchbox-port` or the bench file |

## Run

```
cd tests/hil
P=/dev/serial/by-id/usb-FTDI_FT230X_Basic_UART_XXXXXXXX-if00-port0
uv run pytest tests/test_harness_offline.py tests/test_*_offline.py      # no board needed (CI runs these)
uv run python -m tinyg_hil info --port $P                                 # identity and protocol of the board
uv run python -m tinyg_hil flash --port $P --build ../..                  # build this checkout, flash, keep settings
uv run pytest --port $P                                                   # offline tests + hardware tests that do not move
uv run pytest tests/bugs --port $P --allow-motion                         # bug tests, including motion
uv run pytest --port $P --list-configs                                    # the settings each test would run under
```

Opt-in flags: `--allow-motion` (moves axes, switches outputs), `--ice` (Atmel-ICE tests), `--diagnostics`
(investigation tests that record observations), `--streaming` (whole-file streaming, minutes each),
`--large-travel` (needs about 110 mm of free X/Y travel), `--switchbox`, `--allow-destructive` (flashing, `$defa`).
`--runs-dir D` chooses where run records go; `--profile NAME` and `--matrix NAME` apply settings from `config/`.
`uv run pytest --help` lists them all under "tinyg".

Before a firmware fix merges it must pass the bug suite and soaks on the bench with a hex from the pinned toolchain;
a passing offline run alone says nothing about the firmware.

## Reference

**Safety**
- The port is never guessed. Pass `--port` (pytest and the ICE CLI also read `TINYG_PORT`).
- Anything that could move axes or switch outputs is refused unless `--allow-motion` is given (`tinyg_hil/safety.py`).
- At session start the harness reads every persisted setting into `.snapshots/`, then switches the response format to `js=1 jv=4 ee=0 ec=0 tv=1 sv=1 qv=0`. At the end it writes back anything that differs.

**Known bugs** are tests marked `@pytest.mark.bug("E0xx", on=["d449"])`, where the ID is from `docs/audit/edge-0.97/findings.json`.
- On the listed dialects the test runs as a strict xfail: it must fail.
- The PR that fixes the bug removes the marker, so the test then has to pass.

**Tables.** `tinyg_hil/data/d440.json` and `d449.json` hold the token manifest and status codes. Regenerate them with `python tools/gen_tables.py <git-ref> <name>` (needs avr-gcc) whenever cfgArray or error codes change.

**Settings across builds.**
- `snapshot`/`restore` go through token names, so a 440 snapshot can be restored onto a 449 build.
- Tokens missing on the target are reported as dropped.
- `se00`-`se29` are never copied: they hold build-specific cfgArray row numbers (E140). The status-report list is restored by name instead.

**Dashboard.**
- Every pytest run with a board writes a run record to `.runs/<UTC>-<branch>/`. Each record holds the traffic each test sent and received, its outcome, and its bug IDs. Motion tests also record their start position.
- `uv run python -m tinyg_hil.dashboard` serves them at http://127.0.0.1:8765/. It shows:
  - every audit finding with its test status, branch and latest hardware outcome;
  - why a finding has no test (from `docs/audit/edge-0.97/test-coverage.json` on the docs branch);
  - per-finding pages with the evidence, test source, failure text and serial traffic.
- **Path plots.** For motion tests, `tinyg_hil/gsim.py` simulates where the sent G-code should go, following NIST RS274NGC: lines, IJK/R arcs in G17/G18/G19, units, distance modes and offsets. `paths.py` overlays the positions the board actually reported.
- `render.py` draws expected (dashed) against board-reported (solid) paths in XY and XZ. It also reports the largest deviation and the end-point error, so a test can assert on the path and not just the endpoint.

**Sharing the board.** Every pytest session and every `python -m tinyg_hil` command takes an exclusive lock on the port (`$TINYG_HIL_STATE/tinyg-hil-<port>.lock`, plus the older `/tmp` lock while old worktrees are still in use). A pytest session waits up to `--lock-wait` seconds (default 600) for a busy board, then fails with a message naming who holds the board and why. Set `TINYG_OWNER` (for example your name) so the other side knows who is on the board. Ad-hoc scripts that open the port directly bypass the lock; use the harness instead.

**Atmel-ICE (peek/poke).** With the ICE on the PDI header (AVR port), `tinyg_hil/ice.py` attaches to the running firmware.
- It reads and writes RAM by symbol, including struct members (`mb.buffers_available`, `cm.hold_state`), reads the program counter as `function+offset`, and dumps EEPROM.
- Each access halts the CPU for a few milliseconds.
- Symbols come from the ELF that `tinyg_hil flash` recorded for the build on the board. The Makefile builds with `-g` for DWARF.

```
uv run python -m tinyg_hil.ice peek mb.buffers_available cm.hold_state
uv run python -m tinyg_hil.ice watch cm.hold_state mb.buffers_available --interval 0.1
uv run python -m tinyg_hil.ice where
uv run pytest --port ... --ice           # enables tests marked @pytest.mark.ice (fixture: ice)
```

**Saleae logic analyzer.** For timing claims (stop distance, pulse width, latency) a capture is the evidence;
ICE peeks and serial samples only prove logic. The bench file maps channels to signals (`saleae_channels`) and lists
channels not to use (`saleae_faulty_channels`). Tests capture through `tinyg_hil.saleae.Capture(...)` with
`save_as=` so the `.sal` file and its edge list land in the run record; `uv run python -m tinyg_hil evidence
promote-timing ...` turns a run into stored evidence under `evidence/`. `tests/diagnostics/test_saleae_wiring.py`
checks that the channel map matches the wiring.

**Switchbox (electrical switches).** A Feather HUZZAH ESP8266 wired to the TinyG's limit/homing inputs opens and closes them as a real switch would: open-drain contacts, timed pulses and bounces on the board, ttl auto-release, and an event log with µs timestamps. The box itself (firmware, wiring, API, limits) lives in its own repository, synthetos/tinyg-switchbox. That repository owns the API definition (`openapi.json`), the box's self-tests and its administration (WiFi, firmware). This harness keeps only a thin client (`tinyg_hil/switchbox.py`: the channel operations TinyG tests need, accepting any switchbox API 1.x), the `switchbox` fixture and the TinyG tests that use the box. The DTR/RTS handling comes from the bench file's switchbox entry (`"lines"`; a native-USB Feather ESP32-S2 needs `"asserted"`).

```
uv run pytest tests/diagnostics/test_switchbox_map.py --port $P --switchbox --diagnostics   # fixture: switchbox (port from the bench file)
uv run python -m tinyg_hil.switchbox info --port /dev/cu.usbserial-XXXX
```


### Failed flash: AVR109 recovery only

Every application transport open first sends only ESC/S and checks for the
`XBoot++` signature. With no unsafe-flash marker, the probe may itself enter a
healthy bootloader during its reset entry window. In that case open sends AVR109
`E` exactly once, drains the ACK/banner until quiet (bounded to three seconds),
then re-probes with ESC/S. It logs the attempt and result in the transcript and
standard warning log. A remaining signature or an exception closes and
quarantines the port before any JSON, G-code, reset or XON byte is sent. An
existing unsafe-flash marker blocks open before any probe or auto-exit.

AVR109 `E` is not universally just a jump. In tg-xboot builds with
`ENABLE_API_FIRMWARE_UPDATE`, the exit path checks for an `XBIF` staged-update
marker and may install that image before jumping to the application. TinyG does
not stage these updates. With the entire application section erased, no staged
marker exists and this path does not program flash, EEPROM or lock bits. This
source-level observation does not establish that a partially written application
is valid; an unsafe-flash marker must still block auto-exit and application traffic.

A flash creates the same persistent per-port guard before entering the bootloader. Failure leaves it in place;
ordinary open/write calls, including teardown and later sessions, refuse traffic.
The marker is `TINYG_HIL_STATE/tinyg-hil-<port>.flash-unsafe` (under the normal
persistent state directory when the variable is unset). Do not delete it simply
to make a session connect.

Recovery uses `tinyg_hil flash --no-snapshot --restore SAVED.json --hex IMAGE.hex`.
This skips application bootstrap, probes with ESC/S and retries programming
through AVR109 directly. It never sends a boot JSON request to a responding
bootloader. If a quarantined port does not return the signature, stop and use
the ICE; do not send wake/reset text. Only a verified programming run with no
remaining bootloader signature clears the guard before reconnecting and restoring
settings. Physical recovery/ICE verification may require the operator to retire
the guard explicitly after verifying the application; absence of a signature
alone is not sufficient to clear a failed-flash guard.

All avrdude calls retain durable start/output/error records under
`TINYG_HIL_STATE/flash-attempts`. A cleanup failure preserves the first error.
Use the updated harness for subsequent sessions: older worktrees do not enforce
this guard. The new bootloader protections are an additional layer, not a reason
to send application text into AVR109.
