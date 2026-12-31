"""Bench wiring: the Atmel-ICE, Saleae and analyzer channels that belong to each serial port.

The tracked config/benches.json is an example with placeholder serials. The real file for a machine
lives outside the repository: $TINYG_BENCHES if set, else ~/.config/tinyg-hil/benches.json. The
example is used only when neither exists.
"""
import json
import os
import pathlib

EXAMPLE = pathlib.Path(__file__).resolve().parent.parent / "config" / "benches.json"


def path() -> pathlib.Path:
    env = os.environ.get("TINYG_BENCHES")
    if env:
        return pathlib.Path(env).expanduser()
    local = pathlib.Path.home() / ".config" / "tinyg-hil" / "benches.json"
    return local if local.exists() else EXAMPLE


def load() -> dict:
    return json.loads(path().read_text())


def bench(port) -> dict:
    return load().get(port) or {}


def axis_step(tg, axis="x"):
    """(bench, Saleae channel, steps per mm) of the first motor mapped to `axis` whose step line is on the
    analyzer; None if this bench has no Saleae or no such line. Benches map their motors differently."""
    config = bench(tg.transport.port)
    if not config.get("saleae"):
        return None
    channels = {name: int(number) for number, name in config.get("saleae_channels", {}).items()}
    for motor in range(1, 5):
        if tg.get(f"{motor}ma") == "xyzabc".index(axis) and f"M{motor} step" in channels:
            spm = 360.0 / tg.get(f"{motor}sa") * tg.get(f"{motor}mi") / tg.get(f"{motor}tr")
            return config, channels[f"M{motor} step"], spm
    return None
