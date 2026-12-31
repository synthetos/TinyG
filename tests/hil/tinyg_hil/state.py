"""Persistent harness state, with legacy records supported during changeover."""
import os
import json
import tempfile
from pathlib import Path

PREVIOUS_DEFAULT = Path('/Volumes/External/projects/TinyG-work/state')   # the default before it became per user
LEGACY_STATE = Path('/tmp')


def default_state():
    """An installation that has the previous default keeps it: its failed-flash guards, flash records and
    logs stay in force. Otherwise per user and persistent, the XDG state home (a relative XDG_STATE_HOME
    is invalid and ignored). night-lib.sh (_state_dir) computes the same path."""
    if PREVIOUS_DEFAULT.is_dir():
        return PREVIOUS_DEFAULT
    xdg = os.environ.get('XDG_STATE_HOME') or ''
    return (Path(xdg) if os.path.isabs(xdg) else Path.home() / '.local/state') / 'tinyg-hil'


def state_dir():
    """TINYG_HIL_STATE when set (a bench shares one directory between checkouts), else the default."""
    chosen = os.environ.get('TINYG_HIL_STATE')
    if not chosen:
        return default_state()
    if chosen == '~' or chosen.startswith('~/'):
        chosen = str(Path.home()) + chosen[1:]   # not a join: '~//x' must stay under the home directory
    if not os.path.isabs(chosen):               # a relative path would differ with the working directory
        raise ValueError(f'TINYG_HIL_STATE must be an absolute path, or start with ~/: {chosen!r}')
    return Path(chosen)


def port_path(port, suffix, *, legacy=False):
    return (LEGACY_STATE if legacy else state_dir()) / f'tinyg-hil-{Path(port).name}.{suffix}'


def flash_record(port):
    """Prefer persistent state, except when an old worktree flashed more recently."""
    paths = [port_path(port, 'flashed'), port_path(port, 'flashed', legacy=True)]
    existing = [p for p in paths if p.exists()]
    return max(existing, key=lambda p: p.stat().st_mtime_ns) if existing else paths[0]


def write_flash_record(port, provenance):
    """Publish a complete record in persistent state; never write legacy flash state."""
    path = port_path(port, 'flashed')
    path.parent.mkdir(parents=True, exist_ok=True)
    name = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent,
                                         prefix=path.name + '.', delete=False) as f:
            name = f.name
            json.dump(provenance, f, indent=1)
            f.flush()
            os.fsync(f.fileno())
        os.replace(name, path)
    finally:
        if name is not None:
            Path(name).unlink(missing_ok=True)
