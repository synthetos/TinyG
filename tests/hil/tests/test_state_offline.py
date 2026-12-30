"""No serial ports: lock changeover and flash record provenance."""
import fcntl
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path
import pytest
from tinyg_hil import state
from tinyg_hil.lock import BoardBusy, BoardLock
from tinyg_hil.flash import read_provenance
from tinyg_hil.bootloader import BootloaderActive, quarantine, require_application

@pytest.fixture
def paths(tmp_path, monkeypatch):
    monkeypatch.setenv('TINYG_HIL_STATE', str(tmp_path / 'new'))
    legacy = tmp_path / 'legacy'; legacy.mkdir()
    monkeypatch.setattr(state, 'LEGACY_STATE', legacy)
    return state.port_path('offline-board', 'lock'), state.port_path('offline-board', 'lock', legacy=True)

def try_other_process(path):
    return subprocess.run([sys.executable, '-c', '''import fcntl,sys
with open(sys.argv[1], 'a+') as f:
    try: fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError: sys.exit(7)
''', str(path)], check=False).returncode

def test_new_holder_excludes_old_and_new(paths):
    with BoardLock('offline-board').acquire('offline'):
        for p in paths: assert try_other_process(p) == 7
        with pytest.raises(BoardBusy): BoardLock('offline-board').acquire('second')
    for p in paths: assert try_other_process(p) == 0

def test_old_holder_excludes_new(paths):
    with paths[1].open('a+') as old:
        fcntl.flock(old, fcntl.LOCK_EX | fcntl.LOCK_NB)
        lock = BoardLock('offline-board')
        with pytest.raises(BoardBusy): lock.acquire('new')
        assert lock.fd is None
    with lock.acquire('after old releases'): assert try_other_process(paths[1]) == 7

def test_second_lock_failure_releases_first(paths):
    paths[0].parent.mkdir()
    with paths[0].open('a+') as held:
        fcntl.flock(held, fcntl.LOCK_EX | fcntl.LOCK_NB)
        with pytest.raises(BoardBusy): BoardLock('offline-board').acquire('new')
        assert try_other_process(paths[1]) == 0

def test_record_fallback_and_old_worktree_reflash(paths):
    new = state.port_path('offline-board', 'flashed')
    old = state.port_path('offline-board', 'flashed', legacy=True)
    assert read_provenance('offline-board') == {}
    old.write_text('/old/image.elf')
    assert read_provenance('offline-board') == {'elf': '/old/image.elf', 'legacy': True}
    new.parent.mkdir(exist_ok=True); new.write_text(json.dumps({'hex': 'new'}))
    os.utime(old, ns=(100, 100)); os.utime(new, ns=(200, 200))
    assert read_provenance('offline-board') == {'hex': 'new'}
    old.write_text(json.dumps({'hex': 'reflashed-by-old-worktree'}))
    assert read_provenance('offline-board')['hex'] == 'reflashed-by-old-worktree'

def _night(function='_flash_record', check=True):
    if not shutil.which('zsh'): pytest.skip('night-lib.sh is a zsh script')
    script = Path(__file__).resolve().parents[1] / 'tools/overnight/night-lib.sh'
    command = f'source "$1"; _HIL_PREVIOUS_STATE="$2"; P=offline-board; {function}'
    return subprocess.run(['zsh', '-c', command, '_', str(script), str(state.PREVIOUS_DEFAULT)],
                          text=True, capture_output=True, check=check)


def test_night_reader_uses_same_selection(paths):
    new = state.port_path('offline-board', 'flashed'); new.parent.mkdir(exist_ok=True)
    new.write_text('current-image')
    assert _night().stdout.strip() == str(new)


@pytest.fixture
def unset(tmp_path, monkeypatch):
    """No TINYG_HIL_STATE, no XDG_STATE_HOME, a home of its own and no previous default."""
    monkeypatch.delenv('TINYG_HIL_STATE', raising=False)
    monkeypatch.delenv('XDG_STATE_HOME', raising=False)
    monkeypatch.setenv('HOME', str(tmp_path / 'home'))
    monkeypatch.setattr(state, 'PREVIOUS_DEFAULT', tmp_path / 'previous')
    monkeypatch.setattr(state, 'LEGACY_STATE', tmp_path / 'legacy')
    monkeypatch.chdir(tmp_path)
    return tmp_path


def test_default_state_is_persistent_and_portable(unset, monkeypatch):
    assert state.state_dir() == unset / 'home/.local/state/tinyg-hil'
    monkeypatch.setenv('XDG_STATE_HOME', str(unset / 'xdg'))
    assert state.state_dir() == unset / 'xdg/tinyg-hil'
    monkeypatch.setenv('TINYG_HIL_STATE', '')            # empty counts as unset
    assert state.state_dir() == unset / 'xdg/tinyg-hil'
    monkeypatch.setenv('XDG_STATE_HOME', 'relative/state')   # invalid: ignored, never the working directory
    assert state.state_dir() == unset / 'home/.local/state/tinyg-hil'


def test_state_variable_overrides_every_default(unset, monkeypatch):
    (unset / 'previous').mkdir()
    monkeypatch.setenv('XDG_STATE_HOME', str(unset / 'xdg'))
    monkeypatch.setenv('TINYG_HIL_STATE', str(unset / 'bench'))
    assert state.state_dir() == unset / 'bench'
    assert state.port_path('/dev/serial/by-id/offline-board', 'lock') == unset / 'bench/tinyg-hil-offline-board.lock'
    monkeypatch.setenv('TINYG_HIL_STATE', '~/bench')     # a literal ~/, as from a quoted setting
    assert state.state_dir() == unset / 'home/bench'
    monkeypatch.setenv('TINYG_HIL_STATE', '~//bench')    # still under the home directory, not /bench
    assert state.state_dir() == unset / 'home/bench'
    monkeypatch.setenv('TINYG_HIL_STATE', 'bench')
    with pytest.raises(ValueError, match='absolute'): state.state_dir()


def test_existing_installation_keeps_its_failed_flash_guard(unset, monkeypatch):
    """State written under the previous default stays in force after the default changed."""
    previous = unset / 'previous'; previous.mkdir()
    (previous / 'tinyg-hil-offline-board.flash-unsafe').write_text(json.dumps({'reason': 'failed flash'}))
    (previous / 'tinyg-hil-offline-board.flashed').write_text(json.dumps({'hex': 'old-default-image'}))
    monkeypatch.setenv('XDG_STATE_HOME', str(unset / 'xdg'))
    assert state.state_dir() == previous
    with pytest.raises(BootloaderActive, match='flash state unsafe'): require_application('offline-board')
    assert read_provenance('offline-board') == {'hex': 'old-default-image'}
    quarantine('second-board', 'another failed flash')
    assert (previous / 'tinyg-hil-second-board.flash-unsafe').exists() and not (unset / 'xdg').exists()


@pytest.mark.parametrize('case', ['home', 'xdg', 'relative-xdg', 'previous', 'variable', 'tilde', 'tilde-slashes',
                                  'inner-slashes', 'empty'])
def test_night_library_chooses_the_same_directory(unset, monkeypatch, case):
    if case == 'xdg': monkeypatch.setenv('XDG_STATE_HOME', str(unset / 'xdg'))
    if case == 'relative-xdg': monkeypatch.setenv('XDG_STATE_HOME', 'relative/state')
    if case == 'previous': (unset / 'previous').mkdir()
    if case == 'variable': monkeypatch.setenv('TINYG_HIL_STATE', str(unset / 'bench'))
    if case == 'tilde': monkeypatch.setenv('TINYG_HIL_STATE', '~/bench')
    if case == 'tilde-slashes': monkeypatch.setenv('TINYG_HIL_STATE', '~//bench')
    if case == 'inner-slashes': monkeypatch.setenv('TINYG_HIL_STATE', str(unset) + '//bench///state')
    if case == 'empty': monkeypatch.setenv('TINYG_HIL_STATE', '')
    chosen = state.state_dir()
    assert unset in chosen.parents                       # never outside this test's directory, e.g. /bench
    assert Path(_night('_state_dir').stdout.strip()) == chosen    # Path: repeated slashes are one
    record = state.port_path('offline-board', 'flashed'); record.parent.mkdir(parents=True, exist_ok=True)
    record.write_text('current-image')
    legacy = '/tmp/tinyg-hil-offline-board.flashed'      # the night library's fixed legacy path
    assert not Path(legacy).exists() and Path(_night().stdout.strip()) == record


def test_night_library_refuses_a_relative_state_directory(unset, monkeypatch):
    monkeypatch.setenv('TINYG_HIL_STATE', 'bench')
    for function in ('_state_dir', '_flash_record'):
        result = _night(function, check=False)
        assert result.returncode != 0 and result.stdout == '' and 'absolute' in result.stderr


def test_flash_write_is_persistent_and_leaves_legacy_alone(paths):
    old = state.port_path('offline-board', 'flashed', legacy=True)
    old.write_text('old-image')
    state.write_flash_record('offline-board', {'hex': 'new-image'})
    assert read_provenance('offline-board') == {'hex': 'new-image'}
    assert old.read_text() == 'old-image'
    assert list(state.state_dir().glob('*.flashed.*')) == []


def test_new_holders_with_different_state_dirs_still_exclude(paths, monkeypatch, tmp_path):
    with BoardLock('offline-board').acquire('first directory'):
        monkeypatch.setenv('TINYG_HIL_STATE', str(tmp_path / 'other'))
        with pytest.raises(BoardBusy): BoardLock('offline-board').acquire('second directory')
