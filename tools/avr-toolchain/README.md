# Pinned AVR toolchain

Since November 2026, TinyG release builds (450.x), merge gates and bench soaks use one compiler:

| Component | Version | Ubuntu 24.04 package |
|---|---|---|
| avr-gcc | 7.3.0 | `gcc-avr=1:7.3.0+Atmel3.7.0-1` |
| binutils | 2.26 | `binutils-avr=2.26.20160125+Atmel3.7.0-2` |
| avr-libc | 2.0.0 | `avr-libc=1:2.0.0+Atmel3.7.0-1` |

Other compilers, for example a newer Homebrew avr-gcc or a distribution's current package, build working firmware too.
But it is different firmware: different code, sizes and timing. Bench results only hold for the binary that was
tested, so build with this toolchain for anything that is flashed for testing or released. (Releases before 450.x were built with Atmel Studio.)

Files:
- `Dockerfile`: the build container (`tinyg-avr-ci`). It starts from an Ubuntu 24.04 image pinned by digest and installs the exact packages, so rebuilding the image gives the same compiler.
- `install-apt.sh`: installs the same packages on an Ubuntu 24.04 machine (GitHub Actions uses this).

## Build the container

Needs Docker (on Linux, add yourself to the `docker` group and log in again).

```
docker build -t tinyg-avr-ci tools/avr-toolchain
docker run --rm tinyg-avr-ci avr-gcc --version      # avr-gcc (GCC) 7.3.0
```

## Build firmware with it

From the repository root:

```
cd firmware/tinyg
docker run --rm --user "$(id -u):$(id -g)" -v "$PWD:$PWD" -w "$PWD" tinyg-avr-ci make -B
```

`-B` rebuilds every object: without it, make reuses objects a different compiler left in `build/`. The output is `build/tinyg.hex` and `build/tinyg.elf`. `make lint` and `make clean` run the same way.

## Flash it with the test harness

The harness builds in the container when `TINYG_BUILD_IMAGE` names it. It records the image ID with the flash, so the
run record says which compiler built the board's firmware:

```
export TINYG_BUILD_IMAGE=tinyg-avr-ci
cd tests/hil
uv run python -m tinyg_hil flash --port /dev/serial/by-id/usb-FTDI_... --build ../..
```

Without `TINYG_BUILD_IMAGE` the harness uses whatever `avr-gcc` is on `PATH`. Put the export in your shell profile on
a bench machine.

## Check a release

A release built here matches the published hex byte for byte:

```
git worktree add --detach /path/to/rel 450.07
cd /path/to/rel/firmware/tinyg
docker run --rm --user "$(id -u):$(id -g)" -v "$PWD:$PWD" -w "$PWD" tinyg-avr-ci make
sha256sum build/tinyg.hex          # compare with SHA256SUMS on the GitHub release
```

## Changing the toolchain

The toolchain changes only by maintainer decision. When it does:
1. Change the versions in `Dockerfile` and `install-apt.sh` (which also holds the CI version check) in one commit.
2. Rebuild the container on every bench machine.
3. Run the release checks (bug suite and soaks) on the bench with a hex from the new toolchain before tagging anything built with it.
