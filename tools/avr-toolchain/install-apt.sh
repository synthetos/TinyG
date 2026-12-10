#!/bin/sh
# Install the pinned TinyG AVR toolchain on Ubuntu 24.04 (CI runners): the same package versions as
# tools/avr-toolchain/Dockerfile. Change the versions only together with the Dockerfile.
set -eu
sudo apt-get update
sudo apt-get install -y --no-install-recommends \
    gcc-avr=1:7.3.0+Atmel3.7.0-1 avr-libc=1:2.0.0+Atmel3.7.0-1 binutils-avr=2.26.20160125+Atmel3.7.0-2
avr-gcc --version | head -1
test "$(avr-gcc -dumpversion)" = 7.3.0
