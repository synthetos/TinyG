# The pinned TinyG AVR toolchain: avr-gcc 7.3.0, binutils 2.26, avr-libc 2.0.0 (ubuntu-24.04 packages).
# .github/workflows/build.yml and archive-release.yml (main branch) install the same package versions; release hex files,
# merge gates and bench soaks all use this compiler. Build: docker build -t tinyg-avr-ci tools/avr-toolchain
# Pinned 2026-11-16: base image by digest and exact package versions, so a rebuild of this image gives the same
# compiler. Building the 450.06 tag (plain -g Makefile) in it reproduces the released tinyg-450.06.hex byte for byte.
# If CI's ubuntu-24.04 image moves to newer package versions, update both together and re-verify against CI.
FROM ubuntu@sha256:73b999393d07f2bf65a40373778a44dc9a6d54ad7718d29247d8ff9413c4d6a8
RUN apt-get update && apt-get install -y --no-install-recommends \
        gcc-avr=1:7.3.0+Atmel3.7.0-1 \
        avr-libc=1:2.0.0+Atmel3.7.0-1 \
        binutils-avr=2.26.20160125+Atmel3.7.0-2 \
        make=4.3-4.1build2 \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /src
