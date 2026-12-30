#!/bin/sh
set -eu
cd "$(dirname "$0")/../.."
docker build -t tinyg-avr-ci tools/avr-toolchain >&2
docker build -t tinyg-warnings tools/warnings >&2
exec docker run --rm --network none -e LC_ALL=C -v "$PWD:/src:ro" \
    -w /src tinyg-warnings python3 tools/warnings/check.py "$@"
