#!/usr/bin/env bash
# Start an interactive shell in the CrazySim container, with this repo mounted at /work.
# Host networking so the cflib UDP ports (19850+) are reachable from the host too.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"   # repo root
exec docker run --rm -it --net=host \
    -v "$ROOT":/work \
    -w /work \
    crazysim:22.04 bash
