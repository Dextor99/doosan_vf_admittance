#!/usr/bin/env bash
set -eu
cd -- "$(dirname -- "$0")"
export PYTHONNOUSERSITE=1
export XDG_CACHE_HOME="$PWD/.tmp/cache"
export MPLCONFIGDIR="$PWD/.tmp/matplotlib"
mkdir -p "$XDG_CACHE_HOME" "$MPLCONFIGDIR"
export TMPDIR="$PWD/.tmp"
exec .venv/bin/python -B -m assembly_lab "$@"
