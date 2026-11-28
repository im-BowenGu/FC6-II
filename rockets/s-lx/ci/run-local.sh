#!/bin/sh
# S-LX local CI entry point. Runs entirely on the developer's machine / local
# CI server -- nothing here depends on GitHub Actions, a PR, or upstream refs.
#
#   ./rockets/s-lx/ci/run-local.sh
#
# For the 100 Hz surrogate regression run: make -C ../FC6-II-simulator ci
set -eu

root=$(CDPATH= cd -- "$(dirname -- "$0")/../../.." && pwd)
cd "$root"

echo "== S-LX local CI: host tests + model manifest =="
make -C rockets/s-lx ci

echo "S-LX local CI PASSED"
