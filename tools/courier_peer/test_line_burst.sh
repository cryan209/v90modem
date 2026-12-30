#!/usr/bin/env bash
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
scratch="$(mktemp -d)"
trap 'rm -rf "$scratch"' EXIT
"${CXX:-c++}" -std=c++17 -Wall -Wextra -pedantic "$here/test_line_burst.cpp" -o "$scratch/test"
"$scratch/test"
