#!/bin/sh
set -e
cd "$(dirname "$0")"
checker=$(mktemp -t sentinel_motor_check.XXXXXX)
trap 'rm -f "$checker"' EXIT
c++ -std=c++17 -O2 -Wall -Wextra -I ../sentinel_motor test_core.cpp -o "$checker"
"$checker" "${1:-5}" "${2:-3000000}"
python3 mutants.py
