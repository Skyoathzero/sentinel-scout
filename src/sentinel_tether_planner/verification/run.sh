#!/bin/sh
set -e
cd "$(dirname "$0")"
build=$(mktemp -d)
c++ -std=c++17 -O2 -Wall -Wextra -I ../include check_rule.cpp -o "$build/check_rule"
"$build/check_rule" "$@"
rm -rf "$build"
python3 mutants.py
