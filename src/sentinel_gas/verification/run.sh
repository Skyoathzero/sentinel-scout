#!/bin/sh
set -e
cd "$(dirname "$0")"
python3 check_laws.py "$@"
python3 mutants.py
