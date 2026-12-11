#!/bin/sh
# Run the module straight from source (for a "local" module entry in the machine config).
# Run ./setup.sh once first.
cd "$(dirname "$0")"
exec venv/bin/python src/main.py "$@"
