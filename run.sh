#!/bin/sh
# Run the module straight from source, for development: point a "local" module at this file.
# (The registry release runs dist/main, built by build.sh.)
cd `dirname $0`
if [ ! -f .installed ]; then ./setup.sh >&2; fi
exec venv/bin/python src/main.py "$@"
