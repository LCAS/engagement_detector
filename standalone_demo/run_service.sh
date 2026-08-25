#!/bin/sh
# Launch the engagement scoring service (see engagement_service.py for the API).
# Works from any cwd; extra args pass through (e.g. ./run_service.sh --port 8200).
cd "$(dirname "$0")" || exit 1
exec .venv/bin/python engagement_service.py "$@"
