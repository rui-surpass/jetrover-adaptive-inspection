#!/bin/bash
set -e
cd "$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)"
case "${1:-help}" in
  real-test) exec python3 tools/real_test_session.py --prepare-services "${@:2}" ;;
  replay) exec python3 inspection_workbench.py --replay samples/replay/selection.json ;;
  doctor) exec python3 tools/field_check.py "${@:2}" ;;
  export) exec python3 tools/export_results.py ;;
  help) printf 'Usage: bash start.sh {real-test|replay|doctor|export}\n' ;;
  *) printf 'Unknown command: %s\n' "$1" >&2; exit 2 ;;
esac
