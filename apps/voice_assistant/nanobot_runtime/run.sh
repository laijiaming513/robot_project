#!/usr/bin/env bash
set -euo pipefail
runtime=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
if [[ ! -x "$runtime/.venv/bin/python" ]]; then
    printf '%s\n' '请先执行 nanobot_runtime/setup.sh。' >&2
    exit 1
fi
cd -- "$runtime/.."
export LOGURU_LEVEL="${LOGURU_LEVEL:-WARNING}"
exec "$runtime/.venv/bin/python" -u main.py "$@"
