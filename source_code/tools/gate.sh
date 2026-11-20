#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."

if command -v pio >/dev/null 2>&1; then
  exec pio run "$@"
fi

exec "$HOME/.platformio/penv/bin/pio" run "$@"
