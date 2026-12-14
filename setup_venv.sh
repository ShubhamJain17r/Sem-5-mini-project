#!/usr/bin/env bash
set -euo pipefail

# Lightweight wrapper calling scripts/setup_rpi.sh
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec "${SCRIPT_DIR}/scripts/setup_rpi.sh" "$@"
