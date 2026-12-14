#!/usr/bin/env bash
set -euo pipefail

# Incremental rsync deployment from laptop to Raspberry Pi 5 (no Git on RPi).
# Usage:
#   ./scripts/deploy_to_rpi.sh [--dry-run] [--restart] [--host <ip-or-host>] [--user <user>] [--dir <remote-dir>]

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

RPI_USER="${RPI_USER:-karan}"
RPI_HOST="${RPI_HOST:-karan.local}"
RPI_DIR="${RPI_DIR:-~/Sem-5-mini-project}"
DRY_RUN=""
RESTART_SERVICE=false

while [[ $# -gt 0 ]]; do
  case "$1" in
    --dry-run|-n)
      DRY_RUN="--dry-run"
      shift
      ;;
    --restart)
      RESTART_SERVICE=true
      shift
      ;;
    --host)
      RPI_HOST="$2"
      shift 2
      ;;
    --user)
      RPI_USER="$2"
      shift 2
      ;;
    --dir)
      RPI_DIR="$2"
      shift 2
      ;;
    -h|--help)
      echo "Usage: $0 [--dry-run] [--restart] [--host <ip-or-host>] [--user <user>] [--dir <remote-dir>]"
      echo "Env vars: RPI_USER (default: karan), RPI_HOST (default: karan.local), RPI_DIR (default: ~/Sem-5-mini-project)"
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      exit 1
      ;;
  esac
done

IGNORE_FILE="${REPO_ROOT}/.deployignore"
if [[ ! -f "${IGNORE_FILE}" ]]; then
  echo "Error: .deployignore not found at ${IGNORE_FILE}" >&2
  exit 1
fi

echo "Deploying ${REPO_ROOT} -> ${RPI_USER}@${RPI_HOST}:${RPI_DIR} ${DRY_RUN:+(DRY RUN)}"
rsync -avz --delete ${DRY_RUN} \
  --exclude-from="${IGNORE_FILE}" \
  -e "ssh -o ConnectTimeout=10" \
  "${REPO_ROOT}/" "${RPI_USER}@${RPI_HOST}:${RPI_DIR}/"

if [[ "${RESTART_SERVICE}" == "true" && -z "${DRY_RUN}" ]]; then
  echo "Restarting xarm-dashboard.service on ${RPI_HOST}..."
  ssh -o ConnectTimeout=10 "${RPI_USER}@${RPI_HOST}" "sudo systemctl restart xarm-dashboard.service"
fi

echo "Deploy complete."
