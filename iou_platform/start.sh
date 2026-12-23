#!/usr/bin/env bash
set -e
PLATFORM_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
exec /home/lenovo/venvs/estun_vision/bin/python -u "${PLATFORM_DIR}/server.py" \
  --data /mnt/c/Users/Lenovo/Desktop/estun_raw_data/single \
  --model '/mnt/c/Users/Lenovo/Desktop/best.pt' \
  --port 8772
