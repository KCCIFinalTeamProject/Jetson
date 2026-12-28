#!/usr/bin/env bash
set -euo pipefail

exec journalctl -u mjpeg-stream.service -n 50 -f --no-pager
