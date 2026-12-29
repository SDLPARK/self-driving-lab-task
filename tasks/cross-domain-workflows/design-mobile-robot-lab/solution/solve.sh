#!/bin/bash
set -euo pipefail
python3 "$(dirname "$0")/design.py" /app/output
