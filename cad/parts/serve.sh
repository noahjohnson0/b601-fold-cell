#!/bin/bash
# Serve the breadboard viewer at http://localhost:8642
set -euo pipefail
cd "$(dirname "$0")/viewer"
exec python3 -m http.server 8642 --bind 127.0.0.1
