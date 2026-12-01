#!/usr/bin/env bash
set -euo pipefail
# All dependencies and the Adaptive NMPC solver are installed at build time.
exec "$@"
