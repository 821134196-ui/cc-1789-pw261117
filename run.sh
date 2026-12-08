#!/usr/bin/env bash
# Convenience entry point: delegates to sim/run.sh.
exec "$(dirname "${BASH_SOURCE[0]}")/sim/run.sh" "$@"
