#!/usr/bin/env bash
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
"$DIR/.nixpilot/bootstrap-nix.sh" --from "$DIR/.nixpilot/nix" || true
exec "$DIR/launch_chffrplus.sh"
