#!/usr/bin/env bash
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
"$DIR/.nixpilot/bootstrap-nix.sh" --from "$DIR/.nixpilot/nix" || true
"$DIR/.nixpilot/bootstrap-tailscale.sh" --from "$DIR/.nixpilot/tailscaled" || true
exec "$DIR/launch_chffrplus.sh"
