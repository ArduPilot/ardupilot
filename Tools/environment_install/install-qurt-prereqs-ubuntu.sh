#!/usr/bin/env bash
# Use the same QuRT installation for native builds and the CI image.
set -euo pipefail

case "${1:-}" in
    '') installer=install-native.sh ;;
    --docker) installer=build.sh ;;
    *) echo "Usage: $0 [--docker]" >&2; exit 1 ;;
esac

repo=https://gitlab.com/voxl-public/voxl-docker-images/voxl-docker-dsp-build.git
revision=3be856840b1f6ef0be4d3514f60d1d3a578c5514
tools=$(mktemp -d)
trap 'rm -rf "$tools"' EXIT
git clone --quiet --no-checkout "$repo" "$tools"
git -C "$tools" checkout --quiet --detach "$revision"
"$tools/$installer"
