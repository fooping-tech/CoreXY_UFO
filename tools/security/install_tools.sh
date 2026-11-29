#!/usr/bin/env bash
# Install the pinned secret scanner (gitleaks) into tools/.bin (git-ignored).
#
#   tools/security/install_tools.sh
#
# The version is pinned and the download is checked against the SHA-256 below
# (copied from the upstream release checksums when the version was chosen), so a
# tampered release asset or a moved tag cannot slip in. To upgrade: pick a release
# that has been out for at least two weeks, update VERSION and the hashes together.
# Same version and hashes as CoreXY_UFO_Game/tools/security/install_tools.sh.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
BIN="$ROOT/tools/.bin"
mkdir -p "$BIN"

GITLEAKS_VERSION="8.30.1"

case "$(uname -s)-$(uname -m)" in
  Darwin-arm64)
    GITLEAKS_ASSET="gitleaks_${GITLEAKS_VERSION}_darwin_arm64.tar.gz"
    GITLEAKS_SHA="b40ab0ae55c505963e365f271a8d3846efbc170aa17f2607f13df610a9aeb6a5" ;;
  Darwin-x86_64)
    GITLEAKS_ASSET="gitleaks_${GITLEAKS_VERSION}_darwin_x64.tar.gz"
    GITLEAKS_SHA="dfe101a4db2255fc85120ac7f3d25e4342c3c20cf749f2c20a18081af1952709" ;;
  Linux-x86_64)
    GITLEAKS_ASSET="gitleaks_${GITLEAKS_VERSION}_linux_x64.tar.gz"
    GITLEAKS_SHA="551f6fc83ea457d62a0d98237cbad105af8d557003051f41f3e7ca7b3f2470eb" ;;
  *) echo "unsupported platform: $(uname -s)-$(uname -m)" >&2; exit 1 ;;
esac

sha256() { if command -v sha256sum >/dev/null; then sha256sum "$1" | cut -d' ' -f1; else shasum -a 256 "$1" | cut -d' ' -f1; fi; }

if [[ -x "$BIN/gitleaks" ]] && "$BIN/gitleaks" --version 2>/dev/null | grep -q "$GITLEAKS_VERSION"; then
  echo "gitleaks $GITLEAKS_VERSION: already installed"; exit 0
fi
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT
curl -fsSL -o "$tmp/archive.tar.gz" \
  "https://github.com/gitleaks/gitleaks/releases/download/v${GITLEAKS_VERSION}/${GITLEAKS_ASSET}"
got="$(sha256 "$tmp/archive.tar.gz")"
if [[ "$got" != "$GITLEAKS_SHA" ]]; then
  echo "gitleaks: SHA-256 mismatch (expected $GITLEAKS_SHA, got $got). Not installing." >&2
  exit 1
fi
tar -xzf "$tmp/archive.tar.gz" -C "$tmp" gitleaks
install -m 0755 "$tmp/gitleaks" "$BIN/gitleaks"
echo "gitleaks $GITLEAKS_VERSION: installed to tools/.bin/gitleaks (sha256 verified)"
