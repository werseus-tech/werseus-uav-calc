#!/usr/bin/env bash
# Builds the release binary and packages the Linux x64 tar.gz archive.
# Output: dist/werseus-uav-calc-<tag>-linux-x64.tar.gz and dist/SHA256SUMS-linux.txt
# <tag> is the first argument, or v<version from Cargo.toml> when omitted.
set -euo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"

version="$(sed -n 's/^version *= *"\(.*\)"/\1/p' Cargo.toml | head -n1)"
[ -n "$version" ] || { echo "Could not read package version from Cargo.toml" >&2; exit 1; }
tag="${1:-v$version}"

cargo build --release

name="werseus-uav-calc-${tag}-linux-x64"
stage="dist/$name"
rm -rf "$stage" "dist/$name.tar.gz"
mkdir -p "$stage"

install -m 755 target/release/werseus-uav-calc "$stage/werseus-uav-calc"
[ -f README.md ] && cp README.md "$stage/"
for f in LICENSE COMMERCIAL-LICENSE.md CLA.md PRIVACY.md DISCLAIMER.md; do
  [ -f "$f" ] || { echo "Required legal file missing: $f" >&2; exit 1; }
  cp "$f" "$stage/"
done
[ -f THIRD-PARTY-NOTICES.md ] && cp THIRD-PARTY-NOTICES.md "$stage/"
[ -d examples ] && cp -r examples "$stage/examples"

tar -C dist -czf "dist/$name.tar.gz" "$name"
(cd dist && sha256sum "$name.tar.gz" > SHA256SUMS-linux.txt)
echo "Created dist/$name.tar.gz"
cat dist/SHA256SUMS-linux.txt
