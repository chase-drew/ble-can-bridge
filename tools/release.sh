#!/usr/bin/env bash
# =============================================================================
# release.sh — publish firmware as the GitHub release devices update from
# =============================================================================
#   usage: tools/release.sh [--dry-run] [<commit>]      (default commit: HEAD)
#
# Builds <commit> in a clean temporary git worktree (no include/secrets.h, so
# no private OTA password can be compiled in), checks the image, writes
# version.json, then moves tag `latest` to <commit> and creates/updates the
# GitHub release `latest` with firmware.bin + version.json. Devices fetch
#   https://github.com/<FW_REPO>/releases/latest/download/{version.json,firmware.bin}
#
# Refuses when: the working tree has uncommitted changes, a secrets.h is in the
# build tree, the image is over the size cap, the image does not carry the
# commit's SHA, or it contains $MIATA_BRIDGE_OTA_PW (checked when set; the value
# is passed to grep via a pipe, never printed or put on a command line).
#
# --dry-run: everything except tag / push / gh. Output: .pio/release/
# =============================================================================
set -euo pipefail

DRY=0
if [[ "${1:-}" == "--dry-run" ]]; then DRY=1; shift; fi
REF="${1:-HEAD}"
SIZE_CAP=2800000

die() { echo "release: REFUSED: $*" >&2; exit 1; }

ROOT="$(git rev-parse --show-toplevel)"
cd "$ROOT"
PIO="${PIO:-$(command -v pio || echo "$HOME/.platformio/penv/bin/pio")}"
REPO="$(sed -n 's/^#define FW_REPO "\(.*\)"$/\1/p' include/config.h)"
[[ -n "$REPO" ]] || die "FW_REPO not found in include/config.h"

[[ -z "$(git status --porcelain --untracked-files=no)" ]] || die "working tree is dirty; commit or stash first"
SHA_FULL="$(git rev-parse --verify "$REF^{commit}")" || die "unknown commit: $REF"
SHA="$(git rev-parse --short=7 "$SHA_FULL")"
# Same formula as tools/build_id.py (FW_DATE), so version.json matches the image.
DATE="$(TZ=UTC git log -1 --date=format-local:%Y-%m-%dT%H:%M:%SZ --format=%cd "$SHA_FULL")"

WT="$(mktemp -d "${TMPDIR:-/tmp}/fw-release-XXXXXX")"
cleanup() { git worktree remove --force "$WT" >/dev/null 2>&1 || rm -rf "$WT"; }
trap cleanup EXIT
git worktree add --detach "$WT" "$SHA_FULL" >/dev/null

secrets_check() {
    local found
    found="$(find "$WT" -path "$WT/.pio" -prune -o -name 'secrets.h' -print)"
    [[ -z "$found" ]] || die "secrets.h present in the build tree: $found"
}

secrets_check
echo "release: building $SHA ($DATE) in a clean worktree..."
"$PIO" run -d "$WT" -e nano_esp32 >"$WT.build.log" 2>&1 || { tail -30 "$WT.build.log"; die "build failed"; }
rm -f "$WT.build.log"
secrets_check

BIN="$WT/.pio/build/nano_esp32/firmware.bin"
SIZE="$(stat -c %s "$BIN")"
(( SIZE <= SIZE_CAP )) || die "firmware.bin is $SIZE B, over the $SIZE_CAP B cap"
grep -q -a -F "\"fw\":\"$SHA\"" "$BIN" || die "firmware.bin does not report fw=$SHA (dirty or unknown build id?)"

if [[ -n "${MIATA_BRIDGE_OTA_PW:-}" ]]; then
    HITS="$(grep -c -a -F -f <(printf '%s\n' "$MIATA_BRIDGE_OTA_PW") "$BIN" || true)"
    [[ "$HITS" == "0" ]] || die "firmware.bin CONTAINS the OTA password ($HITS hits)"
    echo "release: OTA password check: absent from firmware.bin"
else
    echo "release: WARNING: MIATA_BRIDGE_OTA_PW not set, OTA password scan skipped"
fi

OUT="$ROOT/.pio/release"
mkdir -p "$OUT"
cp "$BIN" "$OUT/firmware.bin"
printf '{"sha":"%s","date":"%s","size":%s}\n' "$SHA" "$DATE" "$SIZE" >"$OUT/version.json"
echo "release: firmware.bin $SIZE B, version.json: $(cat "$OUT/version.json")"

if (( DRY )); then
    echo "release: --dry-run: would tag latest -> $SHA, push it, and publish release 'latest' on $REPO"
    exit 0
fi

TITLE="Latest firmware $SHA $DATE"
git tag -f latest "$SHA_FULL"
git push -f origin latest
if gh release view latest -R "$REPO" >/dev/null 2>&1; then
    gh release upload latest "$OUT/firmware.bin" "$OUT/version.json" -R "$REPO" --clobber
    gh release edit latest -R "$REPO" --title "$TITLE" --latest
else
    gh release create latest "$OUT/firmware.bin" "$OUT/version.json" -R "$REPO" \
        --title "$TITLE" --notes "Firmware $SHA built $DATE. Devices install it from /update." --latest
fi
echo "release: published $SHA to https://github.com/$REPO/releases/tag/latest"
