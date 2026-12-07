#!/usr/bin/env bash
# =============================================================================
# flash-preflight.sh — is this device safe to flash right now?
# =============================================================================
# Asks the LIVE device one question before anything is written to it, and
# refuses the flash if the answer means an automatic rollback would be unsafe.
# It reads only: GET /api/channels. No secrets, no writes, no side effects —
# which is why it is tracked in the repo rather than living in the (gitignored)
# flash plumbing. The guard logic ships in the deploy candidate
# it guards.
#
#   usage: tools/flash-preflight.sh <host>
#
#   exit 0  proceed
#   exit 1  REFUSE — reason on stdout
#   exit 3  device unreachable; the CALLER decides (espota fails safely against a
#           dark device, and a BLE session legitimately turns WiFi off, so this is
#           not by itself a reason to refuse)
#
# ⛔ The refusal:
#
#   (a) The ARMED listen-only pair — the profile file says listenOnly:false while
#       the live adapter is clamped listen-only. Every firmware built before the
#       clamp applies the file's value UNCONDITIONALLY at boot, so a rollback
#       would bring the car's powertrain bus up in normal mode and start ACKing
#       frames. Only the armed PAIR is refused; file-false + live-false proceeds.
#       Note WHY, because the obvious reading is wrong: the pair check reads the
#       LIVE adapter mode, not any consent record — no endpoint exposes the NVS
#       `canListenOnly` value (noted for I7), so this script cannot know what the
#       owner consented to. What makes file-false + live-false safe is not an
#       inference about consent but the TARGET: every image this script can flash
#       as a rollback (last-good is I3 or newer) boots the file through the
#       listen-only clamp, so the file's `false` is clamped there too. The
#       protection is the clamp in the target firmware, not a consent guess here.
#
# ⛔ FAIL CLOSED. "Reachable" and "readable" are different questions, and only
# one of them is a reason to proceed:
#
#   * transport failure on /api/channels  -> exit 3, the dark device. The ONLY
#     producer of exit 3.
#   * ANY other non-200, or a body that does not parse -> REFUSE. An unreadable
#     answer from a device that is right there is not an answer, and treating it
#     as "no hazard reported" is exactly how a guard passes the state it exists
#     to catch.
#
# Compatibility, both directions: a firmware too old to report a key simply has
# no armed state to detect, and absent keys proceed.
#
# The operator line prints VALUES, never key presence.
# =============================================================================
set -uo pipefail

HOST="${1:-}"
if [[ -z "$HOST" ]]; then
  echo "usage: $(basename "$0") <host>"
  exit 2
fi

TMP="$(mktemp)"
trap 'rm -f "$TMP"' EXIT

# The payload may be pre-supplied through the environment, which is how the
# stage-3 truth table exercises every branch without a device. SET but EMPTY
# means "the endpoint answered with nothing", which is a state of its own; the
# companion *_CODE var defaults to 200 so an existing row keeps its meaning.
if [[ -n "${PREFLIGHT_CH_JSON+x}" ]]; then
  CH="$PREFLIGHT_CH_JSON"
  CH_CODE="${PREFLIGHT_CH_CODE:-200}"
else
  # -o/-w instead of -f: the HTTP CODE is the whole point, and -f throws it away
  # by collapsing every 4xx/5xx into one exit status.
  CH_CODE="$(curl -sS -m 10 -o "$TMP" -w '%{http_code}' \
             "http://$HOST/api/channels" 2>/dev/null)" || CH_CODE="000"
  CH="$(cat "$TMP")"
fi

if [[ -z "$CH_CODE" || "$CH_CODE" == "000" ]]; then
  echo "device $HOST did not answer /api/channels"
  exit 3
fi
if [[ "$CH_CODE" != "200" ]]; then
  echo "REFUSE: $HOST is reachable but /api/channels answered HTTP $CH_CODE -- a"
  echo "        device that cannot be read is not a device proven safe to flash."
  exit 1
fi

# ONE decision, in one place, on parsed JSON. Never `grep -q` on a JSON blob:
# that is fail-OPEN by construction (a truncated or renamed field silently stops
# matching and the flash proceeds), which is the wrong direction for a guard.
_CH="$CH" python3 -c '
import json, os, sys

def parse(txt, name):
    if txt.strip() == "":
        print("REFUSE: %s answered an EMPTY body with HTTP 200 -- an unreadable "
              "answer from a device that is right there is not a safe answer" % name)
        sys.exit(1)
    try:
        v = json.loads(txt)
    except Exception as e:
        print("REFUSE: %s answered something that is not JSON (%s) -- an "
              "unreadable device is not a device proven safe to flash" % (name, e))
        sys.exit(1)
    if not isinstance(v, dict):
        print("REFUSE: %s did not answer a JSON object" % name)
        sys.exit(1)
    return v

ch = parse(os.environ["_CH"], "/api/channels")

# (a) The armed listen-only pair. `is False` / `is True` on purpose: a missing
# key reads as None and proceeds, which is the old-firmware case. `listenOnly` is
# the LIVE adapter mode; there is no endpoint for the NVS consent record, so the
# unarmed case is safe because of the clamp in the rollback target, not because
# live-false implies the owner consented (see the header block).
if ch.get("profileListenOnly") is False and ch.get("listenOnly") is True:
    print("REFUSE: the profile file requests NORMAL mode while the bridge is "
          "clamped listen-only -- an automatic rollback would apply that file "
          "unconditionally and ACK on the car bus.")
    print("        (converge it: wait ~10 s for the firmware to, or POST /api/can "
          "listenOnly=1, then retry)")
    sys.exit(1)

# VALUES, never key presence: a green line printed over a false value is how an
# operator reads a pass off a guard that just waved a hazard through.
bits = []
if "profileListenOnly" in ch:
    bits.append("profileListenOnly=%s" % ch["profileListenOnly"])
if "listenOnly" in ch:
    bits.append("listenOnly=%s" % ch["listenOnly"])
print("preflight ok" + (": " + ", ".join(bits) if bits else " (firmware predates "
      "the reported keys)"))
sys.exit(0)
'
exit $?
