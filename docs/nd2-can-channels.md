# ND2 Miata CAN Channels (verified)

Verified 2026-07-18 against a live capture from the car (engine running,
stationary): steering lock-to-lock, brake pumps, and throttle blips were
performed in sequence and each channel's response matched the action timeline.

Source equations: [timurrrr/RaceChronoDiyBleDevice can_db](https://github.com/timurrrr/RaceChronoDiyBleDevice/blob/master/can_db/mazda_mx5_nd.md)
(documented for a 2019 MX-5 RF; confirmed here on an ND2 soft top).

## RaceChrono channel configuration

Add these under Vehicle profile → CAN-Bus channels. RaceChrono uses decimal
CAN IDs.

| Channel | CAN ID (hex) | RaceChrono equation | Verified behavior |
|---|---|---|---|
| Engine RPM | 514 (0x202) | `bytesToUInt(raw, 0, 2) / 4` | idle ~800, cold fast-idle ~1400, blips to ~1700 |
| Accelerator (%) | 514 (0x202) | `E / 2.5` | 0 at rest, ~44% on small blips |
| Speed | 514 (0x202) | `bytesToInt(raw, 2, 2) / 360.0` | 0.0 while stationary. Yields m/s (RaceChrono's internal speed unit) — pick mph/km/h display in RaceChrono's unit settings, don't convert in the equation. Scale worth confirming against the speedometer on first drive. |
| Steering angle (°) | 134 (0x086) | `(16000 - bytesToUInt(raw, 0, 2)) * 0.1` | ±~490° at full lock; positive = right. **The firmware's built-in channel clamps the result to ±600°** — see the note below. |
| Brake pressure (%) | 120 (0x078) | `min(max(bitsToUInt(raw, 28, 12) - 154, 0) / 4.0, 100)` | 0 released, ~61% hard static pump; rescaled from the community /2.56 for track headroom (offset tuned to this car's 152-153 baseline) |
| Brake position (%) | 120 (0x078) | `min(max(bitsToUInt(raw, 28, 12) - 156, 0) / 2.56, 100)` | Legacy community scaling of the same field, kept for comparability with sessions recorded before the rescale (~95% hard static pump, clips in hard track braking) |
| Coolant temp (°C) | 1056 (0x420) | `A - 40` | Cold-start capture: 33→47 °C monotonic warmup ramp over 45 s of idle — classic ECT curve, matches Mazda 0x420 precedent. Verify ~90-100 °C plateau when warm. Not in the community db (found here). |
| Intake air temp (°C) | 1274 (0x4FA) | `bytesToUInt(raw, 4, 1) - 40` | Probable: 31→34 °C heat-soak creep at standstill idle (true ambient reads 23-24 °C in the body-module cluster). Confirm on a driving log: IAT should fall toward ambient at speed, rise at stops. |
| Wheel speed FL (m/s) | 533 (0x215) | `(bytesToUInt(raw, 0, 2) - 10000) / 360.0` | Drive-verified: r≥0.9997 vs speed; +6.0% outer in right turns |
| Wheel speed FR (m/s) | 533 (0x215) | `(bytesToUInt(raw, 2, 2) - 10000) / 360.0` | −5.0% inner in right turns |
| Wheel speed RL (m/s) | 533 (0x215) | `(bytesToUInt(raw, 4, 2) - 10000) / 360.0` | +4.8% outer, narrower arc than FL |
| Wheel speed RR (m/s) | 533 (0x215) | `(bytesToUInt(raw, 6, 2) - 10000) / 360.0` | −5.8% inner, tightest arc — corner assignment from turn geometry, conventional FL/FR/RL/RR order |

### Synthetic PID reuse (after deleting a channel)

The `/channels` page assigns each channel the lowest free synthetic PID, which
makes the ids deterministic — the same profile always lands on the same CAN IDs.
The trade-off: deleting a channel FREES its PID, so the next channel you add
takes the lowest free one, which may be a PID you just deleted. A RaceChrono
channel still defined on that CAN ID would then show the NEW signal under the
old name (same equation, different meaning). After deleting a channel, re-check
your RaceChrono channel definitions.

## Steering clamp (firmware channel only)

The equation above is unbounded, but the 16-bit field can hold raws the rack
cannot physically reach: raw 65535 works out to −4953.5°, and the on-device
channel encodes ×10 into a signed 16-bit output, so anything past ±3276.7°
saturates and RaceChrono sees a hard rail at a nonsense angle. The built-in
`Steering` channel therefore clamps the PHYSICAL value to **±600°** — well
outside the ±~490° the wheel actually travels, so no real reading is affected,
while a glitched or out-of-range frame rails at a plausible number instead of
−3276.8. Reading the raw bus with the RaceChrono equation directly (no bridge
decode) is unchanged; the clamp lives in the profile and is editable per car on
the `/channels` page.

## Steering auto-zero

The angle sensor is relative: it reads 0° wherever the wheel was when the car
started. The bridge finds true center from the front wheel speeds — when FL and
FR turn at the same speed the car is going straight, and the angle read then is
the offset. A steering sample counts as "straight" when **all** hold:

- mean front wheel speed ≥ 10 m/s (36 km/h)
- |FL − FR| / mean ≤ 0.3 %
- steering moved ≤ 2° over the last ≥ 1 s
- steering, FL and FR all updated < 200 ms ago

The offset is the mean of the qualifying angles (a slow EMA once ~3000 samples
are in, so it keeps refining all session). After **3 s** of cumulative straight
time it is applied: the `Steering` channel sends `clamp(angle − offset, ±600°)`.
Before that the channel sends exactly the raw angle, as it always did. The offset
lives in RAM only and is forgotten at boot, when steering frames stop for > 2 s
(car restarted with the bridge still powered — the sensor re-zeroed), and by the
**Re-learn** button on `/channels` (`POST /api/steerzero/reset`).
`/api/channels/live` reports `steerZero: {enabled, learned, offsetDeg, qualifiedMs}`.

It is **on by default** for any profile with channels named `Steering`,
`WheelFL` and `WheelFR` (the `mazda_nd2` seed, and profile files written by older
firmware) — nothing to edit. The **Enable/Disable** button on `/channels` saves
the choice into the profile (same save path and consent prompts as a channel
edit). In the file that is the optional key:

- absent — the default above
- `"steerZero": false` — off (written only when you disabled it)
- `"steerZero": {"steer":"S","left":"L","right":"R"}` — bind other channel names

The key is written only when it differs from the default, so existing profiles
save byte-identically. Older firmware ignores it.

Limits: a tire rolling-diameter mismatch between FL and FR (0.3 % is a few
degrees of steering wheel) and road crown / camber both bias the learned zero.
The upgrade path is to learn the FL/FR ratio from long straight runs and compare
against it instead of 1.0.

## Brake signal validation detail

The 0x078 bits 28-39 field behaves like true hydraulic pressure, not pedal
position or a switch: four stationary pumps produced four analog
build/release ramps with force-dependent peaks (raw 375/340/375/400 over a
152-153 resting baseline — the baseline is what the equation's `-156` offset
removes). Scale caveat: 100% corresponds to raw 412 and a hard stationary
pump reached 400, so track threshold braking may clip at the `min(..., 100)`
clamp; if the trace flat-tops at 100 on track, change `/2.56` to `/4.0` for
headroom. The raw field is 12-bit (max 4095); absolute units unknown.

### OBD-II query alternative (not supported by this bridge)

Brake pressure is also readable via diagnostic query — header 0x760 (ABS/DSC
module), UDS DID 0x2B0D, equation `min(100, max(0, bytesToInt(raw, 1, 2)) * 0.39)`.
The 0.39 scale ≈ 1/2.56, i.e. the same sensor scaling as the broadcast — prefer
the passive 0x078 channel (faster, no bus transmission). OBD queries would only
become interesting for values that are never broadcast (coolant temp, fuel
level); the bridge would need non-listen-only mode plus a CAN transmit path and
query scheduler to support them.

## Notes

- Bus: 500 kbps, ~790 frames/s at idle, 98 unique IDs seen with ignition on.
- The bridge runs in listen-only mode; RaceChrono requests these PIDs via the
  DIY BLE filter characteristic and the bridge forwards only what is requested.
- Captures for further decoding: `/log` page on the bridge web UI → binary
  download (17 bytes/frame) or browser-side candump export for SavvyCAN.
  Full-bus logging fills the 9.4 MB partition in roughly 3 minutes; auto
  drive-captures are rate-capped and last ~20+ minutes.
- **After parking: wait ~30 s before key-off.** The auto-capture finalizes
  once the bridge has been back on home WiFi for a few seconds. Cutting
  power mid-write risks FAT corruption (recoverable via `/fs/raw` carving,
  but avoidable).
- Gear: no confirmed broadcast byte yet. Candidates from the first drive
  capture: 0x4FE byte 0 and 0x477 byte 1 both separate 2nd vs 3rd at ~80%
  agreement with the RPM/speed ratio (value ≈ gear − 1); 0x4FE has extra
  states at stops (neutral/clutch?). To finalize: one capture holding each
  gear ~10 s steady. Until then use a RaceChrono computed gear channel from
  RPM/speed. Also identified: 0x217 bytes 4-5 and 0x25E bytes 0-1 are
  vehicle-speed mirrors (no turn asymmetry — not wheel speeds).
- Still unmapped: clutch, fuel level. Full active-ID list via `/ids`.
