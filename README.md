# Miata CAN-to-BLE Bridge for RaceChrono

Captures CAN bus data from an ND2 Miata via an 8devices KORLAN DB9 adapter and forwards it over BLE to RaceChrono.

## Hardware

- Arduino Nano ESP32
- 8devices KORLAN DB9 (USB-to-CAN adapter)
- USB-C hub with power passthrough
- OBD-II cable for KORLAN

## Wiring

```
[Miata OBD-II] → [KORLAN DB9] → [USB-A to hub] → [USB-C Hub] → [Nano ESP32]
                                                      ↑
                                                 [Power input]
```

## Building

### Prerequisites

1. Install [PlatformIO](https://platformio.org/install)
2. Install VS Code with PlatformIO extension (recommended)

### Build

```bash
pio run -e nano_esp32          # firmware
pio test -e native             # host unit tests
```

The firmware reports its git commit and commit date (`/` page, `/status` →
`fw`, `fwDate`; `-dirty` = built with uncommitted changes).

## First-time setup

1. **First flash over USB (esptool).** Put the Nano in bootloader mode
   (bridge GND and B1, plug in USB) and run `pio run -e nano_esp32 -t upload`,
   or, on a factory-fresh Nano (stock bootloader and partition table), flash
   a downloaded release `firmware.bin` with esptool:
   `esptool.py --chip esp32s3 write_flash 0x10000 firmware.bin`.
2. **Join the hotspot.** With no known WiFi in range the bridge starts the
   hotspot `MiataCAN-Bridge` (default password `miata-can`). Browse to
   http://192.168.4.1.
3. **On the WiFi page**, set:
   - your WiFi network(s) (ranked; the bridge joins the best one in range),
   - your own **hotspot password** (8-63 characters; the UI warns while the
     default is in use),
   - an **OTA password** (8-63 characters). Wireless flashing stays OFF until
     one is set. Passwords are write-only: no page or API ever shows them.
4. Reboot (Home → Reboot). New passwords apply from the next boot.

## Updating

### From the web UI (`/update`)

With the bridge on a WiFi network that has internet (hotspot-only cannot reach
GitHub), open **Update**. It checks the latest GitHub release
(`version.json`) against the running commit; **Install latest** downloads
`firmware.bin` over verified HTTPS into the spare app slot, checks it, then
reboots into it. If anything fails the current firmware keeps running.
The download takes about a minute and pauses CAN processing meanwhile.

API: `GET /api/update/check` → `{ok, fw, fwDate, latest, latestDate, size,
updateAvailable}`; `POST /api/update/install` → `{ok:true, rebooting:true}` or
`{ok:false, err}`. Only the official release URL is ever fetched.

### Over WiFi with PlatformIO (espota)

```bash
export MIATA_BRIDGE_OTA_PW='<the OTA password set on /wifi>'
pio run -e nano_esp32_ota -t upload
```

### Publishing a release (maintainers)

`tools/release.sh [--dry-run] [<commit>]` builds the commit in a clean
temporary worktree (no `include/secrets.h`), refuses if the tree is dirty, the
image is too big, or it contains `$MIATA_BRIDGE_OTA_PW` (checked when set),
writes `version.json`, moves tag `latest` and creates/updates the GitHub
release `latest` (`firmware.bin` + `version.json`).

### Private builds and `include/secrets.h`

`include/secrets.h` (gitignored, template `include/secrets.h.example`) may
define `OTA_PASSWORD`. A device whose NVS has no OTA password yet copies it
into NVS once at boot. Because it is compiled into the image, never publish a
binary built with a `secrets.h`; release builds never have one.

## Usage

### Serial Commands

Connect via serial monitor (115200 baud) for debugging:

| Command | Description |
|---------|-------------|
| `status` / `s` | Show current status |
| `ids` / `i` | List all discovered CAN IDs |
| `reset` / `r` | Reset counters and ID list |
| `help` / `h` | Show available commands |

### Finding CAN IDs

The bridge always forwards whitelisted raw frames plus the decoded profile
channels. Every CAN ID seen on the bus is listed on the web UI home page
(`/ids`); correlate IDs with actions (RPM, steering, etc.).

### RaceChrono Setup

1. Open RaceChrono on iPhone
2. Go to Settings → DIY devices
3. Add new BLE device
4. Select "Miata CAN Bridge"
5. Configure CAN channels based on discovered IDs

The decoded `Steering` channel auto-zeroes itself on the first few seconds of straight
driving (front wheel speeds equal); see [docs/nd2-can-channels.md](docs/nd2-can-channels.md#steering-auto-zero).

### USB management mode

No WiFi handy? Unplug the KORLAN and plug the Nano straight into a computer
with a USB data cable. About 15 s after power-up, when the bridge sees nothing
at all on its USB port (not even a hub), it turns into a USB network adapter:

1. The computer finds a new wired network ("CAN Bridge Network") and gets an
   address by DHCP (driverless on macOS, Linux and Windows 11).
2. Browse to **http://192.168.7.1** -- the same web pages as over WiFi, no login.

Only an address is handed out (no gateway, no DNS), so the computer keeps its
own internet connection. WiFi, OTA and BLE keep working as usual.

- **Windows 10:** may need a one-time manual driver pick: Device Manager ->
  the unknown "CAN Bridge (USB network)" device -> Update driver -> Browse ->
  Let me pick -> Network adapters -> Microsoft -> **UsbNcm Host Device**.
- **Back to bridge mode:** the switch only happens at boot. Power-cycle it in
  the car hub with the KORLAN attached, or `POST /reboot` with the KORLAN
  plugged in.
- `/status` reports `"usbNet": true` and `/usb` starts with
  "USB network mode active (192.168.7.1)" while in this mode.

## Security notes

- **The web UI has no login.** Anyone who can reach it can change settings,
  set passwords and install the official firmware. Protect it with a strong
  hotspot password and only join trusted networks (your LAN).
- Wireless flashing (espota) requires the OTA password; with none set it is off.
- `/update` only installs the official release of this repository over
  certificate-checked HTTPS. A failed or interrupted download never replaces
  the running firmware.

## Configuration

Edit `include/config.h` to customize:

- `SLCAN_SPEED_CODE` - CAN bus speed (S6 = 500kbps for ND Miata)
- `CAN_ID_WHITELIST[]` - raw CAN IDs to forward over BLE
- `BLE_DEVICE_NAME` - Bluetooth device name

## Known Mazda ND Miata CAN IDs

These are suspected IDs - verify on the car:

| CAN ID | Data (suspected) |
|--------|------------------|
| 0x200 | Steering angle |
| 0x201 | RPM, throttle |
| 0x212 | Vehicle speed |
| 0x231 | Brake pressure |
| 0x240 | Accelerator pedal |
| 0x4B0 | Wheel speeds |

## Troubleshooting

### KORLAN not detected

1. Check USB hub connections
2. Try a different USB-A port on the hub
3. Some hubs may not support USB host passthrough - try a simple OTG adapter

### No CAN data

1. Verify car is running (or ignition ON)
2. Check KORLAN LEDs (should blink on CAN activity)
3. Verify CAN speed setting matches vehicle (500kbps for ND Miata)

### BLE not connecting

1. Check iPhone Bluetooth is enabled
2. Try forgetting and re-pairing the device
3. Check serial output for BLE status

## License

MIT
