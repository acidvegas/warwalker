# Warwalker

A pocket **WiFi (2.4 + 5 GHz) + BLE survey logger** built on a Seeed **XIAO
ESP32-C5**. It walks an area scanning every band, logs each network to microSD
with the GPS position, shows live counts and browsable lists on an OLED, and
beeps on open networks (detecting captive portals so it doesn't waste time on
them). A one-button UI drives everything, including a "fox hunt" mode that turns
the buzzer into a Geiger counter for locating a specific transmitter.

Dedup, unique counts, and transmitter-position solving happen **offline** from
the CSV logs (see `tools/solve_positions.py`): on-device RAM stays constant no
matter how many networks are around, so it never runs out or drops data.

---

## Hardware

| Part    | Model                       | Notes                                                                 |
|---------|-----------------------------|-----------------------------------------------------------------------|
| MCU     | **Seeed XIAO ESP32-C5**     | Dual-band WiFi (2.4 **and** 5 GHz) + BLE. uFL antenna attached.       |
| Screen  | **OLED SSD1306** (I²C)      | 128×64 assumed in code; swap one constructor line for 128×32.         |
| GPS     | **ATGM336H-5N** (UART/NMEA) | 9600 baud default; uFL antenna attached.                              |
| Storage | **microSD reader** (SPI)    | Optional: logs only if a card is present.                             |
| Buzzer  | **Passive piezo**           | Driven with `tone()` @ 2700 Hz. (Not active, confirmed on the bench.) |
| Button  | momentary                   | Active-low, uses the internal pull-up (no resistor).                  |
| Battery | **3.7V LiPo** *(optional)*  | Read via the XIAO's built-in 1:2 divider. Charges over USB-C.         |

Everything is powered from **3V3**. Nothing uses VBUS/5V.

---

## Physical pin layouts (boards facing up)

**XIAO ESP32-C5**, USB-C at the top, board face up:

```
        USB-C
   ┌─────────────┐
D0 │o           o│ VBUS
D1 │o           o│ GND
D2 │o           o│ 3V3
D3 │o           o│ D10
D4 │o           o│ D9
D5 │o           o│ D8
D6 │o           o│ D7
   └─────────────┘
  (left)      (right)
```

**OLED SSD1306**, screen face up, pins along the top, left→right: `GND  VCC  SCL  SDA`
**GPS ATGM336H-5N**, pins along the top, left→right: `VCC  GND  TX  RX  PPS`
**microSD reader**, card slot up, pins left→right: `GND  MISO  CLK  MOSI  CS  3V3`

---

## Wiring

First, bring power to the breadboard rails:
- XIAO **3V3 → + rail**
- XIAO **GND → – rail**

Then everything hangs off the rails and these signal pins:

| Module      | Module pin | → XIAO pin   | GPIO   | Notes                        |
|-------------|------------|--------------|--------|------------------------------|
| **OLED**    | GND        | – rail       | -      |                              |
|             | VCC        | + rail (3V3) | -      |                              |
|             | SCL        | **D5**       | GPIO24 | I²C clock                    |
|             | SDA        | **D4**       | GPIO23 | I²C data                     |
| **GPS**     | VCC        | + rail (3V3) | -      |                              |
|             | GND        | – rail       | -      |                              |
|             | TX         | **D7**       | GPIO12 | GPS talks → XIAO listens     |
|             | RX         | **D6**       | GPIO11 | XIAO talks → GPS listens     |
|             | PPS        | -            | -      | not connected                |
| **microSD** | GND        | – rail       | -      |                              |
|             | MISO       | **D9**       | GPIO9  |                              |
|             | CLK        | **D8**       | GPIO8  |                              |
|             | MOSI       | **D10**      | GPIO10 |                              |
|             | CS         | **D3**       | GPIO7  | chip select                  |
|             | 3V3        | + rail (3V3) | -      |                              |
| **Buzzer**  | +          | **D0**       | GPIO1  | passive, `tone()`            |
|             | –          | – rail       | -      |                              |
| **Button**  | pin 1      | **D2**       | GPIO25 | active-low, internal pull-up |
|             | pin 2      | – rail       | -      |                              |

### Wiring gotchas (the things that bite)
- **GPS is crossed:** module **TX → D7**, module **RX → D6**. A device's TX
  always goes to the other device's RX.
- **Buzzer is passive:** it only makes sound from an AC tone (`tone()`), never
  from steady voltage. `+ → D0`, `– → GND`.
- **Button is active-low:** other leg to GND, no external resistor
  (`BUTTON_ACTIVE_LOW = true`).
- **OLED and GPS both have uFL antennas**: make sure they're attached or range
  suffers badly.

---

## One-button controls

- **Short press** → next screen:
  `Overview → Open → 2.4 → 5G → BLE → Channels → GPS → Fox → System → Wipe → (loop)`
- **Long press (~1 s)** → the current screen's action:
  - **Fox** → cycle hunt target (buzzer pitch/rate rises as you near it)
  - **System** → buzzer self-test (5 s tone)
  - **Wipe** → hold 4 s to erase all logs (release cancels)

On-screen band counters show the **last scan's** count (live density). The
System page shows `rows:N bledrop:N`, the cumulative rows written this session
and any BLE advertisements dropped; true unique totals come from the CSV.

---

## Open networks & captive portals

On an open network it beeps, associates once, and probes for real internet.
Two probes, to deliberately unrelated networks:

1. **Cloudflare** `cp.cloudflare.com/cdn-cgi/trace` - returns plain text that
   includes your **public IP** as seen from the internet, so one request covers
   both the captive check and the WAN address.
2. **Apple** `captive.apple.com/hotspot-detect.html` - must return `Success`.

Both must agree before a network is logged as `internet`. A single probe isn't
enough: some portals whitelist one vendor's check endpoint so phones believe
they're online, which would otherwise read as working internet on a network that
blocks everything else.

Both probes go to a **hardcoded IP with a manual `Host:` header**, so no DNS
lookup runs. The resolve would otherwise happen inside `connect()` before the
socket timeout applies, letting an AP that black-holes DNS stall the rig well
past its own timeout. Update `PROBE1_IP` / `PROBE2_IP` if those anycast
addresses ever move.

Logged reasons: `internet`, `internet_unconfirmed` (probe 1 clean, probe 2
unreachable), `captive`, `no_internet`, `connect_fail`. Hidden APs are never
connect-attempted (you can't associate by empty SSID), and each SSID is tried
only **once**, so a venue running one captive SSID on dozens of APs doesn't eat
the whole survey. That tried-list is a ring of the 256 most recent BSSIDs and 64
most recent SSIDs: once full, the oldest entry is pushed off rather than new ones
being ignored, so somewhere you walked away from long ago can be tried again if
you come back. Auto-reconnect is disabled so it never loops.

It **detects** portals; it never tries to log in through one.

---

## SD log format

`/wifi_logs/wifi_NNNN.csv` and `/ble_logs/ble_NNNN.csv` (NNNN = session id):

```
timestamp_utc,type,bssid,ssid,band,channel,rssi,auth,hidden,lat,lon,alt_m,sats,hdop,reason,local_ip,public_ip
```

Position fields are blank when there's no GPS fix. `local_ip` (the DHCP address
the AP handed out) and `public_ip` (the WAN address, from probe 1) are only
filled on open-network connect rows, blank on every ordinary sighting. A
per-session `/session_NNNN.json` records start time, device MAC, and software
version.

A wipe erases all of it: both log directories, every `/session_*.json`, and
`/session.txt` (the session counter), so numbering restarts at 1.

### Offline analysis
```
python3 tools/solve_positions.py wifi_0001.csv [more.csv ...]
```
Estimates one lat/lon per BSSID (RSSI-weighted centroid) from the multi-point
samples. More rows = better triangulation.

### Map viewer
```
pip install -r tools/web/requirements.txt
python3 tools/web/app.py --logs /path/to/logs
```
Opens on `http://127.0.0.1:8000`. Loads logs three ways: a **path** on disk, a
drag-and-drop **upload**, or straight off the board over **serial** (no ejecting
the card, see the console below).

Base layers are OSM, Esri satellite and a dark CartoDB. Overlays toggle
independently, each rendering as clustered markers, plain markers or a heatmap:

| Layer                | What it shows                                                                       |
|----------------------|-------------------------------------------------------------------------------------|
| **band**             | 2.4 GHz, 5 GHz and BLE sightings, sized by signal strength                          |
| **encryption**       | open / WEP / WPA-WPA2 / WPA3 / enterprise, colour coded                             |
| **open networks**    | only the ones actually connected to, coloured by result, with both IPs in the popup |
| **solved positions** | estimated transmitter location per BSSID, with sample count and spread              |

Encryption and solved layers start hidden so the map opens readable.

---

## Serial console

The firmware listens for newline-terminated commands on USB serial. Responses
are framed between `--BEGIN <what>--` and `--END--` so a host can resync past
the periodic scan chatter on the same port.

| Command      | Result                                                                                    |
|--------------|-------------------------------------------------------------------------------------------|
| `HELP`       | list commands                                                                             |
| `STATUS`     | one `key=value` per line: version, session, SD, rows, battery, fix, sats, bledrop, uptime |
| `LIST`       | every CSV on the card, `path<tab>bytes`                                                   |
| `CAT <path>` | raw file contents                                                                         |

A `CAT` runs to completion inside the main loop, so nothing prints into the
middle of a transfer. Scanning pauses for its duration.

---

## Build & flash

- **Board:** `esp32:esp32:XIAO_ESP32C5` (Arduino ESP32 core)
- Compile + flash: `./reflash.sh` (finds the port automatically)

```
./reflash.sh
```

---

## Known limits
- On-device dedup cache is direct-mapped on the MAC hash: 1024 WiFi / 512 BLE
  buckets, constant RAM and constant cost per sighting. Two MACs that collide
  evict each other, costing one extra row, never a *missed* network; offline
  dedup cleans it up.
- microSD is optional; with no card it still scans/displays, just doesn't log.
- Before the first GPS fix (and before RTC sync), rows log with a blank timestamp.
- Battery is shown as raw voltage, not a percentage. A LiPo discharge curve is
  nonlinear, so a 3.0-4.2V linear map would look precise and be wrong. Two long
  beeps mean below 3.40V; the System page reads `USB` when no pack is attached.
- BLE hits cross from the scan callback on a 96-slot queue. Somewhere dense
  enough to fill it faster than the main loop drains it, advertisements are
  dropped; `bledrop` on the System page counts them. Non-zero means that BLE
  scan undercounted.
