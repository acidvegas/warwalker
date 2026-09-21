#!/usr/bin/env python3
"""
solve_positions.py - estimate where each WiFi/BLE transmitter actually is,
from the multi-point samples the wardrive rig logs.

The rig logs a network the first time it sees it, and again whenever it comes
back 6 dB stronger (RELOG_DELTA) - so you get several rows per network as you
walk past it, each carrying the GPS position where it was heard and the RSSI
there. There is no row cap and no distance gate; how many samples a network
ends up with depends on how its signal rose and fell along your route. Given
several (lat, lon, rssi) samples for one BSSID, we estimate its location.

Method: RSSI-weighted centroid. Stronger signal == closer == that observation
point is a better guess for where the transmitter is, so we weight each sample
point by its signal strength and average. It's simple, robust to noise, and
needs no path-loss model or assumptions about TX power. With samples that
surround the transmitter it lands close; with samples only on one side it
biases toward that side (a fundamental limit of any method on one-sided data).

We convert RSSI (dBm, e.g. -75) to a linear weight. Two schemes:
  - "linear": weight = (rssi - floor), clamped >= 0   (default, stable)
  - "power" : weight = 10**(rssi/10)                  (sharper, trusts the
              single strongest sample much more)

Usage:
  python3 solve_positions.py wifi_0006.csv [more.csv ...] \
      [--min-samples 2] [--weight linear|power] [--out estimates.csv]

Outputs one row per BSSID: bssid, ssid, samples, est_lat, est_lon,
best_rssi, spread_m (how far apart the samples were - a rough confidence:
small spread = we barely moved = don't trust the fix much).
"""

import argparse
import csv
import math
from collections import defaultdict


def haversine_m(lat1, lon1, lat2, lon2):
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.asin(math.sqrt(a))


def solve(samples, weight_mode, rssi_floor=-100.0):
    """samples: list of (lat, lon, rssi). Returns (lat, lon, spread_m)."""
    wsum = 0.0
    la = 0.0
    lo = 0.0
    for lat, lon, rssi in samples:
        if weight_mode == "power":
            w = 10 ** (rssi / 10.0)
        else:  # linear
            w = max(rssi - rssi_floor, 0.1)
        wsum += w
        la += lat * w
        lo += lon * w
    if wsum == 0:
        return None
    est_lat, est_lon = la / wsum, lo / wsum

    # spread = max pairwise distance among sample points (cheap: vs centroid*2)
    clat = sum(s[0] for s in samples) / len(samples)
    clon = sum(s[1] for s in samples) / len(samples)
    spread = max((haversine_m(clat, clon, s[0], s[1]) for s in samples), default=0.0) * 2
    return est_lat, est_lon, spread


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csvs", nargs="+", help="wifi_*.csv / ble_*.csv log files")
    ap.add_argument("--min-samples", type=int, default=2,
                    help="skip networks with fewer positioned samples")
    ap.add_argument("--weight", choices=["linear", "power"], default="linear")
    ap.add_argument("--out", default="estimates.csv")
    args = ap.parse_args()

    # bssid -> list of (lat, lon, rssi); plus best ssid/rssi seen
    pts = defaultdict(list)
    meta = {}  # bssid -> [ssid, best_rssi]

    for path in args.csvs:
        with open(path, newline="") as fh:
            for row in csv.DictReader(fh):
                bssid = row.get("bssid", "").strip()
                if not bssid:
                    continue
                lat, lon = row.get("lat", ""), row.get("lon", "")
                if not lat or not lon:  # no GPS fix on this row -> unusable
                    continue
                try:
                    lat, lon, rssi = float(lat), float(lon), float(row["rssi"])
                except ValueError:
                    continue
                pts[bssid].append((lat, lon, rssi))
                ssid = row.get("ssid", "")
                m = meta.setdefault(bssid, [ssid, rssi])
                if ssid and not m[0]:
                    m[0] = ssid
                if rssi > m[1]:
                    m[1] = rssi

    rows = []
    for bssid, samples in pts.items():
        if len(samples) < args.min_samples:
            continue
        res = solve(samples, args.weight)
        if not res:
            continue
        est_lat, est_lon, spread = res
        ssid, best = meta[bssid]
        rows.append((bssid, ssid, len(samples), round(est_lat, 6),
                     round(est_lon, 6), int(best), round(spread, 1)))

    rows.sort(key=lambda r: -r[2])  # most-sampled first

    with open(args.out, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["bssid", "ssid", "samples", "est_lat", "est_lon",
                    "best_rssi", "spread_m"])
        w.writerows(rows)

    print(f"{len(rows)} networks estimated -> {args.out}")
    print("Tip: paste est_lat,est_lon into Google Maps. Low spread_m (you "
          "barely moved past it) = low confidence.")


if __name__ == "__main__":
    main()
