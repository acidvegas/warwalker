#!/usr/bin/env python3
# web - Developed by acidvegas in Python (https://github.com/acidvegas)
# app.py

'''
app.py - map viewer for warwalker survey logs.

Loads wifi_*.csv / ble_*.csv either from a path on disk or straight off the
board over USB serial (the firmware's LIST/CAT console), and plots every
sighting on a Leaflet map with OSM and satellite base layers.

Layers toggle independently: by band (2.4 / 5 / BLE), by encryption, the
open-network connect results, and the solved transmitter positions from
solve_positions.py. Each layer renders as clustered markers, plain markers or
a heatmap.

	python3 app.py [--host 127.0.0.1] [--port 8000] [--logs ../../logs]
'''

import csv
import io
import sys
import time

from pathlib import Path

try:
	from flask import Flask, jsonify, render_template, request
except ImportError:
	raise SystemExit('flask is required: pip install flask')

try:
	import serial
	import serial.tools.list_ports
except ImportError:
	serial = None  # serial features degrade gracefully, path loading still works

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from solve_positions import solve


app        = Flask(__name__)
CMD_END    = '--END--'
BAUD       = 115200
LOG_ROOT   = Path('.')


def collect_rows(text: str) -> list[dict]:
	'''
	Parse one CSV file's text into plottable sighting dicts.

	:param text: raw CSV contents, header row included
	'''

	out = []
	for row in csv.DictReader(io.StringIO(text)):
		lat, lon = row.get('lat', ''), row.get('lon', '')
		if not lat or not lon:  # no GPS fix on this row, nothing to plot
			continue
		try:
			rec = {
				'lat'     : float(lat),
				'lon'     : float(lon),
				'rssi'    : int(float(row['rssi'])),
				'bssid'   : (row.get('bssid') or '').strip(),
				'ssid'    : row.get('ssid') or '',
				'type'    : (row.get('type') or 'wifi').strip(),
				'band'    : (row.get('band') or '').strip(),
				'channel' : (row.get('channel') or '').strip(),
				'auth'    : (row.get('auth') or '').strip(),
				'hidden'  : (row.get('hidden') or '').strip() == '1',
				'reason'  : (row.get('reason') or '').strip(),
				'ts'      : (row.get('timestamp_utc') or '').strip(),
				'local_ip': (row.get('local_ip') or '').strip(),
				'pub_ip'  : (row.get('public_ip') or '').strip(),
			}
		except (ValueError, KeyError, TypeError):
			continue  # truncated final line from a power cut, skip it
		out.append(rec)
	return out


def layer_of(rec: dict) -> str:
	'''
	Bucket a sighting into its band layer.

	:param rec: parsed sighting
	'''

	if rec['type'] == 'ble':
		return 'ble'
	if rec['band'] == '5':
		return 'wifi5'
	return 'wifi24'


def read_serial(port: str, command: str, timeout: float = 30.0) -> str:
	'''
	Send one console command to the board and return its framed response.

	:param port:    serial device path
	:param command: command line to send, without the newline
	:param timeout: seconds to wait for the closing marker
	'''

	if serial is None:
		raise RuntimeError('pyserial is not installed: pip install pyserial')
	with serial.Serial(port, BAUD, timeout=1) as ser:
		time.sleep(0.2)
		ser.reset_input_buffer()
		ser.write((command + '\n').encode())
		ser.flush()
		started  = False
		deadline = time.time() + timeout
		lines    = []
		while time.time() < deadline:
			raw = ser.readline()
			if not raw:
				continue
			line = raw.decode('utf-8', 'replace').rstrip('\r\n')
			if line.startswith('--BEGIN '):
				started, lines = True, []
				continue
			if line == CMD_END:
				if started:
					return '\n'.join(lines)
				continue
			if started:
				lines.append(line)
	raise TimeoutError(f'no response to {command!r} within {timeout}s')


def serial_ports() -> list[str]:
	'''Return candidate serial devices the board might be on.'''

	if serial is None:
		return []
	keep = ('usbmodem', 'ttyACM', 'ttyUSB', 'usbserial', 'wchusb', 'SLAB')
	return [p.device for p in serial.tools.list_ports.comports() if any(k in p.device for k in keep)]


def solved_points(rows: list[dict], min_samples: int = 2) -> list[dict]:
	'''
	Estimate one position per BSSID from its multi-point sightings.

	:param rows:        parsed sightings
	:param min_samples: skip transmitters with fewer positioned rows than this
	'''

	grouped: dict[str, list] = {}
	meta:    dict[str, dict] = {}
	for rec in rows:
		if not rec['bssid']:
			continue
		grouped.setdefault(rec['bssid'], []).append((rec['lat'], rec['lon'], rec['rssi']))
		m = meta.setdefault(rec['bssid'], {'ssid': rec['ssid'], 'best': rec['rssi'], 'layer': layer_of(rec)})
		if rec['ssid'] and not m['ssid']:
			m['ssid'] = rec['ssid']
		m['best'] = max(m['best'], rec['rssi'])

	out = []
	for bssid, samples in grouped.items():
		if len(samples) < min_samples:
			continue
		res = solve(samples, 'linear')
		if not res:
			continue
		lat, lon, spread = res
		out.append({
			'bssid'   : bssid,
			'ssid'    : meta[bssid]['ssid'],
			'layer'   : meta[bssid]['layer'],
			'lat'     : round(lat, 6),
			'lon'     : round(lon, 6),
			'samples' : len(samples),
			'best'    : meta[bssid]['best'],
			'spread_m': round(spread, 1),
		})
	return out


@app.route('/api/load', methods=['POST'])
def api_load():
	'''Load logs from a filesystem path, an upload, or the board over serial.'''

	src   = request.form.get('source') or 'path'
	texts = []
	names = []

	try:
		if src == 'upload':
			for fh in request.files.getlist('files'):
				texts.append(fh.read().decode('utf-8', 'replace'))
				names.append(fh.filename)
		elif src == 'serial':
			port  = request.form['port']
			files = [ln.split('\t')[0] for ln in read_serial(port, 'LIST').splitlines() if '\t' in ln]
			for remote in files:
				texts.append(read_serial(port, f'CAT {remote}', timeout=180))
				names.append(remote)
		else:
			target = Path(request.form.get('path') or LOG_ROOT).expanduser()
			paths  = sorted(target.rglob('*.csv')) if target.is_dir() else [target]
			for p in paths:
				texts.append(p.read_text(encoding='utf-8', errors='replace'))
				names.append(str(p))
	except Exception as exc:
		return jsonify({'error': str(exc)}), 400

	if not texts:
		return jsonify({'error': 'no CSV files found'}), 400

	rows = []
	for text in texts:
		rows.extend(collect_rows(text))
	if not rows:
		return jsonify({'error': f'{len(texts)} file(s) read, but no rows had a GPS fix'}), 400

	for rec in rows:
		rec['layer'] = layer_of(rec)

	return jsonify({
		'files'  : names,
		'rows'   : rows,
		'solved' : solved_points(rows),
		'bounds' : [
			[min(r['lat'] for r in rows), min(r['lon'] for r in rows)],
			[max(r['lat'] for r in rows), max(r['lon'] for r in rows)],
		],
	})


@app.route('/api/ports')
def api_ports():
	'''List serial devices the board might be attached to.'''

	return jsonify({'ports': serial_ports(), 'pyserial': serial is not None})


@app.route('/api/status')
def api_status():
	'''Ask the board for one line of live state.'''

	port = request.args.get('port', '')
	if not port:
		return jsonify({'error': 'no port given'}), 400
	try:
		parsed = dict(ln.split('=', 1) for ln in read_serial(port, 'STATUS', 10).splitlines() if '=' in ln)
	except Exception as exc:
		return jsonify({'error': str(exc)}), 400
	return jsonify(parsed)


@app.route('/')
def index():
	'''Serve the map page.'''

	return render_template('index.html', log_root=str(LOG_ROOT))



if __name__ == '__main__':
	import argparse

	parser = argparse.ArgumentParser(description='warwalker log map viewer')
	parser.add_argument('--host', default='127.0.0.1', help='bind address')
	parser.add_argument('--port', type=int, default=8000, help='bind port')
	parser.add_argument('--logs', default='.', help='default directory to look for CSVs in')
	args = parser.parse_args()

	LOG_ROOT = Path(args.logs).expanduser()
	print(f'warwalker map on http://{args.host}:{args.port}  (logs: {LOG_ROOT})')
	app.run(host=args.host, port=args.port, debug=False)
