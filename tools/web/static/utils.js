// static - Developed by acidvegas in JavaScript (https://github.com/acidvegas)
// utils.js

'use strict';

// ---- map + base layers ----------------------------------------------------

const map = L.map('map', { zoomControl: true }).setView([39.5, -98.35], 4);

const bases = {
	'OSM': L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', {
		maxZoom: 19,
		attribution: '&copy; OpenStreetMap contributors'
	}),
	'Satellite': L.tileLayer('https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}', {
		maxZoom: 19,
		attribution: 'Imagery &copy; Esri, Maxar, Earthstar Geographics'
	}),
	'Dark': L.tileLayer('https://{s}.basemaps.cartocdn.com/dark_all/{z}/{x}/{y}{r}.png', {
		maxZoom: 20,
		attribution: '&copy; OpenStreetMap contributors &copy; CARTO'
	})
};

bases['Dark'].addTo(map);
L.control.layers(bases, null, { position: 'topright' }).addTo(map);

// ---- layer definitions ----------------------------------------------------

const BAND = {
	wifi24: { label: '2.4 GHz', color: '#4da3ff' },
	wifi5:  { label: '5 GHz',   color: '#b06cff' },
	ble:    { label: 'BLE',     color: '#46c66d' }
};

const AUTH = {
	OPEN:    { label: 'open',       color: '#e5544b' },
	WEP:     { label: 'WEP',        color: '#e8b13a' },
	WPA:     { label: 'WPA / WPA2', color: '#4da3ff' },
	WPA3:    { label: 'WPA3',       color: '#46c66d' },
	ENT:     { label: 'enterprise', color: '#b06cff' },
	OTHER:   { label: 'other',      color: '#8b94a7' }
};

const OPENRES = {
	internet:             { label: 'internet',        color: '#46c66d' },
	internet_unconfirmed: { label: 'unconfirmed',     color: '#9ad36f' },
	captive:              { label: 'captive portal',  color: '#e8b13a' },
	no_internet:          { label: 'no internet',     color: '#e5544b' },
	connect_fail:         { label: 'connect failed',  color: '#8b94a7' }
};

// group key -> { layers: {key: L.LayerGroup}, boxEl, defs, builder }
const groups = {};
let data = { rows: [], solved: [] };
let mode = 'cluster';

// ---- helpers --------------------------------------------------------------

function authBucket(auth) {
	if (!auth) return 'OTHER';
	if (auth === 'OPEN' || auth === 'OWE') return 'OPEN';
	if (auth === 'WEP') return 'WEP';
	if (auth.includes('ENT')) return 'ENT';
	if (auth.includes('WPA3')) return 'WPA3';
	if (auth.includes('WPA')) return 'WPA';
	return 'OTHER';
}

function esc(s) {
	return String(s ?? '').replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
}

function popup(rec) {
	const rows = [
		['ssid',    rec.ssid || (rec.hidden ? '<hidden>' : '')],
		['bssid',   rec.bssid],
		['rssi',    rec.rssi + ' dBm'],
		['band',    rec.band + (rec.channel ? '  ch ' + rec.channel : '')],
		['auth',    rec.auth],
		['reason',  rec.reason],
		['local',   rec.local_ip],
		['public',  rec.pub_ip],
		['time',    rec.ts]
	].filter(r => r[1]);
	return '<b>' + esc(rec.ssid || rec.bssid || 'unknown') + '</b><table>' +
		rows.map(r => '<tr><td>' + esc(r[0]) + '</td><td>' + esc(r[1]) + '</td></tr>').join('') +
		'</table>';
}

function popupSolved(rec) {
	const rows = [
		['ssid',     rec.ssid],
		['bssid',    rec.bssid],
		['samples',  rec.samples],
		['best',     rec.best + ' dBm'],
		['spread',   rec.spread_m + ' m'],
		['position', rec.lat + ', ' + rec.lon]
	].filter(r => r[1] !== '' && r[1] !== undefined);
	return '<b>' + esc(rec.ssid || rec.bssid) + '</b> <i>(solved)</i><table>' +
		rows.map(r => '<tr><td>' + esc(r[0]) + '</td><td>' + esc(r[1]) + '</td></tr>').join('') +
		'</table>';
}

// radius grows with signal strength so strong hits read as bigger dots
function radiusFor(rssi) {
	const r = Math.max(-95, Math.min(-35, rssi));
	return 3 + ((r + 95) / 60) * 5;
}

// ---- layer building -------------------------------------------------------

function buildContainer(color) {
	if (mode === 'cluster') {
		return L.markerClusterGroup({
			maxClusterRadius: 50,
			chunkedLoading: true,
			iconCreateFunction: cluster => L.divIcon({
				html: '<div style="background:' + color + '"><span>' + cluster.getChildCount() + '</span></div>',
				className: 'marker-cluster marker-cluster-small',
				iconSize: [34, 34]
			})
		});
	}
	if (mode === 'heat') return L.layerGroup();
	return L.layerGroup();
}

function fillLayer(container, recs, color, popupFn, solid) {
	if (mode === 'heat') {
		const pts = recs.map(r => [r.lat, r.lon, (Math.max(-95, Math.min(-35, r.rssi)) + 95) / 60]);
		container.addLayer(L.heatLayer(pts, { radius: 22, blur: 16, maxZoom: 17 }));
		return;
	}
	const markers = recs.map(r => L.circleMarker([r.lat, r.lon], {
		radius: solid ? 7 : radiusFor(r.rssi),
		color: solid ? '#ffffff' : color,
		weight: solid ? 2 : 1,
		fillColor: color,
		fillOpacity: solid ? 0.95 : 0.55
	}).bindPopup(() => popupFn(r)));
	if (mode === 'cluster') container.addLayers(markers);
	else markers.forEach(m => container.addLayer(m));
}

function makeGroup(key, boxId, defs, bucketFn, recsFor, popupFn, solid) {
	const box = document.getElementById(boxId);
	box.innerHTML = '';
	const layers = {};

	for (const [k, def] of Object.entries(defs)) {
		const recs = recsFor(k, bucketFn);
		if (!recs.length) continue;

		const container = buildContainer(def.color);
		fillLayer(container, recs, def.color, popupFn, solid);
		layers[k] = container;

		const label = document.createElement('label');
		label.innerHTML = '<input type="checkbox" checked>' +
			'<span class="swatch" style="background:' + def.color + '"></span>' +
			esc(def.label) + '<span class="count">' + recs.length + '</span>';
		label.querySelector('input').addEventListener('change', ev => {
			if (ev.target.checked) map.addLayer(container);
			else map.removeLayer(container);
		});
		box.appendChild(label);
		map.addLayer(container);
	}

	if (!Object.keys(layers).length) box.innerHTML = '<span class="hint">nothing in this category</span>';
	groups[key] = layers;
}

function rebuild() {
	for (const layers of Object.values(groups)) {
		for (const l of Object.values(layers)) map.removeLayer(l);
	}

	makeGroup('band', 'band-layers', BAND, null,
		k => data.rows.filter(r => r.layer === k), popup, false);

	makeGroup('auth', 'auth-layers', AUTH, authBucket,
		(k, fn) => data.rows.filter(r => r.type !== 'ble' && fn(r.auth) === k), popup, false);

	makeGroup('open', 'open-layers', OPENRES, null,
		k => data.rows.filter(r => r.reason === k), popup, true);

	makeGroup('solved', 'solved-layers', BAND, null,
		k => data.solved.filter(r => r.layer === k), popupSolved, true);

	// encryption and solved layers start hidden so the map opens readable
	for (const key of ['auth', 'solved']) {
		for (const l of Object.values(groups[key] || {})) map.removeLayer(l);
	}
	document.querySelectorAll('#auth-layers input, #solved-layers input').forEach(i => { i.checked = false; });

	document.getElementById('counts').textContent =
		data.rows.length.toLocaleString() + ' sightings, ' + data.solved.length.toLocaleString() + ' solved';
}

// ---- loading --------------------------------------------------------------

function setStatus(msg, cls) {
	const el = document.getElementById('status');
	el.textContent = msg;
	el.className = cls || '';
}

async function load() {
	const src = document.querySelector('.tab.active').dataset.src;
	const body = new FormData();
	body.append('source', src);

	if (src === 'path') {
		body.append('path', document.getElementById('path').value);
	} else if (src === 'upload') {
		const files = document.getElementById('files').files;
		if (!files.length) return setStatus('pick at least one file', 'err');
		for (const f of files) body.append('files', f);
	} else {
		const port = document.getElementById('port').value;
		if (!port) return setStatus('no serial port selected', 'err');
		body.append('port', port);
	}

	document.getElementById('load').disabled = true;
	setStatus(src === 'serial' ? 'pulling off the board, this takes a moment...' : 'loading...');

	try {
		const res  = await fetch('/api/load', { method: 'POST', body });
		const json = await res.json();
		if (!res.ok) throw new Error(json.error || 'load failed');

		data = json;
		rebuild();
		document.getElementById('layers-box').hidden = false;
		map.fitBounds(json.bounds, { padding: [40, 40] });
		setStatus(json.rows.length.toLocaleString() + ' rows from ' + json.files.length + ' file(s)', 'ok');
	} catch (err) {
		setStatus(err.message, 'err');
	} finally {
		document.getElementById('load').disabled = false;
	}
}

async function refreshPorts() {
	const sel  = document.getElementById('port');
	const hint = document.getElementById('serial-hint');
	try {
		const json = await (await fetch('/api/ports')).json();
		if (!json.pyserial) {
			hint.textContent = 'pyserial not installed: pip install pyserial';
			hint.className = 'hint err';
			return;
		}
		sel.innerHTML = json.ports.map(p => '<option>' + esc(p) + '</option>').join('');
		hint.textContent = json.ports.length ? 'Pulls every CSV off the board without ejecting the card.' : 'No board detected. Plug it in and rescan.';
	} catch {
		hint.textContent = 'could not list ports';
	}
}

async function showDeviceStatus() {
	const port = document.getElementById('port').value;
	const box  = document.getElementById('devstatus');
	if (!port) { box.innerHTML = ''; return; }
	try {
		const json = await (await fetch('/api/status?port=' + encodeURIComponent(port))).json();
		if (json.error) throw new Error(json.error);
		box.className = '';
		box.innerHTML = '<table>' + Object.entries(json)
			.map(([k, v]) => '<tr><td>' + esc(k) + '</td><td>' + esc(v) + '</td></tr>').join('') + '</table>';
	} catch (err) {
		box.className = 'err';
		box.textContent = err.message;
	}
}

// ---- wiring ---------------------------------------------------------------

document.querySelectorAll('.tab').forEach(tab => {
	tab.addEventListener('click', () => {
		document.querySelectorAll('.tab').forEach(t => t.classList.toggle('active', t === tab));
		document.querySelectorAll('.pane').forEach(p => p.classList.toggle('active', p.dataset.pane === tab.dataset.src));
		if (tab.dataset.src === 'serial') refreshPorts();
	});
});

document.querySelectorAll('input[name=mode]').forEach(radio => {
	radio.addEventListener('change', ev => {
		mode = ev.target.value;
		if (data.rows.length) rebuild();
	});
});

document.getElementById('load').addEventListener('click', load);
document.getElementById('refresh-ports').addEventListener('click', refreshPorts);
document.getElementById('port').addEventListener('change', showDeviceStatus);

document.getElementById('collapse').addEventListener('click', () => {
	document.getElementById('panel').hidden = true;
	document.getElementById('reopen').hidden = false;
});

document.getElementById('reopen').addEventListener('click', () => {
	document.getElementById('panel').hidden = false;
	document.getElementById('reopen').hidden = true;
});
