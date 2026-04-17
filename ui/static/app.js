/**
 * FxUAV P900 Swarm GCS – Operator UI (Phase 1)
 * Vanilla JS + Leaflet.  No frameworks, no build step.
 *
 * Data flows:
 *   WebSocket (server → UI): fleet_update, topology_update, alert, mission_update, ping
 *   REST     (UI → server) : commands, mission upload, emergency actions
 */

'use strict';

// ──────────────────────────────────────────────
// State
// ──────────────────────────────────────────────
const state = {
  drones:   {},     // drone_id → drone state dict
  missions: {},     // mission_id → mission dict
  topology: {},     // node_id → link health
  alerts:   [],     // [{severity, message, ts}]
  selected: null,   // currently selected drone_id
};

// ──────────────────────────────────────────────
// Map setup
// ──────────────────────────────────────────────
const map = L.map('map', {
  center: [28.6139, 77.2090],
  zoom: 16,
  zoomControl: true,
});

L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', {
  attribution: '© OpenStreetMap contributors',
  maxZoom: 20,
}).addTo(map);

const droneMarkers = {};    // drone_id → L.Marker
const droneTrails  = {};    // drone_id → L.Polyline (last N positions)
const droneHistory = {};    // drone_id → [[lat,lon], ...]
const MAX_TRAIL    = 60;

function getDroneIcon(droneId, mode) {
  const label = droneId.replace('DRONE-', '');
  return L.divIcon({
    className: '',
    html: `<div class="drone-marker-icon mode-${mode}">${label}</div>`,
    iconSize:   [32, 32],
    iconAnchor: [16, 16],
    popupAnchor:[0, -18],
  });
}

function upsertMarker(d) {
  const id   = d.drone_id;
  const mode = d.mode;
  const lat  = d.lat;
  const lon  = d.lon;

  if (!lat && !lon) return;

  if (!droneMarkers[id]) {
    droneMarkers[id] = L.marker([lat, lon], { icon: getDroneIcon(id, mode) })
      .addTo(map)
      .on('click', () => openDroneModal(id));
    droneHistory[id] = [];
    droneTrails[id]  = L.polyline([], { color: '#4e9af1', weight: 1.5, opacity: 0.5 }).addTo(map);
  }

  droneMarkers[id].setLatLng([lat, lon]);
  droneMarkers[id].setIcon(getDroneIcon(id, mode));
  droneMarkers[id].bindPopup(buildPopupHtml(d));

  // Trail
  droneHistory[id].push([lat, lon]);
  if (droneHistory[id].length > MAX_TRAIL) droneHistory[id].shift();
  droneTrails[id].setLatLngs(droneHistory[id]);
}

function buildPopupHtml(d) {
  return `
    <div style="font-size:0.8rem;min-width:160px;">
      <div class="fw-bold">${d.drone_id}</div>
      <div>Mode: <b>${d.mode}</b> | Role: ${d.role}</div>
      <div>Alt: ${d.altitude_m.toFixed(1)} m [${d.altitude_band}]</div>
      <div>Battery: ${d.battery_pct.toFixed(0)}%</div>
      <div>Speed: ${d.ground_speed_ms.toFixed(1)} m/s</div>
      <div>Link: ${(d.link_quality * 100).toFixed(0)}% | Loss: ${d.packet_loss_pct.toFixed(0)}%</div>
      <div>Sector: ${d.sector || '—'}</div>
      ${d.is_lost  ? '<div style="color:#dc3545;font-weight:bold;">⚠ LINK LOST</div>' : ''}
      ${d.is_stale ? '<div style="color:#ffc107;">⚠ Stale heartbeat</div>' : ''}
    </div>`;
}

// ──────────────────────────────────────────────
// Fleet cards
// ──────────────────────────────────────────────
function renderFleet() {
  const container = document.getElementById('drone-cards');
  const drones = Object.values(state.drones);
  document.getElementById('fleet-count').textContent = `${drones.length} drones`;

  // Update drone select in mission upload
  const sel = document.getElementById('mission-drone');
  sel.innerHTML = drones.map(d => `<option value="${d.drone_id}">${d.drone_id}</option>`).join('');

  container.innerHTML = drones.map(d => {
    const cardClass = droneCardClass(d);
    const battClass = d.battery_pct > 30 ? 'battery-high' : d.battery_pct > 15 ? 'battery-med' : 'battery-low';
    const selected  = d.drone_id === state.selected ? 'selected' : '';
    return `
      <div class="drone-card ${cardClass} ${selected}" onclick="selectDrone('${d.drone_id}')">
        <div class="d-flex justify-content-between align-items-start">
          <div>
            <div class="fw-bold">${d.drone_id}</div>
            <div class="drone-id">Role: ${d.role} | Sector: ${d.sector || '—'}</div>
          </div>
          <div class="text-end">
            <div class="drone-mode mode-text-${d.mode}">${d.mode.toUpperCase()}</div>
            <div class="small">${d.altitude_m.toFixed(0)}m [${d.altitude_band}]</div>
          </div>
        </div>
        <div class="d-flex justify-content-between align-items-center mt-1">
          <span class="small text-muted">${d.battery_pct.toFixed(0)}% batt</span>
          <span class="small ${d.link_quality > 0.6 ? 'text-success' : d.link_quality > 0.3 ? 'text-warning' : 'text-danger'}">
            ${(d.link_quality * 100).toFixed(0)}% link
          </span>
          ${d.is_lost  ? '<span class="badge bg-danger">LOST</span>'  : ''}
          ${d.is_stale && !d.is_lost ? '<span class="badge bg-warning text-dark">STALE</span>' : ''}
          ${d.immediate_hazard ? '<span class="badge bg-danger">⚠ HAZARD</span>' : ''}
        </div>
        <div class="battery-bar"><div class="battery-fill ${battClass}" style="width:${d.battery_pct.toFixed(0)}%"></div></div>
      </div>`;
  }).join('');
}

function droneCardClass(d) {
  if (d.is_lost)    return 'status-lost';
  if (d.is_stale)   return 'status-stale';
  if (d.mode === 'hold' || d.mode === 'emergency') return 'status-hold';
  if (d.mode === 'mission' || d.mode === 'taking_off') return 'status-mission';
  return 'status-ok';
}

function selectDrone(droneId) {
  state.selected = droneId;
  renderFleet();
  // Pan map to drone
  const d = state.drones[droneId];
  if (d && d.lat && d.lon) {
    map.panTo([d.lat, d.lon]);
    if (droneMarkers[droneId]) droneMarkers[droneId].openPopup();
  }
}

// ──────────────────────────────────────────────
// Alerts
// ──────────────────────────────────────────────
const MAX_ALERTS = 50;

function pushAlert(severity, message) {
  const ts = new Date().toLocaleTimeString();
  state.alerts.unshift({ severity, message, ts });
  if (state.alerts.length > MAX_ALERTS) state.alerts.pop();
  renderAlerts();
}

function renderAlerts() {
  const feed = document.getElementById('alert-feed');
  feed.innerHTML = state.alerts.map(a => `
    <div class="alert-item sev-${a.severity}">
      <span class="text-muted" style="font-size:0.65rem;">${a.ts}</span>
      ${a.message}
    </div>`).join('');
}

function clearAlerts() {
  state.alerts = [];
  renderAlerts();
}

// ──────────────────────────────────────────────
// Mesh health
// ──────────────────────────────────────────────
function renderMesh(topology) {
  state.topology = topology;
  const el = document.getElementById('mesh-health');
  const nodes = topology.nodes || [];
  const loss  = topology.packet_loss || {};
  const seen  = topology.last_seen   || {};
  const deg   = topology.degraded_links || [];

  if (!nodes.length) {
    el.innerHTML = '<div class="text-muted">No nodes</div>';
    return;
  }

  const now = Date.now() / 1000;
  el.innerHTML = nodes.map(nid => {
    const lossVal  = (loss[nid] || 0).toFixed(0);
    const lastHrd  = seen[nid] ? ((now - seen[nid]) < 3600 ? `${(now - seen[nid]).toFixed(0)}s ago` : '—') : '—';
    const isDeg    = deg.includes(nid);
    const cls      = isDeg ? 'link-degraded' : 'link-ok';
    return `
      <div class="mesh-row">
        <span class="${cls}">${nid}</span>
        <span>Loss: ${lossVal}%</span>
        <span class="text-muted">${lastHrd}</span>
        ${isDeg ? '<span class="badge bg-warning text-dark" style="font-size:0.6rem;">DEG</span>' : ''}
      </div>`;
  }).join('');
}

// ──────────────────────────────────────────────
// Missions
// ──────────────────────────────────────────────
function renderMissions(missions) {
  state.missions = missions;
  const el = document.getElementById('mission-list');
  const entries = Object.values(missions);
  if (!entries.length) {
    el.innerHTML = '<div class="text-muted">No missions</div>';
    return;
  }
  el.innerHTML = entries.map(m => `
    <div class="mission-row">
      <div class="d-flex justify-content-between">
        <span class="fw-bold">${m.mission_id}</span>
        <span class="mission-status-${m.status}">${m.status.toUpperCase()}</span>
      </div>
      <div class="text-muted">${m.drone_id} — leg ${m.current_leg}/${m.total_legs}</div>
    </div>`).join('');
}

// ──────────────────────────────────────────────
// WebSocket
// ──────────────────────────────────────────────
let ws = null;
let wsReconnectTimer = null;

function connectWS() {
  const url = `ws://${window.location.host}/ws`;
  ws = new WebSocket(url);

  ws.onopen = () => {
    document.getElementById('nav-status').textContent = 'CONNECTED';
    document.getElementById('nav-status').className   = 'badge bg-success';
    if (wsReconnectTimer) { clearTimeout(wsReconnectTimer); wsReconnectTimer = null; }
  };

  ws.onmessage = (evt) => {
    let msg;
    try { msg = JSON.parse(evt.data); } catch { return; }
    handleWsMessage(msg);
  };

  ws.onclose = () => {
    document.getElementById('nav-status').textContent = 'DISCONNECTED';
    document.getElementById('nav-status').className   = 'badge bg-danger';
    wsReconnectTimer = setTimeout(connectWS, 3000);
  };

  ws.onerror = () => ws.close();
}

function handleWsMessage(msg) {
  switch (msg.type) {
    case 'fleet_update':
      state.drones = msg.drones || {};
      Object.values(state.drones).forEach(upsertMarker);
      renderFleet();
      break;

    case 'topology_update':
      renderMesh(msg);
      // Update launch queue overlay
      renderLaunchQueue(msg.launch_queue || []);
      break;

    case 'alert':
      pushAlert(msg.severity || 'info', msg.message || '');
      break;

    case 'mission_update':
      renderMissions(msg.missions || {});
      break;

    case 'ping':
      break;

    default:
      // Forward unknown events as alerts for debugging
      if (msg.message) pushAlert('info', msg.message);
  }
}

// ──────────────────────────────────────────────
// Launch queue overlay
// ──────────────────────────────────────────────
function renderLaunchQueue(queue) {
  const overlay = document.getElementById('launch-queue-overlay');
  const list    = document.getElementById('launch-queue-list');
  if (!queue || !queue.length) {
    overlay.style.display = 'none';
    return;
  }
  overlay.style.display = 'block';
  list.innerHTML = queue.map((id, i) => `
    <div>${i + 1}. ${id}</div>`).join('');
}

// ──────────────────────────────────────────────
// REST helpers
// ──────────────────────────────────────────────
async function api(method, path, body) {
  try {
    const resp = await fetch(path, {
      method,
      headers: body ? { 'Content-Type': 'application/json' } : {},
      body: body ? JSON.stringify(body) : undefined,
    });
    return await resp.json();
  } catch (e) {
    pushAlert('warning', `API error: ${e.message}`);
  }
}

async function emergencyAction(action) {
  const labels = { hold_all: 'HOLD ALL', rtl_all: 'RTL ALL', land_all: 'LAND ALL' };
  if (!confirm(`Confirm: ${labels[action]}?`)) return;
  await api('POST', `/api/emergency/${action}`);
}

async function uploadMission() {
  const droneId = document.getElementById('mission-drone').value;
  const raw     = document.getElementById('mission-json').value.trim();
  if (!droneId || !raw) return;
  let waypoints;
  try { waypoints = JSON.parse(raw); } catch { pushAlert('warning', 'Invalid mission JSON'); return; }
  const res = await api('POST', `/api/mission/${droneId}`, { waypoints });
  if (res && res.ok) pushAlert('info', `Mission ${res.mission_id} uploaded to ${droneId}`);
}

// ──────────────────────────────────────────────
// Drone modal
// ──────────────────────────────────────────────
let modalDroneId = null;

function openDroneModal(droneId) {
  modalDroneId = droneId;
  const d = state.drones[droneId];
  if (!d) return;
  document.getElementById('drone-modal-title').textContent = droneId;
  document.getElementById('drone-modal-body').innerHTML = `
    <table class="table table-sm table-dark table-borderless mb-0">
      <tr><td>Mode</td><td><b>${d.mode}</b></td></tr>
      <tr><td>Role</td><td>${d.role}</td></tr>
      <tr><td>Battery</td><td>${d.battery_pct.toFixed(0)}%</td></tr>
      <tr><td>Altitude</td><td>${d.altitude_m.toFixed(1)} m [${d.altitude_band}]</td></tr>
      <tr><td>Sector</td><td>${d.sector || '—'}</td></tr>
      <tr><td>Intent</td><td>${d.intent_state}</td></tr>
      <tr><td>Speed</td><td>${d.ground_speed_ms.toFixed(1)} m/s @ ${d.heading_deg.toFixed(0)}°</td></tr>
      <tr><td>Link Quality</td><td>${(d.link_quality * 100).toFixed(0)}%</td></tr>
      <tr><td>Packet Loss</td><td>${d.packet_loss_pct.toFixed(0)}%</td></tr>
      <tr><td>Mission</td><td>${d.current_mission_id || '—'} leg ${d.mission_leg ?? '—'}</td></tr>
    </table>`;
  document.getElementById('modal-role').value = d.role;
  new bootstrap.Modal(document.getElementById('droneModal')).show();
}

async function modalCmd(command) {
  if (!modalDroneId) return;
  await api('POST', `/api/command/${modalDroneId}`, { command });
}

async function modalSetRole() {
  if (!modalDroneId) return;
  const role = document.getElementById('modal-role').value;
  await api('POST', `/api/role/${modalDroneId}`, { role });
}

async function modalLaunch() {
  if (!modalDroneId) return;
  const res = await api('POST', `/api/launch/${modalDroneId}`);
  if (res) {
    pushAlert('info',
      res.can_launch_now
        ? `${modalDroneId} LAUNCH cleared`
        : `${modalDroneId} queued at position ${res.queue_position}`
    );
  }
}

// ──────────────────────────────────────────────
// Clock
// ──────────────────────────────────────────────
function updateClock() {
  document.getElementById('nav-time').textContent =
    new Date().toUTCString().replace('GMT', 'UTC');
}
setInterval(updateClock, 1000);
updateClock();

// ──────────────────────────────────────────────
// Poll mesh health periodically (supplement WS)
// ──────────────────────────────────────────────
async function pollMesh() {
  const data = await api('GET', '/api/mesh');
  if (data) {
    const nodes = Object.keys(data);
    const loss  = {};
    const deg   = [];
    nodes.forEach(nid => {
      loss[nid] = data[nid].packet_loss_pct || 0;
      if (data[nid].is_degraded) deg.push(nid);
    });
    renderMesh({ nodes, packet_loss: loss, degraded_links: deg, last_seen: {} });
  }
}
setInterval(pollMesh, 5000);
pollMesh();

// ──────────────────────────────────────────────
// Boot
// ──────────────────────────────────────────────
connectWS();
