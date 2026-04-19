/**
 * FxUAV P900 Swarm GCS – Operator UI (Phase 1 + Phase 2)
 * Vanilla JS + Leaflet.  No frameworks, no build step.
 *
 * Data flows:
 *   WebSocket (server → UI):
 *     Phase 1: fleet_update, topology_update, alert, mission_update, ping
 *     Phase 2: zone_update, formation_update, corridor_update,
 *              reassignment_suggestion, leader_suggestion
 *   REST (UI → server): commands, mission upload, emergency actions,
 *                       patrol confirm/dismiss, formation set/change-leader
 */

'use strict';

// ──────────────────────────────────────────────
// State
// ──────────────────────────────────────────────
const state = {
  drones:      {},   // drone_id → drone state dict
  missions:    {},   // mission_id → mission dict
  topology:    {},   // node_id → link health
  alerts:      [],   // [{severity, message, ts}]
  selected:    null, // currently selected drone_id
  zones:       {},   // zone_id → zone dict (Phase 2)
  formation:   null, // formation state dict (Phase 2)
  corridors:   [],   // array of corridor dicts (Phase 2)
  suggestions: {},   // id → suggestion dict (Phase 2: reassignment + leader)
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

const droneMarkers  = {};   // drone_id → L.Marker
const droneTrails   = {};   // drone_id → L.Polyline
const droneHistory  = {};   // drone_id → [[lat,lon], ...]
const MAX_TRAIL     = 60;

// Phase 2 map layers
const zoneRects      = {};  // zone_id → L.Rectangle
let   formationLines = [];  // [L.Polyline] – leader→follower dashes
const corridorCircles = {}; // corridor_id → L.Circle

// ──────────────────────────────────────────────
// Drone markers
// ──────────────────────────────────────────────
/** Builds a Leaflet divIcon for a drone marker using its short ID and flight mode for colour styling. */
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

/** Creates or updates a drone's map marker, icon, popup, and trail polyline with the latest telemetry. */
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

/** Returns an HTML string for the Leaflet popup showing altitude, battery, link quality, and warning badges. */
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
/** Re-renders all drone sidebar cards and repopulates the drone-select dropdowns from current state. */
function renderFleet() {
  const container = document.getElementById('drone-cards');
  const drones = Object.values(state.drones);
  document.getElementById('fleet-count').textContent = `${drones.length} drones`;

  // Update drone selects
  ['mission-drone', 'form-leader', 'form-relay'].forEach(selId => {
    const sel = document.getElementById(selId);
    if (!sel) return;
    const addBlank = selId !== 'mission-drone';
    sel.innerHTML = (addBlank ? '<option value="">-- select --</option>' : '') +
      drones.map(d => `<option value="${d.drone_id}">${d.drone_id} (${d.role})</option>`).join('');
  });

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

/** Maps a drone's current mode/status to the appropriate CSS class for the sidebar card background colour. */
function droneCardClass(d) {
  if (d.is_lost)    return 'status-lost';
  if (d.is_stale)   return 'status-stale';
  if (d.mode === 'hold' || d.mode === 'emergency') return 'status-hold';
  if (d.mode === 'mission' || d.mode === 'taking_off') return 'status-mission';
  return 'status-ok';
}

/** Sets the selected drone, re-renders the fleet panel, and pans the map to that drone's position. */
function selectDrone(droneId) {
  state.selected = droneId;
  renderFleet();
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

/** Prepends a new timestamped alert to the state array and refreshes the alert feed, capping at MAX_ALERTS. */
function pushAlert(severity, message) {
  const ts = new Date().toLocaleTimeString();
  state.alerts.unshift({ severity, message, ts });
  if (state.alerts.length > MAX_ALERTS) state.alerts.pop();
  renderAlerts();
}

/** Re-renders the alert feed div by mapping each stored alert to a styled HTML row with severity class and timestamp. */
function renderAlerts() {
  const feed = document.getElementById('alert-feed');
  feed.innerHTML = state.alerts.map(a => `
    <div class="alert-item sev-${a.severity}">
      <span class="text-muted" style="font-size:0.65rem;">${a.ts}</span>
      ${a.message}
    </div>`).join('');
}

/** Empties the alerts array and clears the alert feed panel. */
function clearAlerts() {
  state.alerts = [];
  renderAlerts();
}

// ──────────────────────────────────────────────
// Mesh health
// ──────────────────────────────────────────────
/** Updates the mesh health panel with per-node packet loss, last-heard time, and degradation badges. */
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
    const lastHrd  = seen[nid] ? `${(now - seen[nid]).toFixed(0)}s ago` : '—';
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
/** Stores mission state and renders each active mission as a row showing drone, status, and current leg. */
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
// Phase 2 – Patrol zones
// ──────────────────────────────────────────────
/** Updates the patrol zone panel, coverage badge, and draws colour-coded zone rectangles on the map. */
function renderZones(zones, coverage) {
  state.zones = zones || {};

  // Update coverage badge in nav + panel
  if (coverage) {
    const pct = coverage.coverage_pct || 0;
    const badge = document.getElementById('coverage-badge');
    badge.textContent = `${coverage.covered}/${coverage.total_zones} zones`;
    badge.className = `badge small ${pct >= 100 ? 'bg-success' : pct > 50 ? 'bg-warning text-dark' : 'bg-danger'}`;

    const navBadge = document.getElementById('nav-coverage');
    navBadge.textContent = `Coverage ${pct}%`;
    navBadge.className = `badge ${pct >= 100 ? 'bg-success' : pct > 50 ? 'bg-warning text-dark' : 'bg-danger'}`;
    navBadge.classList.remove('d-none');
  }

  // Render zone list in panel
  const el = document.getElementById('patrol-zones');
  const zoneList = Object.values(state.zones);
  if (!zoneList.length) {
    el.innerHTML = '<div class="text-muted">No zones defined</div>';
  } else {
    el.innerHTML = zoneList.map(z => {
      const statusCls = z.status === 'covered' ? 'text-success' : z.status === 'uncovered' ? 'text-danger' : 'text-muted';
      const statusIcon = z.status === 'covered' ? 'bi-check-circle-fill' : z.status === 'uncovered' ? 'bi-exclamation-circle-fill' : 'bi-circle';
      return `
        <div class="zone-row d-flex align-items-center gap-2 py-1 border-bottom border-secondary">
          <span style="width:10px;height:10px;background:${z.color};border-radius:2px;flex-shrink:0;"></span>
          <div class="flex-grow-1">
            <div class="fw-semibold" style="font-size:0.8rem;">${z.name}</div>
            <div class="text-muted" style="font-size:0.7rem;">${z.assigned_drone || 'Unassigned'}</div>
          </div>
          <i class="bi ${statusIcon} ${statusCls}"></i>
        </div>`;
    }).join('');
  }

  // Render zone rectangles on map
  zoneList.forEach(z => {
    const bounds = [[z.sw_lat, z.sw_lon], [z.ne_lat, z.ne_lon]];
    const color  = z.color;
    const opacity = z.status === 'covered' ? 0.18 : z.status === 'uncovered' ? 0.35 : 0.08;

    if (zoneRects[z.zone_id]) {
      zoneRects[z.zone_id].setBounds(bounds);
      zoneRects[z.zone_id].setStyle({ color, fillOpacity: opacity });
    } else {
      zoneRects[z.zone_id] = L.rectangle(bounds, {
        color,
        weight: 2,
        fillOpacity: opacity,
        dashArray: '5 4',
      }).addTo(map).bindTooltip(`${z.name} [${z.status.toUpperCase()}]`, { sticky: true });
    }
  });
}

// ──────────────────────────────────────────────
// Phase 2 – Formation
// ──────────────────────────────────────────────
/** Redraws formation dashed lines on the map and updates the formation panel with leader, relay, and integrity badge. */
function renderFormation(formation) {
  state.formation = formation;

  // Remove old lines
  formationLines.forEach(l => map.removeLayer(l));
  formationLines = [];

  if (!formation || !formation.leader_id) {
    document.getElementById('formation-status').innerHTML = '<div class="text-muted">No formation set</div>';
    document.getElementById('nav-integrity').classList.add('d-none');
    return;
  }

  const integrityColor = {
    intact:   'bg-success',
    degraded: 'bg-warning text-dark',
    broken:   'bg-danger',
  }[formation.integrity] || 'bg-secondary';

  document.getElementById('formation-status').innerHTML = `
    <div class="d-flex gap-1 flex-wrap">
      <span class="badge bg-secondary">${formation.formation_type.toUpperCase()}</span>
      <span class="badge ${integrityColor}">${formation.integrity.toUpperCase()}</span>
    </div>
    <div class="text-muted mt-1" style="font-size:0.75rem;">
      Leader: <b>${formation.leader_id || '—'}</b>
      ${formation.relay_id ? ` | Relay: <b>${formation.relay_id}</b>` : ''}
      ${formation.follower_ids && formation.follower_ids.length ? ` | Followers: ${formation.follower_ids.join(', ')}` : ''}
    </div>`;

  const navBadge = document.getElementById('nav-integrity');
  navBadge.textContent = `${formation.integrity.toUpperCase()}`;
  navBadge.className = `badge ${integrityColor}`;
  navBadge.classList.remove('d-none');

  // Draw dashed lines on map: leader → each follower
  const leaderPos = droneMarkers[formation.leader_id]?.getLatLng();
  if (!leaderPos) return;

  (formation.follower_ids || []).forEach(fid => {
    const followerPos = droneMarkers[fid]?.getLatLng();
    if (!followerPos) return;
    const line = L.polyline([leaderPos, followerPos], {
      color: '#0dcaf0',
      weight: 2,
      dashArray: '6 5',
      opacity: 0.75,
    }).addTo(map);
    formationLines.push(line);
  });

  // Draw leader → relay (dashed yellow)
  if (formation.relay_id) {
    const relayPos = droneMarkers[formation.relay_id]?.getLatLng();
    if (relayPos) {
      const line = L.polyline([leaderPos, relayPos], {
        color: '#ffc107',
        weight: 2,
        dashArray: '3 6',
        opacity: 0.65,
      }).addTo(map);
      formationLines.push(line);
    }
  }
}

// ──────────────────────────────────────────────
// Phase 2 – Corridors
// ──────────────────────────────────────────────
/** Syncs altitude-corridor circles on the map — adds new ones, updates existing ones, and removes stale ones. */
function renderCorridors(corridors) {
  state.corridors = corridors || [];

  // Remove stale
  const activeIds = new Set((corridors || []).map(c => c.corridor_id));
  Object.keys(corridorCircles).forEach(cid => {
    if (!activeIds.has(cid)) {
      map.removeLayer(corridorCircles[cid]);
      delete corridorCircles[cid];
    }
  });

  (corridors || []).forEach(c => {
    const color = '#fd7e14';
    if (corridorCircles[c.corridor_id]) {
      corridorCircles[c.corridor_id].setLatLng([c.center_lat, c.center_lon]);
      corridorCircles[c.corridor_id].setRadius(c.radius_m);
    } else {
      corridorCircles[c.corridor_id] = L.circle([c.center_lat, c.center_lon], {
        radius: c.radius_m,
        color,
        fillColor: color,
        fillOpacity: 0.15,
        weight: 2,
        dashArray: '4 4',
      }).addTo(map).bindTooltip(
        `Corridor: ${c.drone_id}\n${c.altitude_band} band`,
        { sticky: true }
      );
    }
  });
}

// ──────────────────────────────────────────────
// Phase 2 – Suggestion banners (reassignment + leader)
// ──────────────────────────────────────────────
/** Stores or updates a suggestion (reassignment or leader) in state and re-renders the suggestion banners. */
function upsertSuggestion(id, type, data) {
  state.suggestions[id] = { type, data };
  renderSuggestions();
}

/** Deletes a suggestion from state by ID and refreshes the suggestion banners. */
function removeSuggestion(id) {
  delete state.suggestions[id];
  renderSuggestions();
}

/** Renders actionable confirm/dismiss banners for all pending reassignment and leader-promotion suggestions. */
function renderSuggestions() {
  const container = document.getElementById('suggestion-list');
  const items = Object.entries(state.suggestions);
  if (!items.length) {
    container.innerHTML = '';
    return;
  }
  container.innerHTML = items.map(([sid, s]) => {
    if (s.type === 'reassignment') {
      const d = s.data;
      return `
        <div class="suggestion-banner border border-warning rounded bg-dark bg-opacity-90 p-2 mb-1 shadow">
          <div class="d-flex justify-content-between align-items-start">
            <div>
              <span class="badge bg-warning text-dark me-1">PATROL</span>
              <span class="small fw-bold">${d.zone_name || d.zone_id}</span>
            </div>
            <button class="btn-close btn-close-white" style="font-size:0.6rem;" onclick="dismissSuggestion('${sid}')"></button>
          </div>
          <div class="small text-light mt-1">${d.message}</div>
          <div class="d-flex gap-1 mt-2">
            <button class="btn btn-sm btn-success py-0" onclick="confirmReassignment('${sid}')">
              <i class="bi bi-check-lg me-1"></i>Confirm
            </button>
            <button class="btn btn-sm btn-outline-secondary py-0" onclick="dismissSuggestion('${sid}')">
              Dismiss
            </button>
          </div>
        </div>`;
    }
    if (s.type === 'leader') {
      const d = s.data;
      return `
        <div class="suggestion-banner border border-danger rounded bg-dark bg-opacity-90 p-2 mb-1 shadow">
          <div class="d-flex justify-content-between align-items-start">
            <div>
              <span class="badge bg-danger me-1">LEADER LOST</span>
              <span class="small fw-bold">${d.lost_leader}</span>
            </div>
            <button class="btn-close btn-close-white" style="font-size:0.6rem;" onclick="dismissSuggestion('${sid}')"></button>
          </div>
          <div class="small text-light mt-1">${d.message}</div>
          <div class="d-flex gap-1 mt-2">
            <button class="btn btn-sm btn-warning py-0" onclick="confirmLeader('${sid}', '${d.suggested_leader}')">
              <i class="bi bi-arrow-up-circle me-1"></i>Promote ${d.suggested_leader}
            </button>
            <button class="btn btn-sm btn-outline-secondary py-0" onclick="dismissSuggestion('${sid}')">
              Dismiss
            </button>
          </div>
        </div>`;
    }
    return '';
  }).join('');
}

/** POSTs confirmation of a patrol reassignment suggestion to the server, then removes the banner on success. */
async function confirmReassignment(suggestionId) {
  const res = await api('POST', `/api/patrol/suggest/${suggestionId}/confirm`);
  if (res && res.ok) {
    removeSuggestion(suggestionId);
    pushAlert('info', `Patrol reassignment ${suggestionId} confirmed`);
  }
}

/** Notifies the server that the suggestion was dismissed and removes it from the suggestion banners. */
async function dismissSuggestion(suggestionId) {
  await api('POST', `/api/patrol/suggest/${suggestionId}/dismiss`);
  removeSuggestion(suggestionId);
}

/** Promotes the suggested drone to LEADER via the formation API, then clears the leader-suggestion banner. */
async function confirmLeader(suggestionId, newLeaderId) {
  const res = await api('POST', '/api/formation/leader', { new_leader_id: newLeaderId });
  if (res && res.ok) {
    removeSuggestion(suggestionId);
    pushAlert('info', `${newLeaderId} promoted to LEADER`);
  }
}

// ──────────────────────────────────────────────
// Phase 2 – Formation control
// ──────────────────────────────────────────────
/** Reads formation type, leader, and relay from the UI form and POSTs a new formation assignment to the server. */
async function setFormation() {
  const type    = document.getElementById('form-type').value;
  const leader  = document.getElementById('form-leader').value;
  const relay   = document.getElementById('form-relay').value;

  if (!leader) { pushAlert('warning', 'Select a leader drone first'); return; }

  // Followers = all drones except leader and relay
  const drones = Object.keys(state.drones);
  const followers = drones.filter(id => id !== leader && id !== relay);

  const body = { formation_type: type, leader_id: leader, follower_ids: followers };
  if (relay) body.relay_id = relay;

  const res = await api('POST', '/api/formation', body);
  if (res && res.ok) {
    pushAlert('info', `Formation set: ${type.toUpperCase()} | leader=${leader}`);
  }
}

// ──────────────────────────────────────────────
// WebSocket
// ──────────────────────────────────────────────
let ws = null;
let wsReconnectTimer = null;

/** Opens a WebSocket connection to the server and wires up open/message/close/error handlers with auto-reconnect. */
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

/** Dispatches an incoming WebSocket message to the correct render function based on its type field. */
function handleWsMessage(msg) {
  switch (msg.type) {
    case 'fleet_update':
      state.drones = msg.drones || {};
      Object.values(state.drones).forEach(upsertMarker);
      renderFleet();
      // Re-render formation lines whenever fleet moves
      if (state.formation) renderFormation(state.formation);
      break;

    case 'topology_update':
      renderMesh(msg);
      renderLaunchQueue(msg.launch_queue || []);
      break;

    case 'alert':
      pushAlert(msg.severity || 'info', msg.message || '');
      break;

    case 'mission_update':
      renderMissions(msg.missions || {});
      break;

    // ── Phase 2 ─────────────────────────────────
    case 'zone_update':
      renderZones(msg.zones, msg.coverage);
      break;

    case 'formation_update':
      renderFormation(msg.formation);
      break;

    case 'corridor_update':
      renderCorridors(msg.corridors);
      break;

    case 'reassignment_suggestion':
      upsertSuggestion(msg.suggestion_id, 'reassignment', msg);
      pushAlert('warning', msg.message || `Patrol reassignment suggested`);
      break;

    case 'leader_suggestion':
      upsertSuggestion(msg.lost_leader + '_leader', 'leader', msg);
      pushAlert('critical', msg.message || `Leader lost – promotion suggested`);
      break;

    case 'ping':
      break;

    default:
      if (msg.message) pushAlert('info', msg.message);
  }
}

// ──────────────────────────────────────────────
// Launch queue overlay
// ──────────────────────────────────────────────
/** Shows or hides the launch-queue overlay and lists queued drone IDs in order. */
function renderLaunchQueue(queue) {
  const overlay = document.getElementById('launch-queue-overlay');
  const list    = document.getElementById('launch-queue-list');
  if (!queue || !queue.length) {
    overlay.style.display = 'none';
    return;
  }
  overlay.style.display = 'block';
  list.innerHTML = queue.map((id, i) => `<div>${i + 1}. ${id}</div>`).join('');
}

// ──────────────────────────────────────────────
// REST helpers
// ──────────────────────────────────────────────
/** Generic fetch wrapper that sends a REST request and returns the parsed JSON response, pushing an alert on error. */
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

/** Prompts the operator for confirmation then POSTs the emergency action (hold/RTL/land all) to the server. */
async function emergencyAction(action) {
  const labels = { hold_all: 'HOLD ALL', rtl_all: 'RTL ALL', land_all: 'LAND ALL' };
  if (!confirm(`Confirm: ${labels[action]}?`)) return;
  await api('POST', `/api/emergency/${action}`);
}

/** Parses the waypoint JSON from the mission textarea and POSTs it as a new mission for the selected drone. */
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

/** Populates and opens the drone detail modal with a full telemetry table for the clicked drone. */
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

/** Sends a flight command (e.g. hold, rtl, land) to the currently open modal's drone via the REST API. */
async function modalCmd(command) {
  if (!modalDroneId) return;
  await api('POST', `/api/command/${modalDroneId}`, { command });
}

/** Reads the role dropdown in the modal and POSTs a role-change request for the selected drone. */
async function modalSetRole() {
  if (!modalDroneId) return;
  const role = document.getElementById('modal-role').value;
  await api('POST', `/api/role/${modalDroneId}`, { role });
}

/** Requests a launch clearance for the modal's drone and alerts whether it launched immediately or was queued. */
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

/** Confirms with the operator then promotes the modal's drone to formation leader via the API. */
async function modalPromoteLeader() {
  if (!modalDroneId) return;
  if (!confirm(`Promote ${modalDroneId} to LEADER?`)) return;
  const res = await api('POST', '/api/formation/leader', { new_leader_id: modalDroneId });
  if (res && res.ok) {
    pushAlert('info', `${modalDroneId} promoted to LEADER`);
  }
}

// ──────────────────────────────────────────────
// Clock
// ──────────────────────────────────────────────
/** Updates the navbar UTC clock display with the current time; called every second via setInterval. */
function updateClock() {
  document.getElementById('nav-time').textContent =
    new Date().toUTCString().replace('GMT', 'UTC');
}
setInterval(updateClock, 1000);
updateClock();

// ──────────────────────────────────────────────
// Poll mesh health periodically (supplement WS)
// ──────────────────────────────────────────────
/** Fetches the latest mesh health snapshot from the REST API and calls renderMesh to supplement WebSocket updates. */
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
// Poll corridors periodically
// ──────────────────────────────────────────────
/** Periodically fetches the current altitude corridors from the API and refreshes their map circles. */
async function pollCorridors() {
  const data = await api('GET', '/api/corridors');
  if (data && data.corridors) renderCorridors(data.corridors);
}
setInterval(pollCorridors, 8000);
pollCorridors();

// ──────────────────────────────────────────────
// Boot
// ──────────────────────────────────────────────
connectWS();
