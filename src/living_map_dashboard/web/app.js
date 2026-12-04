'use strict';
// LivingMap command post + simulation harness.
// Everything arrives as gateway snapshots over /ws; commands go back through
// /api/demo (the gateway uplink) and /api/estop (emergency stop). Offline: no CDN.
//
// It provides: marker rendering, the telemetry bar, E-STOP and the mission report
// (command post view), plus event placement, fault injection and restart (harness view).

const $ = id => document.getElementById(id);
// Two views of one page: the read-only command post, and the simulation harness.
const HARNESS = location.pathname.replace(/\/+$/, '') === '/harness';
document.body.classList.add(HARNESS ? 'view-harness' : 'view-command');
const canvas = $('map');
const ctx = canvas.getContext('2d');

const COLORS = {
  writer: '#56d4e8', executor: '#f2b84b', victim: '#5fd99a', gas: '#f0727f',
  fire: '#ff9a4d', beacon: '#8fb3c4', gateway: '#b28cff', bad: '#f0727f', warn: '#f2b84b',
  junction: '#ffd34d', relay: '#c3a6ff', mesh: '#4fc3d9', firebot: '#ff5c5c',
  grid: 'rgba(120, 160, 180, .07)', gridMajor: 'rgba(120, 160, 180, .14)',
  free: '#11222c', occupied: '#9bb8c4', text: '#e6f0f4', muted: '#8ba3b1',
};
const EVENT = {
  0: { key: 'nav', name: 'Navigation memory', short: 'NAV', color: COLORS.beacon, icon: 'i-beacon' },
  1: { key: 'victim', name: 'Victim', short: 'V01', color: COLORS.victim, icon: 'i-victim' },
  2: { key: 'gas', name: 'Gas hazard', short: 'H01', color: COLORS.gas, icon: 'i-gas' },
  3: { key: 'blocked', name: 'Blocked path', short: 'P01', color: '#c9a0ff', icon: 'i-beacon' },
  4: { key: 'fire', name: 'Fire', short: 'F01', color: COLORS.fire, icon: 'i-fire' },
};
const KEEPOUT_M = { 2: 2.0, 3: 0.7, 4: 1.8 };   // Executor hard keep-out per hazard type
const GATEWAY = [-1.5, 0];         // map frame
// Reference mine walls in the Writer map frame (world - (-11, 0)).
const WALLS = [[-3, 5, 21, 5], [-3, -5, 21, -5], [21, -5, 21, 5], [3, -1, 3, 5], [5, 1, 13, 1],
  [11.25, -1, 14.75, -1], [11, 1, 11, 5], [16, -1, 16, 5], [13.5, -3, 18.5, -3]];
const PHASES = {
  READY: 'Ready when you are', STARTING: 'Starting exploration', EXPLORING: 'Writer exploring',
  PAUSED: 'Writer paused', FAILING_WRITER: 'Preserving knowledge', WAITING_FAILURE: 'Confirming failure',
  STICKING_WRITER: 'Immobilising the Writer', WAITING_STUCK: 'Confirming STUCK',
  MEMORY_PRESERVED: 'Knowledge handed over', SECURING: 'Securing the scene', EXECUTING: 'Rescue under way',
  COMPLETE: 'Mission complete', REASSIGNING: 'Reassigning targets',
  HALTED: 'Emergency stop engaged',
  ERROR: 'Sequence needs attention',
};
const SPEEDS = { normal: 'Normal speed', fast: 'Fast', very_fast: 'Very fast' };

let state = { memories: [], robots: {}, mission: {}, network: {} };
let connected = false, submitting = false, restarting = false;
let speedSelected = false, modeSelected = false, outcomeSelected = false;
let occupancy = null, mapKey = '';
let view = null;                    // world bounds currently shown
let hover = null;                   // {x, y} canvas px
let memFilter = 'all';
let scenario = null;
const placing = () => HARNESS && Boolean($('placement-type').value);
const layers = { trails: true, mesh: true, links: false, zones: true, walls: false };
const HANDOVER = ['FAILED', 'STUCK', 'HOME'];
const ROBOT_NAMES = { writer: 'Writer', executor: 'RescueBot', firebot: 'FireBot' };   // display names; IDs unchanged
const RESCUE = ['executor', 'firebot'];
const tx = m => (m.target_x ?? m.x), ty = m => (m.target_y ?? m.y);
const resolved = m => (m.roles || []).includes('RESOLVED');
const bid = id => `B${String(id).padStart(3, '0')}`;
const outcome = () => document.querySelector('input[name=outcome]:checked')?.value || 'destroyed';

const escapeHTML = value => String(value ?? '').replace(/[&<>"']/g,
  ch => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[ch]));
const num = (v, n = 2) => Number.isFinite(v) ? v.toFixed(n) : '—';
const fresh = () => connected && state.received_age_s != null && state.received_age_s < 5;
const eventInfo = type => EVENT[type] || EVENT[0];

/* ---------- Map geometry ---------- */
function resize() {
  const ratio = window.devicePixelRatio || 1;
  canvas.width = canvas.clientWidth * ratio;
  canvas.height = canvas.clientHeight * ratio;
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
}
new ResizeObserver(resize).observe(canvas);

function contentBounds() {
  const b = { xmin: -3.5, xmax: 21.5, ymin: -5.5, ymax: 5.5 };   // mine extent
  if (placing()) return b;
  const grow = (x, y) => {
    if (!Number.isFinite(x) || !Number.isFinite(y)) return;
    b.xmin = Math.min(b.xmin, x); b.xmax = Math.max(b.xmax, x);
    b.ymin = Math.min(b.ymin, y); b.ymax = Math.max(b.ymax, y);
  };
  const m = state.map;
  if (m) { grow(m.origin_x, m.origin_y); grow(m.origin_x + m.width * m.resolution, m.origin_y + m.height * m.resolution); }
  for (const r of Object.values(state.robots || {})) grow(r.x, r.y);
  for (const mem of state.memories || []) { grow(mem.x, mem.y); grow(tx(mem), ty(mem)); }
  return b;
}
function updateView() {
  const target = contentBounds();
  if (!view) { view = { ...target }; return; }
  // Only ever expand (so the map does not jitter), easing toward the target.
  for (const k of ['xmin', 'ymin']) view[k] += (Math.min(view[k], target[k]) - view[k]) * 0.2;
  for (const k of ['xmax', 'ymax']) view[k] += (Math.max(view[k], target[k]) - view[k]) * 0.2;
}
function scale() {
  const pad = 36;
  return Math.min((canvas.clientWidth - pad * 2) / (view.xmax - view.xmin),
                  (canvas.clientHeight - pad * 2 - 40) / (view.ymax - view.ymin));
}
function pt(x, y) {
  const s = scale();
  const ox = (canvas.clientWidth - (view.xmax - view.xmin) * s) / 2;
  const oy = (canvas.clientHeight - 40 - (view.ymax - view.ymin) * s) / 2;
  return [ox + (x - view.xmin) * s, oy + (view.ymax - y) * s];
}

function cacheMap() {
  const m = state.map;
  if (!m) return;
  const key = `${m.width}x${m.height}@${m.origin_x},${m.origin_y}:${m.runs?.length}:${JSON.stringify(m.runs?.slice(0, 40))}`;
  if (key === mapKey) return;
  mapKey = key;
  occupancy = document.createElement('canvas');
  occupancy.width = m.width; occupancy.height = m.height;
  const image = occupancy.getContext('2d').createImageData(m.width, m.height);
  const free = [17, 34, 44, 255], occ = [155, 184, 196, 255], unknown = [0, 0, 0, 0];
  let cell = 0;
  for (const [value, count] of m.runs) {
    for (let j = 0; j < count && cell < m.width * m.height; j++, cell++) {
      const row = Math.floor(cell / m.width), col = cell % m.width;
      image.data.set(value > 20 ? occ : value >= 0 ? free : unknown, ((m.height - 1 - row) * m.width + col) * 4);
    }
  }
  occupancy.getContext('2d').putImageData(image, 0, 0);
}

/* ---------- Map drawing ---------- */
function drawGrid() {
  const s = scale();
  for (let x = Math.ceil(view.xmin); x <= view.xmax; x++) {
    ctx.strokeStyle = x % 5 === 0 ? COLORS.gridMajor : COLORS.grid;
    ctx.beginPath(); ctx.moveTo(...pt(x, view.ymin)); ctx.lineTo(...pt(x, view.ymax)); ctx.stroke();
  }
  for (let y = Math.ceil(view.ymin); y <= view.ymax; y++) {
    ctx.strokeStyle = y % 5 === 0 ? COLORS.gridMajor : COLORS.grid;
    ctx.beginPath(); ctx.moveTo(...pt(view.xmin, y)); ctx.lineTo(...pt(view.xmax, y)); ctx.stroke();
  }
  // Scale bar (bottom right, above the legend line).
  const metres = s > 40 ? 2 : 5;
  const [x0, y0] = [canvas.clientWidth - 24 - metres * s, canvas.clientHeight - 22];
  ctx.strokeStyle = COLORS.muted; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.moveTo(x0, y0 - 4); ctx.lineTo(x0, y0); ctx.lineTo(x0 + metres * s, y0); ctx.lineTo(x0 + metres * s, y0 - 4); ctx.stroke();
  ctx.lineWidth = 1;
  ctx.fillStyle = COLORS.muted; ctx.font = '11px ui-monospace, monospace'; ctx.textAlign = 'center';
  ctx.fillText(`${metres} m`, x0 + metres * s / 2, y0 - 7);
  ctx.textAlign = 'left';
}

function drawZone(m, info) {
  const [x, y] = pt(tx(m), ty(m)), r = (KEEPOUT_M[m.event_type] || 1.5) * scale();
  // Gas hazard zones use purple (#a855f7) for the exclusion boundary
  const zoneColor = m.event_type === 2 ? '#a855f7' : info.color;
  const g = ctx.createRadialGradient(x, y, 0, x, y, r);
  g.addColorStop(0, zoneColor + '55'); g.addColorStop(0.7, zoneColor + '1f'); g.addColorStop(1, zoneColor + '00');
  ctx.fillStyle = g; ctx.beginPath(); ctx.arc(x, y, r, 0, Math.PI * 2); ctx.fill();
  ctx.setLineDash([4, 5]); ctx.strokeStyle = zoneColor + '80';
  ctx.beginPath(); ctx.arc(x, y, r, 0, Math.PI * 2); ctx.stroke(); ctx.setLineDash([]);
  // Gas exclusion label showing the keep-out radius
  if (m.event_type === 2) {
    ctx.font = '600 10px system-ui, sans-serif'; ctx.textAlign = 'center';
    ctx.fillStyle = zoneColor + 'cc';
    ctx.fillText(`${KEEPOUT_M[2]} m exclusion`, x, y + r + 14);
    ctx.textAlign = 'left';
  }
}

function beaconPoint(m) {
  const roles = m.roles || [];
  const [x, y] = pt(m.x, m.y);
  const color = roles.includes('JUNCTION') ? COLORS.junction : roles.includes('RELAY') ? COLORS.relay
    : roles.includes('ENTRANCE') ? COLORS.victim : m.event_type ? eventInfo(m.event_type).color : COLORS.beacon;
  ctx.fillStyle = color; ctx.strokeStyle = color;
  if (roles.includes('JUNCTION')) {
    ctx.beginPath(); ctx.moveTo(x, y - 5); ctx.lineTo(x + 5, y); ctx.lineTo(x, y + 5); ctx.lineTo(x - 5, y); ctx.closePath(); ctx.fill();
  } else if (roles.includes('ENTRANCE')) {
    ctx.fillRect(x - 4, y - 4, 8, 8);
  } else {
    ctx.beginPath(); ctx.arc(x, y, 3, 0, Math.PI * 2); ctx.fill();
  }
  if (roles.includes('RELAY')) { ctx.lineWidth = 1.5; ctx.beginPath(); ctx.arc(x, y, 7, 0, Math.PI * 2); ctx.stroke(); ctx.lineWidth = 1; }
  else if (!m.event_type) { ctx.globalAlpha *= .6; ctx.beginPath(); ctx.arc(x, y, 6, 0, Math.PI * 2); ctx.stroke(); ctx.globalAlpha /= .6; }
  if (m.destroyed) {
    ctx.strokeStyle = COLORS.bad; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(x - 6, y - 6); ctx.lineTo(x + 6, y + 6); ctx.moveTo(x + 6, y - 6); ctx.lineTo(x - 6, y + 6); ctx.stroke();
    ctx.lineWidth = 1;
  }
}

function drawMarker(m) {
  const info = eventInfo(m.event_type);
  const isResolved = resolved(m);
  ctx.globalAlpha = m.freshness === 'EXPIRED' ? .35 : 1;
  beaconPoint(m);
  if (!m.event_type) {
    if (m.executor_confirmed) {
      const [bx, by] = pt(m.x, m.y);
      ctx.strokeStyle = COLORS.executor; ctx.lineWidth = 1.5;
      ctx.beginPath(); ctx.arc(bx, by, 9, 0, Math.PI * 2); ctx.stroke(); ctx.lineWidth = 1;
    }
    ctx.globalAlpha = 1;
    return;
  }

  // Visual state colors per event type:
  //   Fire:   orange (#ff9a4d) -> green (#5fd99a) when RESOLVED
  //   Victim: blue (#4da6ff) with triage priority badge
  //   Gas:    purple (#a855f7) with 2m exclusion circle
  const markerColor =
    m.event_type === 4 ? (isResolved ? '#5fd99a' : COLORS.fire) :
    m.event_type === 1 ? '#4da6ff' :
    m.event_type === 2 ? '#a855f7' :
    info.color;

  // Event: the beacon sits at a safe standoff and points at the event.
  const [bx, by] = pt(m.x, m.y), [x, y] = pt(tx(m), ty(m));
  if (isResolved && m.event_type !== 4) ctx.globalAlpha = .55;
  if (Math.hypot(x - bx, y - by) > 2) {
    ctx.strokeStyle = markerColor + 'aa'; ctx.setLineDash([3, 4]); ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.moveTo(bx, by); ctx.lineTo(x, y); ctx.stroke(); ctx.setLineDash([]); ctx.lineWidth = 1;
  }
  ctx.fillStyle = markerColor; ctx.strokeStyle = markerColor;

  if (m.event_type === 1) {            // victim: blue pin with triage priority
    ctx.shadowColor = markerColor; ctx.shadowBlur = 14;
    // Pin body -- teardrop pointing down
    ctx.beginPath();
    ctx.moveTo(x, y + 10);
    ctx.bezierCurveTo(x - 8, y, x - 8, y - 10, x, y - 10);
    ctx.bezierCurveTo(x + 8, y - 10, x + 8, y, x, y + 10);
    ctx.fill();
    // Inner dot
    ctx.fillStyle = '#04131a';
    ctx.beginPath(); ctx.arc(x, y - 4, 3.5, 0, Math.PI * 2); ctx.fill();
    ctx.fillStyle = markerColor;
    // Triage priority indicator -- severity or default P1
    const priority = m.severity ? `P${m.severity}` : 'P1';
    ctx.shadowBlur = 0;
    ctx.font = '700 9px system-ui, sans-serif'; ctx.textAlign = 'center';
    const tw = ctx.measureText(priority).width + 8;
    ctx.fillStyle = 'rgba(7, 13, 18, .85)';
    ctx.beginPath(); ctx.roundRect(x - tw / 2, y - 24, tw, 14, 4); ctx.fill();
    ctx.fillStyle = markerColor;
    ctx.fillText(priority, x, y - 13);
    ctx.textAlign = 'left';
  } else if (m.event_type === 2) {     // gas: purple hazard circle
    ctx.shadowColor = markerColor; ctx.shadowBlur = 14;
    ctx.beginPath(); ctx.arc(x, y, 5, 0, Math.PI * 2); ctx.fill();
    ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(x, y, 9, 0, Math.PI * 2); ctx.stroke();
    ctx.lineWidth = 1; ctx.setLineDash([3, 3]);
    ctx.beginPath(); ctx.arc(x, y, 13, 0, Math.PI * 2); ctx.stroke();
    ctx.setLineDash([]);
  } else if (m.event_type === 4) {     // fire: flame (orange or green when resolved)
    ctx.shadowColor = markerColor; ctx.shadowBlur = 14;
    ctx.beginPath(); ctx.moveTo(x, y - 12);
    ctx.bezierCurveTo(x + 10, y - 3, x + 8, y + 9, x, y + 9);
    ctx.bezierCurveTo(x - 8, y + 9, x - 10, y - 3, x, y - 12); ctx.fill();
    // Inner flame highlight
    if (!isResolved) {
      ctx.fillStyle = '#ffd34d'; ctx.globalAlpha *= .5;
      ctx.beginPath(); ctx.moveTo(x, y - 5);
      ctx.bezierCurveTo(x + 4, y - 1, x + 3, y + 5, x, y + 5);
      ctx.bezierCurveTo(x - 3, y + 5, x - 4, y - 1, x, y - 5); ctx.fill();
      ctx.globalAlpha = m.freshness === 'EXPIRED' ? .35 : 1;
    }
  } else {
    ctx.fillRect(x - 5, y - 5, 10, 10);
  }
  ctx.shadowBlur = 0;
  if (m.executor_confirmed) {
    ctx.globalAlpha = 1; ctx.strokeStyle = COLORS.executor; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.arc(bx, by, 9, 0, Math.PI * 2); ctx.stroke(); ctx.lineWidth = 1;
  }
  ctx.globalAlpha = 1;
  if (isResolved) {                    // dealt with by a rescue robot -- checkmark
    const checkColor = m.event_type === 4 ? '#5fd99a' : COLORS.victim;
    ctx.strokeStyle = checkColor; ctx.lineWidth = 2.5;
    ctx.beginPath(); ctx.moveTo(x - 6, y + 1); ctx.lineTo(x - 1, y + 6); ctx.lineTo(x + 8, y - 6); ctx.stroke(); ctx.lineWidth = 1;
  }
  // Label color follows the marker's live state
  const done = isResolved ? (m.event_type === 4 ? ' \u00b7 OUT' : m.event_type === 1 ? ' \u00b7 ASSISTED' : ' \u00b7 RESOLVED') : '';
  label(`${info.name.toUpperCase()} \u00b7 ${bid(m.beacon_id)}${done}`, x + 14, y - 10, markerColor);
}

function drawMesh(memories) {
  const mesh = state.mesh || {};
  const pos = id => id === 'gateway' ? GATEWAY : (mesh.beacons || {})[id];
  for (const [id, route] of Object.entries(mesh.routes || {})) {
    const a = pos(id), b = pos(String(route.next));
    if (!a || !b) continue;
    const p = route.p ?? 1;
    ctx.strokeStyle = p >= .9 ? COLORS.mesh + 'cc' : p >= .6 ? COLORS.warn + 'cc' : COLORS.bad + 'cc';
    ctx.lineWidth = 1.6;
    ctx.beginPath(); ctx.moveTo(...pt(...a)); ctx.lineTo(...pt(...b)); ctx.stroke();
  }
  for (const id of mesh.unreachable || []) {
    const a = pos(String(id)); if (!a) continue;
    const [x, y] = pt(...a);
    ctx.strokeStyle = COLORS.bad; ctx.setLineDash([2, 3]);
    ctx.beginPath(); ctx.arc(x, y, 10, 0, Math.PI * 2); ctx.stroke(); ctx.setLineDash([]);
  }
  // Each robot's first radio hop into the mesh.
  for (const [id, r] of Object.entries(state.robots || {})) {
    const route = r.route;
    if (!route || !Number.isFinite(r.x) || r.comms === 'SILENT') continue;
    const first = route.connected ? (route.path?.length ? pos(String(route.path[0])) : GATEWAY) : null;
    if (!first) continue;
    ctx.strokeStyle = (COLORS[id] || COLORS.text) + 'aa'; ctx.setLineDash([5, 4]); ctx.lineWidth = 1.4;
    ctx.beginPath(); ctx.moveTo(...pt(r.x, r.y)); ctx.lineTo(...pt(...first)); ctx.stroke();
    ctx.setLineDash([]); ctx.lineWidth = 1;
  }
  ctx.lineWidth = 1;
}

let placedLabels = [];   // label boxes drawn this frame, to avoid overlaps
function label(text, x, y, color) {
  const compact = canvas.clientWidth < 560;   // phones: shorter, smaller labels
  if (compact) text = text.split(' \u00b7 ').slice(0, 2).join(' \u00b7 ');
  ctx.font = compact ? '600 9px system-ui, sans-serif' : '600 11px system-ui, sans-serif';
  const w = ctx.measureText(text).width + 10;
  const hits = (yy) => placedLabels.some(b => x - 5 < b.x + b.w && b.x < x - 5 + w && yy - 11 < b.y + 16 && b.y < yy + 5);
  for (let i = 0; i < 4 && hits(y); i++) y += 17;
  x = Math.min(x, canvas.clientWidth - w - 2);
  placedLabels.push({ x: x - 5, y: y - 11, w });
  ctx.fillStyle = 'rgba(7, 13, 18, .82)';
  ctx.beginPath(); ctx.roundRect(x - 5, y - 11, w, 16, 4); ctx.fill();
  ctx.fillStyle = color; ctx.fillText(text, x, y + 1);
}

function heading(r) {
  const h = r.history || [];
  for (let i = h.length - 1; i > 0; i--) {
    const dx = h[i][0] - h[i - 1][0], dy = h[i][1] - h[i - 1][1];
    if (Math.hypot(dx, dy) > 0.05) return Math.atan2(dy, dx);
  }
  return 0;
}

function drawRobot(id, r) {
  if (!Number.isFinite(r.x)) return;
  const [x, y] = pt(r.x, r.y);
  const failed = r.state === 'FAILED' || r.state === 'MISSION_FAILED';
  const stuck = r.state === 'STUCK';
  const color = failed ? COLORS.bad : stuck ? COLORS.warn : COLORS[id] || COLORS.text;
  const t = performance.now() / 1000;
  if (!failed) {                                   // pulsing halo
    const pulse = 14 + 6 * ((t * 0.8) % 1);
    ctx.strokeStyle = color + '55'; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(x, y, pulse, 0, Math.PI * 2); ctx.stroke(); ctx.lineWidth = 1;
  }
  ctx.save(); ctx.translate(x, y); ctx.rotate(-heading(r));
  ctx.fillStyle = color; ctx.shadowColor = color; ctx.shadowBlur = 14;
  ctx.beginPath(); ctx.moveTo(11, 0); ctx.lineTo(-8, 8); ctx.lineTo(-4, 0); ctx.lineTo(-8, -8); ctx.closePath(); ctx.fill();
  ctx.restore(); ctx.shadowBlur = 0;
  if (failed) {
    ctx.strokeStyle = '#ffd5da'; ctx.lineWidth = 2.5;
    ctx.beginPath(); ctx.moveTo(x - 6, y - 6); ctx.lineTo(x + 6, y + 6); ctx.moveTo(x + 6, y - 6); ctx.lineTo(x - 6, y + 6); ctx.stroke();
    ctx.lineWidth = 1;
  }
  const tag = failed ? ' \u00b7 FAILED' : stuck ? ' \u00b7 STUCK' : r.state === 'E_STOPPED' ? ' \u00b7 E-STOP'
    : r.state === 'HOME' ? ' \u00b7 HOME' : '';
  label(`${(ROBOT_NAMES[id] || id).toUpperCase()}${tag}${r.comms === 'SILENT' ? ' \u00b7 RADIO SILENT' : ''}`, x + 14, y + 20, color);
}

function draw() {
  placedLabels = [];
  ctx.clearRect(0, 0, canvas.clientWidth, canvas.clientHeight);
  updateView();
  drawGrid();
  const m = state.map;
  if (occupancy && m && !placing()) {
    const [x, y] = pt(m.origin_x, m.origin_y + m.height * m.resolution);
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(occupancy, x, y, m.width * m.resolution * scale(), m.height * m.resolution * scale());
  }
  if (layers.walls || placing()) {
    ctx.strokeStyle = '#b39a74'; ctx.lineWidth = 3; ctx.setLineDash([7, 5]);
    for (const w of WALLS) { ctx.beginPath(); ctx.moveTo(...pt(w[0], w[1])); ctx.lineTo(...pt(w[2], w[3])); ctx.stroke(); }
    ctx.setLineDash([]); ctx.lineWidth = 1;
  }
  const memories = placing() ? [] : state.memories || [];
  if (layers.zones) for (const mem of memories) if ((mem.event_type === 2 || mem.event_type === 4) && !resolved(mem)) drawZone(mem, eventInfo(mem.event_type));

  if (layers.trails && !placing()) {
    for (const [id, r] of Object.entries(state.robots || {})) {
      const h = r.history || [];
      if (h.length < 2) continue;
      ctx.strokeStyle = (COLORS[id] || COLORS.text) + '99'; ctx.lineWidth = 2.5; ctx.lineJoin = 'round';
      ctx.beginPath(); h.forEach((p, i) => i ? ctx.lineTo(...pt(...p)) : ctx.moveTo(...pt(...p))); ctx.stroke();
      ctx.lineWidth = 1;
    }
  }
  if (layers.mesh && !placing()) drawMesh(memories);
  if (layers.links) {
    const byId = new Map(memories.map(mem => [mem.beacon_id, mem]));
    ctx.strokeStyle = 'rgba(143, 179, 196, .45)'; ctx.setLineDash([2, 5]);
    for (const mem of memories) {
      const prev = byId.get(mem.previous_beacon_id);
      if (prev) { ctx.beginPath(); ctx.moveTo(...pt(prev.x, prev.y)); ctx.lineTo(...pt(mem.x, mem.y)); ctx.stroke(); }
    }
    ctx.setLineDash([]);
  }
  // Gateway
  const [gx, gy] = pt(...GATEWAY);
  ctx.fillStyle = COLORS.gateway; ctx.shadowColor = COLORS.gateway; ctx.shadowBlur = 12;
  ctx.beginPath(); ctx.moveTo(gx, gy - 8); ctx.lineTo(gx + 7, gy); ctx.lineTo(gx, gy + 8); ctx.lineTo(gx - 7, gy); ctx.closePath(); ctx.fill();
  ctx.shadowBlur = 0; label('GATEWAY', gx - 30, gy - 16, COLORS.gateway);

  for (const mem of [...memories].sort((a, b) => a.event_type - b.event_type)) drawMarker(mem);
  if (!placing()) for (const [id, r] of Object.entries(state.robots || {})) drawRobot(id, r);
  if (placing() && scenario) {
    for (const event of scenario.events) {
      const [x, y] = pt(event.x, event.y);
      const info = Object.values(EVENT).find(e => e.key ===
        ({ VICTIM: 'victim', GAS_HAZARD: 'gas', FIRE: 'fire' })[event.type]);
      ctx.strokeStyle = info.color;
      ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(x, y, 9, 0, Math.PI * 2); ctx.stroke();
      ctx.lineWidth = 1;
      label(`${event.id} \u00b7 NEXT RUN`, x + 14, y - 10, info.color);
    }
  }
  updateTooltip();
  requestAnimationFrame(draw);
}

/* ---------- Tooltip ---------- */
function updateTooltip() {
  const tip = $('tooltip');
  if (!hover || !view || placing()) { tip.hidden = true; return; }
  let best = null, bestD = 16;
  for (const mem of state.memories || []) {
    const [x, y] = pt(mem.x, mem.y), d = Math.hypot(x - hover.x, y - hover.y);
    if (d < bestD) { best = { kind: 'mem', item: mem }; bestD = d; }
  }
  for (const [id, r] of Object.entries(state.robots || {})) {
    const [x, y] = pt(r.x, r.y), d = Math.hypot(x - hover.x, y - hover.y);
    if (d < bestD) { best = { kind: 'robot', id, item: r }; bestD = d; }
  }
  if (!best) { tip.hidden = true; return; }
  const key = best.kind + (best.id || best.item.beacon_id) + Math.floor(performance.now() / 500);
  if (tip.dataset.key !== key) {
    tip.dataset.key = key;
    if (best.kind === 'mem') {
      const m = best.item, info = eventInfo(m.event_type);
      // Tooltip header uses the same enhanced marker colors
      const tipColor =
        m.event_type === 4 ? (resolved(m) ? '#5fd99a' : COLORS.fire) :
        m.event_type === 1 ? '#4da6ff' :
        m.event_type === 2 ? '#a855f7' :
        info.color;
      const g = m.guidance;
      const resolvedTag = resolved(m) ? (m.event_type === 4 ? ' \u00b7 <span style="color:#5fd99a">EXTINGUISHED</span>' : m.event_type === 1 ? ' \u00b7 <span style="color:#5fd99a">ASSISTED</span>' : ' \u00b7 <span style="color:#5fd99a">RESOLVED</span>') : '';
      const priorityTag = m.event_type === 1 ? ` \u00b7 <b style="color:#4da6ff">Triage ${m.severity ? `P${m.severity}` : 'P1'}</b>` : '';
      tip.innerHTML = `<b style="color:${tipColor}">${bid(m.beacon_id)} \u00b7 ${escapeHTML(info.name)}</b>${resolvedTag}${priorityTag}${(m.roles || []).length ? ` \u00b7 ${escapeHTML(m.roles.join(' / '))}` : ''}<br>
        ${escapeHTML(m.freshness)} \u00b7 ${Math.floor(m.age_s || 0)} s old \u00b7 TTL ${m.ttl_sec} s${m.hops ? ` \u00b7 ${m.hops} radio hop${m.hops > 1 ? 's' : ''}` : ''}<br>
        Confidence ${num(m.confidence * 100, 0)}%${m.severity ? ` \u00b7 severity ${m.severity}` : ''}<br>
        ${g ? `${turnText(m) ? `${escapeHTML(turnText(m))}, then g` : 'G'}o ${num(g.range_m, 1)} m ${escapeHTML(g.compass)} (${num(g.compass_deg, 0)}\u00b0) to ${escapeHTML(g.to)}<br>` : ''}
        <span class="mono">beacon ${num(m.x)}, ${num(m.y)}${m.target_x != null ? `<br>event ${num(m.target_x)}, ${num(m.target_y)}` : ''}<br>GPS ${num(m.gps?.lat, 6)}, ${num(m.gps?.lon, 6)}</span>
        ${m.destroyed ? '<br><span style="color:#f0727f">\u2715 Beacon destroyed \u00b7 memory kept by the gateway</span>' : ''}
        ${m.executor_confirmed ? '<br><span style="color:#f2b84b">\u2713 Heard by a rescue robot</span>' : ''}`;
    } else {
      const r = best.item;
      tip.innerHTML = `<b style="color:${COLORS[best.id]}">${escapeHTML((ROBOT_NAMES[best.id] || best.id).toUpperCase())}</b> \u00b7 ${escapeHTML(r.state || '\u2014')}<br>
        ${escapeHTML(r.detail || '')}<br>${escapeHTML(routeText(r))}`;
    }
  }
  const wrap = canvas.getBoundingClientRect();
  tip.hidden = false;
  const left = Math.min(hover.x + 16, wrap.width - tip.offsetWidth - 8);
  const top = hover.y + 16 + tip.offsetHeight > wrap.height ? hover.y - tip.offsetHeight - 12 : hover.y + 16;
  tip.style.left = `${Math.max(8, left)}px`; tip.style.top = `${Math.max(8, top)}px`;
}
canvas.addEventListener('mousemove', e => { const r = canvas.getBoundingClientRect(); hover = { x: e.clientX - r.left, y: e.clientY - r.top }; });
canvas.addEventListener('mouseleave', () => { hover = null; });

/* Next-run setup uses reference Writer odometry, independent of SLAM drift. */
function showPlacement() {
  canvas.classList.toggle('placing', placing());
}

function setPlacement(x, y) {
  const event = scenario?.events.find(e => e.id === $('placement-type').value);
  if (!event) return;
  x = Math.round(x * 100) / 100;
  y = Math.round(y * 100) / 100;
  const blocked = scenario.walls.some(w => Math.abs(x - w.x) <= w.width / 2 + 0.4 && Math.abs(y - w.y) <= w.height / 2 + 0.4);
  if (!Number.isFinite(x) || !Number.isFinite(y) || x < -2.5 || x > 20.5 || y < -4.5 || y > 4.5 || blocked) {
    $('placement-status').textContent = 'Choose a point inside the mine, at least 0.4 m from walls.';
    return;
  }
  event.x = x;
  event.y = y;
  $('placement-status').textContent = `${event.id} selected. Restart simulation to apply.`;
  showPlacement();
}

$('placement-type').addEventListener('change', () => {
  view = contentBounds();
  showPlacement();
  $('placement-status').textContent = placing() ? 'Click the mine map to place this event. Changes apply after restart.' : 'Showing live discoveries.';
});
canvas.addEventListener('click', e => {
  if (!placing() || !view) return;
  const rect = canvas.getBoundingClientRect();
  const [originX, originY] = pt(0, 0);
  setPlacement((e.clientX - rect.left - originX) / scale(), (originY - (e.clientY - rect.top)) / scale());
});

async function loadScenario() {
  try {
    const response = await fetch('/api/scenario');
    if (!response.ok) throw new Error('Scenario setup unavailable');
    scenario = await response.json();
    showPlacement();
    $('placement-status').textContent = 'Choose an event, then click the mine map to place it.';
  } catch (error) {
    $('placement-status').textContent = error.message;
  }
}
showPlacement();
if (HARNESS) loadScenario();

/* ---------- Panels ---------- */
function stateClass(s) {
  if (!s) return '';
  if (['FAILED', 'MISSION_FAILED', 'E_STOPPED'].includes(s)) return 'bad';
  if (s === 'MISSION_COMPLETE') return 'ok';
  if (['ONLINE', 'EXPLORING', 'NAVIGATING', 'RETURNING', 'ASSISTING', 'EXTINGUISHING', 'REPORTING'].includes(s)) return 'busy';
  if (s === 'HOME') return 'ok';
  if (['PAUSED', 'MISSION_READY', 'STUCK'].includes(s)) return 'warn';
  return '';
}
function setText(id, text) { const el = $(id); if (el.textContent !== text) el.textContent = text; }

function renderRobot(id, r) {
  const s = $(`${id}-state`);
  s.textContent = r.state || 'WAITING';
  s.className = `state ${stateClass(r.state)}`;
  setText(`${id}-detail`, r.detail || 'Waiting for telemetry');
  // Age as seen here: how old the robot's report was when the gateway sent it, plus how
  // long ago that snapshot arrived. A stale gateway therefore makes every robot look stale.
  const age = state.generated_at && r.last_seen
    ? Math.max(0, state.generated_at - r.last_seen) + Math.max(0, state.received_age_s || 0) : null;
  const ageEl = $(`${id}-age`);
  ageEl.textContent = age == null ? '\u2014' : `${num(age, 1)} s ago${r.comms === 'SILENT' ? ' \u00b7 radio silent' : ''}`;
  ageEl.className = `mono ${age == null ? '' : age < 3 && fresh() ? 'ok-text' : age < 10 ? 'warn-text' : 'bad-text'}`;
  ageEl.title = routeText(r);
  const battery = Number.isFinite(r.battery) ? r.battery : null;
  setText(`${id}-battery`, battery == null ? '\u2014' : `${num(battery, 0)} %`);
  const bar = $(`${id}-battery-bar`);
  bar.style.width = `${battery ?? 0}%`;
  bar.style.background = battery == null ? 'transparent' : battery > 40 ? 'var(--ok)' : battery > 20 ? 'var(--warn)' : 'var(--bad)';
}

function routeText(r) {
  const route = r.route;
  if (!route) return 'Radio route unknown';
  if (!route.connected) return `No radio route out (best link ${num((route.uplink_p || 0) * 100, 0)}%)`;
  if (!route.path?.length) return `Direct to gateway \u00b7 ${num(route.p * 100, 0)}% delivery`;
  return `Via ${route.path.map(bid).join(' \u2192 ')} \u00b7 ${route.hops} hops \u00b7 ${num(route.p * 100, 0)}% delivery`;
}

function renderNetwork() {
  const n = state.network || {};
  const link = n.long_distance_link || 'WAITING';
  setText('net-gateway', n.gateway || '\u2014');
  $('net-gateway').className = n.gateway === 'ONLINE' ? 'ok-text' : 'warn-text';
  setText('net-link', link);
  $('net-link').className = link === 'ONLINE' ? 'ok-text' : link === 'WAITING' ? 'warn-text' : 'bad-text';
  setText('net-rssi', Number.isFinite(n.last_rssi_dbm) ? `${num(n.last_rssi_dbm, 0)} dBm` : '\u2014');
  const p = n.last_delivery_probability;
  setText('net-prob', Number.isFinite(p) ? `${num(p * 100, 0)}%` : '\u2014');
  const bar = $('net-prob-bar');
  bar.style.width = `${Number.isFinite(p) ? p * 100 : 0}%`;
  bar.style.background = p >= .8 ? 'var(--ok)' : p >= .4 ? 'var(--warn)' : 'var(--bad)';
  setText('net-rx', String(n.packets_received || 0));
  setText('net-drop', String(n.packets_dropped || 0));
  setText('net-queue', String(n.queued_snapshots || 0));
  const mesh = state.mesh || {};
  const dead = new Set(mesh.dead || []);
  const onAir = Object.keys(mesh.beacons || {}).filter(id => !dead.has(Number(id))).length;
  const hops = Object.values(mesh.routes || {}).map(route => route.hops || 0);
  setText('mesh-alive', String(onAir));
  setText('mesh-hops', hops.length ? String(Math.max(...hops)) : '\u2014');
  setText('mesh-cut', String((mesh.unreachable || []).length + dead.size));
  for (const id of ['writer', 'executor', 'firebot']) {
    const r = state.robots?.[id] || {}, route = r.route;
    setText(`mesh-${id}`, r.comms === 'SILENT' ? 'radio silent' : route ? (route.connected
      ? `${route.hops} hop${route.hops > 1 ? 's' : ''} \u00b7 ${num(route.p * 100, 0)}%` : 'out of reach') : '\u2014');
  }
  setText('net', `Gateway ${fresh() ? 'live' : 'stale'} \u00b7 link ${link} \u00b7 ${n.stale_snapshots_discarded || 0} superseded snapshots discarded during outages`);
  setText('link-text', `Link ${link === 'ONLINE' ? 'online' : link.toLowerCase()}`);
  $('link-led').className = `led ${link === 'ONLINE' ? 'live' : link === 'WAITING' ? '' : 'down'}`;
}

/* ---------- Telemetry bar (battery volts + radio RSSI) ---------- */
// Robots report charge in percent. When a robot does not report volts (battery_v),
// the pack voltage is estimated from the charge for a 3S Li-ion/LiPo pack and shown as "est.".
const PACK_CURVE = [[0, 9.9], [10, 10.5], [40, 11.1], [75, 12.0], [100, 12.6]];   // [percent, volts]
const VOLT_GREEN = 12.0, VOLT_RED = 11.1, VOLT_MIN = 9.9, VOLT_MAX = 12.6;
const RSSI_LABELS = ['No signal', 'Poor', 'Fair', 'Good', 'Excellent'];           // indexed by bars

function estimateVoltage(pct) {
  if (!Number.isFinite(pct)) return null;
  const p = Math.min(100, Math.max(0, pct));
  for (let i = 1; i < PACK_CURVE.length; i++) {
    const [p1, v1] = PACK_CURVE[i];
    if (p <= p1) {
      const [p0, v0] = PACK_CURVE[i - 1];
      return v0 + (v1 - v0) * (p - p0) / (p1 - p0);
    }
  }
  return PACK_CURVE[PACK_CURVE.length - 1][1];
}
// Green above 12 V, red below 11.1 V, amber in between.
function batteryTone(volts) {
  if (!Number.isFinite(volts)) return 'none';
  return volts > VOLT_GREEN ? 'ok' : volts < VOLT_RED ? 'bad' : 'warn';
}
function rssiBars(dbm) {
  if (!Number.isFinite(dbm)) return 0;
  return dbm >= -60 ? 4 : dbm >= -70 ? 3 : dbm >= -80 ? 2 : dbm >= -90 ? 1 : 0;
}

function renderBatteryTile(id, r) {
  const item = $(`tm-${id}`);
  if (!item) return;
  const pct = Number.isFinite(r.battery) ? r.battery : null;
  const measured = Number.isFinite(r.battery_v);
  const volts = measured ? r.battery_v : estimateVoltage(pct);
  const fill = pct ?? (volts == null ? 0 : Math.min(100, Math.max(0, (volts - VOLT_MIN) / (VOLT_MAX - VOLT_MIN) * 100)));
  const voltText = volts == null ? '\u2014' : `${num(volts, 1)} V${measured ? '' : ' est.'}`;
  setText(`tm-${id}-value`, pct == null ? voltText : `${voltText} \u00b7 ${num(pct, 0)} %`);
  $(`tm-${id}-bar`).style.width = `${fill}%`;
  item.dataset.tone = batteryTone(volts);
  item.classList.toggle('stale', !fresh());
}

function renderRssi() {
  const item = $('tm-rssi');
  if (!item) return;
  const dbm = (state.network || {}).last_rssi_dbm;
  const known = Number.isFinite(dbm);
  const bars = rssiBars(dbm);
  setText('tm-rssi-value', known ? `${num(dbm, 0)} dBm` : '\u2014');
  setText('tm-rssi-label', known ? RSSI_LABELS[bars] : 'Waiting');
  item.dataset.tone = !known ? 'none' : bars >= 3 ? 'ok' : bars === 2 ? 'warn' : 'bad';
  item.classList.toggle('stale', !fresh());
  $('tm-rssi-bars').querySelectorAll('i').forEach((el, i) => el.classList.toggle('on', i < bars));
}

function renderTelemetry() {
  renderBatteryTile('firebot', state.robots?.firebot || {});
  renderBatteryTile('executor', state.robots?.executor || {});
  renderRssi();
}

// "Turn right" is relative to how you arrive, so it is derived here from the
// previous beacon's guidance (the direction of arrival), not stored in the frame.
function turnText(m) {
  const prev = (state.memories || []).find(p => p.beacon_id === m.previous_beacon_id);
  const into = prev?.guidance?.bearing_deg, out = m.guidance?.bearing_deg;
  if (!Number.isFinite(into) || !Number.isFinite(out) || prev.next_beacon_id !== m.beacon_id) return '';
  const turn = ((out - into + 540) % 360) - 180;          // counter-clockwise positive
  if (Math.abs(turn) < 30) return 'straight on';
  if (Math.abs(turn) > 150) return 'turn back';
  return turn > 0 ? (turn > 100 ? 'sharp left' : 'turn left') : (turn < -100 ? 'sharp right' : 'turn right');
}

function guidanceText(m) {
  const g = m.guidance;
  if (!g) return '';
  const arrow = `<span class="arrow" style="transform:rotate(${(g.compass_deg || 0) - 90}deg)">\u279c</span>`;
  const turn = turnText(m);
  const place = (m.roles || []).find(r => ['CORRIDOR', 'JUNCTION', 'DEAD END'].includes(r));
  return `<div class="guidance">${arrow} ${turn ? `${turn} \u00b7 ` : ''}${num(g.range_m, 1)} m ${escapeHTML(g.compass)} to ${escapeHTML(g.to)}${place ? ` \u00b7 ${escapeHTML(place.toLowerCase())}` : ''}</div>`;
}

function memoryCard(m) {
  const info = eventInfo(m.event_type);
  // Use the same enhanced marker colors for memory cards
  const isResolved = resolved(m);
  const cardColor =
    m.event_type === 4 ? (isResolved ? '#5fd99a' : COLORS.fire) :
    m.event_type === 1 ? '#4da6ff' :
    m.event_type === 2 ? '#a855f7' :
    info.color;
  const roles = [...(m.roles || []), ...(m.destroyed ? ['DESTROYED'] : [])];
  const ttl = Math.max(1, m.ttl_sec || 1), lifeLeft = Math.max(0, 1 - (m.age_s || 0) / ttl);
  const lifeColor = m.freshness === 'FRESH' ? 'var(--ok)' : m.freshness === 'EXPIRED' ? 'var(--bad)' : 'var(--warn)';
  return `<article class="memory ${m.freshness === 'EXPIRED' ? 'expired' : ''} ${m.destroyed ? 'destroyed' : ''}" style="--accent:${cardColor}">
    <div class="mem-head"><svg class="ico"><use href="#${info.icon}"/></svg><strong>B${String(m.beacon_id).padStart(3, '0')}</strong>
      <span class="mem-name">${escapeHTML(info.name)}${m.event_type === 1 ? ` \u00b7 <span style="color:${cardColor};font-weight:700">${m.severity ? `P${m.severity}` : 'P1'}</span>` : ''}${isResolved && m.event_type === 4 ? ' \u00b7 <span style="color:#5fd99a;font-weight:700">EXTINGUISHED</span>' : ''}</span>
      <span class="fresh-tag f-${escapeHTML(m.freshness)}">${escapeHTML(m.freshness)}</span></div>
    <div class="mem-bars">
      <div><label><span>Lifetime left</span><span class="mono">${Math.floor(m.age_s || 0)} / ${ttl} s</span></label><div class="bar"><span style="width:${lifeLeft * 100}%;background:${lifeColor}"></span></div></div>
      <div><label><span>Confidence</span><span class="mono">${num(m.confidence * 100, 0)}%</span></label><div class="bar"><span style="width:${(m.confidence || 0) * 100}%;background:${cardColor}"></span></div></div>
    </div>
    ${roles.length ? `<div class="role-tags">${roles.map(r => `<span class="role-tag r-${escapeHTML(r.replace(' ', '-'))}">${escapeHTML(r)}</span>`).join('')}</div>` : ''}
    ${guidanceText(m)}
    <div class="mem-coords">${m.target_x != null ? `EVENT ${num(m.target_x)}, ${num(m.target_y)} \u00b7 ` : ''}BEACON ${num(m.x)}, ${num(m.y)}<br>
      GPS ${num(m.gps?.lat, 6)}, ${num(m.gps?.lon, 6)}<br>
      way out ${m.previous_beacon_id ? bid(m.previous_beacon_id) : 'entrance'} \u00b7 way in ${m.next_beacon_id ? bid(m.next_beacon_id) : 'end'} \u00b7 seq ${m.sequence ?? '\u2014'}${m.hops ? ` \u00b7 ${m.hops} hop${m.hops > 1 ? 's' : ''}` : ''}</div>
    ${m.executor_confirmed ? '<span class="heard"><svg class="ico"><use href="#i-check"/></svg>Heard by a rescue robot</span>' : ''}
  </article>`;
}

let lastMemHTML = '', lastTimelineHTML = '';
function render() {
  cacheMap();
  const w = state.robots?.writer || {}, e = state.robots?.executor || {}, d = state.demo_control || {};

  setText('connection', restarting ? 'Restarting \u00b7 reconnecting\u2026' : fresh() ? 'Gateway live' : connected ? 'Gateway stale' : 'Disconnected \u00b7 retrying\u2026');
  $('connection-dot').className = `led ${fresh() ? 'live' : connected ? '' : 'down'}`;
  const t = Math.floor(state.elapsed_s || 0);
  setText('elapsed', `T+${Math.floor(t / 60)}:${String(t % 60).padStart(2, '0')}`);
  $('map-empty').hidden = Boolean(state.map) || placing();
  const standalone = /standalone/i.test(state.network?.mode || '');
  setText('mode-badge', `${standalone ? 'Standalone sim' : d.navigation_mode === 'guided' ? 'Guided replay' : 'Autonomous'}${d.speed ? ` \u00b7 ${SPEEDS[d.speed] || d.speed}` : ''}`);
  $('mode-badge').title = standalone ? 'No ROS/Gazebo: grid robot motion; beacons, mesh, gateway and link use the project models' : '';
  renderEstop(d);
  if (!outcomeSelected && d.outcome && d.phase !== 'READY') { const r = document.querySelector(`input[name=outcome][value=${d.outcome}]`); if (r) r.checked = true; }
  if (!speedSelected && d.speed) { const r = document.querySelector(`input[name=speed][value=${d.speed}]`); if (r) r.checked = true; }
  if (!modeSelected && d.navigation_mode) { const r = document.querySelector(`input[name=mode][value=${d.navigation_mode}]`); if (r) r.checked = true; }

  renderRobot('writer', w);
  renderRobot('executor', e);
  renderRobot('firebot', state.robots?.firebot || {});
  renderNetwork();
  renderTelemetry();

  const live = (state.memories || []).filter(m => m.mission_id === 1 && m.freshness !== 'EXPIRED');
  const gasCount = live.filter(m => m.event_type === 2).length;
  const gasRequired = d.gas_hazards_required || 1;
  const victim = live.some(m => m.event_type === 1), gas = gasCount >= gasRequired, fire = live.some(m => m.event_type === 4);
  $('victim-ready').classList.toggle('ready', victim);
  $('gas-ready').classList.toggle('ready', gas);
  $('gas-ready').querySelector('span').textContent = `Gas ${gasCount}/${gasRequired}`;
  $('fire-ready').classList.toggle('ready', fire);

  setText('demo-title', PHASES[d.phase] || 'Connecting');
  $('demo-title').classList.toggle('error', d.phase === 'ERROR');
  setText('demo-message', uiMode === 'operations' && d.phase === 'READY' && !d.estop?.engaged
    ? 'Start exploration, then dispatch the fleet once the Writer is lost, stuck or home.'
    : d.message || 'Waiting for demo controls.');

  const mission = state.mission || {};
  const fleet = d.fleet || {};
  const missions = Object.values(state.missions || {});
  const done = missions.length && missions.every(m => m.status === 'MISSION COMPLETE');
  setText('mission-status', !missions.length ? 'Awaiting brief' : done ? 'MISSION COMPLETE'
    : missions.length === 1 ? (missions[0].status || 'Briefed') : `${missions.length} robots on mission`);
  setText('mission-robot', missions.length
    ? missions.map(m => `${ROBOT_NAMES[m.robot_id] || m.robot_id}${fleet[m.robot_id] ? ` (${fleet[m.robot_id].role})` : ''}`).join(' \u00b7 ')
    : 'Chosen by capability');
  setText('mission-target', missions.length
    ? missions.map(m => `${m.target_event || '\u2014'}: ${(m.status || '').toLowerCase()}`).join(' \u00b7 ')
    : 'Most urgent fire and victim memories');
  const latest = missions[missions.length - 1] || mission;
  setText('mission-seeded', latest.seeded_memories != null
    ? `${latest.seeded_memories} memories${latest.map_included ? ' + Writer map' : ' \u00b7 no map'}` : '\u2014');

  // Button availability: the same rules the command post enforces server-side.
  const busy = submitting || d.busy || d.automatic || !fresh() || restarting;
  for (const b of document.querySelectorAll('[data-action]')) {
    const a = b.dataset.action;
    let off = busy;
    if (a === 'cancel_auto') off = !d.automatic || submitting;
    if (d.estop?.engaged && ['full_demo', 'start', 'dispatch', 'return_home'].includes(a)) off = true;
    if (['start', 'full_demo'].includes(a) && HANDOVER.includes(w.state)) off = true;
    if (a === 'pause' && HANDOVER.includes(w.state)) off = true;
    if (a === 'fail_writer' && w.state === 'FAILED') off = true;
    if (a === 'stuck_writer' && ['FAILED', 'STUCK'].includes(w.state)) off = true;
    if (a === 'destroy_beacon' && !$('beacon-target').value) off = true;
    if (a === 'return_home' && ['FAILED', 'STUCK', 'HOME'].includes(w.state)) off = true;
    if (a === 'full_demo' && e.state !== 'READY') off = true;
    if (a === 'dispatch' && (!HANDOVER.includes(w.state) || !victim || !['READY', 'MISSION_FAILED'].includes(e.state))) off = true;
    b.disabled = off;
  }
  $('cancel-auto').hidden = !d.automatic;
  $('full-demo').querySelector('span').textContent = d.automatic ? 'Sequence running\u2026' : 'Run full demo';
  $('restart').disabled = submitting || restarting;

  let stage = HANDOVER.includes(w.state) ? 2 : ['ONLINE', 'RETURNING'].includes(w.state) ? 0 : -1;
  if (victim && gas && fire && !HANDOVER.includes(w.state)) stage = 1;
  const rescue = RESCUE.map(id => state.robots?.[id]?.state).filter(Boolean);
  if (rescue.some(s => s !== 'READY')) stage = 3;
  if (done) stage = 4;
  for (let i = 0; i < 5; i++) {
    const el = $(`stage-${i}`);
    el.classList.toggle('active', i === stage && stage !== 4);
    el.classList.toggle('done', i < stage || stage === 4);
    el.setAttribute('aria-current', i === stage ? 'step' : 'false');
  }
  $('progress-bar').style.width = `${stage < 0 ? 0 : ((stage + 1) / 5) * 100}%`;

  const select = $('beacon-target'), chosen = select.value;
  const options = (state.memories || []).filter(m => !m.destroyed).sort((a, b) => a.beacon_id - b.beacon_id)
    .map(m => `<option value="${m.beacon_id}">${bid(m.beacon_id)} \u00b7 ${escapeHTML((m.roles || []).join('/') || eventInfo(m.event_type).name)}</option>`).join('');
  const optionHTML = `<option value="">Choose a beacon\u2026</option>${options}`;
  if (select.dataset.html !== optionHTML) { select.innerHTML = optionHTML; select.dataset.html = optionHTML; select.value = chosen; }

  const memories = (state.memories || []).slice()
    .filter(m => memFilter === 'all' || (memFilter === 'events' ? m.event_type !== 0 : m.event_type === 0))
    .sort((a, b) => (b.event_type !== 0) - (a.event_type !== 0) || b.event_type - a.event_type || a.beacon_id - b.beacon_id);
  setText('memory-count', String((state.memories || []).length));
  const memHTML = memories.map(memoryCard).join('') ||
    `<p class="empty">${(state.memories || []).length ? 'No memories match this filter.' : 'No memories yet. Start exploration to discover the environment.'}</p>`;
  if (memHTML !== lastMemHTML) { $('mem').innerHTML = memHTML; lastMemHTML = memHTML; }

  const timelineHTML = (d.events || []).slice().reverse()
    .map(ev => `<li><time>${escapeHTML(ev.time)}</time>${escapeHTML(ev.message)}</li>`).join('') ||
    '<li><time>\u2014</time>Waiting for the first command.</li>';
  if (timelineHTML !== lastTimelineHTML) { $('timeline').innerHTML = timelineHTML; lastTimelineHTML = timelineHTML; }
}

/* ---------- Commands ---------- */
async function post(path, payload) {
  submitting = true; render();
  const notice = $('notice');
  try {
    const response = await fetch(path, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(payload) });
    const result = await response.json();
    if (!response.ok) throw new Error(result.detail || 'Command rejected');
    notice.textContent = result.message || 'Command sent. Waiting for gateway acknowledgement.';
    return true;
  } catch (error) {
    notice.textContent = error.message;
    return false;
  } finally {
    submitting = false; render();
    clearTimeout(post.timer);
    post.timer = setTimeout(() => { notice.textContent = ''; }, 8000);
  }
}

for (const b of document.querySelectorAll('[data-action]')) {
  b.addEventListener('click', () => {
    const payload = { action: b.dataset.action };
    if (payload.action === 'full_demo') payload.outcome = outcome();
    if (payload.action === 'destroy_beacon') payload.beacon_id = Number($('beacon-target').value);
    post('/api/demo', payload);
  });
}
$('beacon-target').addEventListener('change', render);

/* ---------- E-STOP ----------
   The command post has no direct line to any robot. The stop is sent through the
   gateway uplink and broadcast on the mine radio; only robots in radio reach hear
   it. It is latched: nothing moves again until the operator releases it, and even
   then nothing resumes by itself. The banner shows what the gateway confirmed.   */
let estopSending = false, directStopMs = null;
function renderEstop(d) {
  const e = d.estop || {}, btn = $('estop-btn'), banner = $('estop-banner');
  const engaged = Boolean(e.engaged);
  document.body.classList.toggle('estop-on', engaged);
  btn.classList.toggle('engaged', engaged);
  btn.querySelector('span').textContent = engaged ? 'RELEASE E-STOP' : 'E-STOP';
  btn.setAttribute('aria-label', engaged ? 'Release the emergency stop' : 'Emergency stop: halt all robots in radio reach');
  btn.disabled = estopSending || !connected;
  banner.hidden = !engaged && !e.report?.message?.startsWith('No gateway');
  if (banner.hidden) return;
  const r = e.report || {};
  let text;
  if (e.pending) text = `Sending through the satellite link and gateway… (attempt ${e.attempts || 1})`;
  else if (r.message) text = r.message;
  else text = 'Waiting for the gateway to confirm which robots heard it.';
  const out = (r.unreachable || []).map(id => ROBOT_NAMES[id] || id);
  setText('estop-title', engaged ? 'EMERGENCY STOP ENGAGED' : 'EMERGENCY STOP NOT CONFIRMED');
  const direct = engaged && directStopMs != null
    ? `Zero velocity sent directly to every robot (${num(directStopMs, 1)} ms) and streamed while engaged. ` : '';
  const named = text.replace(/\b(writer|executor|firebot)\b/g, id => ROBOT_NAMES[id] || id);
  setText('estop-text', `${direct}Latched stop: ${named}`);
  $('estop-warn').hidden = !out.length && r.success !== false;
  setText('estop-warn', out.length ? `Not reached: ${out.join(', ')}. These robots may still be moving.`
    : 'No confirmation from the gateway: robots may still be moving.');
}

function releaseWarning() {
  const r = state.demo_control?.estop?.report || {};
  const heard = new Set(r.reachable || []);
  const active = Object.entries(state.robots || {}).filter(([, v]) => v.state && v.state !== 'FAILED').map(([id]) => id);
  const unheard = active.filter(id => !heard.has(id)).map(id => ROBOT_NAMES[id] || id);
  let text = 'Release the emergency stop?\n\nRobots that heard the latched stop stay where they are; re-brief them or start a new demo.';
  if (unheard.length) text += `\n\nWARNING: ${unheard.join(', ')} did not confirm the latched stop and may resume their previous task as soon as the direct zero-velocity stream ends.`;
  return text;
}

async function sendEstop(engaged) {
  if (!engaged && !confirm(releaseWarning())) return;
  estopSending = true; render();
  const notice = $('notice');
  try {
    const res = await fetch('/api/estop', {
      method: 'POST', headers: { 'Content-Type': 'application/json' }, keepalive: true,
      body: JSON.stringify({ engaged, reason: 'Operator emergency stop' }),
    });
    const data = await res.json();
    if (res.ok && engaged) directStopMs = data.direct_stop_ms ?? null;
    notice.textContent = res.ok ? data.message : `E-STOP ${engaged ? '' : 'release '}failed: ${data.detail || res.status}`;
  } catch (err) {
    notice.textContent = `E-STOP request failed: ${err.message}. The command post may be unreachable.`;
  } finally {
    estopSending = false; render();
  }
}
$('estop-btn').addEventListener('click', () => sendEstop(!(state.demo_control?.estop?.engaged)));
$('estop-release').addEventListener('click', () => sendEstop(false));

/* ---------- Harness fault injection ---------- */
$('link-cut').addEventListener('click', () => post('/api/harness/link', { up: false, restore_after_s: 20 }));
$('link-restore').addEventListener('click', () => post('/api/harness/link', { up: true }));
if (!document.querySelector('input[name=outcome]:checked')) document.querySelector('input[name=outcome]').checked = true;
$('restart').addEventListener('click', async () => {
  const speed = document.querySelector('input[name=speed]:checked')?.value || 'normal';
  const mode = document.querySelector('input[name=mode]:checked')?.value || 'autonomous';
  const events = scenario?.events.map(({ id, x, y }) => ({ id, x, y }));
  if (await post('/api/demo/restart', { mode, speed, ...(events ? { events } : {}) })) {
    $('placement-type').value = '';
    showPlacement();
    restarting = true; occupancy = null; mapKey = ''; view = null; render();
  }
});
for (const r of document.querySelectorAll('input[name=speed]')) r.addEventListener('change', () => { speedSelected = true; });
for (const r of document.querySelectorAll('input[name=outcome]')) r.addEventListener('change', () => { outcomeSelected = true; });
for (const r of document.querySelectorAll('input[name=mode]')) r.addEventListener('change', () => { modeSelected = true; });

/* ---------- Layer + filter toggles ---------- */
for (const b of document.querySelectorAll('[data-layer]')) {
  b.addEventListener('click', () => {
    layers[b.dataset.layer] = !layers[b.dataset.layer];
    b.setAttribute('aria-pressed', String(layers[b.dataset.layer]));
  });
}
for (const b of document.querySelectorAll('[data-filter]')) {
  b.addEventListener('click', () => {
    memFilter = b.dataset.filter;
    for (const o of document.querySelectorAll('[data-filter]')) o.setAttribute('aria-pressed', String(o === b));
    render();
  });
}

/* ---------- Mission report ----------
   The four mission report items: mission duration, beacons detected vs.
   resolved, hazard avoidance verification, confirmation that all robots
   safely returned to the entrance. A printable evidence summary built ONLY from the telemetry the command post
   received. Nothing is asserted that the data does not show: hazard clearance is
   measured from the robots' reported trails, returns come from the robots'
   own at_entrance / return_failed reports, and the jury verdict is left blank. */
const HAZARD_LABEL = { 2: 'Gas hazard', 3: 'Blocked path', 4: 'Fire' };

function trailClearance(robot, x, y) {
  const pts = [...(robot.history || [])];
  if (Number.isFinite(robot.x)) pts.push([robot.x, robot.y]);
  let best = Infinity;
  for (let i = 0; i < pts.length; i++) {
    const a = pts[i], b = pts[i + 1] || a;        // distance to each trail segment
    const dx = b[0] - a[0], dy = b[1] - a[1], len = dx * dx + dy * dy;
    const t = len ? Math.max(0, Math.min(1, ((x - a[0]) * dx + (y - a[1]) * dy) / len)) : 0;
    best = Math.min(best, Math.hypot(a[0] + t * dx - x, a[1] + t * dy - y));
  }
  return pts.length ? best : null;
}

function hazardAudit() {
  const rows = [];
  for (const m of (state.memories || []).filter(m => [2, 3, 4].includes(m.event_type))) {
    const keepout = KEEPOUT_M[m.event_type];
    // A fire is a hazard to the rescue robot; the fire robot is meant to approach it (from outside its keep-out).
    for (const id of RESCUE) {
      const r = state.robots?.[id];
      if (!r) continue;
      if (m.event_type === 4 && id === 'executor' && resolved(m)) continue;   // fire already out when it went in
      const d = trailClearance(r, tx(m), ty(m));
      rows.push({ m, id, keepout, d, ok: d == null ? null : d >= keepout - 0.05 });
    }
  }
  return rows;
}

function returnStatus(id, r) {
  if (!r || !r.state) return { badge: '<span class="badge badge-info">NO TELEMETRY</span>', ok: null };
  if (id === 'writer') {
    if (r.state === 'FAILED') return { badge: '<span class="badge badge-warn">LOST (destroyed) — beacons persisted</span>', ok: null };
    if (r.state === 'STUCK') return { badge: '<span class="badge badge-warn">IMMOBILISED — still relaying</span>', ok: null };
  }
  if (r.at_entrance) return { badge: '<span class="badge badge-pass">AT ENTRANCE (robot-reported)</span>', ok: true };
  if (r.return_failed) return { badge: '<span class="badge badge-bad">COULD NOT GET BACK</span>', ok: false };
  return { badge: '<span class="badge badge-info">NOT AT ENTRANCE</span>', ok: false };
}

function buildMissionReportHTML() {
  const d = state.demo_control || {};
  const robots = state.robots || {};
  const allMem = state.memories || [];
  const events = allMem.filter(m => m.event_type !== 0);
  const objectives = events.filter(m => m.event_type === 1 || m.event_type === 4);   // gas and blocked paths are avoided, not resolved
  const done = objectives.filter(resolved);
  const fires = objectives.filter(m => m.event_type === 4), victims = objectives.filter(m => m.event_type === 1);
  const audit = hazardAudit();
  const breaches = audit.filter(a => a.ok === false), measured = audit.filter(a => a.ok !== null);
  const rescueReturns = RESCUE.filter(id => robots[id]?.state && robots[id].state !== 'READY').map(id => returnStatus(id, robots[id]));
  const returned = rescueReturns.filter(r => r.ok).length;
  const elapsedSec = Math.floor(state.elapsed_s || 0);
  const durationStr = `${Math.floor(elapsedSec / 60)} min ${String(elapsedSec % 60).padStart(2, '0')} s`;
  const stale = !fresh();
  const simulated = /standalone/i.test(state.network?.mode || '') || Object.values(robots).some(r => r.simulated);
  const verdict = (ok, text) => ok === true ? `<span class="badge badge-pass">${text}</span>` : ok === false ? `<span class="badge badge-bad">${text}</span>` : `<span class="badge badge-info">${text}</span>`;
  const kindName = m => ({ 1: 'Victim', 2: 'Gas hazard', 3: 'Blocked path', 4: 'Fire' })[m.event_type] || 'Event';

  const eventRows = events.map(m => {
    const status = resolved(m) ? `<span class="badge badge-pass">RESOLVED (${m.event_type === 4 ? 'extinguished' : 'assisted'})</span>`
      : [2, 3].includes(m.event_type) ? `<span class="badge badge-gas">AVOIDED (${KEEPOUT_M[m.event_type]} m keep-out)</span>`
      : '<span class="badge badge-active">UNRESOLVED</span>';
    return `<tr>
      <td class="mono font-bold">${bid(m.beacon_id)}</td><td>${kindName(m)}${m.severity ? ` · sev ${m.severity}` : ''}</td>
      <td class="mono">(${num(m.x)}, ${num(m.y)})</td><td class="mono">(${num(tx(m))}, ${num(ty(m))})</td>
      <td class="mono">${m.gps ? `${num(m.gps.lat, 5)}, ${num(m.gps.lon, 5)}` : '—'}</td>
      <td class="mono">${m.guidance ? `${num(m.guidance.range_m, 1)} m ${escapeHTML(m.guidance.compass)}` : '—'}</td>
      <td>${num((m.confidence || 0) * 100, 0)}%</td><td>${escapeHTML(m.freshness || '')}${m.destroyed ? ' · beacon destroyed' : ''}</td><td>${status}</td></tr>`;
  }).join('') || '<tr><td colspan="9" style="text-align:center;padding:16px;color:#64748b;">No event memories recorded yet.</td></tr>';

  const auditRows = audit.map(a => `<tr>
      <td class="mono font-bold">${bid(a.m.beacon_id)}</td><td>${HAZARD_LABEL[a.m.event_type]}</td>
      <td>${escapeHTML(ROBOT_NAMES[a.id])}</td><td class="mono">${a.keepout.toFixed(1)} m</td>
      <td class="mono">${a.d == null ? '—' : `${num(a.d, 2)} m`}</td>
      <td>${a.ok == null ? verdict(null, 'NO TRAIL DATA') : a.ok ? verdict(true, 'CLEAR') : verdict(false, 'INSIDE KEEP-OUT')}</td></tr>`).join('')
    || '<tr><td colspan="6" style="text-align:center;padding:16px;color:#64748b;">No hazards recorded.</td></tr>';

  const robotRow = (id, role) => {
    const r = robots[id] || {}, rs = returnStatus(id, r);
    return `<tr><td><strong>${escapeHTML(ROBOT_NAMES[id])}</strong></td><td>${role}</td>
      <td class="mono font-bold">${escapeHTML(r.state || '—')}</td>
      <td class="mono">${Number.isFinite(r.x) ? `(${num(r.x)}, ${num(r.y)})` : '—'}</td>
      <td class="mono">${Number.isFinite(r.battery) ? `${num(r.battery, 0)} %` : '—'}</td><td>${rs.badge}</td></tr>`;
  };

  return `<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <title>LivingMap — Mission Report</title>
  <style>
    * { box-sizing: border-box; margin: 0; padding: 0; }
    body {
      font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Helvetica, Arial, sans-serif;
      color: #0f172a; background: #f8fafc; padding: 24px; line-height: 1.5; font-size: 13px;
    }
    @media print {
      body { background: #fff; padding: 0; }
      .no-print { display: none !important; }
      @page { margin: 12mm 15mm; size: A4 portrait; }
      .page-break { page-break-before: always; }
      .section-card { break-inside: avoid; }
    }
    .report-wrap {
      max-width: 920px; margin: 0 auto; background: #fff;
      border-radius: 8px; box-shadow: 0 4px 24px rgba(0,0,0,.08); padding: 36px 42px;
    }
    @media print {
      .report-wrap { box-shadow: none; border-radius: 0; padding: 0; max-width: 100%; }
    }
    .no-print-bar {
      display: flex; justify-content: space-between; align-items: center;
      padding: 12px 18px; margin-bottom: 24px; background: #0f172a; color: #fff;
      border-radius: 6px; box-shadow: 0 2px 10px rgba(0,0,0,.15);
    }
    .no-print-bar .title { font-weight: 700; font-size: 14px; display: flex; align-items: center; gap: 8px; }
    .no-print-bar .btns { display: flex; gap: 10px; }
    .report-btn {
      padding: 7px 16px; border-radius: 4px; font-weight: 600; font-size: 12px;
      cursor: pointer; border: none; transition: opacity .15s;
    }
    .report-btn-print { background: #0284c7; color: #fff; }
    .report-btn-close { background: #334155; color: #fff; }
    .report-btn:hover { opacity: .9; }

    .header {
      display: flex; justify-content: space-between; align-items: flex-start;
      border-bottom: 2px solid #0f172a; padding-bottom: 18px; margin-bottom: 22px;
    }
    .brand-title { font-size: 20px; font-weight: 800; color: #0f172a; letter-spacing: -.02em; }
    .brand-subtitle { font-size: 12px; font-weight: 600; color: #475569; text-transform: uppercase; letter-spacing: .06em; margin-top: 2px; }
    .doc-meta { text-align: right; font-size: 11px; color: #64748b; line-height: 1.4; }
    .doc-badge {
      display: inline-block; padding: 3px 8px; border-radius: 4px;
      background: #0f172a; color: #38bdf8; font-weight: 700; font-size: 10px;
      letter-spacing: .08em; text-transform: uppercase; margin-bottom: 4px;
    }

    .kpi-grid { display: grid; grid-template-columns: repeat(4, 1fr); gap: 12px; margin-bottom: 24px; }
    .kpi-card { background: #f8fafc; border: 1px solid #e2e8f0; border-radius: 6px; padding: 14px 10px; text-align: center; }
    .kpi-value { font-size: 21px; font-weight: 800; color: #0f172a; font-family: ui-monospace, SFMono-Regular, monospace; }
    .kpi-label { font-size: 10px; font-weight: 700; text-transform: uppercase; color: #64748b; margin-top: 4px; letter-spacing: .05em; }
    .kpi-note { font-size: 11px; font-weight: 700; margin-top: 4px; }

    .section-card {
      margin-top: 20px; border: 1px solid #e2e8f0; border-radius: 6px;
      padding: 16px 20px; background: #fff;
    }
    .section-title {
      font-size: 14px; font-weight: 700; color: #0f172a;
      border-bottom: 1.5px solid #e2e8f0; padding-bottom: 8px; margin-bottom: 12px;
      display: flex; justify-content: space-between; align-items: center;
    }
    .section-num {
      display: inline-flex; align-items: center; justify-content: center;
      width: 20px; height: 20px; border-radius: 50%; background: #0f172a; color: #fff;
      font-size: 11px; font-weight: 700; margin-right: 8px;
    }
    .section-badge {
      font-size: 10px; padding: 2px 7px; border-radius: 4px; font-weight: 700;
      background: #dcfce7; color: #15803d; letter-spacing: .04em;
    }

    table.report-table { width: 100%; border-collapse: collapse; margin-top: 8px; font-size: 12px; }
    table.report-table th, table.report-table td { padding: 7px 10px; text-align: left; border-bottom: 1px solid #e2e8f0; }
    table.report-table th { background: #f1f5f9; color: #475569; font-weight: 600; font-size: 11px; text-transform: uppercase; letter-spacing: .03em; }
    table.report-table tr:nth-child(even) td { background: #fafbfc; }

    .mono { font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace; }
    .font-bold { font-weight: 700; }

    .badge { display: inline-block; padding: 2px 6px; border-radius: 4px; font-size: 10px; font-weight: 700; }
    .badge-pass { background: #dcfce7; color: #15803d; }
    .badge-warn { background: #fef3c7; color: #b45309; }
    .badge-gas { background: #f3e8ff; color: #7e22ce; }
    .badge-active { background: #ffedd5; color: #c2410c; }
    .badge-info { background: #e0f2fe; color: #0369a1; }
    .badge-bad { background: #fee2e2; color: #b91c1c; }
    .note { font-size: 11.5px; color: #475569; margin-top: 8px; }

    .audit-list { list-style: none; display: grid; gap: 8px; margin-top: 10px; font-size: 12px; }
    .audit-item {
      display: flex; align-items: flex-start; gap: 10px;
      padding: 10px 14px; background: #f8fafc; border: 1px solid #e2e8f0; border-radius: 5px;
    }
    .audit-icon { font-size: 15px; line-height: 1; flex: none; }
    .audit-body { flex: 1; }
    .audit-title { font-weight: 700; color: #0f172a; }
    .audit-desc { color: #475569; font-size: 11.5px; margin-top: 2px; }
    .audit-pass { color: #15803d; font-weight: 700; margin-left: auto; font-size: 11px; white-space: nowrap; }

    .jury-box {
      margin-top: 24px; border: 1.5px dashed #94a3b8; border-radius: 6px;
      padding: 18px 22px; background: #f8fafc; break-inside: avoid;
    }
    .jury-head { font-size: 13px; font-weight: 700; color: #0f172a; text-transform: uppercase; letter-spacing: .05em; }
    .jury-grid { display: grid; grid-template-columns: repeat(3, 1fr); gap: 20px; margin-top: 16px; }
    .jury-col { display: flex; flex-direction: column; }
    .jury-label { font-size: 11px; font-weight: 600; color: #64748b; }
    .jury-line { border-bottom: 1.5px solid #94a3b8; height: 32px; margin-top: 4px; }
    .jury-verdict {
      display: flex; align-items: center; gap: 18px; margin-top: 16px;
      padding-top: 12px; border-top: 1px solid #e2e8f0; font-size: 12px; font-weight: 600;
    }
    .check-box {
      display: inline-flex; align-items: center; justify-content: center;
      width: 16px; height: 16px; border: 1.5px solid #0f172a; border-radius: 3px; margin-right: 6px;
    }
    .check-box.checked::after { content: "\u2713"; font-weight: 800; font-size: 12px; color: #15803d; }
  </style>
</head>
<body>
  <div class="report-wrap">
    <div class="no-print-bar no-print">
      <div class="title"><span>LivingMap mission report</span></div>
      <div class="btns">
        <button class="report-btn report-btn-print" onclick="window.print()">Print / Save as PDF</button>
        <button class="report-btn report-btn-close" onclick="window.close()">Close</button>
      </div>
    </div>

    <div class="header">
      <div>
        <div class="brand-title">LivingMap · Mission Evidence Report</div>
        <div class="brand-subtitle">Generated at the command post from gateway telemetry</div>
      </div>
      <div class="doc-meta">
        <div class="doc-badge">${simulated ? 'Standalone simulation' : 'Gazebo simulation run'}</div>
        <div>Generated: <span class="mono">${new Date().toLocaleString()}</span></div>
        <div>Mode: <strong>${escapeHTML(d.navigation_mode || '—')}</strong> · Speed: <strong>${escapeHTML(d.speed || '—')}</strong> · Writer outcome: <strong>${escapeHTML(d.outcome || '—')}</strong></div>
      </div>
    </div>
    ${stale ? '<p class="note" style="color:#b45309;font-weight:700;">Warning: gateway telemetry was stale when this report was generated; figures reflect the last snapshot received.</p>' : ''}

    <div class="kpi-grid">
      <div class="kpi-card"><div class="kpi-value">${durationStr}</div><div class="kpi-label">Mission Duration</div><div class="kpi-note">gateway clock</div></div>
      <div class="kpi-card"><div class="kpi-value">${done.length} / ${objectives.length}</div><div class="kpi-label">Fires &amp; victims resolved</div>
        <div class="kpi-note">${fires.filter(resolved).length}/${fires.length} fires · ${victims.filter(resolved).length}/${victims.length} victims</div></div>
      <div class="kpi-card"><div class="kpi-value">${breaches.length}</div><div class="kpi-label">Keep-out entries observed</div>
        <div class="kpi-note">${measured.length} robot/hazard pairs measured</div></div>
      <div class="kpi-card"><div class="kpi-value">${returned} / ${rescueReturns.length}</div><div class="kpi-label">Dispatched robots back at entrance</div>
        <div class="kpi-note">as reported by each robot</div></div>
    </div>

    <div class="section-card">
      <div class="section-title"><div><span class="section-num">1</span>Mission Duration &amp; Sequence</div></div>
      <table class="report-table"><tbody>
        <tr><td style="width:24%;font-weight:600;">Elapsed (gateway)</td><td class="mono font-bold">${durationStr}</td>
            <td style="width:24%;font-weight:600;">Final command-post phase</td><td><strong>${escapeHTML(PHASES[d.phase] || d.phase || '—')}</strong></td></tr>
        <tr><td style="font-weight:600;">Phase message</td><td colspan="3">${escapeHTML(d.message || '—')}</td></tr>
        <tr><td style="font-weight:600;">Verified fleet tracker</td><td colspan="3">${escapeHTML(d.verified_fleet?.phase || '—')} · ${escapeHTML(d.verified_fleet?.message || '')}</td></tr>
        <tr><td style="font-weight:600;">Emergency stop</td><td colspan="3">${d.estop?.engaged ? 'ENGAGED' : 'not engaged'}${d.estop?.report?.message ? ` · ${escapeHTML(d.estop.report.message)}` : ''}</td></tr>
      </tbody></table>
    </div>

    <div class="section-card">
      <div class="section-title"><div><span class="section-num">2</span>Beacons Detected vs. Resolved</div><span class="section-badge">${done.length}/${objectives.length} OBJECTIVES RESOLVED</span></div>
      <p class="note">${allMem.length} beacon memories reached the gateway (${events.length} event, ${allMem.length - events.length} navigation). Only fires and victims can be resolved; gas and blocked paths are kept out of every route.</p>
      <table class="report-table">
        <thead><tr><th>Beacon</th><th>Event</th><th>Beacon at</th><th>Event at</th><th>GPS (event)</th><th>Guidance</th><th>Conf.</th><th>Freshness</th><th>Status</th></tr></thead>
        <tbody>${eventRows}</tbody>
      </table>
    </div>

    <div class="section-card">
      <div class="section-title"><div><span class="section-num">3</span>Hazard Avoidance Verification</div>
        <span class="section-badge" style="${breaches.length ? 'background:#fee2e2;color:#b91c1c' : measured.length ? '' : 'background:#e0f2fe;color:#0369a1'}">${breaches.length ? `${breaches.length} KEEP-OUT ENTR${breaches.length > 1 ? 'IES' : 'Y'}` : measured.length ? 'NO ENTRY OBSERVED' : 'NO DATA'}</span></div>
      <p class="note">Closest approach of each rescue robot's reported trail to each recorded hazard, against the keep-out radius the robot stamps into its planning map. Trails are bounded histories sampled from telemetry, so this is evidence from what was received, not a proof. The fire robot is expected to stop about 2.45 m from the fire.</p>
      <table class="report-table">
        <thead><tr><th>Beacon</th><th>Hazard</th><th>Robot</th><th>Keep-out</th><th>Closest approach</th><th>Result</th></tr></thead>
        <tbody>${auditRows}</tbody>
      </table>
    </div>

    <div class="section-card">
      <div class="section-title"><div><span class="section-num">4</span>Confirmation that All Robots Safely Returned to Entrance</div>
        <span class="section-badge" style="${returned === rescueReturns.length && rescueReturns.length ? '' : 'background:#fef3c7;color:#b45309'}">${rescueReturns.length ? `${returned}/${rescueReturns.length} CONFIRMED` : 'NO ROBOT DISPATCHED'}</span></div>
      <p class="note">Return status is each robot's own report (at_entrance / return_failed), relayed through the mesh and gateway.</p>
      <table class="report-table">
        <thead><tr><th>Robot</th><th>Role</th><th>Last state</th><th>Last position (map)</th><th>Battery</th><th>Entrance</th></tr></thead>
        <tbody>${robotRow('writer', 'Explores, records events, drops beacons')}${robotRow('firebot', 'Extinguishes fires')}${robotRow('executor', 'Reaches and assists victims')}</tbody>
      </table>
    </div>

    <div class="jury-box">
      <div class="jury-head">Evaluator sign-off</div>
      <div class="jury-grid">
        <div class="jury-col"><span class="jury-label">Evaluator</span><div class="jury-line"></div></div>
        <div class="jury-col"><span class="jury-label">Signature</span><div class="jury-line"></div></div>
        <div class="jury-col"><span class="jury-label">Date</span><div class="jury-line"></div></div>
      </div>
      <div class="jury-verdict">
        <span>Assessment:</span>
        <span><span class="check-box"></span>Objectives met</span>
        <span><span class="check-box"></span>Partially met</span>
        <span><span class="check-box"></span>Retest required</span>
      </div>
    </div>
  </div>
</body>
</html>`;
}

function openMissionReport() {
  const html = buildMissionReportHTML();

  // Try opening in a new dedicated print window
  let printWin = null;
  try {
    printWin = window.open('', '_blank');
  } catch (err) {
    console.warn('Popup blocked or error:', err);
  }

  if (printWin && !printWin.closed) {
    printWin.document.open();
    printWin.document.write(html);
    printWin.document.close();
    printWin.focus();
    // Trigger browser print preview automatically
    setTimeout(() => {
      try {
        printWin.print();
      } catch (err) {
        console.warn('Print preview trigger failed:', err);
      }
    }, 300);
    return;
  }

  // Fallback: If popup blocker blocked the new window, show modal in current document
  let modal = $('jury-report-modal');
  if (!modal) {
    modal = document.createElement('div');
    modal.id = 'jury-report-modal';
    document.body.appendChild(modal);
  }
  modal.innerHTML = `
    <div class="modal-content">
      <div class="no-print" style="display:flex;justify-content:flex-end;gap:10px;margin-bottom:16px;">
        <button id="modal-print-btn" class="btn btn-primary" style="width:auto;padding:8px 16px;">\uD83D\uDDA8\uFE0F Print / Save PDF</button>
        <button id="modal-close-btn" class="btn" style="width:auto;padding:8px 16px;">\u2715 Close</button>
      </div>
      ${html}
    </div>
  `;
  modal.classList.add('open');
  document.body.classList.add('printing-report');

  const closeBtn = $('modal-close-btn');
  if (closeBtn) {
    closeBtn.onclick = () => {
      modal.classList.remove('open');
      document.body.classList.remove('printing-report');
    };
  }
  const printBtn = $('modal-print-btn');
  if (printBtn) {
    printBtn.onclick = () => window.print();
  }

  setTimeout(() => {
    window.print();
  }, 250);
}

(function wireReportBtn() {
  window.buildMissionReportHTML = buildMissionReportHTML;
  window.openMissionReport = openMissionReport;

  const attach = (btn) => {
    if (!btn || btn.dataset.reportWired) return;
    btn.dataset.reportWired = 'true';
    btn.addEventListener('click', (e) => {
      e.preventDefault();
      openMissionReport();
    });
  };

  attach($('btn-report'));
  document.querySelectorAll('[data-action="report"], .btn-report, #btn-report').forEach(attach);
}());

/* ---------- UI mode ---------- */
let uiMode = 'demo';
fetch('/api/config').then(r => r.ok ? r.json() : {}).then(cfg => {
  uiMode = cfg.ui_mode === 'operations' ? 'operations' : 'demo';
  document.body.classList.toggle('ops', uiMode === 'operations');
  render();
}).catch(() => {});

/* ---------- WebSocket connection ---------- */
function connect() {
  const ws = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`);
  ws.onopen = () => { connected = true; };
  ws.onmessage = event => { state = JSON.parse(event.data); connected = true; restarting = false; render(); };
  ws.onerror = () => ws.close();
  ws.onclose = () => { connected = false; render(); setTimeout(connect, 1000); };
}

view = contentBounds();
setInterval(render, 1000);
requestAnimationFrame(draw);
connect();
