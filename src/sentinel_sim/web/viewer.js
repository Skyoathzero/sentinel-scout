const POLL_MS = 50, GLIDE_MS = 90, WORLD_POLL_MS = 2000, DRIVE_SEND_MS = 100, GAIN_SEND_MS = 150;
const TRAIL_STEP_M = 0.02, TRAIL_LIMIT = 6000, MARGIN_M = 0.25;
const WALL_HEIGHT_M = 0.24, WALL_PIECE_M = 0.175, SCAN_HEIGHT_M = 0.117;
const CAMERA_ELEVATION = 0.92, CAMERA_AZIMUTH = -0.5, CAMERA_SWAY = 0.16, CAMERA_SWAY_SECONDS = 52;
const LOG_LINES = 8, DRIVE_LINEAR_M_S = 0.15, DRIVE_ANGULAR_RAD_S = 1.0, LARGEST_SEED = 999999;
const OPERATOR_STOP = 'stopped by the operator';
const KEY_ALIASES = { arrowup: 'w', arrowdown: 's', arrowleft: 'a', arrowright: 'd' };

const token = name => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
const COLOUR = {
  ink: token('--ink'), soft: token('--ink-soft'), rule: token('--rule'), sheet: token('--sheet'), deep: token('--sheet-deep'),
  computed: token('--computed'), hardware: token('--hardware'), lidar: token('--lidar'), fault: token('--fault'),
};
const FIGURE_FACE = token('--face-figures');
const el = id => document.getElementById(id);
const ratio = () => window.devicePixelRatio || 1;
const stillCamera = window.matchMedia('(prefers-reduced-motion: reduce)').matches;

let world = null, worldText = null, state = null, reachable = false;
let mapImage = null, mapMeta = null, mapVersion = 0, costImage = null, costMeta = null, costVersion = 0;
let trail = [], treadPhase = [0, 0], lastFrame = performance.now(), wallPieces = null;
let truePose = null, estimatedPose = null;
let serialLines = [], serialSeen = 0, heldKeys = new Set(), driveWasActive = false, gainTouchedAt = 0, seedTouched = false;

function fit(canvas) {
  const box = canvas.getBoundingClientRect();
  const width = Math.max(1, Math.round(box.width * ratio())), height = Math.max(1, Math.round(box.height * ratio()));
  if (canvas.width !== width || canvas.height !== height) { canvas.width = width; canvas.height = height; }
  return canvas.getContext('2d');
}

function rgb(hex) { return [parseInt(hex.slice(1, 3), 16), parseInt(hex.slice(3, 5), 16), parseInt(hex.slice(5, 7), 16)]; }
function tint(hex, alpha) { const [r, g, b] = rgb(hex); return `rgba(${r}, ${g}, ${b}, ${alpha})`; }

function glideTo(glide, pose, now) {
  if (!glide) return { from: pose, to: pose, at: now };
  return { from: shownPose(glide, now), to: pose, at: now };
}

function shownPose(glide, now) {
  const share = Math.max(0, Math.min(1, (now - glide.at) / GLIDE_MS)), [fx, fy, fyaw] = glide.from, [tx, ty, tyaw] = glide.to;
  const turn = Math.atan2(Math.sin(tyaw - fyaw), Math.cos(tyaw - fyaw));
  return [fx + (tx - fx) * share, fy + (ty - fy) * share, fyaw + turn * share];
}

function bounds() {
  let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
  for (const [x1, y1, x2, y2] of world.walls) {
    minX = Math.min(minX, x1, x2); maxX = Math.max(maxX, x1, x2);
    minY = Math.min(minY, y1, y2); maxY = Math.max(maxY, y1, y2);
  }
  return { minX, minY, maxX, maxY };
}

function flatProjector(canvas) {
  const b = bounds(), spanX = b.maxX - b.minX + 2 * MARGIN_M, spanY = b.maxY - b.minY + 2 * MARGIN_M;
  const keysHeight = 50 * ratio(), scale = Math.min(canvas.width / spanX, (canvas.height - keysHeight) / spanY);
  const offsetX = (canvas.width - scale * spanX) / 2, offsetY = (canvas.height - keysHeight - scale * spanY) / 2;
  return { scale, x: wx => offsetX + (wx - b.minX + MARGIN_M) * scale, y: wy => canvas.height - keysHeight - offsetY - (wy - b.minY + MARGIN_M) * scale };
}

function camera(canvas, seconds) {
  const b = bounds(), centreX = (b.minX + b.maxX) / 2, centreY = (b.minY + b.maxY) / 2;
  const azimuth = CAMERA_AZIMUTH + (stillCamera ? 0 : CAMERA_SWAY * Math.sin(seconds * 2 * Math.PI / CAMERA_SWAY_SECONDS));
  const cosA = Math.cos(azimuth), sinA = Math.sin(azimuth), sinE = Math.sin(CAMERA_ELEVATION), cosE = Math.cos(CAMERA_ELEVATION);
  const turn = (x, y) => [(x - centreX) * cosA + (y - centreY) * sinA, -(x - centreX) * sinA + (y - centreY) * cosA];
  let left = Infinity, right = -Infinity, top = Infinity, bottom = -Infinity;
  for (const [x, y] of [[b.minX, b.minY], [b.maxX, b.minY], [b.maxX, b.maxY], [b.minX, b.maxY]]) for (const z of [0, WALL_HEIGHT_M]) {
    const [xr, yr] = turn(x, y), sy = -(yr * sinE + z * cosE);
    left = Math.min(left, xr); right = Math.max(right, xr); top = Math.min(top, sy); bottom = Math.max(bottom, sy);
  }
  const pad = 22 * ratio(), keysHeight = 26 * ratio();
  const scale = Math.min((canvas.width - 2 * pad) / (right - left), (canvas.height - 2 * pad - keysHeight) / (bottom - top));
  const originX = canvas.width / 2 - scale * (left + right) / 2, originY = (canvas.height - keysHeight) / 2 - scale * (top + bottom) / 2;
  return { scale, depth: (x, y) => turn(x, y)[1],
    point: (x, y, z) => { const [xr, yr] = turn(x, y); return [originX + xr * scale, originY - (yr * sinE + z * cosE) * scale]; } };
}

function polygon(ctx, points, fill, stroke, width) {
  ctx.beginPath(); points.forEach(([x, y], index) => index ? ctx.lineTo(x, y) : ctx.moveTo(x, y)); ctx.closePath();
  if (fill) { ctx.fillStyle = fill; ctx.fill(); }
  if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = width || 1; ctx.stroke(); }
}

function splitWalls() {
  wallPieces = [];
  for (const [x1, y1, x2, y2] of world.walls) {
    const pieces = Math.max(1, Math.round(Math.hypot(x2 - x1, y2 - y1) / WALL_PIECE_M));
    for (let piece = 0; piece < pieces; piece++) {
      const a = piece / pieces, b = (piece + 1) / pieces;
      wallPieces.push([x1 + (x2 - x1) * a, y1 + (y2 - y1) * a, x1 + (x2 - x1) * b, y1 + (y2 - y1) * b, y1 === y2]);
    }
  }
}

function drawBox(ctx, cam, centre, yaw, forward, sideways, length, width, z0, z1, side, top) {
  const cosY = Math.cos(yaw), sinY = Math.sin(yaw), corners = [];
  for (const [dx, dy] of [[1, 1], [1, -1], [-1, -1], [-1, 1]]) {
    const lx = forward + dx * length / 2, ly = sideways + dy * width / 2;
    corners.push([centre[0] + lx * cosY - ly * sinY, centre[1] + lx * sinY + ly * cosY]);
  }
  const faces = corners.map((corner, index) => {
    const next = corners[(index + 1) % 4];
    return { depth: cam.depth((corner[0] + next[0]) / 2, (corner[1] + next[1]) / 2),
      points: [cam.point(corner[0], corner[1], z0), cam.point(next[0], next[1], z0), cam.point(next[0], next[1], z1), cam.point(corner[0], corner[1], z1)] };
  }).sort((a, b) => b.depth - a.depth);
  for (const face of faces) polygon(ctx, face.points, side, tint(COLOUR.ink, 0.5), 1);
  polygon(ctx, corners.map(corner => cam.point(corner[0], corner[1], z1)), top, tint(COLOUR.ink, 0.5), 1);
}

function drawRobot3d(ctx, cam, pose, blocked) {
  const chassis = world.chassis, centre = [pose[0], pose[1]], yaw = pose[2], body = blocked ? COLOUR.fault : COLOUR.hardware;
  const wheels = [];
  for (const front of [1, -1]) for (const left of [1, -1]) {
    const fx = front * chassis.wheelbase_m / 2, fy = left * chassis.track_width_m / 2;
    wheels.push({ fx, fy, depth: cam.depth(centre[0] + fx * Math.cos(yaw) - fy * Math.sin(yaw), centre[1] + fx * Math.sin(yaw) + fy * Math.cos(yaw)) });
  }
  wheels.sort((a, b) => b.depth - a.depth);
  const drawWheel = wheel => drawBox(ctx, cam, centre, yaw, wheel.fx, wheel.fy, chassis.wheel_radius_m * 2, chassis.wheel_width_m, 0, chassis.wheel_radius_m * 2, COLOUR.ink, '#2c3d4b');
  wheels.slice(0, 2).forEach(drawWheel);
  drawBox(ctx, cam, centre, yaw, 0, 0, chassis.plate_length_m, chassis.plate_width_m, chassis.plate_bottom_above_floor_m, chassis.deck_top_above_floor_m, tint(body, 0.78), body);
  wheels.slice(2).forEach(drawWheel);
  const laserX = centre[0] + world.laser.x_m * Math.cos(yaw), laserY = centre[1] + world.laser.x_m * Math.sin(yaw);
  const base = cam.point(laserX, laserY, chassis.deck_top_above_floor_m), head = cam.point(laserX, laserY, SCAN_HEIGHT_M + 0.02), radius = 0.036 * cam.scale;
  ctx.fillStyle = COLOUR.ink; ctx.beginPath(); ctx.ellipse(base[0], base[1], radius, radius * 0.62, 0, 0, Math.PI * 2); ctx.fill();
  ctx.fillRect(base[0] - radius, head[1], radius * 2, base[1] - head[1]);
  ctx.fillStyle = COLOUR.lidar; ctx.beginPath(); ctx.ellipse(head[0], head[1], radius, radius * 0.62, 0, 0, Math.PI * 2); ctx.fill();
}

function scanHits(sim) {
  const [ox, oy, oyaw] = sim.scan.origin, hits = [];
  sim.scan.ranges_cm.forEach((cm, index) => {
    if (!cm) return;
    const angle = oyaw - Math.PI + world.beam_stride_rad * index;
    hits.push([ox + Math.cos(angle) * cm / 100, oy + Math.sin(angle) * cm / 100]);
  });
  return hits;
}

function drawWorld(seconds) {
  const canvas = el('world'), ctx = fit(canvas);
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  if (!world) return;
  if (!wallPieces) splitWalls();
  const cam = camera(canvas, seconds), b = bounds(), sim = state && state.sim;
  const pose = truePose ? shownPose(truePose, performance.now()) : null;
  polygon(ctx, [cam.point(b.minX, b.minY, 0), cam.point(b.maxX, b.minY, 0), cam.point(b.maxX, b.maxY, 0), cam.point(b.minX, b.maxY, 0)], '#ffffff', COLOUR.rule, 1);
  ctx.strokeStyle = tint(COLOUR.ink, 0.1); ctx.lineWidth = 1; ctx.beginPath();
  for (let column = 1; column < world.columns; column++) {
    const x = b.minX + column * world.cell_size_m, a = cam.point(x, b.minY, 0), c = cam.point(x, b.maxY, 0); ctx.moveTo(a[0], a[1]); ctx.lineTo(c[0], c[1]);
  }
  for (let row = 1; row < world.rows; row++) {
    const y = b.minY + row * world.cell_size_m, a = cam.point(b.minX, y, 0), c = cam.point(b.maxX, y, 0); ctx.moveTo(a[0], a[1]); ctx.lineTo(c[0], c[1]);
  }
  ctx.stroke();
  const hits = sim && sim.scan ? scanHits(sim) : [];
  if (hits.length > 2) {
    const origin = pose ? cam.point(pose[0] + world.laser.x_m * Math.cos(pose[2]), pose[1] + world.laser.x_m * Math.sin(pose[2]), 0)
      : cam.point(sim.scan.origin[0], sim.scan.origin[1], 0);
    ctx.beginPath(); ctx.moveTo(origin[0], origin[1]);
    for (const [hx, hy] of hits) { const p = cam.point(hx, hy, 0); ctx.lineTo(p[0], p[1]); }
    ctx.closePath(); ctx.fillStyle = tint(COLOUR.lidar, 0.14); ctx.fill();
  }
  if (trail.length > 1) {
    ctx.strokeStyle = tint(COLOUR.hardware, 0.75); ctx.lineWidth = Math.max(1.5, cam.scale * 0.012); ctx.lineJoin = 'round';
    ctx.beginPath(); trail.forEach(([x, y], index) => { const p = cam.point(x, y, 0); index ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1]); }); ctx.stroke();
  }
  const items = wallPieces.map(piece => ({ depth: cam.depth((piece[0] + piece[2]) / 2, (piece[1] + piece[3]) / 2), piece }));
  if (sim && pose) items.push({ depth: cam.depth(pose[0], pose[1]), robot: true });
  items.sort((a, b) => b.depth - a.depth);
  const capWidth = Math.max(2, cam.scale * 0.03);
  for (const item of items) {
    if (item.robot) { drawRobot3d(ctx, cam, pose, sim.blocked); continue; }
    const [x1, y1, x2, y2, alongX] = item.piece;
    const quad = [cam.point(x1, y1, 0), cam.point(x2, y2, 0), cam.point(x2, y2, WALL_HEIGHT_M), cam.point(x1, y1, WALL_HEIGHT_M)];
    polygon(ctx, quad, alongX ? '#6f8597' : '#4d6478');
    ctx.strokeStyle = COLOUR.ink; ctx.lineWidth = capWidth; ctx.lineCap = 'round';
    ctx.beginPath(); ctx.moveTo(quad[3][0], quad[3][1]); ctx.lineTo(quad[2][0], quad[2][1]); ctx.stroke();
  }
  ctx.fillStyle = COLOUR.lidar; const dot = 3 * ratio() / 1.5;
  for (const [hx, hy] of hits) { const p = cam.point(hx, hy, SCAN_HEIGHT_M); ctx.fillRect(p[0] - dot / 2, p[1] - dot / 2, dot, dot); }
}

function drawFootprint(ctx, p, pose) {
  const chassis = world.chassis;
  ctx.save(); ctx.translate(p.x(pose[0]), p.y(pose[1])); ctx.rotate(-pose[2]); ctx.scale(p.scale, -p.scale);
  ctx.fillStyle = COLOUR.hardware; ctx.fillRect(-chassis.plate_length_m / 2, -chassis.plate_width_m / 2, chassis.plate_length_m, chassis.plate_width_m);
  ctx.fillStyle = COLOUR.ink;
  for (const front of [1, -1]) for (const left of [1, -1]) ctx.fillRect(front * chassis.wheelbase_m / 2 - chassis.wheel_radius_m,
    left * chassis.track_width_m / 2 - chassis.wheel_width_m / 2, chassis.wheel_radius_m * 2, chassis.wheel_width_m);
  ctx.strokeStyle = '#ffffff'; ctx.lineWidth = 0.016; ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(chassis.plate_length_m / 2, 0); ctx.stroke();
  ctx.restore();
}

function drawGrid(ctx, p, image, meta) {
  const left = p.x(meta.origin[0]), bottom = p.y(meta.origin[1]);
  const width = meta.width * meta.resolution * p.scale, height = meta.height * meta.resolution * p.scale;
  ctx.imageSmoothingEnabled = false; ctx.drawImage(image, left, bottom - height, width, height);
}

function drawMap() {
  const canvas = el('map'), ctx = fit(canvas);
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  if (!world) return;
  const p = flatProjector(canvas);
  if (mapImage) drawGrid(ctx, p, mapImage, mapMeta);
  if (costImage) drawGrid(ctx, p, costImage, costMeta);
  const frontiers = state && state.frontiers;
  if (frontiers) {
    ctx.fillStyle = COLOUR.ink; const size = Math.max(3, p.scale * 0.035);
    for (const [x, y] of frontiers.cells) ctx.fillRect(p.x(x) - size / 2, p.y(y) - size / 2, size, size);
    ctx.strokeStyle = COLOUR.ink; ctx.lineWidth = 2 * ratio();
    for (const [x, y] of frontiers.targets) { ctx.beginPath(); ctx.arc(p.x(x), p.y(y), Math.max(7, p.scale * 0.08), 0, Math.PI * 2); ctx.stroke(); }
  }
  if (state && state.plan && state.plan.length > 1) {
    ctx.strokeStyle = COLOUR.computed; ctx.lineWidth = Math.max(3, p.scale * 0.025); ctx.lineJoin = 'round'; ctx.lineCap = 'round';
    ctx.beginPath(); state.plan.forEach(([x, y], index) => index ? ctx.lineTo(p.x(x), p.y(y)) : ctx.moveTo(p.x(x), p.y(y))); ctx.stroke();
    const [gx, gy] = state.plan[state.plan.length - 1];
    ctx.fillStyle = COLOUR.computed; ctx.beginPath(); ctx.arc(p.x(gx), p.y(gy), Math.max(6, p.scale * 0.055), 0, Math.PI * 2); ctx.fill();
  }
  const sim = state && state.sim, estimate = estimatedPose ? shownPose(estimatedPose, performance.now()) : null;
  if (sim && sim.scan && estimate) {
    const laserX = estimate[0] + world.laser.x_m * Math.cos(estimate[2]), laserY = estimate[1] + world.laser.x_m * Math.sin(estimate[2]);
    ctx.fillStyle = COLOUR.lidar; const dot = 2 * ratio();
    sim.scan.ranges_cm.forEach((cm, index) => {
      if (!cm) return;
      const angle = estimate[2] + world.laser.yaw_rad - Math.PI + world.beam_stride_rad * index;
      ctx.fillRect(p.x(laserX + Math.cos(angle) * cm / 100) - dot / 2, p.y(laserY + Math.sin(angle) * cm / 100) - dot / 2, dot, dot);
    });
  }
  if (estimate) drawFootprint(ctx, p, estimate);
}

function drawWheels() {
  const canvas = el('wheels'), ctx = fit(canvas);
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  const sim = state && state.sim, scale = ratio();
  const centreX = canvas.width * 0.42, centreY = canvas.height / 2, bodyLength = canvas.width * 0.52, bodyWidth = canvas.height * 0.34;
  const wheelLength = bodyLength * 0.37, wheelWidth = canvas.height * 0.14;
  ctx.fillStyle = '#ffffff'; ctx.strokeStyle = COLOUR.ink; ctx.lineWidth = 1.5 * scale;
  ctx.beginPath(); ctx.rect(centreX - bodyLength / 2, centreY - bodyWidth / 2, bodyLength, bodyWidth); ctx.fill(); ctx.stroke();
  ctx.fillStyle = COLOUR.lidar; ctx.beginPath(); ctx.arc(centreX + bodyLength * 0.2, centreY, bodyWidth * 0.2, 0, Math.PI * 2); ctx.fill();
  ctx.fillStyle = COLOUR.soft; ctx.font = `${11 * scale}px ${FIGURE_FACE}`; ctx.textAlign = 'left';
  ctx.fillText('front', centreX + bodyLength / 2 + 6 * scale, centreY + 4 * scale);
  for (const [name, front, side, sideIndex, wheelIndex] of [['A', 1, -1, 0, 0], ['B', -1, -1, 0, 1], ['C', 1, 1, 1, 2], ['D', -1, 1, 1, 3]]) {
    const x = centreX + front * bodyLength * 0.29 - wheelLength / 2, y = centreY + side * (bodyWidth / 2 + wheelWidth * 0.6) - wheelWidth / 2;
    const speed = sim ? sim.wheel_mm_s[sideIndex] : 0;
    ctx.save(); ctx.beginPath(); ctx.rect(x, y, wheelLength, wheelWidth); ctx.clip();
    ctx.fillStyle = COLOUR.ink; ctx.fillRect(x, y, wheelLength, wheelWidth);
    ctx.strokeStyle = Math.abs(speed) > 1 ? COLOUR.hardware : COLOUR.soft; ctx.lineWidth = 2.5 * scale;
    const pitch = wheelLength / 5, shift = ((treadPhase[sideIndex] % pitch) + pitch) % pitch;
    for (let tread = -1; tread < 7; tread++) { const tx = x + tread * pitch + shift; ctx.beginPath(); ctx.moveTo(tx, y); ctx.lineTo(tx - wheelWidth * 0.35, y + wheelWidth); ctx.stroke(); }
    ctx.restore();
    ctx.fillStyle = COLOUR.ink; ctx.textAlign = 'center';
    ctx.fillText(name, x + wheelLength / 2, side < 0 ? y - 5 * scale : y + wheelWidth + 13 * scale);
  }
}

function drawVibration() {
  const canvas = el('vibration'), ctx = fit(canvas), imu = state && state.robot_imu;
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  ctx.strokeStyle = COLOUR.ink; ctx.lineWidth = 1.5 * ratio(); ctx.beginPath(); ctx.moveTo(0, canvas.height - 1); ctx.lineTo(canvas.width, canvas.height - 1); ctx.stroke();
  if (!imu || !imu.vibration_m_s2.length) return;
  const values = imu.vibration_m_s2, top = Math.max(0.3, ...values) * 1.15, step = canvas.width / 239;
  ctx.beginPath(); ctx.moveTo(canvas.width - (values.length - 1) * step, canvas.height - 1);
  values.forEach((value, index) => ctx.lineTo(canvas.width - (values.length - 1 - index) * step, canvas.height - 1 - value / top * (canvas.height - 6)));
  ctx.lineTo(canvas.width, canvas.height - 1); ctx.closePath();
  ctx.fillStyle = tint(COLOUR.hardware, 0.25); ctx.fill(); ctx.strokeStyle = COLOUR.hardware; ctx.lineWidth = 1.5 * ratio(); ctx.stroke();
}

function setMeter(id, value, fullScale) {
  const share = Math.max(-1, Math.min(1, value / fullScale)) * 50, bar = el(id);
  bar.style.left = (share >= 0 ? 50 : 50 + share) + '%'; bar.style.width = Math.abs(share) + '%';
}

function setStatus(id, text, tone) { const node = el(id); node.textContent = text; node.className = 'status' + (tone ? ' status--' + tone : ''); }
function clock(seconds) { const whole = Math.max(0, Math.floor(seconds)); return Math.floor(whole / 60) + ':' + String(whole % 60).padStart(2, '0'); }
function escapeText(text) { return text.replace(/&/g, '&amp;').replace(/</g, '&lt;'); }

function updateSerialLog(mirror) {
  if (!mirror) { el('serialLog').textContent = state && !state.mirror_enabled ? 'This run started without the real motors.' : 'Waiting for the motor controller'; return; }
  for (const [sequence, direction, text] of mirror.serial || []) {
    if (sequence <= serialSeen) continue;
    serialSeen = sequence;
    const last = serialLines[serialLines.length - 1], unsolicited = text.startsWith('EVT') || text.startsWith('READY') || text.startsWith('BOOT');
    if (direction === 'rx' && last && last.sent !== null && last.reply === null && !unsolicited) last.reply = text;
    else serialLines.push(direction === 'tx' ? { sequence, sent: text, reply: null } : { sequence, sent: null, reply: text });
  }
  serialLines = serialLines.slice(-LOG_LINES);
  el('serialLog').innerHTML = serialLines.map(line => {
    const count = '<span class="log__count">' + String(line.sequence).padStart(6, ' ') + '</span>  ';
    if (line.sent === null) return count + '<span class="log__event">' + escapeText(line.reply) + '</span>';
    return count + '<span class="log__sent">' + escapeText(line.sent).padEnd(12, ' ') + '</span>' + (line.reply === null ? '' : '<span class="log__reply">' + escapeText(line.reply) + '</span>');
  }).join('\n');
}

function motorFault(mirror) { return mirror && mirror.fault && mirror.fault !== OPERATOR_STOP ? mirror.fault : null; }

function updateOperator() {
  const sim = state && state.sim, mirror = state && state.mirror, manual = Boolean(state && state.manual);
  if (!reachable) setStatus('statusLine', 'Building the maze, about 25 seconds', '');
  else if (!sim) setStatus('statusLine', 'Waiting for the simulator', '');
  else if (state.complete) setStatus('statusLine', 'Maze fully explored in ' + clock(state.exploring_s), 'live');
  else if (manual) setStatus('statusLine', 'You are driving', 'live');
  else if (state.exploring) setStatus('statusLine', 'Exploring for ' + clock(state.exploring_s || 0), 'live');
  else setStatus('statusLine', 'Ready. The robot is waiting.', '');
  el('modeAutonomous').setAttribute('aria-pressed', String(!manual)); el('modeManual').setAttribute('aria-pressed', String(manual));
  el('autonomousControls').hidden = manual; el('manualControls').hidden = !manual;
  el('drivingHint').textContent = manual
    ? 'Hold W, A, S, D or the arrow keys. The robot stops when you let go. It keeps mapping while you drive.'
    : 'The robot drives to the unexplored edges of its own map until none are left.';
  const toggle = el('exploreToggle'), exploring = Boolean(state && state.exploring);
  toggle.textContent = state && state.complete ? 'Nothing left to explore' : exploring ? 'Pause exploring' : 'Start exploring';
  toggle.disabled = Boolean(state && state.complete) || !sim;
  toggle.className = 'button button--wide' + (exploring ? '' : ' button--go');
  const fault = motorFault(mirror);
  if (!mirror) setStatus('motorLine', state && state.mirror_enabled === false ? 'Off for this run' : 'Not connected', '');
  else if (fault) setStatus('motorLine', 'Stopped by the controller', 'fault');
  else if (mirror.drive === 'armed') setStatus('motorLine', 'Armed, following the simulation', 'hardware');
  else if (mirror.link !== 'ready') setStatus('motorLine', 'Starting: ' + mirror.link, '');
  else setStatus('motorLine', 'Disarmed', '');
  el('arm').disabled = !mirror || mirror.drive !== 'disarmed' || mirror.link !== 'ready';
  el('stop').disabled = !mirror;
  const moving = Boolean(state && (state.exploring || state.manual) && !state.complete);
  const forgotten = Boolean(mirror && !fault && mirror.drive === 'disarmed' && mirror.link === 'ready' && moving);
  el('fault').hidden = !fault && !forgotten;
  el('fault').className = 'notice' + (fault ? ' notice--fault' : ' notice--hardware');
  el('fault').textContent = fault ? 'The motor controller reported: ' + fault + '. Arm the motors to continue.'
    : forgotten ? 'The real wheels are not following: the motors are disarmed. Press Arm motors.' : '';
  const gain = el('gain');
  gain.disabled = !mirror;
  if (mirror && performance.now() - gainTouchedAt > 1500) gain.value = mirror.speed_gain;
  el('gainOut').textContent = Number(gain.value).toFixed(1) + ' x';
  if (world && !seedTouched && document.activeElement !== el('seed')) el('seed').value = world.seed;
  const board = state && state.board;
  el('boardLine').textContent = board
    ? 'Orange Pi 4 Pro, ' + (board.temperature_c === null ? '' : board.temperature_c.toFixed(0) + ' °C, ') + 'load ' + board.load_1min.toFixed(1) + ' of ' + board.cores + ' cores'
    : 'Orange Pi 4 Pro';
}

function updateReadouts() {
  const sim = state && state.sim, mirror = state && state.mirror, limit = world ? world.speed_limit_mm_s : 150;
  const gain = mirror ? mirror.speed_gain : 1;
  const simSpeed = sim ? sim.wheel_mm_s : [0, 0];
  setMeter('barSimL', simSpeed[0], limit); setMeter('barSimR', simSpeed[1], limit);
  el('outSimL').textContent = Math.round(simSpeed[0]) + ' mm/s'; el('outSimR').textContent = Math.round(simSpeed[1]) + ' mm/s';
  const duty = mirror ? mirror.duty_percent : [0, 0], ceiling = mirror ? mirror.max_duty_percent : 50;
  setMeter('barDutyL', duty[0], ceiling); setMeter('barDutyR', duty[1], ceiling);
  el('outDutyL').textContent = mirror ? duty[0].toFixed(0) + ' %' : 'off'; el('outDutyR').textContent = mirror ? duty[1].toFixed(0) + ' %' : 'off';
  const real = mirror && mirror.measured_mm_s, realLeft = real ? (real[0] + real[1]) / 2 : 0, realRight = real ? (real[2] + real[3]) / 2 : 0;
  setMeter('barRealL', realLeft, limit * gain); setMeter('barRealR', realRight, limit * gain);
  el('outRealL').textContent = real ? Math.round(realLeft) + ' mm/s' : 'no data'; el('outRealR').textContent = real ? Math.round(realRight) + ' mm/s' : 'no data';
  el('statDistance').textContent = sim ? sim.travelled_m.toFixed(2) + ' m' : '0.00 m';
  el('statScans').textContent = sim ? sim.scans : 0;
  el('statBlocked').textContent = sim && sim.blocked_steps ? 'touched' : 'none';
  el('statLost').textContent = mirror ? mirror.lost_replies + ' of ' + mirror.lines_sent : 'no motors';
  el('statCommand').textContent = state && state.command ? state.command[0].toFixed(2) + ' m/s, ' + state.command[1].toFixed(2) + ' rad/s' : 'none';
  if (world && state && state.map) {
    const floor = world.columns * world.rows * world.cell_size_m * world.cell_size_m;
    el('statArea').textContent = Math.min(100, Math.round(100 * state.map.free_m2 / floor)) + ' % of ' + floor.toFixed(1) + ' m²';
  }
  if (world) el('worldNote').textContent = world.columns + ' by ' + world.rows + ' cells of ' + world.cell_size_m + ' m, seed ' + world.seed;
  const imu = state && state.robot_imu;
  if (imu) {
    const latest = imu.vibration_m_s2.length ? imu.vibration_m_s2[imu.vibration_m_s2.length - 1] : 0;
    el('imuLine').textContent = latest.toFixed(2) + ' m/s\u00b2, rises as the wheels spin';
    el('imuNote').textContent = 'real IMU, ' + imu.rate_hz.toFixed(0) + ' Hz';
  } else el('imuLine').textContent = 'The real IMU is not being read';
  updateSerialLog(mirror);
  updateOperator();
}

function gridImage(grid, colourOf) {
  const raw = atob(grid.cells), buffer = document.createElement('canvas'); buffer.width = grid.width; buffer.height = grid.height;
  const context = buffer.getContext('2d'), image = context.createImageData(grid.width, grid.height);
  for (let row = 0; row < grid.height; row++) for (let column = 0; column < grid.width; column++) {
    const colour = colourOf(raw.charCodeAt(row * grid.width + column)), target = ((grid.height - 1 - row) * grid.width + column) * 4;
    image.data[target] = colour[0]; image.data[target + 1] = colour[1]; image.data[target + 2] = colour[2]; image.data[target + 3] = colour[3];
  }
  context.putImageData(image, 0, 0);
  return buffer;
}

async function loadMap(version) {
  const response = await fetch('/map?v=' + version);
  if (!response.ok) return;
  const grid = await response.json(), unknown = rgb(COLOUR.deep), free = [255, 255, 255], occupied = rgb(COLOUR.ink);
  mapImage = gridImage(grid, value => [...(value === 255 ? unknown : value > 65 ? occupied : value < 25 ? free : unknown), 255]);
  mapMeta = grid; mapVersion = version;
}

async function loadCostmap(version) {
  const response = await fetch('/costmap?v=' + version);
  if (!response.ok) return;
  const grid = await response.json(), wash = rgb(COLOUR.computed);
  costImage = gridImage(grid, value => value === 255 || value === 0 || value >= 100 ? [0, 0, 0, 0] : [...wash, value >= 99 ? 150 : Math.round(10 + value * 1.1)]);
  costMeta = grid; costVersion = version;
}

function forgetRun() {
  trail = []; wallPieces = null; truePose = estimatedPose = null; mapImage = costImage = null; mapVersion = costVersion = 0; serialLines = []; serialSeen = 0; seedTouched = false;
}

async function pollWorld() {
  try {
    const response = await fetch('/world');
    if (response.ok) {
      const text = await response.text();
      if (text !== worldText && text !== 'null') { worldText = text; world = JSON.parse(text); forgetRun(); }
    }
  } catch (error) { reachable = false; }
  setTimeout(pollWorld, WORLD_POLL_MS);
}

async function poll() {
  try {
    state = await (await fetch('/state')).json();
    reachable = !state.restarting;
    const now = performance.now();
    if (state.sim) truePose = glideTo(truePose, state.sim.pose, now);
    if (state.estimate) estimatedPose = glideTo(estimatedPose, state.estimate, now);
    if (state.sim) {
      const [x, y] = state.sim.pose, last = trail[trail.length - 1];
      if (!last || Math.hypot(x - last[0], y - last[1]) > TRAIL_STEP_M) { trail.push([x, y]); if (trail.length > TRAIL_LIMIT) trail.shift(); }
    }
    if (state.map && state.map.version !== mapVersion) await loadMap(state.map.version);
    if (state.costmap_version && state.costmap_version !== costVersion) await loadCostmap(state.costmap_version);
  } catch (error) { state = null; reachable = false; }
  updateReadouts();
  setTimeout(poll, POLL_MS);
}

function post(name, body) {
  return fetch('/control/' + name, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body || {}) }).catch(() => null);
}

function driveCommand() {
  const forward = (heldKeys.has('w') ? 1 : 0) - (heldKeys.has('s') ? 1 : 0), turn = (heldKeys.has('a') ? 1 : 0) - (heldKeys.has('d') ? 1 : 0);
  return { linear: forward * DRIVE_LINEAR_M_S, angular: turn * DRIVE_ANGULAR_RAD_S };
}

function sendDrive() {
  const active = heldKeys.size > 0 && state && state.manual;
  if (active || driveWasActive) post('drive', active ? driveCommand() : { linear: 0, angular: 0 });
  driveWasActive = Boolean(active);
}

function showHeldKeys() { for (const keycap of document.querySelectorAll('.keycap')) keycap.dataset.held = String(heldKeys.has(keycap.dataset.key)); }
function hold(key) { heldKeys.add(key); showHeldKeys(); }
function release(key) { heldKeys.delete(key); showHeldKeys(); }
function typingInField(event) { return event.target instanceof HTMLInputElement && event.target.type === 'number'; }

window.addEventListener('keydown', event => {
  if (event.key === 'Escape') { post('stop'); return; }
  if (typingInField(event) || !(state && state.manual)) return;
  const key = KEY_ALIASES[event.key.toLowerCase()] || event.key.toLowerCase();
  if (key === ' ') { heldKeys.clear(); showHeldKeys(); event.preventDefault(); return; }
  if ('wasd'.includes(key) && key.length === 1) { hold(key); event.preventDefault(); }
});
window.addEventListener('keyup', event => { release(KEY_ALIASES[event.key.toLowerCase()] || event.key.toLowerCase()); });
window.addEventListener('blur', () => { heldKeys.clear(); showHeldKeys(); });
for (const keycap of document.querySelectorAll('.keycap')) {
  keycap.addEventListener('pointerdown', event => { keycap.setPointerCapture(event.pointerId); hold(keycap.dataset.key); });
  for (const ending of ['pointerup', 'pointercancel', 'lostpointercapture']) keycap.addEventListener(ending, () => release(keycap.dataset.key));
}

el('modeAutonomous').addEventListener('click', () => { if (!(state && state.manual)) return; heldKeys.clear(); showHeldKeys(); post('autonomous'); });
el('modeManual').addEventListener('click', () => { if (state && !state.manual) post('manual'); });
el('exploreToggle').addEventListener('click', () => post(state && state.exploring ? 'pause' : 'explore'));
el('arm').addEventListener('click', () => post('arm'));
el('stop').addEventListener('click', () => post('stop'));
let gainTimer = null;
el('gain').addEventListener('input', () => {
  gainTouchedAt = performance.now(); el('gainOut').textContent = Number(el('gain').value).toFixed(1) + ' x';
  clearTimeout(gainTimer); gainTimer = setTimeout(() => post('gain', { value: Number(el('gain').value) }), GAIN_SEND_MS);
});
el('seed').addEventListener('input', () => { seedTouched = true; });
function buildMaze(seed) {
  if (!Number.isInteger(seed) || seed < 0 || seed > LARGEST_SEED) { el('seed').focus(); return; }
  reachable = false; post('restart', { seed });
}
el('build').addEventListener('click', () => buildMaze(Number(el('seed').value)));
el('random').addEventListener('click', () => { const seed = Math.floor(Math.random() * 9000) + 1; el('seed').value = seed; seedTouched = true; buildMaze(seed); });

function frame(now) {
  const elapsed = Math.min(0.1, (now - lastFrame) / 1000); lastFrame = now;
  if (state && state.sim) for (const side of [0, 1]) treadPhase[side] += state.sim.wheel_mm_s[side] * elapsed * 0.25 * ratio();
  drawWorld(now / 1000); drawMap(); drawWheels(); drawVibration();
  requestAnimationFrame(frame);
}

setInterval(sendDrive, DRIVE_SEND_MS);
pollWorld(); poll(); requestAnimationFrame(frame);
