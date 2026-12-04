/* Outback Haul: a top-down road train + forklift game.
 * Units: metres, seconds, kilograms, radians. Screen y points down, so a
 * positive heading change turns the vehicle clockwise (to the right). */
'use strict';

// ---------------------------------------------------------------- helpers
const TAU = Math.PI * 2;
const DEG = Math.PI / 180;
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
const wrap = a => { a = (a + Math.PI) % TAU; if (a < 0) a += TAU; return a - Math.PI; };
const lerp = (a, b, t) => a + (b - a) * t;
const dist = (ax, ay, bx, by) => Math.hypot(ax - bx, ay - by);
function rng(seed) { return () => { seed = (seed * 1664525 + 1013904223) >>> 0; return seed / 4294967296; }; }

// ---------------------------------------------------------------- vehicle specs
// Every unit is a rigid body whose reference point is its (rear) axle centre.
// `D` is the distance from the hitch it is towed by to its axle,
// `hitch` is where the NEXT unit couples, measured from this unit's axle.
const SPEC = {
  // sleeper-cab prime mover, proportions taken from the NHVR B-double drawing
  tractor: { L: 5.3, front: 6.2, rear: -1.4, w: 2.5, hitch: 0.3, mass: 9000, cab: 4.4 },
  trailer: { D: 10.2, front: 11.2, rear: -2.5, w: 2.5, hitch: -3.4, mass: 7000, slots: [8.0, 2.4] },
  // B-double/B-triple lead trailer: shorter, with its own fifth wheel just ahead of its axle group
  // B-double geometry, matched to the NHVR B-double drawing (axle-group centres):
  // steer->drive 5.3 (min 3.5), drive->lead tri 8.0 (min 8.0), steer->lead tri 13.3 (min 10.0),
  // drive->rear tri 18.0 (min 18.0), steer->rear tri 23.3 (min 21.0), overall 26.0 m, GCM 62.5 t.
  // The lead trailer's BOX ends ahead of its tri-axle: behind the box only the chassis carries on,
  // with the fifth wheel over the axles. The rear trailer's front overhang sits above that, leaving
  // the ~0.7 m gap you see between the two boxes.
  lead:    { D: 8.3, front: 9.2, boxRear: 2.1, rear: -1.6, w: 2.5, hitch: 0.2, mass: 7000, slots: [7.6, 3.8] },
  rearB:   { D: 10.2, front: 11.4, rear: -1.8, w: 2.5, hitch: -3.4, mass: 7000, slots: [8.8, 2.6] },
  // truck and dog: rigid tipper (L = steer axle to drive tandem) towing a dog trailer.
  // The dog's front axle group sits on a turntable at the end of a drawbar (max 5 m by law);
  // that drawbar is the 'extension' that keeps the two bodies from hitting in a turn.
  rigid:   { L: 4.8, front: 6.2, rear: -2.3, w: 2.5, hitch: -2.7, mass: 12000, slots: [2.6, -0.6] },
  dogbar:  { D: 3.8, front: 3.8, rear: -0.8, w: 2.4, hitch: 0.0, mass: 1800 },
  dog:     { D: 5.0, front: 6.2, rear: -1.6, w: 2.5, hitch: 0, mass: 4500, slots: [3.8, 0.6] },
  dolly:   { D: 3.4, front: 3.4, rear: -0.8, w: 2.4, hitch: 0.0, mass: 1500 },
};
// coupling 'B': each extra trailer's kingpin sits on a fifth wheel at the rear of the
// trailer ahead (one hinge per trailer). 'A': converter dolly on a drawbar (two hinges).
const RIGS = {
  1: { name: 'Semi-trailer', gcm: 42.5,  n: 1, coupling: 'B', color: '#c9302c', trim: '#f0c419' },
  2: { name: 'B-double', gcm: 62.5,  n: 2, coupling: 'B', color: '#1f6fb2', trim: '#e8e8e8' },
  3: { name: 'B-triple', gcm: 82.5,  n: 3, coupling: 'B', color: '#e07b12', trim: '#202020' },
  4: { name: 'A-double road train (dolly)', gcm: 79.0,  n: 2, coupling: 'A', color: '#f2f2f2', trim: '#2a5fa8' },
  5: { name: 'Truck and dog (tipper)', gcm: 50.5,  n: 2, coupling: 'dog', color: '#e9e9e9', trim: '#333' },
};
const CARGO = {
  bricks: { color: '#b5502f', mass: 2500, label: 'Bricks' },
  steel:  { color: '#8f9ba6', mass: 3500, label: 'Steel' },
  timber: { color: '#d9a85b', mass: 1800, label: 'Timber' },
  container: { color: '#2b7a4b', mass: 18000, label: 'Container' },
};
const CONTAINER_COLORS = ['#2b7a4b', '#b23a2a', '#2a5fa8', '#c48a1c', '#6b3fa0'];

function buildChain(key) {
  const { n, coupling } = RIGS[key];
  if (coupling === 'dog') return [
    { kind: 'tractor', rigid: true, ...SPEC.rigid, x: 0, y: 0, h: 0, cargo: [null, null] },
    { kind: 'dolly', ...SPEC.dogbar, x: 0, y: 0, h: 0, cargo: [] },
    { kind: 'trailer', dog: true, ...SPEC.dog, x: 0, y: 0, h: 0, cargo: [null, null] }];
  const units = [{ kind: 'tractor', ...SPEC.tractor, x: 0, y: 0, h: 0, cargo: [] }];
  for (let i = 0; i < n; i++) {
    if (i > 0 && coupling === 'A') units.push({ kind: 'dolly', ...SPEC.dolly, x: 0, y: 0, h: 0, cargo: [] });
    const lead = coupling === 'B' && i < n - 1;
    units.push({ kind: 'trailer', lead, ...(lead ? SPEC.lead : coupling === 'B' && n > 1 ? SPEC.rearB : SPEC.trailer), x: 0, y: 0, h: 0, cargo: [null, null] });
  }
  return units;
}
function hitchPoint(u) { return [u.x + Math.cos(u.h) * u.hitch, u.y + Math.sin(u.h) * u.hitch]; }
// Lay the whole chain out dead straight behind the tractor.
function placeChain(units, x, y, h) {
  units[0].x = x; units[0].y = y; units[0].h = h;
  for (let i = 1; i < units.length; i++) {
    const [hx, hy] = hitchPoint(units[i - 1]);
    units[i].h = h; units[i].x = hx - Math.cos(h) * units[i].D; units[i].y = hy - Math.sin(h) * units[i].D;
  }
}
// The towed units follow their hitch like a wheel on a rope: the axle can only
// move along its own heading, so it is dragged toward the hitch. This is the
// exact non-holonomic trailer constraint in the limit of small steps and works
// both forward and in reverse (where it is unstable, exactly like real life).
function followChain(units) {
  for (let i = 1; i < units.length; i++) {
    const [hx, hy] = hitchPoint(units[i - 1]);
    const u = units[i];
    const dx = hx - u.x, dy = hy - u.y, d = Math.hypot(dx, dy) || 1;
    u.h = Math.atan2(dy, dx);
    u.x = hx - dx / d * u.D; u.y = hy - dy / d * u.D;
  }
}
function unitCorners(u, pad = 0) {
  const c = Math.cos(u.h), s = Math.sin(u.h), hw = u.w / 2 + pad;
  return [[u.front + pad, -hw], [u.front + pad, hw], [u.rear - pad, hw], [u.rear - pad, -hw]]
    .map(([lx, ly]) => [u.x + lx * c - ly * s, u.y + lx * s + ly * c]);
}
function chainExtent(n, withTractor) {
  const units = buildChain(n); placeChain(units, 0, 0, 0);
  let mn = Infinity, mx = -Infinity;
  units.forEach((u, i) => { if (i === 0 && !withTractor && !u.slots) return; unitCorners(u).forEach(([x]) => { mn = Math.min(mn, x); mx = Math.max(mx, x); }); });
  return { min: mn, max: mx, len: mx - mn };
}
function slotPos(u, k) {
  const lx = u.slots[k];
  return [u.x + Math.cos(u.h) * lx, u.y + Math.sin(u.h) * lx];
}

// ---------------------------------------------------------------- SAT collision
function obbVsRect(corners, r) {
  const rc = [[r.x0, r.y0], [r.x1, r.y0], [r.x1, r.y1], [r.x0, r.y1]];
  const axes = [[1, 0], [0, 1]];
  for (let i = 0; i < 2; i++) { const a = corners[i], b = corners[i + 1]; axes.push([b[0] - a[0], b[1] - a[1]]); }
  for (const [ax, ay] of axes) {
    let a0 = Infinity, a1 = -Infinity, b0 = Infinity, b1 = -Infinity;
    for (const [x, y] of corners) { const p = x * ax + y * ay; a0 = Math.min(a0, p); a1 = Math.max(a1, p); }
    for (const [x, y] of rc) { const p = x * ax + y * ay; b0 = Math.min(b0, p); b1 = Math.max(b1, p); }
    if (a1 < b0 || b1 < a0) return false;
  }
  return true;
}

// ---------------------------------------------------------------- bays
function makeBay(mx, my, dirAngle, width, len, rule, label) {
  return { mx, my, a: dirAngle, w: width, len, rule, label, dx: Math.cos(dirAngle), dy: Math.sin(dirAngle) };
}
function bayLocal(b, x, y) {
  const px = x - b.mx, py = y - b.my;
  return [px * b.dx + py * b.dy, -px * b.dy + py * b.dx];
}
function bayCheck(b, units) {
  let ok = true; const per = [];
  units.forEach((u, i) => {
    if (i === 0 && b.rule !== 'all' && !u.slots) { per.push(null); return; }
    const inside = unitCorners(u).every(([x, y]) => { const [lu, lv] = bayLocal(b, x, y); return lu >= -0.05 && lu <= b.len + 0.05 && Math.abs(lv) <= b.w / 2; });
    per.push(inside); if (!inside) ok = false;
  });
  const last = units[units.length - 1];
  let angErr = wrap(last.h - b.a);
  if (Math.abs(angErr) > Math.PI / 2) angErr = wrap(angErr + Math.PI);
  return { ok, per, angErr };
}

// ---------------------------------------------------------------- maps
function trainingMap(extra) {
  return Object.assign({
    w: 420, h: 260, bg: '#a99a64',
    ground: [{ x0: 6, y0: 6, x1: 414, y1: 254, c: '#8d8f8c' }],
    buildings: [], cones: [], pallets: [], zones: [], roads: [], decor: [],
  }, extra);
}
function careerMap() {
  const ground = [
    { x0: 10, y0: 360, x1: 165, y1: 690, c: '#9a9c98' },   // depot yard
    { x0: 10, y0: 10, x1: 165, y1: 318, c: '#9fa19c' },    // factory yard
    { x0: 845, y0: 380, x1: 995, y1: 690, c: '#9b7a4f' },  // construction site dirt
    { x0: 845, y0: 10, x1: 995, y1: 318, c: '#7e8287' },   // docks
  ];
  const roads = [
    { x0: 0, y0: 328, x1: 1000, y1: 352, dir: 'h' },
    { x0: 168, y0: 0, x1: 186, y1: 700, dir: 'v' },
    { x0: 818, y0: 0, x1: 836, y1: 700, dir: 'v' },
    { x0: 186, y0: 112, x1: 818, y1: 130, dir: 'h' },
    { x0: 186, y0: 570, x1: 818, y1: 588, dir: 'h' },
    { x0: 496, y0: 130, x1: 514, y1: 570, dir: 'v' },
    { x0: 836, y0: 190, x1: 870, y1: 210, dir: 'h' },  // dock gate
  ];
  const b = [];
  const r = rng(7);
  const blocks = [[192, 14, 814, 106], [192, 136, 492, 324], [518, 136, 814, 324], [192, 356, 492, 566], [518, 356, 814, 566], [192, 592, 814, 690]];
  const roofs = ['#6d6a63', '#7b5a46', '#55606b', '#8a7f6a', '#5c6b58', '#7a6f7f', '#965c3e'];
  for (const [x0, y0, x1, y1] of blocks) {
    const nx = Math.max(1, Math.round((x1 - x0) / 55)), ny = Math.max(1, Math.round((y1 - y0) / 50));
    const cw = (x1 - x0) / nx, ch = (y1 - y0) / ny;
    for (let i = 0; i < nx; i++) for (let j = 0; j < ny; j++) {
      const roll = r();
      const cx0 = x0 + i * cw, cy0 = y0 + j * ch;
      if (roll < 0.18) { b.push({ x0: cx0 + 3, y0: cy0 + 3, x1: cx0 + cw - 3, y1: cy0 + ch - 3, h: 0, c: '#6f8f45', park: true }); continue; }
      const m = 4 + r() * 5;
      b.push({ x0: cx0 + m, y0: cy0 + m, x1: cx0 + cw - m, y1: cy0 + ch - m, h: 8 + r() * 26, c: roofs[Math.floor(r() * roofs.length)] });
    }
  }
  // depot
  b.push({ x0: 10, y0: 370, x1: 60, y1: 540, h: 12, c: '#5f6f7f', label: 'WAREHOUSE' });
  // factory
  b.push({ x0: 12, y0: 20, x1: 82, y1: 150, h: 15, c: '#6e5f52', label: 'FACTORY' });
  b.push({ x0: 30, y0: 160, x1: 36, y1: 166, h: 30, c: '#8a8a8a' }); // chimney
  // construction site fence + office + piles
  b.push({ x0: 992, y0: 380, x1: 995, y1: 690, h: 2, c: '#d8d0b8' });
  b.push({ x0: 845, y0: 687, x1: 995, y1: 690, h: 2, c: '#d8d0b8' });
  b.push({ x0: 845, y0: 520, x1: 848, y1: 690, h: 2, c: '#d8d0b8' });
  b.push({ x0: 860, y0: 640, x1: 885, y1: 680, h: 4, c: '#e0e0e0', label: 'SITE' });
  b.push({ x0: 950, y0: 600, x1: 985, y1: 650, h: 18, c: '#7a756c', label: 'NEW BUILD' });
  // docks water + container stacks
  b.push({ x0: 962, y0: 0, x1: 1000, y1: 322, h: 0, c: '#2d5c7c', water: true });
  for (let k = 0; k < 6; k++) {
    b.push({ x0: 880 + (k % 3) * 25, y0: 30 + Math.floor(k / 3) * 40, x1: 880 + (k % 3) * 25 + 13, y1: 30 + Math.floor(k / 3) * 40 + 28, h: 6 + (k % 3) * 2.6, c: CONTAINER_COLORS[k % 5], container: true });
    if (k % 3 !== 2) b.push({ x0: 930 + (k % 3) * 16, y0: 236 + Math.floor(k / 3) * 38, x1: 930 + (k % 3) * 16 + 13, y1: 236 + Math.floor(k / 3) * 38 + 26, h: 5.2, c: CONTAINER_COLORS[(k + 2) % 5], container: true });
  }
  return {
    w: 1000, h: 700, bg: '#b3a067', ground, roads, buildings: b, cones: [], pallets: [], decor: [],
    zones: [
      { x0: 10, y0: 360, x1: 165, y1: 690, name: 'Depot', fork: { x: 90, y: 420, h: Math.PI / 2 } },
      { x0: 10, y0: 10, x1: 165, y1: 318, name: 'Factory', fork: { x: 100, y: 165, h: 0 } },
    ],
  };
}
function addCrane(map, bay) {
  // gantry crane legs on both sides of the bay
  const legs = [];
  for (const along of [bay.len * 0.15, bay.len * 0.85]) for (const side of [-1, 1]) {
    const cx = bay.mx + bay.dx * along - bay.dy * side * (bay.w / 2 + 2.2);
    const cy = bay.my + bay.dy * along + bay.dx * side * (bay.w / 2 + 2.2);
    legs.push({ x0: cx - 0.6, y0: cy - 0.6, x1: cx + 0.6, y1: cy + 0.6, h: 14, c: '#e6b422', crane: true });
  }
  map.buildings.push(...legs);
  bay.crane = true;
}
function conesAlongBay(map, bay, extra = 6) {
  for (let d = -extra; d <= bay.len; d += 4) for (const side of [-1, 1]) {
    map.cones.push([bay.mx + bay.dx * d - bay.dy * side * (bay.w / 2 + 0.6), bay.my + bay.dy * d + bay.dx * side * (bay.w / 2 + 0.6)]);
  }
}

// ---------------------------------------------------------------- levels
const LEVELS = [
  {
    id: 't1', title: 'Tutorial 1: Drive and stop', blurb: 'Get a feel for weight and braking. Stop the whole rig inside the box.',
    build(n) {
      const ext = chainExtent(n, true);
      const map = trainingMap();
      const sx = 12 - ext.min, sy = 130;
      const bay = makeBay(sx + ext.max + 40, sy, 0, 4.4, ext.len + 6, 'all', 'STOP BOX');
      conesAlongBay(map, bay, 0);
      return { map, start: [sx, sy, 0], stages: [{ type: 'park', bay }],
        tips: ['W to build speed. Feel how slow a loaded rig is to get rolling.', 'Brake early with S: a road train needs a long way to stop.', 'Stop with the entire rig inside the box and hold still.'] };
    },
  },
  {
    id: 't2', title: 'Tutorial 2: Straight back', blurb: 'Reverse in a straight line between the cones. Harder than it sounds.',
    build(n) {
      const ext = chainExtent(n, false), full = chainExtent(n, true);
      const map = trainingMap();
      const bay = makeBay(30 + ext.len + 5, 130, Math.PI, 4.0, ext.len + 5, 'trailers', 'BAY');
      conesAlongBay(map, bay, 12);
      const sx = bay.mx + 6 - full.min;
      return { map, start: [sx, 130, 0], stages: [{ type: 'park', bay }],
        tips: ['Hold S at a standstill to select Reverse (you will hear the beeper).', 'In reverse the trailer goes the opposite way to the wheel. Put your hand at the BOTTOM of the wheel and move it the way you want the trailer rear to go. Tiny inputs only.', 'Press G for coach view: the dashed line shows where the trailer will go.'] };
    },
  },
  {
    id: 't3', title: 'Tutorial 3: 90° alley dock', blurb: 'The classic. Set up, swing the trailer, follow it in. Coach view is on.',
    build(n) {
      const ext = chainExtent(n, false), full = chainExtent(n, true);
      const map = trainingMap({ h: 260 });
      const bayW = 4.0, mx = 210, my = 252 - (ext.len + 3);
      const bay = makeBay(mx, my, Math.PI / 2, bayW, ext.len + 3, 'trailers', 'DOCK');
      map.buildings.push({ x0: 90, y0: my, x1: mx - bayW / 2 - 0.5, y1: 254, h: 9, c: '#6a6f75', label: 'DOCK' });
      map.buildings.push({ x0: mx + bayW / 2 + 0.5, y0: my, x1: 330, y1: 254, h: 9, c: '#6a6f75' });
      const sy = my - 32;
      return { map, start: [mx + 14 + full.max * 0.1, sy, 0], coach: true, stages: [{ type: 'park', bay }],
        tips: ['1. Pull forward past the dock. 2. Steer LEFT (away) to angle the tractor, so the trailer rear points toward the dock.', '3. Reverse: the trailer swings toward the dock. 4. Once it is swinging, FOLLOW it: steer toward the trailer side to stop the angle growing.', 'Keep the articulation (bottom gauge) under ~45°. If it gets ugly, pull forward and try again: that is a "pull-up", real drivers do it too.'] };
    },
  },
  {
    id: 't4', title: 'Tutorial 4: Forklift 101', blurb: 'Jump on the yard forklift and load every deck slot.',
    build(n) {
      const map = trainingMap();
      map.buildings.push({ x0: 20, y0: 20, x1: 140, y1: 80, h: 12, c: '#5f6f7f', label: 'WAREHOUSE' });
      const slots = RIGS[n].n * 2;
      for (let i = 0; i < slots; i++) map.pallets.push({ x: 40 + i * 9, y: 102, h: Math.PI / 2, type: i % 2 ? 'timber' : 'bricks', z: 0 });
      map.zones.push({ x0: 0, y0: 0, x1: 420, y1: 260, name: 'Yard', fork: { x: 30, y: 120, h: 0 } });
      const full = chainExtent(n, true);
      return { map, start: [20 - full.min, 160, 0], stages: [{ type: 'load', zone: 0 }],
        tips: ['Press E to hop onto the yard forklift.', 'Line the forks up square with a pallet, drive in, press Space to lift. Back out slowly.', 'Drive alongside the trailer and press Space over a deck slot (yellow box) to set it down. Load every slot.'] };
    },
  },
  {
    id: 'j1', title: 'Job 1: Bricks to the site', blurb: 'Load bricks at the depot, haul across town, back into the crane bay.',
    build(n) {
      const map = careerMap();
      const ext = chainExtent(n, false);
      for (let i = 0; i < RIGS[n].n * 2; i++) map.pallets.push({ x: 82, y: 440 + i * 9, h: 0, type: 'bricks', z: 0 });
      const site = makeBay(920, 405, Math.PI / 2, 4.6, ext.len + 4, 'trailers', 'CRANE');
      addCrane(map, site);
      return { map, start: [128, 470, -Math.PI / 2], stages: [{ type: 'load', zone: 0 }, { type: 'deliver', bay: site, where: 'Construction site (east)' }],
        tips: ['Load all deck slots with the forklift (E).', 'Follow the arrow to the construction site, reverse into the crane bay.'] };
    },
  },
  {
    id: 'j2', title: 'Job 2: Box run from the docks', blurb: 'Collect containers at the wharf crane, deliver them to the factory.',
    build(n) {
      const map = careerMap();
      const ext = chainExtent(n, false);
      const dock = makeBay(900, 178, -Math.PI / 2, 4.6, ext.len + 4, 'trailers', 'WHARF');
      const fac = makeBay(125, 300, -Math.PI / 2, 4.6, ext.len + 4, 'trailers', 'CRANE');
      addCrane(map, dock); addCrane(map, fac);
      return { map, start: [700, 345, 0], stages: [{ type: 'craneLoad', bay: dock, where: 'Docklands wharf (north-east)' }, { type: 'deliver', bay: fac, where: 'Factory (north-west)' }],
        tips: ['Reverse under the wharf crane to take on containers.', 'Containers are heavy: expect slow acceleration and long stopping distances.'] };
    },
  },
  {
    id: 'j3', title: 'Job 3: Steel for the high-rise', blurb: 'Forklift steel at the factory, deliver to the construction site.',
    build(n) {
      const map = careerMap();
      const ext = chainExtent(n, false);
      for (let i = 0; i < RIGS[n].n * 2; i++) map.pallets.push({ x: 100 + (i % 3) * 8, y: 180 + Math.floor(i / 3) * 10, h: 0, type: 'steel', z: 0 });
      const site = makeBay(920, 405, Math.PI / 2, 4.6, ext.len + 4, 'trailers', 'CRANE');
      addCrane(map, site);
      return { map, start: [145, 200, -Math.PI / 2], stages: [{ type: 'load', zone: 1 }, { type: 'deliver', bay: site, where: 'Construction site (east)' }],
        tips: ['Steel is dense: every pack adds 3.5 t.', 'Find your way out of the factory yard without clipping the gate.'] };
    },
  },
];

// ---------------------------------------------------------------- radio
// Built-in dial: Australian country streams listed (and passing checks) on radio-browser.info, Dec 2026.
// Each rig tunes to its own station first (see RIG_STATION).
const DEFAULT_STATIONS = [
  { name: 'Truck Driving Country (ADRN)', url: 'http://abm21.com.au:8000/CONTAINER24' },
  { name: 'iHeartCountry Australia', url: 'http://playerservices.streamtheworld.com/api/livestream-redirect/ARN_IHRT9.mp3' },
  { name: 'KIX Country', url: 'http://playerservices.streamtheworld.com/api/livestream-redirect/KIXCOUNTRY.mp3' },
  { name: 'Aussie Country Radio (ADRN)', url: 'http://www.abmbackup.com.au:8000/ACR' },
  { name: "Tamworth's 88.9 FM", url: 'https://stream.889fmtamworth.com.au/stream' },
  { name: 'Totally Radio Country', url: 'http://playerservices.streamtheworld.com/api/livestream-redirect/T_RAD_COUNTRY_S01.mp3' },
  { name: 'Nova Fresh Country', url: 'http://playerservices.streamtheworld.com/api/livestream-redirect/NOVA_POPUP1_AAC128.aac' },
  { name: 'Country 1980s (ADRN)', url: 'http://abm21.com.au:8000/CONTAINER136' },
  { name: 'Casey Radio 97.7 (Melbourne)', url: 'https://28863.live.streamtheworld.com/3SERAAC.aac' },
  { name: 'Howdy FM', url: 'https://listen.howdyfm.com/listen/howdyfm/stream.aac' },
  { name: 'ABC Country', url: 'https://mediaserviceslive.akamaized.net/hls/live/2038322/abccountry/index.m3u8' },
];
const RIG_STATION = { 1: 0, 2: 1, 3: 2, 4: 3, 5: 4 };
const Radio = {
  stations: DEFAULT_STATIONS.slice(), idx: 0, fails: 0, level: 0.5, audio: new Audio(), on: true, loaded: false, msg: '', msgT: 0,
  async load() {
    if (this.loaded) return; this.loaded = true;
    const hosts = ['de1.api.radio-browser.info', 'de2.api.radio-browser.info', 'nl1.api.radio-browser.info', 'at1.api.radio-browser.info', 'all.api.radio-browser.info'];
    for (const host of hosts) {
      try {
        const res = await fetch(`https://${host}/json/stations/search?countrycode=AU&tag=country&hidebroken=true&order=clickcount&reverse=true&limit=25`);
        if (!res.ok) continue;
        const list = await res.json();
        const https = location.protocol === 'https:';
        const seen = new Set();
        for (const s of list) {
          const url = s.url_resolved || s.url;
          if (!url || (https && !url.startsWith('https:')) || seen.has(s.name)) continue;
          seen.add(s.name); if (!this.stations.some(x => x.url === url)) this.stations.push({ name: s.name.trim(), url });
        }
        break;
      } catch (e) { /* try next mirror */ }
    }
    
  },
  add(name, url) { this.stations.push({ name, url }); },
  flash(m) { this.msg = m; this.msgT = 4; },
  tune(i, auto) {
    if (!auto) this.fails = 0;
    if (!this.stations.length) { this.flash('Radio: static... no stations'); return; }
    this.idx = ((i % this.stations.length) + this.stations.length) % this.stations.length;
    const s = this.stations[this.idx];
    this.audio.src = s.url;
    if (this.on) this.audio.play().catch(() => this.flash(window.top !== window
      ? 'Radio is blocked inside the claude.ai viewer. Open the downloaded index.html to hear it.'
      : `${s.name}: stream refused, press R`));
    this.flash(`📻 ${s.name}`);
  },
  toggle() { this.on = !this.on; if (this.on) this.tune(this.idx); else { this.audio.pause(); this.flash('Radio off'); } },
  setVolume(v) { this.audio.volume = clamp(v, 0, 1); },
};
Radio.audio.crossOrigin = null;
// a dead or unsupported stream skips to the next station (gives up after a full lap)
Radio.audio.addEventListener('error', () => {
  if (!Radio.on || !Radio.audio.src) return;
  if (++Radio.fails >= Radio.stations.length) { Radio.flash('Radio: no station would play'); return; }
  Radio.flash(`${Radio.stations[Radio.idx].name}: off air, retuning...`);
  setTimeout(() => Radio.tune(Radio.idx + 1, true), 800);
});
Radio.audio.addEventListener('playing', () => { Radio.fails = 0; });

// ---------------------------------------------------------------- engine sound
const Sfx = {
  ctx: null, osc: null, gain: null, beep: null, beepGain: null,
  init() {
    if (this.ctx) return;
    try {
      this.ctx = new (window.AudioContext || window.webkitAudioContext)();
      const lp = this.ctx.createBiquadFilter(); lp.type = 'lowpass'; lp.frequency.value = 650; this.lp = lp;
      this.osc = this.ctx.createOscillator(); this.osc.type = 'sawtooth';
      this.gain = this.ctx.createGain(); this.gain.gain.value = 0;
      this.osc.connect(lp); lp.connect(this.gain); this.gain.connect(this.ctx.destination); this.osc.start();
      // diesel rumble: a square-wave sub an octave down, mixed in under the main note
      this.sub = this.ctx.createOscillator(); this.sub.type = 'square'; this.sub.connect(lp); this.sub.start();
      this.beep = this.ctx.createOscillator(); this.beep.frequency.value = 1150; this.beep.type = 'square';
      this.beepGain = this.ctx.createGain(); this.beepGain.gain.value = 0;
      this.beep.connect(this.beepGain); this.beepGain.connect(this.ctx.destination); this.beep.start();
    } catch (e) { this.ctx = null; }
  },
  update(rpm, load, reversing, t, active) {
    if (!this.ctx) return;
    const now = this.ctx.currentTime;
    this.osc.frequency.setTargetAtTime(rpm / 60 * 3, now, 0.05); this.sub.frequency.setTargetAtTime(rpm / 60 * 1.5, now, 0.05);
    this.lp.frequency.setTargetAtTime(500 + load * 900, now, 0.1);
    this.gain.gain.setTargetAtTime(active ? 0.16 + load * 0.14 : 0.04, now, 0.1);
    this.beepGain.gain.setTargetAtTime(reversing && (t % 1) < 0.45 ? 0.09 : 0, now, 0.01);
  },
};

// ---------------------------------------------------------------- game state
const cv = document.getElementById('game');
const ctx = cv.getContext('2d');
let W = 0, H = 0, DPR = 1;
function resize() { DPR = window.devicePixelRatio || 1; W = innerWidth; H = innerHeight; cv.width = W * DPR; cv.height = H * DPR; }
addEventListener('resize', resize); resize();

const keys = {};
let G = null;           // current game
let rigN = 1, levelIdx = 0;
let paused = true;

function newGame(li) {
  levelIdx = li; if (typeof AP !== 'undefined') apStop();
  const L = LEVELS[li].build(rigN);
  const units = buildChain(rigN);
  placeChain(units, ...L.start);
  // loading made quick: stage one pallet straight across from each deck slot, on the driver's (right) side
  if (L.stages.some(st => st.type === 'load')) {
    const types = L.map.pallets.map(p => p.type); L.map.pallets.length = 0; let i = 0;
    units.forEach(u => (u.slots || []).forEach((lx, k) => {
      const rx = -Math.sin(u.h), ry = Math.cos(u.h);
      const sx = u.x + Math.cos(u.h) * lx, sy = u.y + Math.sin(u.h) * lx;
      L.map.pallets.push({ x: sx + rx * 10, y: sy + ry * 10, h: u.h + Math.PI / 2, type: types[i++ % Math.max(1, types.length)] || 'bricks', z: 0 });
    }));
  }
  const zones = L.map.zones;
  G = {
    level: LEVELS[li], map: L.map, stages: L.stages, stage: 0, tips: L.tips,
    units, prev: null, v: 0, steer: 0, gear: 'D', gearNo: 1, shiftT: 0, parkBrake: false,
    rpm: 700, throttle: 0, holdSteer: false,
    mode: 'truck', fork: null, zones,
    coach: !!L.coach, t: 0, stillT: 0, pullUps: 0, bumps: 0, jackknifes: 0, bumpCool: 0,
    msg: '', msgT: 0, shake: 0, zoomMul: 1, cam: { x: L.start[0], y: L.start[1] },
    crane: null, delivered: 0, done: false, lastDir: 0,
  };
  setMsg(L.tips[0], 6);
}
function setMsg(m, t = 3) { G.msg = m; G.msgT = t; }
function curStage() { return G.stages[G.stage]; }
function cargoMass() { let m = 0; G.units.forEach(u => u.cargo.forEach(c => { if (c) m += CARGO[c.type].mass; })); return m; }
function totalMass() { return G.units.reduce((m, u) => m + u.mass, 0) + cargoMass(); }
function trailers() { return G.units.filter(u => u.slots); }
function freeSlots() { let n = 0; trailers().forEach(t => t.cargo.forEach(c => { if (!c) n++; })); return n; }
function inZone(x, y) { return G.zones.findIndex(z => x >= z.x0 && x <= z.x1 && y >= z.y0 && y <= z.y1); }

// ---------------------------------------------------------------- input
addEventListener('keydown', e => {
  if (['ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight', ' '].includes(e.key)) e.preventDefault();
  const k = e.key.toLowerCase();
  if (k === '?' || (k === '/' && e.shiftKey)) { if (!e.repeat) toggleHelp(); return; }
  if (keys[k]) return; keys[k] = true;
  if (!G || paused) return;
  if (k === 'escape') { if (helpOpen) { toggleHelp(); return; } showMenu(); return; }
  if (k === 'backspace') { newGame(levelIdx); return; }
  if (k === 'g') { G.coach = !G.coach; setMsg(G.coach ? 'Coach view ON' : 'Coach view OFF', 1.5); }
  if (k === 'h') { G.holdSteer = !G.holdSteer; setMsg(G.holdSteer ? 'Steering hold ON: the wheel stays where you leave it' : 'Steering hold OFF: wheel self-centres', 2.5); }
  if (k === 'r') Radio.tune(Radio.idx + 1);
  if (k === 'q') Radio.tune(Radio.idx - 1);
  if (k === 'm') Radio.toggle();
  if (k === '-' || k === '=' || k === '+') { Radio.level = clamp(Radio.level + (k === '-' ? -0.1 : 0.1), 0, 1); Radio.flash(`Radio volume ${Math.round(Radio.level * 10)}/10`); }
  if (AP.on && ['w', 'a', 's', 'd', 'arrowup', 'arrowdown', 'arrowleft', 'arrowright'].includes(k)) apStop('Solution stopped: back to where you were');
  if (k === 'p') apToggle();
  if (k === 'e') toggleForklift();
  if (k === ' ') { if (G.mode === 'fork') forkAction(); else { G.parkBrake = !G.parkBrake; } }
});
addEventListener('keyup', e => { keys[e.key.toLowerCase()] = false; });
addEventListener('wheel', e => { if (G) G.zoomMul = clamp(G.zoomMul * (e.deltaY > 0 ? 0.9 : 1.1), 0.35, 3); }, { passive: true });
const kd = (...ks) => ks.some(k => keys[k]);

// ---------------------------------------------------------------- forklift
// where you swap between cab and forklift: beside the cab on the driver's (right) side
function cabSpot() { const t = G.units[0]; const fx = t.front - 2; return [t.x + Math.cos(t.h) * fx - Math.sin(t.h) * 4.5, t.y + Math.sin(t.h) * fx + Math.cos(t.h) * 4.5]; }
function toggleForklift() {
  if (G.mode === 'truck') {
    if (Math.abs(G.v) > 0.3) { setMsg('Stop the truck first', 2); return; }
    const t = G.units[0];
    const zi = inZone(t.x, t.y);
    if (zi < 0) { setMsg('No forklift here. Forklifts live at the depot and factory yards.', 3); return; }
    const z = G.zones[zi];
    const [cx, cy] = cabSpot();
    if (!G.fork || G.fork.zone !== zi) G.fork = { x: cx, y: cy, h: t.h + Math.PI / 2, v: 0, steer: 0, lift: 0, carry: null, zone: zi };
    G.mode = 'fork'; G.parkBrake = true;
    setMsg('On the forklift. Rear-wheel steering: the tail swings wide!', 3);
  } else {
    const t = G.units[0], f = G.fork;
    const [cx, cy] = cabSpot(); void t;
    if (dist(f.x, f.y, cx, cy) > 5) { setMsg('Park the forklift on the flashing CAB marker beside the cab', 2.5); return; }
    if (f.carry) { setMsg('Put the load down first', 2); return; }
    G.mode = 'truck';
    setMsg('Back in the cab', 1.5);
  }
}
const FORK = { L: 1.7, front: 0.5, rear: -2.4, w: 1.3, tip: 1.75, mid: 1.15 };
function forkPoint(f) { return [f.x + Math.cos(f.h) * FORK.mid, f.y + Math.sin(f.h) * FORK.mid]; }
function forkAction() {
  const f = G.fork; const [fx, fy] = forkPoint(f);
  if (Math.abs(f.v) > 0.6) { setMsg('Slow down before working the forks', 1.5); return; }
  if (!f.carry) {
    // pick from ground
    let best = null, bd = 2.0;
    for (const p of G.map.pallets) {
      const d = dist(fx, fy, p.x, p.y); let ad = Math.abs(wrap(p.h - f.h)); ad = Math.min(ad, Math.PI - ad);
      if (d < bd && (ad < 35 * DEG || Math.abs(ad - Math.PI / 2) < 35 * DEG)) { best = p; bd = d; }
    }
    if (best) { G.map.pallets.splice(G.map.pallets.indexOf(best), 1); f.carry = best; setMsg(`${CARGO[best.type].label} up!`, 1.2); return; }
    // pick from a trailer deck
    for (const u of trailers()) u.cargo.forEach((c, k) => {
      if (f.carry || !c || c.type === 'container') return; const [sx, sy] = slotPos(u, k);
      if (dist(fx, fy, sx, sy) < 1.8) { f.carry = { type: c.type, h: f.h }; u.cargo[k] = null; }
    });
    if (!f.carry) setMsg('Nothing on the forks. Line up square and drive the forks under a pallet.', 2);
  } else {
    for (const u of trailers()) for (let k = 0; k < u.cargo.length; k++) {
      if (u.cargo[k]) continue; const [sx, sy] = slotPos(u, k);
      if (dist(fx, fy, sx, sy) < 2.6) { u.cargo[k] = { type: f.carry.type }; f.carry = null; setMsg(`Loaded. ${freeSlots()} slot(s) to go`, 1.6); return; }
    }
    G.map.pallets.push({ x: fx, y: fy, h: f.h, type: f.carry.type, z: 0 }); f.carry = null; setMsg('Set down on the ground', 1.2);
  }
}
function forkCorners(f) { return unitCorners({ x: f.x, y: f.y, h: f.h, front: FORK.front, rear: FORK.rear, w: FORK.w }); }
function updateForklift(dt) {
  const f = G.fork;
  const thr = kd('w', 'arrowup') ? 1 : 0, rev = kd('s', 'arrowdown') ? 1 : 0;
  const target = thr ? 4.5 : rev ? -2.8 : 0;
  f.v += clamp(target - f.v, -4 * dt, (target === 0 ? 4 : 1.8) * dt);
  const sIn = (kd('d', 'arrowright') ? 1 : 0) - (kd('a', 'arrowleft') ? 1 : 0);
  f.steer = clamp(f.steer + (sIn ? sIn * 2.2 * dt : -Math.sign(f.steer) * Math.min(Math.abs(f.steer), 2.5 * dt)), -0.95, 0.95);
  const old = { x: f.x, y: f.y, h: f.h };
  f.h += f.v / FORK.L * Math.tan(f.steer) * dt;
  f.x += Math.cos(f.h) * f.v * dt; f.y += Math.sin(f.h) * f.v * dt;
  const c = forkCorners(f);
  const hit = G.map.buildings.some(b => !b.park && obbVsRect(c, b)) || G.units.some(u => satOBB(c, unitCorners(u)));
  if (hit || f.x < 1 || f.y < 1 || f.x > G.map.w - 1 || f.y > G.map.h - 1) { Object.assign(f, old); f.v = -f.v * 0.2; }
  f.lift = lerp(f.lift, f.carry ? 1 : 0, dt * 3);
  if (f.carry) { const [fx, fy] = forkPoint(f); f.carry.x = fx; f.carry.y = fy; f.carry.h = f.h; }
}
function satOBB(a, b) {
  for (const poly of [a, b]) for (let i = 0; i < 2; i++) {
    const ax = poly[i + 1][0] - poly[i][0], ay = poly[i + 1][1] - poly[i][1];
    let a0 = Infinity, a1 = -Infinity, b0 = Infinity, b1 = -Infinity;
    for (const [x, y] of a) { const p = x * ax + y * ay; a0 = Math.min(a0, p); a1 = Math.max(a1, p); }
    for (const [x, y] of b) { const p = x * ax + y * ay; b0 = Math.min(b0, p); b1 = Math.max(b1, p); }
    if (a1 < b0 || b1 < a0) return false;
  }
  return true;
}

// ---------------------------------------------------------------- truck physics
// Longitudinal model: power-limited tractive force through an automated
// 18-speed box (with torque interruption on each shift), rolling resistance
// and aerodynamic drag. ~450 kW (600 hp), typical for an Aussie road train prime mover.
const ENGINE_P = 450000, MAX_TRACTION = 75000, CRR = 0.0065, CDA = 7.5, G0 = 9.81;
const GEAR_TOP = [0, 2.2, 3.2, 4.4, 5.8, 7.2, 8.8, 10.4, 12.2, 14.2, 16.4, 18.6, 21, 23.5, 26, 28, 30, 31.5, 33]; // m/s at 1900 rpm
function updateTruck(dt) {
  const m = totalMass();
  const fwdKey = kd('w', 'arrowup'), backKey = kd('s', 'arrowdown');
  const active = G.mode === 'truck';
  let throttle = 0, brake = 0, apCmd = null;
  if (active && AP.on) {
    apCmd = apControl(dt); throttle = apCmd.throttle; brake = apCmd.brake;
    if (apCmd.dir && Math.abs(G.v) < 0.15 && (apCmd.dir < 0) !== (G.gear === 'R')) {
      if (apCmd.dir > 0 && curStage() && curStage().bay && G.gear === 'R') G.pullUps++;
      G.gear = apCmd.dir < 0 ? 'R' : 'D'; G.gearNo = 1;
    }
    if (throttle) G.parkBrake = false;
  } else if (active) {
    if (G.gear === 'D') { throttle = fwdKey ? 1 : 0; brake = backKey ? 1 : 0; if (backKey && Math.abs(G.v) < 0.15) { G.gear = 'R'; setMsg('Reverse selected  *beep beep*', 1.2); } }
    else { throttle = backKey ? 1 : 0; brake = fwdKey ? 1 : 0; if (fwdKey && Math.abs(G.v) < 0.15) { G.gear = 'D'; G.gearNo = 1; if (curStage() && curStage().bay) G.pullUps++; setMsg('Drive', 1); } }
    if (throttle) G.parkBrake = false;
  }
  if (G.parkBrake) brake = 1;
  const dir = G.gear === 'R' ? -1 : 1;
  const sp = Math.abs(G.v);
  // automated gearbox
  if (G.gear === 'D') {
    if (G.shiftT > 0) G.shiftT -= dt;
    else if (G.gearNo < 18 && sp > GEAR_TOP[G.gearNo] * 0.92 && throttle) { G.gearNo++; G.shiftT = 0.45; }
    else if (G.gearNo > 1 && sp < GEAR_TOP[G.gearNo - 1] * 0.7) { G.gearNo--; }
    G.rpm = clamp(650 + 1250 * sp / GEAR_TOP[G.gearNo], 650, 2100);
  } else G.rpm = clamp(650 + 1250 * sp / 2.4, 650, 2100);
  let F = 0;
  if (throttle && G.shiftT <= 0) F = Math.min(MAX_TRACTION, ENGINE_P / Math.max(sp, 0.5)) * throttle * (G.gear === 'R' ? 0.35 : 1);
  if (G.gear === 'R' && sp > 2.6) F = 0;
  const resist = CRR * m * G0 + 0.5 * 1.2 * CDA * G.v * G.v;
  const brakeF = brake * 0.55 * m * G0;
  // apply along the travel direction
  let a = (dir * F) / m;
  const opp = resist + brakeF;
  const vNew = G.v + a * dt;
  const dec = opp / m * dt;
  G.v = Math.abs(vNew) <= dec ? (throttle ? vNew : 0) : vNew - Math.sign(vNew) * dec;
  if (!throttle && Math.abs(G.v) < 0.02) G.v = 0;
  G.throttle = throttle;

  // steering: ~2 s lock to lock, self-centring unless hold is on
  const sIn = active ? (kd('d', 'arrowright') ? 1 : 0) - (kd('a', 'arrowleft') ? 1 : 0) : 0;
  const MAXS = 38 * DEG;
  if (apCmd) G.steer += clamp(apCmd.steer - G.steer, -40 * DEG * dt, 40 * DEG * dt);  // autopilot turns the wheel at a human rate
  else if (sIn) G.steer += sIn * 40 * DEG * dt * (G.v > 8 ? 0.5 : 1);
  else if (!G.holdSteer && Math.abs(G.v) > 0.05) G.steer -= Math.sign(G.steer) * Math.min(Math.abs(G.steer), (0.4 + Math.abs(G.v) * 0.06) * dt);
  const speedLimit = MAXS * clamp(1.25 - Math.abs(G.v) / 25, 0.25, 1);
  G.steer = clamp(G.steer, -speedLimit, speedLimit);

  // kinematics with sub-steps
  const save = G.units.map(u => ({ x: u.x, y: u.y, h: u.h }));
  const t = G.units[0];
  const ds = G.v * dt;
  const n = Math.max(1, Math.ceil(Math.abs(ds) / 0.05));
  for (let i = 0; i < n; i++) {
    const s = ds / n;
    t.h += s / t.L * Math.tan(G.steer);
    t.x += Math.cos(t.h) * s; t.y += Math.sin(t.h) * s;
    followChain(G.units);
  }
  // jackknife check
  for (let i = 1; i < G.units.length; i++) {
    const art = Math.abs(wrap(G.units[i - 1].h - G.units[i].h));
    const was = Math.abs(wrap(save[i - 1].h - save[i].h));
    const lim = G.units[i].kind === 'dolly' || G.units[i - 1].kind === 'dolly' ? 75 * DEG : 88 * DEG;
    if (art > lim && art > was) {
      if (G.v > 0) { G.steer *= 0.5; break; } // forward: cab touches the trailer, so the wheel can't turn tighter; driving on straightens it
      G.units.forEach((u, k) => Object.assign(u, save[k]));
      G.v = 0; G.jackknifes++; G.shake = 0.6;
      setMsg('JACKKNIFE! Pull forward (W) to straighten out.', 2.5); break;
    }
  }
  // collisions
  if (G.bumpCool > 0) G.bumpCool -= dt;
  let hit = false;
  for (const u of G.units) {
    const c = unitCorners(u);
    if (c.some(([x, y]) => x < 0 || y < 0 || x > G.map.w || y > G.map.h)) { hit = true; break; }
    if (G.map.buildings.some(b => !b.park && obbVsRect(c, b))) { hit = true; break; }
  }
  if (G.mode === 'fork' && G.fork && G.units.some(u => satOBB(unitCorners(u), forkCorners(G.fork)))) hit = true;
  if (hit) {
    G.units.forEach((u, k) => Object.assign(u, save[k]));
    if (Math.abs(G.v) > 0.6 && G.bumpCool <= 0) { G.bumps++; G.bumpCool = 1; G.shake = Math.min(1, Math.abs(G.v) / 8); setMsg(Math.abs(G.v) > 5 ? 'CRUNCH! That will come out of your pay.' : 'Bump!', 1.5); }
    G.v = -G.v * 0.15;
  }
  // count direction changes for stats
  return { m };
}

// ---------------------------------------------------------------- stage logic
function updateStage(dt) {
  const st = curStage(); if (!st || G.done) return;
  if (G.crane) { updateCrane(dt); return; }
  if (st.type === 'load') {
    if (freeSlots() === 0 && G.mode === 'truck') { nextStage('Fully loaded. Hit the road!'); }
    else if (freeSlots() === 0 && G.mode === 'fork' && !G.toldCab) { G.toldCab = true; setMsg('All loaded! Park the forklift on the blue CAB marker and press E', 4); }
  } else if (st.bay) {
    if (st.type === 'deliver' && freeSlots() === trailers().length * 2 && !trailers().some(t => t.cargo.some(c => c))) { /* empty: allowed but pointless */ }
    const chk = bayCheck(st.bay, G.units);
    G.bayChk = chk;
    if (chk.ok && Math.abs(G.v) < 0.05 && G.mode === 'truck') {
      G.stillT += dt;
      if (G.stillT > 1.2) {
        if (AP.on) { apDemoDone(); return; }   // solution demo: show the result, then hand the rig back where it was
        if (st.type === 'park') { finish(); return; }
        startCrane(st);
      }
    } else G.stillT = 0;
  }
}
function nextStage(msg) {
  G.stage++; G.stillT = 0; G.bayChk = null;
  if (G.stage >= G.stages.length) finish(); else setMsg(msg, 3);
}
function startCrane(st) {
  const items = [];
  if (st.type === 'deliver') {
    trailers().forEach(u => u.cargo.forEach((c, k) => { if (c) items.push({ u, k, c, out: true }); }));
    if (!items.length) { setMsg('Nothing on the deck to unload! Go get the load first.', 3); G.stillT = -3; return; }
  } else {
    let ci = 0;
    trailers().forEach(u => { u.cargo = [null, null]; items.push({ u, k: 0, c: { type: 'container', color: CONTAINER_COLORS[ci++ % 5] }, out: false }); });
  }
  G.parkBrake = true;
  G.crane = { items, i: 0, t: 0, bay: st.bay };
  setMsg(st.type === 'deliver' ? 'Spot on! Crane is unloading...' : 'Spot on! Crane is loading...', 3);
}
function updateCrane(dt) {
  const cr = G.crane; cr.t += dt;
  const it = cr.items[cr.i];
  if (cr.t > 1.4) {
    if (it.out) it.u.cargo[it.k] = null; else { it.u.cargo = [it.c, null]; }
    cr.i++; cr.t = 0;
    if (cr.i >= cr.items.length) {
      const wasDeliver = curStage().type === 'deliver';
      G.crane = null; G.parkBrake = false;
      if (wasDeliver) G.delivered += cr.items.length;
      nextStage('Loaded! Follow the arrow to the drop-off.');
    }
  }
}
function finish() {
  G.done = true;
  const time = G.t;
  const base = 400 + RIGS[rigN].n * 250 + (RIGS[rigN].coupling === 'A') * 200 + G.level.id.startsWith('j') * 600;
  const pay = Math.max(50, Math.round(base - G.bumps * 60 - G.jackknifes * 120 - G.pullUps * 25 - Math.max(0, time - 120) * 1));
  const best = JSON.parse(localStorage.getItem('oh_best') || '{}'); const key = `${G.level.id}_${rigN}`;
  const isBest = !best[key] || pay > best[key]; if (isBest) { best[key] = pay; localStorage.setItem('oh_best', JSON.stringify(best)); }
  const praise = G.bumps + G.jackknifes === 0 && G.pullUps <= 1 ? 'Textbook. Good on ya, mate!' : G.bumps > 3 ? 'She\'ll be right... the panel beater will be thrilled.' : 'Not bad for a day\'s work.';
  document.getElementById('resTitle').textContent = G.level.title.replace(/^.*?: /, '') + ': done';
  document.getElementById('resBody').innerHTML = `<p>${praise}</p>
    <table class="keys"><tr><td>Rig</td><td>${RIGS[rigN].name}</td></tr>
    <tr><td>Time</td><td>${Math.floor(time / 60)}:${String(Math.floor(time % 60)).padStart(2, '0')}</td></tr>
    <tr><td>Pull-ups (forward corrections)</td><td>${G.pullUps}</td></tr>
    <tr><td>Bumps</td><td>${G.bumps}</td></tr><tr><td>Jackknifes</td><td>${G.jackknifes}</td></tr>
    <tr><td>Pay</td><td><b>$${pay}</b>${isBest ? ' (personal best)' : ''}</td></tr></table>`;
  document.getElementById('resNext').style.display = levelIdx < LEVELS.length - 1 ? '' : 'none';
  setTimeout(() => { paused = true; document.getElementById('result').classList.remove('hidden'); }, 600);
}

// ---------------------------------------------------------------- coach maths
// Steady-state reversing: with the hitch near the drive axle, the articulation
// angle γ between tractor and trailer changes as
//     dγ/dt = v · ( tan δ / L  −  sin γ / D )
// so the steering angle that HOLDS γ constant is  δ_hold = atan( L·sin γ / D ).
function holdSteer(gamma) { const u = G ? G.units : buildChain(1); return Math.atan(u[0].L * Math.sin(gamma) / u[1].D); }
function predictPath(dir, meters) {
  const u = G.units.map(x => ({ ...x }));
  const paths = u.map(() => []); let jk = false;
  const step = 0.3 * dir;
  for (let d = 0; d < meters; d += 0.3) {
    u[0].h += step / u[0].L * Math.tan(G.steer);
    u[0].x += Math.cos(u[0].h) * step; u[0].y += Math.sin(u[0].h) * step;
    followChain(u);
    for (let i = 1; i < u.length; i++) if (Math.abs(wrap(u[i - 1].h - u[i].h)) > 80 * DEG) jk = true;
    if (Math.round(d / 0.3) % 3 === 0) u.forEach((x, i) => { const rx = x.x + Math.cos(x.h) * x.rear, ry = x.y + Math.sin(x.h) * x.rear; paths[i].push([rx, ry]); });
    if (jk) break;
  }
  return { paths, jk };
}
function coachHint() {
  if (G.mode !== 'truck' || G.units.length < 2) return '';
  const gam = wrap(G.units[0].h - G.units[1].h);
  const hs = holdSteer(gam);
  if (G.gear !== 'R') return '';
  const side = gam > 0 ? 'LEFT' : 'RIGHT';
  if (Math.abs(gam) > 50 * DEG) return `Articulation ${Math.round(Math.abs(gam) / DEG)}° and growing risk: steer ${gam > 0 ? 'RIGHT' : 'LEFT'} hard to follow the trailer, or pull forward.`;
  if (Math.abs(gam) < 3 * DEG) return 'Trailer straight. Small inputs: hand at the bottom of the wheel, move it the way you want the trailer rear to go.';
  const beyond = (G.steer - hs) * Math.sign(gam);
  return beyond > 0.02 ? 'Wheel is past HOLD: the articulation is shrinking (you are following the trailer).'
    : `Articulation is growing (trailer cab-side: ${side}). To stop it, steer past the HOLD mark (${Math.round(hs / DEG)}°).`;
}


// ---------------------------------------------------------------- show solution (autopilot demo)
// A demonstration only: it never completes the job. When it finishes (or you stop it) the rig, the
// clock and your stats are put back exactly as they were, and it is your turn.
// Parks the rig (within AP_RANGE metres of the bay) using the same maths the coach view teaches:
//  1. SETUP: pull forward along the bay's centre line until the whole rig is straight in front of it.
//  2. REVERSE: aim the LAST trailer at a point on the line behind it, then work forward through the
//     chain: each trailer is steered by the articulation angle of the unit in front of it
//     (to swing a trailer one way, the unit ahead must sit at an angle the other way), and finally the
//     wheel angle is the HOLD angle for the wanted articulation plus a correction.
//  3. PULL-UP: if any angle gets too big or the trailer wanders off the line, drive forward and retry.
const APK = { vr: 1.4, qy: 1, qh: 4, qg: 1, r: 8 };
// Linear-quadratic regulator for reversing, built from the game's own trailer model:
// linearise one 0.25 m reverse step around "dead straight on the line" by finite differences,
// then solve the discrete Riccati equation. Works for any chain: semi, B-double/triple, dollies.
const apGainCache = {};
function apGains() {
  const key = rigN + JSON.stringify(APK); if (apGainCache[key]) return apGainCache[key];
  const U0 = buildChain(rigN), N = U0.length - 1, nx = N + 2, ds = -0.25;
  const build = xs => {
    const U = buildChain(rigN), l = U[N]; l.x = 0; l.y = xs[0]; l.h = xs[1];
    for (let i = N; i >= 1; i--) {
      const u = U[i], f = U[i - 1]; const hx = u.x + Math.cos(u.h) * u.D, hy = u.y + Math.sin(u.h) * u.D;
      f.h = u.h + xs[1 + i]; f.x = hx - Math.cos(f.h) * f.hitch; f.y = hy - Math.sin(f.h) * f.hitch;
    }
    return U;
  };
  const step = (xs, d) => {
    const U = build(xs), t = U[0];
    for (let k = 0; k < 5; k++) { t.h += ds / 5 / t.L * Math.tan(d); t.x += Math.cos(t.h) * ds / 5; t.y += Math.sin(t.h) * ds / 5; followChain(U); }
    return [U[N].y, U[N].h, ...U.slice(1).map((u, i) => wrap(U[i].h - u.h))];
  };
  const z = new Array(nx).fill(0), base = step(z, 0), eps = 1e-4;
  const A = [...Array(nx)].map(() => new Array(nx).fill(0)), Bv = new Array(nx);
  for (let j = 0; j < nx; j++) { const x = z.slice(); x[j] = eps; const r = step(x, 0); for (let i = 0; i < nx; i++) A[i][j] = (r[i] - base[i]) / eps; }
  { const r = step(z, eps); for (let i = 0; i < nx; i++) Bv[i] = (r[i] - base[i]) / eps; }
  const Q = [APK.qy, APK.qh, ...new Array(N).fill(APK.qg)];
  let P = [...Array(nx)].map((_, i) => [...Array(nx)].map((_, j) => i === j ? Q[i] : 0));
  let K = new Array(nx).fill(0);
  const mv = (M, v) => M.map(row => row.reduce((a, m, j) => a + m * v[j], 0));
  // value iteration in Joseph form (numerically stable: the plain form drifts to a non-stabilising answer)
  for (let it = 0; it < 8000; it++) {
    const PB = mv(P, Bv); const sd = APK.r + Bv.reduce((a, b, i) => a + b * PB[i], 0);
    K = A[0].map((_, j) => PB.reduce((a, pb, i) => a + pb * A[i][j], 0) / sd);
    const Acl = A.map((row, i) => row.map((v, j) => v - Bv[i] * K[j]));
    const PAcl = P.map(row => Acl[0].map((_, j) => row.reduce((a, p, k) => a + p * Acl[k][j], 0)));
    P = Acl[0].map((_, i) => Acl[0].map((_, j) => (i === j ? Q[i] : 0) + APK.r * K[i] * K[j] + Acl.reduce((a, row, k) => a + row[i] * PAcl[k][j], 0)));
  }
  apGains.dbg = { A, Bv }; return (apGainCache[key] = K);
}
const AP_RANGE = 120;
const AP = { on: false, setupFrom: null, phase: '', note: '', route: null, rs: { i: 0 }, stage: -1, crewT: 0, stuckT: 0 };
function apToggle() {
  if (!G || G.done) return;
  if (AP.on) { apStop('Solution stopped: back to where you were'); return; }
  const st = curStage();
  if (!st || !st.bay) { setMsg('The solution demo shows how to park. Load up first, then drive to the bay.', 3); return; }
  if (G.mode === 'fork') { setMsg('Hop back in the cab first (E)', 2); return; }
  const t = G.units[0], b = st.bay, d = Math.round(dist(t.x, t.y, b.mx + b.dx * b.len / 2, b.my + b.dy * b.len / 2));
  if (d > AP_RANGE) { setMsg(`Get within ${AP_RANGE} m of the bay to see the parking solution (you are ${d} m away).`, 3.5); return; }
  AP.snap = { units: G.units.map(u => ({ x: u.x, y: u.y, h: u.h })), keep: ['v', 'steer', 'gear', 'gearNo', 'parkBrake', 'pullUps', 'bumps', 'jackknifes', 't', 'coach', 'holdSteer'].map(k => [k, G[k]]) };
  AP.on = true; AP.retries = 0; AP.phase = ''; AP.route = null; AP.stage = -1; AP.note = 'Thinking...';
  G.coach = true; G.holdSteer = false;
  setMsg('SOLUTION: watch the steering bar, the angles and the coach lines. Nothing here counts.', 3.5);
}
function apStop(m) {
  const was = AP.on; AP.on = false; AP.route = null;
  if (was && AP.snap) {   // rewind: the demo leaves no trace
    G.units.forEach((u, i) => Object.assign(u, AP.snap.units[i])); AP.snap.keep.forEach(([k, v]) => { G[k] = v; });
    G.stillT = 0; G.bayChk = null; AP.snap = null;
  }
  if (m) setMsg(m, 3);
}
function apDemoDone() { apStop("That's the solution. Rig is back where you left it: your turn!"); }
function ppSteer(tx, ty) {  // pure pursuit for driving forward
  const t = G.units[0]; const dx = tx - t.x, dy = ty - t.y;
  const alpha = wrap(Math.atan2(dy, dx) - t.h);
  if (Math.abs(alpha) > Math.PI / 2) return Math.sign(alpha) * 38 * DEG;
  return Math.atan(2 * t.L * Math.sin(alpha) / Math.max(4, Math.hypot(dx, dy)));
}
function speedCmd(out, vt) {
  const sp = Math.abs(G.v);
  out.throttle = vt <= 0 ? 0 : clamp((vt - sp) * 0.9, 0, 1);
  out.brake = vt <= 0 ? 1 : clamp((sp - vt) * 0.5, 0, 1);
}
const deg = r => Math.round(r / DEG);
// reversing state relative to a straight line through (px,py) whose 'out' direction is outH
function lqrState(px, py, outH) {
  const U = G.units, last = U[U.length - 1];
  const ym = -(last.x - px) * Math.sin(outH) + (last.y - py) * Math.cos(outH);
  return [clamp(ym, -2.5, 2.5), clamp(wrap(last.h - outH), -0.6, 0.6), ...U.slice(1).map((u, i) => wrap(U[i].h - u.h))];
}
function lqrSteer(xs) { return clamp(-apGains().reduce((acc, k, i) => acc + k * xs[i], 0), -38 * DEG, 38 * DEG); }
function apControl(dt) {
  const out = { throttle: 0, brake: 1, steer: G.steer, dir: 0 };
  const st = curStage();
  if (!st || !st.bay) { apStop(); return out; }
  if (G.crane) { AP.note = 'Crane is working. Sit tight.'; return out; }
  if (AP.stage < 0) AP.stage = G.stage;
  if (AP.stage !== G.stage) { apStop(); return out; }
  const b = st.bay, U = G.units, t = U[0], last = U[U.length - 1];
  const fwdPark = b.rule === 'all';
  const arts = U.slice(1).map((u, i) => wrap(U[i].h - u.h));
  const [ul, vl] = bayLocal(b, last.x, last.y);
  const outH = b.a + Math.PI;                       // heading that points OUT of the bay
  const want = dir => { out.dir = dir; if ((dir < 0) !== (G.gear === 'R') && Math.abs(G.v) > 0.1) { out.throttle = 0; out.brake = 1; return false; } return true; };

  if (!AP.phase) {
    if (fwdPark) AP.phase = 'fpark';
    else {
      const ok = ul < 1 && Math.abs(vl) < 1.2 && Math.abs(wrap(last.h - outH)) < 12 * DEG && arts.every(a => Math.abs(a) < 12 * DEG);
      AP.phase = ok ? 'reverse' : 'setup';
    }
  }
  // stuck against something while driving forward: back off a few metres, then carry on
  if (AP.phase === 'setup' || AP.phase === 'fpark') {
    AP.fstuck = G.throttle > 0 && Math.abs(G.v) < 0.05 ? (AP.fstuck || 0) + dt : 0;
    if (AP.fstuck > 2.5) { AP.fstuck = 0; AP.resume = AP.phase; AP.phase = 'unstick'; AP.retries = (AP.retries || 0) + 1; AP.unstickFrom = [t.x, t.y]; AP.unstickLine = [last.x, last.y, last.h]; setMsg('Autopilot: blocked, backing off a bit', 2); }
  }
  if (AP.phase === 'unstick') {
    if (!want(-1)) return out;
    out.steer = lqrSteer(lqrState(...AP.unstickLine)); speedCmd(out, 0.8); AP.note = 'Backing off a few metres (keeping the trailers straight) to get a better line...';
    if (dist(t.x, t.y, ...AP.unstickFrom) > 10) { AP.phase = AP.resume; }
    return out;
  }
  if (AP.phase === 'fpark') {
    if (!want(1)) return out;
    const [ut] = bayLocal(b, t.x, t.y);
    const goal = b.len - 0.8 - t.front, rem = goal - ut;
    const tu = Math.max(ut + 10, 6);
    out.steer = ppSteer(b.mx + b.dx * tu, b.my + b.dy * tu);
    speedCmd(out, rem <= 0 ? 0 : clamp(Math.sqrt(2 * 0.6 * rem), 0.4, 7));
    AP.note = rem > 0 ? `Driving into the box on its centre line, braking early: ${rem.toFixed(1)} m to go.` : 'Stopped. Holding still for the check.';
    return out;
  }
  if (AP.phase === 'setup') {
    if (!want(1)) return out;
    const [ut] = bayLocal(b, t.x, t.y);
    const tu = Math.min(ut, 0) - Math.min(50, 14 + 10 * (AP.retries || 0));   // after a blocked attempt, aim further down the line for a gentler join
    out.steer = ppSteer(b.mx + b.dx * tu, b.my + b.dy * tu);
    const turning = Math.abs(out.steer) > 12 * DEG;
    speedCmd(out, turning ? 2.2 : 3.5);
    if (AP.setupFrom == null) AP.setupFrom = ut;
    const straight = arts.every(a => Math.abs(a) < 6 * DEG) && Math.abs(vl) < 0.9 && Math.abs(wrap(last.h - outH)) < 6 * DEG;
    const driven = AP.setupFrom - ut > 12;   // always pull forward a decent way before trying again
    AP.note = `Set-up: pulling forward along the bay's centre line so every trailer is straight (angles ${arts.map(a => deg(a) + '°').join(', ')}).`;
    if (driven && ((straight && ul < -2) || (ut < -(chainExtent(rigN, true).len + 160) && Math.abs(vl) < 2.5))) { AP.phase = 'reverse'; AP.stuckT = 0; AP.setupFrom = null; }
    return out;
  }
  // REVERSE
  if (!want(-1)) return out;
  const goal = b.len - 0.7 + last.rear;
  const rem = goal - ul;
  if (rem <= 0.05) {
    speedCmd(out, 0); AP.note = 'In the bay. Holding still while the check passes...';
    AP.waitT = (AP.waitT || 0) + dt;
    if (AP.waitT > 2.5 && !bayCheck(b, U).ok) { AP.waitT = 0; AP.phase = 'setup'; AP.setupFrom = null; setMsg('Autopilot: not quite square. Pull-up and try again', 2.5); }
    return out;
  }
  AP.waitT = 0;
  // LQR state feedback (see apGains): lateral offset of the last axle, heading of the last trailer,
  // and every articulation angle, all measured from the bay's centre line.
  const xs = lqrState(b.mx, b.my, outH);
  out.steer = lqrSteer(xs);
  const ga = arts[0];
  speedCmd(out, clamp(rem * 0.3, 0.35, ul < -8 ? APK.vr : 1.0));
  const hold = holdSteer(ga);
  AP.note = `Reversing: trailer ${Math.abs(vl).toFixed(1)} m off the line, angled ${deg(xs[1])}°. Articulation ${deg(ga)}° (HOLD ${deg(hold)}°), wheel to ${deg(out.steer)}°. ${rem.toFixed(1)} m to go.`;
  // pull-up if it is getting away from us, or we are stuck against something
  AP.stuckT = Math.abs(G.v) < 0.05 && out.throttle > 0 ? AP.stuckT + dt : 0;
  const tooMuch = arts.some((a, i) => Math.abs(a) > ((U[i + 1].kind === 'dolly' || U[i].kind === 'dolly') ? 40 : 55) * DEG);
  if (tooMuch || Math.abs(vl) > 3.5 || AP.stuckT > 2.5) { AP.phase = 'setup'; AP.setupFrom = null; setMsg('Autopilot: pull-up! Driving forward to straighten and try again', 2.5); }
  return out;
}

// ---------------------------------------------------------------- rendering
function drawRect(r, c) { ctx.fillStyle = c; ctx.fillRect(r.x0, r.y0, r.x1 - r.x0, r.y1 - r.y0); }
function poly(pts, fill, stroke, lw) {
  ctx.beginPath(); pts.forEach(([x, y], i) => i ? ctx.lineTo(x, y) : ctx.moveTo(x, y)); ctx.closePath();
  if (fill) { ctx.fillStyle = fill; ctx.fill(); } if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = lw || 0.15; ctx.stroke(); }
}
function shade(hex, f) {
  const n = parseInt(hex.slice(1), 16); let r = n >> 16, g = (n >> 8) & 255, b = n & 255;
  r = clamp(Math.round(r * f), 0, 255); g = clamp(Math.round(g * f), 0, 255); b = clamp(Math.round(b * f), 0, 255);
  return `rgb(${r},${g},${b})`;
}
function drawWorld(cam, scale) {
  const M = G.map;
  ctx.fillStyle = M.bg; ctx.fillRect(-50, -50, M.w + 100, M.h + 100);
  // scrub texture
  const r = rng(3); ctx.fillStyle = 'rgba(80,90,40,0.35)';
  for (let i = 0; i < M.w * M.h / 900; i++) { const x = r() * M.w, y = r() * M.h; ctx.beginPath(); ctx.arc(x, y, 0.6 + r() * 1.4, 0, TAU); ctx.fill(); }
  M.ground.forEach(g => drawRect(g, g.c));
  // roads
  for (const rd of M.roads) {
    drawRect(rd, '#3b3d40');
    ctx.strokeStyle = '#d8d2b8'; ctx.lineWidth = 0.25; ctx.setLineDash([3, 6]); ctx.beginPath();
    if (rd.dir === 'h') { const y = (rd.y0 + rd.y1) / 2; ctx.moveTo(rd.x0, y); ctx.lineTo(rd.x1, y); }
    else { const x = (rd.x0 + rd.x1) / 2; ctx.moveTo(x, rd.y0); ctx.lineTo(x, rd.y1); }
    ctx.stroke(); ctx.setLineDash([]);
    ctx.strokeStyle = '#ece6cc'; ctx.lineWidth = 0.2; ctx.strokeRect(rd.x0 + 0.5, rd.y0 + 0.5, rd.x1 - rd.x0 - 1, rd.y1 - rd.y0 - 1);
  }
  // zones
  for (const z of G.zones) { ctx.fillStyle = 'rgba(255,200,60,0.9)'; ctx.font = 'bold 3px sans-serif'; ctx.fillText(`${z.name.toUpperCase()} (forklift: E)`, z.x0 + 3, z.y1 - 3); }
  // bays
  G.stages.forEach((st, i) => {
    if (!st.bay) return; const b = st.bay; const active = i === G.stage;
    const pts = [[0, -b.w / 2], [b.len, -b.w / 2], [b.len, b.w / 2], [0, b.w / 2]].map(([u, v]) => [b.mx + b.dx * u - b.dy * v, b.my + b.dy * u + b.dx * v]);
    poly(pts, active ? (G.bayChk && G.bayChk.ok ? 'rgba(60,220,90,0.35)' : 'rgba(255,210,0,0.22)') : 'rgba(255,255,255,0.08)', active ? '#ffd23c' : '#999', 0.3);
    // hatched mouth line
    ctx.save(); ctx.translate(b.mx, b.my); ctx.rotate(b.a); ctx.fillStyle = active ? '#ffd23c' : '#888';
    for (let v = -b.w / 2; v < b.w / 2; v += 0.8) ctx.fillRect(-0.3, v, 0.6, 0.4);
    ctx.rotate(Math.PI / 2); ctx.font = 'bold 1.6px sans-serif'; ctx.textAlign = 'center'; ctx.fillText(b.label, b.len / 2, 0.6); ctx.restore();
  });
  // cones
  for (const [x, y] of M.cones) { ctx.fillStyle = '#ff6a00'; ctx.beginPath(); ctx.arc(x, y, 0.35, 0, TAU); ctx.fill(); ctx.fillStyle = '#fff'; ctx.beginPath(); ctx.arc(x, y, 0.14, 0, TAU); ctx.fill(); }
  // pallets on ground
  M.pallets.forEach(p => drawPallet(p, 0));
}
function drawBuildings(cam) {
  // far buildings first, so nearer (taller-looking) ones overlap them
  const dc = b => Math.hypot((b.x0 + b.x1) / 2 - cam.x, (b.y0 + b.y1) / 2 - cam.y);
  const list = G.map.buildings.slice().sort((a, b) => dc(b) - dc(a));
  for (const b of list) {
    if (b.park) { drawRect(b, b.c); ctx.fillStyle = '#4f7232'; const r = rng(Math.floor(b.x0 * 7 + b.y0)); for (let i = 0; i < 6; i++) { ctx.beginPath(); ctx.arc(lerp(b.x0 + 3, b.x1 - 3, r()), lerp(b.y0 + 3, b.y1 - 3, r()), 2 + r() * 2, 0, TAU); ctx.fill(); } continue; }
    if (b.water) { drawRect(b, b.c); continue; }
    if (b.crane) continue;
    const h = b.h || 0; const k = h * 0.006;
    const cx = (b.x0 + b.x1) / 2, cy = (b.y0 + b.y1) / 2;
    let ox = (cx - cam.x) * k, oy = (cy - cam.y) * k;
    const om = Math.hypot(ox, oy), cap = h * 0.45; if (om > cap) { ox *= cap / om; oy *= cap / om; }
    const base = [[b.x0, b.y0], [b.x1, b.y0], [b.x1, b.y1], [b.x0, b.y1]];
    const roof = base.map(([x, y]) => [x + ox, y + oy]);
    ctx.fillStyle = 'rgba(0,0,0,0.25)'; ctx.fillRect(b.x0 + 1, b.y0 + 1, b.x1 - b.x0 + h * 0.15, b.y1 - b.y0 + h * 0.15);
    // only the walls that face the camera are visible; drawing the back walls made blocks look hollow
    const normals = [[0, -1], [1, 0], [0, 1], [-1, 0]];
    for (let i = 0; i < 4; i++) {
      if (normals[i][0] * ox + normals[i][1] * oy >= 0) continue;
      const j = (i + 1) % 4; poly([base[i], base[j], roof[j], roof[i]], shade(b.c, i % 2 ? 0.55 : 0.7), shade(b.c, 0.4), 0.15);
    }
    poly(roof, b.c, shade(b.c, 0.5), 0.3);
    if (b.container) { ctx.strokeStyle = shade(b.c, 0.7); ctx.lineWidth = 0.15; for (let x = b.x0 + 0.6; x < b.x1; x += 0.6) { ctx.beginPath(); ctx.moveTo(x + ox, b.y0 + oy); ctx.lineTo(x + ox, b.y1 + oy); ctx.stroke(); } }
    else if (h > 6) { ctx.fillStyle = shade(b.c, 0.8); ctx.fillRect(roof[0][0] + 2, roof[0][1] + 2, Math.min(4, b.x1 - b.x0 - 4), Math.min(3, b.y1 - b.y0 - 4)); }
    if (b.label) { ctx.fillStyle = 'rgba(255,255,255,0.8)'; ctx.font = 'bold 4px sans-serif'; ctx.textAlign = 'center'; ctx.fillText(b.label, cx + ox, cy + oy + 1.5); ctx.textAlign = 'left'; }
  }
}
function drawCranes() {
  G.stages.forEach(st => {
    if (!st.bay || !st.bay.crane) return; const b = st.bay;
    const off = b.w / 2 + 2.2;
    const p = (u, v) => [b.mx + b.dx * u - b.dy * v, b.my + b.dy * u + b.dx * v];
    ctx.lineCap = 'round';
    // rails along sides and gantry beam
    let beamU = b.len * 0.5;
    if (G.crane && G.crane.bay === b) {
      const it = G.crane.items[G.crane.i];
      if (it) { const [sx, sy] = slotPos(it.u, it.k); beamU = bayLocal(b, sx, sy)[0]; }
    }
    for (const s of [-1, 1]) { ctx.strokeStyle = '#8c6d10'; ctx.lineWidth = 0.5; ctx.beginPath(); ctx.moveTo(...p(b.len * 0.15, s * off)); ctx.lineTo(...p(b.len * 0.85, s * off)); ctx.stroke(); }
    for (const u of [b.len * 0.15, b.len * 0.85]) for (const s of [-1, 1]) { const [x, y] = p(u, s * off); ctx.fillStyle = '#e6b422'; ctx.fillRect(x - 0.6, y - 0.6, 1.2, 1.2); }
    ctx.strokeStyle = '#f0c030'; ctx.lineWidth = 1.2; ctx.beginPath(); ctx.moveTo(...p(beamU, -off - 1)); ctx.lineTo(...p(beamU, off + 1)); ctx.stroke();
    ctx.strokeStyle = '#7a5a00'; ctx.lineWidth = 0.2; ctx.stroke();
    // carried item
    if (G.crane && G.crane.bay === b) {
      const it = G.crane.items[G.crane.i]; if (!it) return;
      const t = clamp(G.crane.t / 1.4, 0, 1);
      const [sx, sy] = slotPos(it.u, it.k);
      const [lx, ly] = p(beamU, off + 4);
      const k = it.out ? t : 1 - t;
      const x = lerp(sx, lx, k), y = lerp(sy, ly, k);
      if (it.c.type === 'container') drawContainerAt(x, y, it.u.h, it.c.color || '#2b7a4b', 1.15, Math.min(12.2, it.u.front - it.u.rear - 0.4));
      else drawPallet({ x, y, h: it.u.h, type: it.c.type }, 1);
      ctx.fillStyle = '#222'; ctx.fillRect(x - 0.4, y - 0.4, 0.8, 0.8);
    }
  });
}
function drawContainerAt(x, y, h, color, z = 1, len = 12.2) {
  const k = len / 12.2;
  ctx.save(); ctx.translate(x, y); ctx.rotate(h); ctx.scale(z * k, z);
  ctx.fillStyle = color; ctx.fillRect(-6, -1.22, 12.2, 2.44);
  ctx.strokeStyle = shade(color, 0.6); ctx.lineWidth = 0.12;
  for (let lx = -5.6; lx < 6; lx += 0.55) { ctx.beginPath(); ctx.moveTo(lx, -1.2); ctx.lineTo(lx, 1.2); ctx.stroke(); }
  ctx.strokeRect(-6, -1.22, 12.2, 2.44); ctx.restore();
}
function drawPallet(p, lift) {
  const c = CARGO[p.type];
  ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(p.h);
  if (lift) { ctx.fillStyle = 'rgba(0,0,0,0.3)'; ctx.fillRect(-1.1 + 0.3, -1.1 + 0.3, 2.2, 2.2); ctx.scale(1 + lift * 0.08, 1 + lift * 0.08); }
  ctx.fillStyle = '#7a5a30'; ctx.fillRect(-1.15, -1.15, 2.3, 2.3);
  ctx.fillStyle = c.color; ctx.fillRect(-1.0, -1.0, 2.0, 2.0);
  ctx.strokeStyle = shade(c.color, 0.6); ctx.lineWidth = 0.08;
  if (p.type === 'steel') for (let y = -0.9; y < 1; y += 0.3) { ctx.beginPath(); ctx.moveTo(-1, y); ctx.lineTo(1, y); ctx.stroke(); }
  else if (p.type === 'timber') for (let x = -0.9; x < 1; x += 0.25) { ctx.beginPath(); ctx.moveTo(x, -1); ctx.lineTo(x, 1); ctx.stroke(); }
  else for (let y = -0.9; y < 1; y += 0.25) for (let x = -1 + ((y * 4) & 1) * 0.25; x < 1; x += 0.5) ctx.strokeRect(x, y, 0.5, 0.25);
  ctx.restore();
}
function fifthWheel(x) {
  ctx.fillStyle = '#5b5f63'; ctx.fillRect(x - 0.75, -0.9, 1.5, 1.8);                     // mounting base
  ctx.fillStyle = '#8c9196'; ctx.beginPath(); ctx.arc(x, 0, 0.72, 0.35, TAU - 0.35); ctx.lineTo(x - 0.1, 0); ctx.closePath(); ctx.fill();
  ctx.fillStyle = '#2b2b2b'; ctx.fillRect(x - 0.75, -0.12, 0.75, 0.24);                    // kingpin slot
  ctx.beginPath(); ctx.arc(x, 0, 0.12, 0, TAU); ctx.fill();
}
function drawUnit(u, i) {
  ctx.save(); ctx.translate(u.x, u.y); ctx.rotate(u.h);
  const rig = RIGS[rigN];
  // shadow
  ctx.fillStyle = 'rgba(0,0,0,0.3)'; ctx.fillRect(u.rear + 0.4, -u.w / 2 + 0.4, u.front - u.rear, u.w);
  const wheel = (x, y, a = 0, len = 1.0) => { ctx.save(); ctx.translate(x, y); ctx.rotate(a); ctx.fillStyle = '#151515'; ctx.fillRect(-len / 2, -0.25, len, 0.5); ctx.restore(); };
  const slotsOutline = () => u.cargo.forEach((c, k) => {
    if (!c && G.mode === 'fork') { ctx.strokeStyle = '#ffd23c'; ctx.lineWidth = 0.15; ctx.setLineDash([0.4, 0.3]); ctx.strokeRect(u.slots[k] - 1.15, -1.15, 2.3, 2.3); ctx.setLineDash([]); }
  });
  if (u.rigid) {
    for (const s of [-1, 1]) { wheel(-0.65, s * 1.05); wheel(0.65, s * 1.05); wheel(u.L, s * 1.05, G.steer); }
    ctx.fillStyle = '#2b2b2b'; ctx.fillRect(u.hitch, -0.15, u.rear - u.hitch + 0.1, 0.3);     // tow coupling
    ctx.fillStyle = '#c9ccd0'; ctx.fillRect(u.rear, -u.w / 2, u.front - 2.5 - u.rear, u.w);   // tipper body
    ctx.strokeStyle = '#7d8187'; ctx.lineWidth = 0.15; ctx.strokeRect(u.rear, -u.w / 2, u.front - 2.5 - u.rear, u.w);
    ctx.fillStyle = rig.color; ctx.fillRect(u.front - 2.3, -u.w / 2, 2.3, u.w);
    ctx.fillStyle = '#9fd3f0'; ctx.fillRect(u.front - 0.6, -u.w / 2 + 0.15, 0.3, u.w - 0.3);
    ctx.fillStyle = '#ffb000'; ctx.fillRect(u.front - 1.4, -0.2, 0.4, 0.4);                  // beacon
    slotsOutline();
  } else if (u.dog) {
    for (const ax of [-0.65, 0.65]) for (const s of [-1, 1]) wheel(ax, s * 1.05);
    ctx.fillStyle = '#c9ccd0'; ctx.fillRect(u.rear, -u.w / 2, u.front - u.rear, u.w);
    ctx.strokeStyle = '#7d8187'; ctx.lineWidth = 0.15; ctx.strokeRect(u.rear, -u.w / 2, u.front - u.rear, u.w);
    ctx.fillStyle = '#d33'; ctx.fillRect(u.rear - 0.05, -u.w / 2, 0.15, 0.4); ctx.fillRect(u.rear - 0.05, u.w / 2 - 0.4, 0.15, 0.4);
    slotsOutline();
  } else if (u.kind === 'tractor') {
    for (const s of [-1, 1]) { wheel(-0.65, s * 1.05); wheel(0.65, s * 1.05); wheel(u.L, s * 1.05, G.steer); }
    ctx.fillStyle = '#2b2b2b'; ctx.fillRect(u.rear, -0.8, u.front - u.rear - 1, 1.6);   // chassis
    fifthWheel(u.hitch);
    ctx.fillStyle = rig.color; ctx.fillRect(u.front - u.cab, -u.w / 2, u.cab, u.w);         // sleeper cab
    ctx.fillStyle = shade(rig.color, 1.25); ctx.fillRect(u.front - u.cab + 0.2, -u.w / 2 + 0.2, u.cab - 1.6, u.w - 0.4);
    ctx.fillStyle = '#9fd3f0'; ctx.fillRect(u.front - 0.7, -u.w / 2 + 0.15, 0.35, u.w - 0.3); // windscreen
    ctx.fillStyle = rig.trim; ctx.fillRect(u.front - 0.15, -u.w / 2, 0.3, u.w);            // roo bar
    ctx.fillStyle = '#ccc'; ctx.fillRect(u.front - 2.6, -u.w / 2 - 0.15, 0.25, 0.25); ctx.fillRect(u.front - 2.6, u.w / 2 - 0.1, 0.25, 0.25); // stacks
  } else if (u.kind === 'trailer') {
    for (const ax of [-1.3, 0, 1.3]) for (const s of [-1, 1]) wheel(ax, s * 1.05);
    const br = u.boxRear != null ? u.boxRear : u.rear;
    if (br > u.rear) { ctx.fillStyle = '#2b2b2b'; ctx.fillRect(u.rear, -0.75, br - u.rear + 0.2, 1.5); }   // lead trailer tail chassis
    ctx.fillStyle = '#6e6458'; ctx.fillRect(br, -u.w / 2, u.front - br, u.w);
    ctx.fillStyle = '#7f7465'; for (let x = br + 0.2; x < u.front; x += 0.6) ctx.fillRect(x, -u.w / 2 + 0.1, 0.45, u.w - 0.2);
    ctx.strokeStyle = '#2a241c'; ctx.lineWidth = 0.15; ctx.strokeRect(br, -u.w / 2, u.front - br, u.w);
    ctx.fillStyle = '#d33'; ctx.fillRect(u.rear - 0.05, -u.w / 2, 0.15, 0.4); ctx.fillRect(u.rear - 0.05, u.w / 2 - 0.4, 0.15, 0.4);
    if (u.lead) fifthWheel(u.hitch);
    else if (u !== G.units[G.units.length - 1]) { ctx.fillStyle = '#444'; ctx.fillRect(u.hitch, -0.15, u.rear - u.hitch, 0.3); }
    // deck slots for the forklift
    u.cargo.forEach((c, k) => {
      if (c && c.type === 'container') return;
      if (!c && G.mode === 'fork') { ctx.strokeStyle = '#ffd23c'; ctx.lineWidth = 0.15; ctx.setLineDash([0.4, 0.3]); ctx.strokeRect(u.slots[k] - 1.15, -1.15, 2.3, 2.3); ctx.setLineDash([]); }
    });
  } else if (u.kind === 'dolly') {
    for (const ax of [-0.65, 0.65]) for (const s of [-1, 1]) wheel(ax, s * 1.0);
    ctx.fillStyle = '#333'; ctx.fillRect(-1.2, -1.0, 2.4, 2.0);
    ctx.fillStyle = '#555'; ctx.fillRect(0, -0.15, u.D, 0.3); // drawbar
    ctx.beginPath(); ctx.arc(0, 0, 0.7, 0, TAU); ctx.fill();
  }
  ctx.restore();
  // cargo (world space)
  if (u.slots) u.cargo.forEach((c, k) => {
    if (!c) return; const [x, y] = slotPos(u, k);
    if (c.type === 'container') { const mid = (u.front + u.rear) / 2; drawContainerAt(u.x + Math.cos(u.h) * mid, u.y + Math.sin(u.h) * mid, u.h, c.color || '#2b7a4b', 1, Math.min(12.2, u.front - u.rear - 0.4)); }
    else drawPallet({ x, y, h: u.h, type: c.type }, 0);
  });
}
function drawForklift(f) {
  ctx.save(); ctx.translate(f.x, f.y); ctx.rotate(f.h);
  ctx.fillStyle = 'rgba(0,0,0,0.3)'; ctx.fillRect(FORK.rear + 0.3, -FORK.w / 2 + 0.3, FORK.front - FORK.rear, FORK.w);
  ctx.fillStyle = '#151515';
  ctx.fillRect(-0.3, -0.75, 0.6, 0.25); ctx.fillRect(-0.3, 0.5, 0.6, 0.25);
  for (const s of [-1, 1]) { ctx.save(); ctx.translate(-FORK.L, s * 0.55); ctx.rotate(-f.steer); ctx.fillRect(-0.25, -0.12, 0.5, 0.24); ctx.restore(); }
  ctx.fillStyle = '#f2b705'; ctx.fillRect(FORK.rear, -FORK.w / 2, FORK.front - FORK.rear, FORK.w);
  ctx.fillStyle = '#333'; ctx.fillRect(FORK.rear, -FORK.w / 2, 0.6, FORK.w); // counterweight
  ctx.fillStyle = '#222'; ctx.fillRect(-1.3, -0.5, 1.1, 1.0); // cage
  ctx.fillStyle = '#555'; ctx.fillRect(FORK.front - 0.1, -0.7, 0.2, 1.4); // mast
  ctx.fillStyle = '#888'; ctx.fillRect(FORK.front, -0.45, FORK.tip - FORK.front + 0.2, 0.14); ctx.fillRect(FORK.front, 0.31, FORK.tip - FORK.front + 0.2, 0.14);
  ctx.restore();
  if (f.carry) drawPallet(f.carry, f.lift);
}
function drawCoach() {
  if (!G.coach || G.mode !== 'truck') return;
  const dir = G.gear === 'R' ? -1 : 1;
  const { paths, jk } = predictPath(dir, dir < 0 ? 30 : 45);
  const last = paths.length - 1;
  ctx.lineWidth = 0.25; ctx.setLineDash([0.8, 0.6]);
  [0, last].forEach(i => {
    if (!paths[i].length) return;
    ctx.strokeStyle = i === 0 ? 'rgba(120,200,255,0.85)' : (jk ? 'rgba(255,60,60,0.95)' : 'rgba(255,240,80,0.95)');
    ctx.beginPath(); paths[i].forEach(([x, y], k) => k ? ctx.lineTo(x, y) : ctx.moveTo(x, y)); ctx.stroke();
  });
  ctx.setLineDash([]);
  // trailer centre line projected backwards (where the trailer is aimed now)
  const u = G.units[last];
  const rx = u.x + Math.cos(u.h) * u.rear, ry = u.y + Math.sin(u.h) * u.rear;
  ctx.strokeStyle = 'rgba(255,255,255,0.35)'; ctx.lineWidth = 0.12; ctx.beginPath(); ctx.moveTo(rx, ry); ctx.lineTo(rx - Math.cos(u.h) * 40, ry - Math.sin(u.h) * 40); ctx.stroke();
}
function render() {
  ctx.setTransform(DPR, 0, 0, DPR, 0, 0);
  ctx.fillStyle = '#111'; ctx.fillRect(0, 0, W, H);
  if (!G) return;
  const focus = G.mode === 'fork' ? G.fork : G.units[0];
  // camera looks ahead in the travel direction and zooms out with speed and rig length
  const lead = G.mode === 'fork' ? 0 : clamp(G.v, -3, 25) * 1.2;
  const tgx = focus.x + Math.cos(focus.h) * lead, tgy = focus.y + Math.sin(focus.h) * lead;
  let tx = tgx, ty = tgy;
  if (G.mode === 'truck' && G.gear === 'R') { const u = G.units[G.units.length - 1]; tx = (focus.x + u.x) / 2; ty = (focus.y + u.y) / 2; }
  G.cam.x = lerp(G.cam.x, tx, 0.08); G.cam.y = lerp(G.cam.y, ty, 0.08);
  const viewM = G.mode === 'fork' ? 32 : 42 + RIGS[rigN].n * 10 + Math.abs(G.v) * 2.2;
  const scale = Math.min(W, H) / viewM * G.zoomMul;
  const sh = G.shake > 0 ? (Math.random() - 0.5) * G.shake * 0.6 : 0;
  ctx.setTransform(scale * DPR, 0, 0, scale * DPR, (W / 2 - (G.cam.x + sh) * scale) * DPR, (H / 2 - (G.cam.y + sh) * scale) * DPR);
  drawWorld(G.cam, scale);
  drawCoach();
  G.units.forEach((u, i) => drawUnit(u, i));
  if (G.mode === 'fork') {
    const [cx, cy] = cabSpot(); const pulse = 0.5 + 0.5 * Math.sin(G.t * 6);
    ctx.strokeStyle = `rgba(80,220,255,${0.5 + pulse * 0.5})`; ctx.lineWidth = 0.3; ctx.setLineDash([0.8, 0.5]);
    ctx.beginPath(); ctx.arc(cx, cy, 2.5 + pulse * 0.4, 0, TAU); ctx.stroke(); ctx.setLineDash([]);
    ctx.fillStyle = '#8fe3ff'; ctx.font = 'bold 1.3px sans-serif'; ctx.textAlign = 'center';
    ctx.fillText('CAB', cx, cy - 0.1); ctx.font = '0.8px sans-serif'; ctx.fillText('park here + E', cx, cy + 1.0); ctx.textAlign = 'left';
    // highlight the pallets still to load
    if (!G.fork.carry && freeSlots()) for (const p of G.map.pallets) { ctx.strokeStyle = `rgba(255,210,60,${0.4 + pulse * 0.6})`; ctx.lineWidth = 0.2; ctx.strokeRect(p.x - 1.5, p.y - 1.5, 3, 3); }
  }
  if (G.fork && G.fork.zone >= 0) drawForklift(G.fork);
  drawBuildings(G.cam);
  drawCranes();
  ctx.setTransform(DPR, 0, 0, DPR, 0, 0);
  drawHUD(scale);
}
function drawHUD(scale) {
  ctx.font = '14px "Trebuchet MS", sans-serif'; ctx.textBaseline = 'top';
  const st = curStage();
  // objective
  let obj = '';
  if (st) {
    if (st.type === 'load') obj = `LOAD UP: ${trailers().length * 2 - freeSlots()}/${trailers().length * 2} deck slots filled (${G.zones[st.zone].name}, press E for forklift)`;
    else if (st.type === 'park') obj = `PARK: get ${st.bay.rule === 'all' ? 'the whole rig' : 'every trailer'} inside the ${st.bay.label} and stop`;
    else if (st.type === 'craneLoad') obj = `PICK UP: reverse under the crane at ${st.where}`;
    else if (st.type === 'deliver') obj = `DELIVER: reverse into the crane bay at ${st.where}`;
  }
  box(10, 10, Math.min(W - 20, 640), 26, 'rgba(0,0,0,0.6)');
  text(`${G.level.title}  |  ${obj}`, 18, 16, '#ffcf7a');
  // tips
  const tip = G.tips[Math.floor(G.t / 8) % G.tips.length];
  wrapText(tip, 18, 44, Math.min(W - 36, 620), '#e9dcbc');
  // message
  if (G.msgT > 0) { ctx.font = 'bold 22px "Trebuchet MS", sans-serif'; ctx.textAlign = 'center'; ctx.fillStyle = '#000'; ctx.fillText(G.msg, W / 2 + 2, H * 0.22 + 2); ctx.fillStyle = '#ffd23c'; ctx.fillText(G.msg, W / 2, H * 0.22); ctx.textAlign = 'left'; ctx.font = '14px "Trebuchet MS", sans-serif'; }
  if (Radio.msgT > 0) { ctx.textAlign = 'right'; ctx.font = 'bold 18px "Trebuchet MS", sans-serif'; ctx.fillStyle = '#000'; ctx.fillText(Radio.msg, W - 18, 18); ctx.fillStyle = '#8fe3ff'; ctx.fillText(Radio.msg, W - 20, 16); ctx.textAlign = 'left'; ctx.font = '14px "Trebuchet MS", sans-serif'; }
  // dashboard
  const by = H - 112;
  box(10, by, 270, 102, 'rgba(0,0,0,0.65)');
  if (G.mode === 'truck') {
    ctx.font = 'bold 34px "Trebuchet MS", sans-serif'; text(`${Math.round(Math.abs(G.v) * 3.6)}`, 20, by + 8, '#fff');
    ctx.font = '14px "Trebuchet MS", sans-serif'; text('km/h', 84, by + 26, '#aaa');
    text(`${G.gear === 'R' ? 'R' : G.parkBrake ? 'P' : 'D' + G.gearNo}`, 130, by + 12, G.gear === 'R' ? '#ff7070' : '#9f9');
    text(`${Math.round(G.rpm)} rpm`, 180, by + 12, '#ccc');
    text(`GCM ${(totalMass() / 1000).toFixed(1)} / ${RIGS[rigN].gcm} t legal   cargo ${(cargoMass() / 1000).toFixed(1)} t`, 20, by + 50, totalMass() / 1000 > RIGS[rigN].gcm ? '#ff7070' : '#ddd');
    text(`${G.holdSteer ? 'HOLD ' : ''}wheel ${Math.round(G.steer / DEG)}°   ${G.coach ? 'coach ON' : 'G: coach'}`, 20, by + 72, '#ddd');
  } else {
    text('FORKLIFT', 20, by + 10, '#f2b705');
    text(`${G.fork.carry ? 'Carrying ' + CARGO[G.fork.carry.type].label : 'Forks empty'}  |  Space: lift / drop`, 20, by + 34, '#ddd');
    text('Rear-wheel steer: swing the tail wide. E near cab: back to truck', 20, by + 56, '#bbb');
    text(`${freeSlots()} deck slot(s) still empty`, 20, by + 78, '#ddd');
  }
  // articulation gauges
  if (G.mode === 'truck') {
    const n = G.units.length - 1; const gw = 64; const gx = W / 2 - (n * gw) / 2; const gy = H - 70;
    box(gx - 10, gy - 30, n * gw + 20, 70, 'rgba(0,0,0,0.6)');
    text('articulation', gx, gy - 26, '#aaa');
    for (let i = 1; i <= n; i++) {
      const a = wrap(G.units[i - 1].h - G.units[i].h); const cx = gx + (i - 0.5) * gw;
      const bad = Math.abs(a) > 45 * DEG;
      ctx.strokeStyle = '#555'; ctx.lineWidth = 3; ctx.beginPath(); ctx.arc(cx, gy + 18, 22, Math.PI, TAU); ctx.stroke();
      ctx.strokeStyle = bad ? '#ff5050' : '#7fe07f'; ctx.beginPath(); ctx.moveTo(cx, gy + 18); ctx.lineTo(cx + Math.sin(a) * 22, gy + 18 - Math.cos(a) * 22); ctx.stroke();
      ctx.textAlign = 'center'; text(`${Math.round(a / DEG)}°`, cx, gy + 20, bad ? '#ff5050' : '#ddd'); ctx.textAlign = 'left';
    }
    // steering bar with HOLD marker
    if (G.coach) {
      const sw = 220, sx = W / 2 - sw / 2, sy = gy - 62;
      box(sx - 10, sy - 6, sw + 20, 34, 'rgba(0,0,0,0.6)');
      ctx.fillStyle = '#444'; ctx.fillRect(sx, sy + 8, sw, 4);
      const toX = d => sx + sw / 2 + d / (38 * DEG) * sw / 2;
      const hs = holdSteer(wrap(G.units[0].h - G.units[1].h));
      ctx.fillStyle = '#ffd23c'; ctx.fillRect(toX(hs) - 2, sy, 4, 20); text('HOLD', toX(hs) - 14, sy + 20, '#ffd23c');
      ctx.fillStyle = '#8fe3ff'; ctx.fillRect(toX(G.steer) - 3, sy + 3, 6, 14);
      text('L', sx - 8, sy + 2, '#888'); text('R', sx + sw + 2, sy + 2, '#888');
      const hint = coachHint(); if (hint) wrapText(hint, W / 2 - 300, gy - 110, 600, '#ffe9a6', true);
    }
  }
  // bay status
  if (st && st.bay && G.bayChk) {
    const c = G.bayChk; const x = W - 230, y = 50;
    box(x, y, 220, 30 + G.units.length * 18, 'rgba(0,0,0,0.6)');
    text(`Bay check  ${c.ok ? '✔ HOLD STILL' : ''}`, x + 10, y + 6, c.ok ? '#7fe07f' : '#ffcf7a');
    G.units.forEach((u, i) => { if (c.per[i] === null) return; text(`${u.kind} ${i}: ${c.per[i] ? 'in' : 'out'}`, x + 10, y + 24 + i * 18, c.per[i] ? '#7fe07f' : '#ff7070'); });
    text(`angle error ${Math.abs(c.angErr / DEG).toFixed(1)}°`, x + 110, y + 24, '#ddd');
  }
  // waypoint arrow
  let tgt = null;
  if (st && st.bay) tgt = [st.bay.mx + st.bay.dx * st.bay.len / 2, st.bay.my + st.bay.dy * st.bay.len / 2];
  if (st && st.type === 'load') {
    const z = G.zones[st.zone];
    if (G.mode !== 'fork') tgt = inZone(G.units[0].x, G.units[0].y) >= 0 ? null : [(z.x0 + z.x1) / 2, (z.y0 + z.y1) / 2];
    else if (!freeSlots()) tgt = cabSpot();
    else if (G.fork.carry) { for (const u of trailers()) u.cargo.forEach((c, k) => { if (!c && !tgt) tgt = slotPos(u, k); }); }
    else if (G.map.pallets.length) { const f = G.fork; tgt = G.map.pallets.reduce((a, p) => dist(f.x, f.y, p.x, p.y) < dist(f.x, f.y, a.x, a.y) ? p : a); tgt = [tgt.x, tgt.y]; }
  }
  if (tgt) {
    const sx = W / 2 + (tgt[0] - G.cam.x) * scale, sy = H / 2 + (tgt[1] - G.cam.y) * scale;
    if (sx < 40 || sy < 90 || sx > W - 40 || sy > H - 130) {
      const a = Math.atan2(sy - H / 2, sx - W / 2);
      const r = Math.min((W / 2 - 50) / Math.abs(Math.cos(a) || 1e-3), (H / 2 - 120) / Math.abs(Math.sin(a) || 1e-3));
      const ax = W / 2 + Math.cos(a) * r, ay = H / 2 + Math.sin(a) * r;
      ctx.save(); ctx.translate(ax, ay); ctx.rotate(a);
      ctx.fillStyle = '#ffd23c'; ctx.strokeStyle = '#000'; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.moveTo(22, 0); ctx.lineTo(-10, -14); ctx.lineTo(-4, 0); ctx.lineTo(-10, 14); ctx.closePath(); ctx.fill(); ctx.stroke(); ctx.restore();
    }
  }
  if (AP.on) {
    ctx.font = 'bold 15px "Trebuchet MS", sans-serif';
    box(W / 2 - 320, 74, 640, 50, 'rgba(0,60,40,0.8)');
    text('SOLUTION DEMO (does not count)', W / 2 - 310, 80, '#7dffc4'); ctx.font = '14px "Trebuchet MS", sans-serif';
    text('P or any drive key: stop and rewind', W / 2 + 60, 80, '#9cc');
    text(AP.note.slice(0, 95), W / 2 - 310, 102, '#e8fff4');
  }
  drawMinimap(tgt);
}
function drawMinimap(tgt) {
  const M = G.map; const mw = 240, mh = mw * M.h / M.w; const x0 = W - mw - 12, y0 = H - mh - 12; const k = mw / M.w;
  box(x0 - 3, y0 - 3, mw + 6, mh + 6, 'rgba(0,0,0,0.7)');
  ctx.fillStyle = M.bg; ctx.fillRect(x0, y0, mw, mh);
  M.ground.forEach(g => { ctx.fillStyle = g.c; ctx.fillRect(x0 + g.x0 * k, y0 + g.y0 * k, (g.x1 - g.x0) * k, (g.y1 - g.y0) * k); });
  M.roads.forEach(g => { ctx.fillStyle = '#333'; ctx.fillRect(x0 + g.x0 * k, y0 + g.y0 * k, (g.x1 - g.x0) * k, (g.y1 - g.y0) * k); });
  M.buildings.forEach(g => { ctx.fillStyle = g.park ? '#6f8f45' : g.water ? '#2d5c7c' : '#555'; ctx.fillRect(x0 + g.x0 * k, y0 + g.y0 * k, Math.max(1, (g.x1 - g.x0) * k), Math.max(1, (g.y1 - g.y0) * k)); });
  if (tgt) { ctx.fillStyle = (G.t * 2 % 1) < 0.5 ? '#ffd23c' : '#ff8a00'; ctx.beginPath(); ctx.arc(x0 + tgt[0] * k, y0 + tgt[1] * k, 4, 0, TAU); ctx.fill(); }
  // the whole rig as a line, then a big heading arrow for the cab (GTA style), plus the forklift
  ctx.strokeStyle = '#fff'; ctx.lineWidth = 3; ctx.lineCap = 'round'; ctx.beginPath();
  G.units.forEach((u, i) => { const x = x0 + u.x * k, y = y0 + u.y * k; i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); }); ctx.stroke();
  const arrow = (wx, wy, h, col, sz) => {
    ctx.save(); ctx.translate(x0 + wx * k, y0 + wy * k); ctx.rotate(h);
    ctx.fillStyle = col; ctx.strokeStyle = '#000'; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.moveTo(sz, 0); ctx.lineTo(-sz * 0.7, -sz * 0.7); ctx.lineTo(-sz * 0.3, 0); ctx.lineTo(-sz * 0.7, sz * 0.7); ctx.closePath(); ctx.fill(); ctx.stroke(); ctx.restore();
  };
  const t = G.units[0];
  if (G.fork && G.mode === 'fork') arrow(G.fork.x, G.fork.y, G.fork.h, '#f2b705', 6);
  const blink = G.mode === 'truck' || (G.t * 2 % 1) < 0.5;
  if (blink) arrow(t.x + Math.cos(t.h) * 3, t.y + Math.sin(t.h) * 3, t.h, '#ff3b3b', 8);
  ctx.fillStyle = '#fff'; ctx.font = 'bold 11px sans-serif'; ctx.fillText('YOU', Math.min(x0 + mw - 26, Math.max(x0 + 2, x0 + t.x * k + 8)), Math.max(y0 + 2, y0 + t.y * k - 18));
}
function box(x, y, w, h, c) { ctx.fillStyle = c; ctx.fillRect(x, y, w, h); }
function text(s, x, y, c) { ctx.fillStyle = c; ctx.fillText(s, x, y); }
function wrapText(s, x, y, maxW, c, bg) {
  const words = s.split(' '); const lines = []; let line = '';
  for (const w of words) { const t = line ? line + ' ' + w : w; if (ctx.measureText(t).width > maxW) { lines.push(line); line = w; } else line = t; }
  if (line) lines.push(line);
  if (bg !== false) box(x - 8, y - 4, maxW + 16, lines.length * 18 + 8, 'rgba(0,0,0,0.5)');
  lines.forEach((l, i) => text(l, x, y + i * 18, c));
}

// ---------------------------------------------------------------- loop
let lastT = performance.now();
function frame(now) {
  const dt = Math.min(0.05, (now - lastT) / 1000); lastT = now;
  if (G && !paused && !G.done) {
    const steps = 4; const h = dt / steps;
    for (let i = 0; i < steps; i++) { updateTruck(h); if (G.mode === 'fork') updateForklift(h); }
    updateStage(dt);
    G.t += dt; G.msgT -= dt; G.shake = Math.max(0, G.shake - dt * 2);
    Radio.msgT -= dt;
    Radio.setVolume((G.mode === 'truck' ? 1 : 0.3) * Radio.level); // radio sits under the engine
    Sfx.update(G.rpm, G.throttle, G.mode === 'truck' && G.gear === 'R' && Math.abs(G.v) > 0.05 || (G.mode === 'fork' && G.fork.v < -0.1), G.t, G.mode === 'truck');
  } else if (Sfx.ctx) Sfx.update(0, 0, false, 0, false);
  render();
  requestAnimationFrame(frame);
}
requestAnimationFrame(frame);

// ---------------------------------------------------------------- menus
const $ = id => document.getElementById(id);
let helpOpen = false;
function toggleHelp() { helpOpen = !helpOpen; $('help').classList.toggle('hidden', !helpOpen); if (G && !G.done && $('menu').classList.contains('hidden')) paused = helpOpen; }
$('apBtn').addEventListener('click', e => { e.currentTarget.blur(); apToggle(); });
$('helpBtn').addEventListener('click', e => { e.currentTarget.blur(); toggleHelp(); });
$('helpClose').addEventListener('click', toggleHelp);
function showMenu() { paused = true; $('menu').classList.remove('hidden'); $('result').classList.add('hidden'); Radio.audio.pause(); }
function startLevel(i) {
  $('menu').classList.add('hidden'); $('result').classList.add('hidden');
  Sfx.init(); if (Sfx.ctx && Sfx.ctx.state === 'suspended') Sfx.ctx.resume();
  newGame(i); paused = false;
  if (Radio.on) Radio.tune(RIG_STATION[rigN] || 0); // each rig has its own default station
  Radio.load(); // adds more stations from radio-browser.info in the background
}
document.querySelectorAll('.rig').forEach(b => b.addEventListener('click', () => {
  document.querySelectorAll('.rig').forEach(x => x.classList.remove('sel')); b.classList.add('sel'); rigN = +b.dataset.rig;
}));
LEVELS.forEach((L, i) => {
  const b = document.createElement('button'); b.innerHTML = `<b>${L.title}</b><br><small>${L.blurb}</small>`;
  b.addEventListener('click', () => startLevel(i)); $('levels').appendChild(b);
});
$('addUrl').addEventListener('click', () => {
  const u = $('customUrl').value.trim();
  if (!/^https?:\/\//.test(u)) return;
  Radio.add('Custom: ' + u.replace(/^https?:\/\//, '').slice(0, 30), u); $('customUrl').value = ''; $('addUrl').textContent = 'Added ✓';
});
$('resNext').addEventListener('click', () => startLevel(Math.min(levelIdx + 1, LEVELS.length - 1)));
$('resRetry').addEventListener('click', () => startLevel(levelIdx));
$('resMenu').addEventListener('click', showMenu);

// ---------------------------------------------------------------- reversing school
const SCHOOL = [
`<h3>1. Why reversing a trailer feels backwards</h3>
<p>Going forward, a trailer is <b>stable</b>: it is pulled, and any angle between it and the truck dies away on its own.
In reverse it is <b>unstable</b>: the truck is <i>pushing</i> on the kingpin, and any angle grows by itself until it jackknifes.
That is why reversing needs constant small corrections and why drivers say "a trailer reverses opposite to the wheel".</p>
<svg viewBox="0 0 520 170" width="520"><g fill="none" stroke-width="3">
<rect x="300" y="65" width="90" height="40" fill="#c9302c"/><rect x="110" y="62" width="180" height="46" fill="#6e6458"/>
<circle cx="294" cy="85" r="6" fill="#ffd23c"/><path d="M110 85 L30 85" stroke="#aaa" stroke-dasharray="6 6"/>
<path d="M200 60 C150 40 100 30 40 40" stroke="#ff6060"/><path d="M200 110 C150 130 100 140 40 130" stroke="#7fe07f"/></g>
<text x="300" y="130" fill="#ddd" font-size="13">wheel right</text><text x="40" y="30" fill="#ff8080" font-size="13">trailer rear goes LEFT</text>
<text x="40" y="155" fill="#7fe07f" font-size="13">wheel left: trailer rear goes RIGHT</text></svg>
<p><b>Hand at the bottom of the wheel:</b> put one hand at 6 o'clock and move it toward the side you want the <b>back of the trailer</b> to go. It is the oldest trick in the book and it works.</p>`,

`<h3>2. The one equation every driver feels</h3>
<p>Call the steering angle <code>δ</code>, the prime mover wheelbase <code>L</code>, the kingpin to trailer-axle distance <code>D</code>
and the articulation angle (truck heading minus trailer heading) <code>γ</code>. With the fifth wheel roughly over the drive axles:</p>
<div class="formula">dγ/dt = v · ( tan δ / L  −  sin γ / D )</div>
<p>Set the bracket to zero and you get the steering angle that <b>holds</b> the current articulation steady:</p>
<div class="formula">δ_hold = atan( L · sin γ / D )</div>
<p>In this game <code>L = 4.2 m</code> and <code>D = 10.4 m</code>, so to hold a 30° articulation you need
<code>atan(4.2 × 0.5 / 10.4) ≈ 11.4°</code> of wheel. In reverse (v negative):</p>
<ul><li>Wheel <b>short of</b> δ_hold → the angle keeps <b>growing</b> (trailer swings further in).</li>
<li>Wheel <b>past</b> δ_hold, toward the trailer → the angle <b>shrinks</b>. That is "following the trailer".</li></ul>
<p>With coach view on (G), the yellow <b>HOLD</b> marker on the steering bar shows exactly this angle live.</p>`,

`<h3>3. The longer the trailer, the easier (really)</h3>
<p>Look at <code>sin γ / D</code>: a long trailer (big D) reacts <b>slowly</b>. A short trailer swings fast and is the hardest to reverse,
which is why a box trailer on a ute is twitchier than a 13.7 m semi. The rate the angle runs away at speed v is roughly <code>v / D</code> per radian,
so at walking pace (1.4 m/s) a 10.4 m trailer gives you about 7 seconds per radian to react. Go slow: time is your friend.</p>
<h3>Jackknife angle</h3>
<p>There is a limit beyond which no amount of steering can bring it back: when <code>sin γ / D &gt; tan δ_max / L</code>.
With 38° of lock: <code>sin γ &gt; 10.4 × tan 38° / 4.2 ≈ 1.93</code> is impossible, so you can always recover in theory.
In practice the cab hits the trailer around 80-90°. Keep it under ~45° and you are in control.</p>`,

`<h3>4. The 90° alley dock, the way drivers are taught</h3>
<ol>
<li><b>Set up.</b> Drive past the dock on the driver's side (the right in Australia) until your trailer axles are about a trailer-length past the bay.</li>
<li><b>Angle away.</b> Steer away from the dock while still moving forward so the tractor ends up 30-45° to the bay. The trailer rear now points toward it.</li>
<li><b>Start the swing.</b> Reverse with the wheel turned toward the dock side: the trailer rear swings in. (Hand at bottom of wheel → toward the dock.)</li>
<li><b>Follow it.</b> As soon as the trailer is swinging, steer the other way (past HOLD) so the tractor "chases" the trailer and the articulation stops growing.</li>
<li><b>Straighten.</b> When the trailer is lined up with the bay, keep the tractor following it until both are straight. Then straight-back in.</li>
<li><b>G.O.A.L.</b> Get Out And Look. In the game, zoom out (mouse wheel) or use coach view. A pull-up costs a little pay; a crunch costs a lot more.</li>
</ol>`,

`<h3>5. B-doubles, B-triples, road trains and truck-and-dog</h3>
<p><b>Truck and dog</b> (tippers all over Victoria): a rigid truck tows a dog trailer whose front axles sit on a turntable at the end of a
<b>drawbar</b> (the law caps it at 5 m from coupling to front axle group). That drawbar gap lets the two bodies swing without hitting.
It is two hinges (coupling and turntable), so in reverse it behaves like a road train dolly: twitchy. Overall length limit 19 m, 20 m from mid-2026.</p>
<p><b>B-double / B-triple</b> (the common Aussie highway rig): the lead trailer carries its own <b>fifth wheel</b> over its rear axles,
and the next trailer's kingpin sits on it. One hinge per trailer, no drawbar. It reverses like a semi with a second, shorter-reacting link behind it:
hard, but drivers do it at depots every day.</p>
<p><b>A-double road train</b>: each extra trailer hangs off a <b>converter dolly</b> on a drawbar, so it adds <b>two</b> hinges.
The dolly's short drawbar (D ≈ 3.4 m) is the twitchiest link of all, and errors compound down the chain.
Real road train drivers almost never reverse one: they break it down at a <b>road train assembly area</b> and shunt one trailer at a time.</p>
<p>Tips: go painfully slow, use tiny inputs, watch the <b>last</b> articulation gauge, and treat coach view's yellow line as gospel.</p>`,
];
let schoolPage = 0;
function showSchool() { $('school').classList.remove('hidden'); renderSchool(); }
function renderSchool() { $('schoolPages').innerHTML = SCHOOL[schoolPage]; $('schoolNum').textContent = `${schoolPage + 1} / ${SCHOOL.length}`; }
$('schoolBtn').addEventListener('click', showSchool);
$('schoolPrev').addEventListener('click', () => { schoolPage = Math.max(0, schoolPage - 1); renderSchool(); });
$('schoolNext').addEventListener('click', () => { schoolPage = Math.min(SCHOOL.length - 1, schoolPage + 1); renderSchool(); });
$('schoolClose').addEventListener('click', () => $('school').classList.add('hidden'));

// expose for automated testing
window.__oh = { AP, APK, apGains, setRigN(n){rigN=n;}, apToggle, sim(sec) { // fast-forward the simulation (testing)
    for (let k = 0; k < sec * 60 && G && !G.done; k++) { const dt = 1 / 60; for (let i = 0; i < 4; i++) { updateTruck(dt / 4); if (G.mode === 'fork') updateForklift(dt / 4); } updateStage(dt); G.t += dt; G.msgT -= dt; }
  }, get G() { return G; }, startLevel, setRig(n) { rigN = n; }, LEVELS, bayCheck, holdSteer };
