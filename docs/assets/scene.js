// The hero stage: five machine cells, each working its own planning grid.
//
// The grid, the route, the velocity profile and every tool position come from
// the compiled library, so what moves on screen is what the library computes.
// Each cell is a different kinematic class, and each one is driven by the part
// of the library that suits it: a cartesian portal runs one long profile, the
// two serial arms solve their own closed-form inverse kinematics over it, the
// delta flies short S-curve hops between stations, and the rover steers along
// a planned route with its pose integrated tick by tick. The cells rotate on a
// timer and each visit lays out a fresh grid, so the stage keeps showing new
// work without any of it being posed by hand.

import { palette } from "./palette.js";

const PITCH = 1;
const V_MAX = 3.6;
const A_MAX = 3;
const J_MAX = 11;
const DWELL = 1.3;
const MIN_HOLD = 7;
// The delta works from a flying start: its tool rides this far above the bed
// between stations, which is what a pick-and-place head does over pallets.
const AIR_TOOL_Y = 0.78;

const CELLS = [
  {
    id: "portal",
    label: "portal",
    algo: "cartesian 3-axis",
    cols: 12,
    rows: 8,
    seed: 0x51ed,
    camera: { pos: [13.2, 11.6, 14.9], look: [0, 1.15, 0] },
  },
  {
    id: "scara",
    label: "scara",
    algo: "planar 2R",
    cols: 10,
    rows: 8,
    seed: 0x2b9c,
    camera: { pos: [9.4, 10.2, 15.2], look: [0, 1.5, -1.6] },
  },
  {
    id: "arm",
    label: "articulated",
    algo: "yaw + vertical 2R",
    cols: 9,
    rows: 7,
    seed: 0x7a13,
    camera: { pos: [8.8, 9.8, 14.4], look: [0, 1.9, -1.5] },
  },
  {
    id: "delta",
    label: "delta",
    algo: "three-plane IK",
    cols: 7,
    rows: 5,
    seed: 0x3c6a,
    camera: { pos: [9.5, 7.5, 12.9], look: [0, 2.3, 0] },
    air: true,
  },
  {
    id: "gantry",
    label: "gantry",
    algo: "MPC belt sync",
    sub: "12.4 m",
    hud: ["progress", "feed", "gap", "belt"],
    bare: true,
    seed: 0x6f21,
    camera: { pos: [7.4, 7.2, 16.6], look: [0.4, 1.28, 0], follow: 0.16 },
  },
  {
    id: "rover",
    label: "rover",
    algo: "A* then pursuit",
    cols: 7,
    rows: 5,
    seed: 0x1d3f,
    camera: { pos: [5.4, 5.4, 8.0], look: [0, 0.6, -0.4], follow: 0.72 },
  },
];

const canvas = document.getElementById("cell-canvas");
const stage = canvas?.closest(".stage");
const reduceMotion = matchMedia("(prefers-reduced-motion: reduce)");

start();

function start() {
  if (!canvas || !stage) return;

  const note = stage.querySelector("[data-stage-note]");
  const algo = stage.querySelector("[data-stage-algo]");
  const env = stage.querySelector("[data-stage-env]");
  const meter = stage.querySelector("[data-cell-meter]");
  const reticle = stage.querySelector("[data-reticle]");
  const retX = stage.querySelector("[data-ret-x]");
  const retZ = stage.querySelector("[data-ret-z]");
  const chips = [...stage.querySelectorAll("[data-cell]")];

  // --- the library ------------------------------------------------------

  function ask(request) {
    const fn = globalThis.MoonMCL;
    if (typeof fn !== "function") return null;
    const out = fn(request);
    if (!out || out.startsWith("ERR")) return null;
    return out;
  }

  // --- layouts ----------------------------------------------------------

  function rng(seed) {
    let s = seed >>> 0;
    return () => {
      s = (s + 0x6d2b79f5) >>> 0;
      let t = Math.imul(s ^ (s >>> 15), 1 | s);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }

  // A start on the left edge, a goal on the right edge, and a handful of
  // clusters in between. Clusters never touch the two end columns, so the
  // ends stay open while the middle fills with castings.
  function layoutOf(cfg, seed) {
    const r = rng(seed);
    const blocked = new Set();
    const clusters = Math.max(3, Math.round((cfg.cols * cfg.rows) / 15));

    for (let k = 0; k < clusters; k++) {
      let c = 2 + Math.floor(r() * (cfg.cols - 4));
      let row = Math.floor(r() * cfg.rows);
      const len = 2 + Math.floor(r() * 5);
      for (let s = 0; s < len; s++) {
        blocked.add(row * cfg.cols + c);
        const turn = r();
        if (turn < 0.34) c = Math.min(cfg.cols - 3, c + 1);
        else if (turn < 0.52) c = Math.max(2, c - 1);
        else row = Math.min(cfg.rows - 1, Math.max(0, row + (r() < 0.5 ? 1 : -1)));
      }
    }

    const start = Math.floor(r() * cfg.rows) * cfg.cols;
    const goal = Math.floor(r() * cfg.rows) * cfg.cols + (cfg.cols - 1);
    blocked.delete(start);
    blocked.delete(goal);
    return { start, goal, blocked: [...blocked].sort((a, b) => a - b) };
  }

  function route(cfg, layout) {
    const raw = ask(
      `plan;${cfg.rows};${cfg.cols};${layout.blocked.join("_")};${layout.start};${layout.goal};0`,
    );
    if (!raw || raw === "-") return null;
    const path = raw.split("\n").filter(Boolean).map(Number);
    if (path.length < 2 || path.some((n) => !Number.isFinite(n))) return null;
    return path;
  }

  // Keep re-seeding until the goal is reachable; a walled-off goal is a fine
  // result for the library but a dull three seconds for the stage.
  function workable(cfg, seed) {
    for (let k = 0; k < 28; k++) {
      const layout = layoutOf(cfg, (seed + k * 7919) >>> 0);
      const path = route(cfg, layout);
      if (path) return { ...layout, path };
    }
    const layout = { start: 0, goal: cfg.cols * cfg.rows - 1, blocked: [] };
    const path = route(cfg, layout);
    return path ? { ...layout, path } : null;
  }

  function profile(distance) {
    const raw = ask(`scurve;${distance};${V_MAX};${A_MAX};${J_MAX};480`);
    if (!raw) return null;
    return raw
      .split("\n")
      .filter(Boolean)
      .map((row) => row.split(",").map(Number));
  }

  // A delta does not run one long move: it flies from station to station, so
  // the route is cut into hops and each hop gets its own S-curve. The timing
  // below is therefore a list of profiles, not a single one.
  const HOP = 3;

  function hops(nodes) {
    const stops = [];
    for (let i = 0; i < nodes.length - 1; i += HOP) stops.push(i);
    stops.push(nodes.length - 1);

    const list = [];
    let t0 = 0;
    for (let k = 0; k < stops.length - 1; k++) {
      const a = stops[k];
      const b = stops[k + 1];
      const span = (b - a) * PITCH;
      const prof = profile(span);
      if (!prof) return null;
      const dur = prof[prof.length - 1][0];
      list.push({ a, b, span, prof, t0, dur, lift: Math.min(2, 0.55 + span * 0.26) });
      t0 += dur + 0.1;
    }
    return { list, stops, total: t0 };
  }

  // The rover is driven, not posed: the planner picks the route, the pursuit
  // law steers and the drive integrates its own pose. One row per tick.
  function roverTrack(cfg, layout) {
    const raw = ask(
      `rover;${cfg.rows};${cfg.cols};${layout.blocked.join("_")};${layout.start};${layout.goal};0.9;1.5;2.2;0.05;420`,
    );
    if (!raw || raw === "-") return null;
    const rows = raw.split("\n").filter(Boolean).map((r) => r.split(",").map(Number));
    if (rows.length < 4 || rows.some((r) => r.some((v) => !Number.isFinite(v)))) return null;
    return rows;
  }

  // --- small geometry helpers ------------------------------------------

  const box = (THREE, w, h, d, m) => new THREE.Mesh(new THREE.BoxGeometry(w, h, d), m);
  const cyl = (THREE, r1, r2, h, m, seg = 20) =>
    new THREE.Mesh(new THREE.CylinderGeometry(r1, r2, h, seg), m);

  function shadowTexture(THREE) {
    const size = 128;
    const c = document.createElement("canvas");
    c.width = c.height = size;
    const g = c.getContext("2d");
    const grad = g.createRadialGradient(size / 2, size / 2, 0, size / 2, size / 2, size / 2);
    grad.addColorStop(0, "rgba(0,0,0,0.58)");
    grad.addColorStop(0.5, "rgba(0,0,0,0.26)");
    grad.addColorStop(1, "rgba(0,0,0,0)");
    g.fillStyle = grad;
    g.fillRect(0, 0, size, size);
    const tex = new THREE.CanvasTexture(c);
    tex.colorSpace = THREE.SRGBColorSpace;
    return tex;
  }

  // A vertical gradient, used as the scene environment: metals need something
  // to reflect, and a two-stop sky keeps the machined surfaces legible without
  // a full studio rig.
  function paintEnv(canvas, colors) {
    const g = canvas.getContext("2d");
    const grad = g.createLinearGradient(0, 0, 0, canvas.height);
    grad.addColorStop(0, colors.paper);
    grad.addColorStop(0.42, colors.panel2);
    grad.addColorStop(0.72, colors.ink3);
    grad.addColorStop(1, colors.ink);
    g.fillStyle = grad;
    g.fillRect(0, 0, canvas.width, canvas.height);
  }

  function environment(THREE, colors) {
    const c = document.createElement("canvas");
    c.width = 8;
    c.height = 128;
    paintEnv(c, colors);
    const tex = new THREE.CanvasTexture(c);
    tex.mapping = THREE.EquirectangularReflectionMapping;
    tex.colorSpace = THREE.SRGBColorSpace;
    return tex;
  }

  // --- one cell ---------------------------------------------------------

  // --- materials --------------------------------------------------------

  // Every cell paints from the same palette. Anything that follows the theme
  // registers itself here, so a theme change repaints it in place rather than
  // rebuilding the cell.
  function materials(THREE, colors, painted) {
    const std = (key, metalness, roughness) => {
      const m = new THREE.MeshStandardMaterial({
        color: new THREE.Color(colors[key]),
        metalness,
        roughness,
      });
      painted.push([m, key, "color"]);
      return m;
    };

    const glow = (key, intensity, opacity = 1) => {
      const m = new THREE.MeshStandardMaterial({
        color: new THREE.Color(colors[key]),
        emissive: new THREE.Color(colors[key]),
        emissiveIntensity: intensity,
        metalness: 0.15,
        roughness: 0.4,
        transparent: opacity < 1,
        opacity,
      });
      painted.push([m, key, "color"], [m, key, "emissive"]);
      return m;
    };

    const line = (key, opacity) => {
      const m = new THREE.LineBasicMaterial({
        color: new THREE.Color(colors[key]),
        transparent: opacity < 1,
        opacity,
      });
      painted.push([m, key, "color"]);
      return m;
    };

    return {
      plate: std("line2", 0.5, 0.42),
      rim: std("ink3", 0.5, 0.55),
      steel: std("ink2", 0.85, 0.28),
      frame: std("ink2", 0.35, 0.55),
      block: std("ink3", 0.2, 0.84),
      cap: glow("amber", 0.3, 0.34),
      accent: glow("amber", 1.4),
      beacon: glow("amber", 1.2),
      ring: std("line2", 0.45, 0.6),
      hair: line("line2", 0.5),
      faint: line("line2", 0.22),
      tape: line("amber", 0.25),
      cable: line("line2", 0.45),
    };
  }

  function buildCell(THREE, cfg, seed, colors, shadowTex) {
    const layout = workable(cfg, seed);
    if (!layout) return null;

    const poses = cfg.id === "rover" ? roverTrack(cfg, layout) : null;
    if (cfg.id === "rover" && !poses) return null;

    const painted = [];
    const root = new THREE.Group();
    const M = materials(THREE, colors, painted);

    const shadowMat = new THREE.MeshBasicMaterial({
      map: shadowTex,
      transparent: true,
      opacity: 0.5,
      depthWrite: false,
    });
    shadowTex.userData.shared = true;

    function shade(x, z, w, d, opacity = 0.5, parent = root) {
      const m = new THREE.Mesh(new THREE.PlaneGeometry(w, d), shadowMat.clone());
      m.material.opacity = opacity;
      m.rotation.x = -Math.PI / 2;
      m.position.set(x, 0.012, z);
      parent.add(m);
    }

    const bedW = cfg.cols * PITCH;
    const bedD = cfg.rows * PITCH;
    const halfW = bedW / 2;
    const halfD = bedD / 2;

    // --- the bed --------------------------------------------------------

    const plate = box(THREE, bedW + 1, 0.24, bedD + 1, M.plate);
    plate.position.y = -0.13;
    root.add(plate);

    const rim = box(THREE, bedW + 1.55, 0.1, bedD + 1.55, M.rim);
    rim.position.y = -0.24;
    root.add(rim);

    for (const sx of [-1, 1]) {
      for (const sz of [-1, 1]) {
        const foot = cyl(THREE, 0.11, 0.11, 0.22, M.steel, 12);
        foot.position.set(sx * (halfW + 0.55), -0.36, sz * (halfD + 0.55));
        root.add(foot);
        const pad = box(THREE, 0.46, 0.05, 0.46, M.frame);
        pad.position.set(sx * (halfW + 0.42), 0, sz * (halfD + 0.42));
        root.add(pad);
        const bolt = cyl(THREE, 0.05, 0.05, 0.06, M.steel, 6);
        bolt.position.set(sx * (halfW + 0.42), 0.04, sz * (halfD + 0.42));
        root.add(bolt);
      }
    }

    const pts = [];
    for (let c = 0; c <= cfg.cols; c++) {
      const x = -halfW + c * PITCH;
      pts.push(x, 0.003, -halfD, x, 0.003, halfD);
    }
    for (let r = 0; r <= cfg.rows; r++) {
      const z = -halfD + r * PITCH;
      pts.push(-halfW, 0.003, z, halfW, 0.003, z);
    }
    const gridGeo = new THREE.BufferGeometry();
    gridGeo.setAttribute("position", new THREE.Float32BufferAttribute(pts, 3));
    root.add(new THREE.LineSegments(gridGeo, M.hair));

    // Survey grid on the floor, and floor tape around the cell.
    const far = [];
    for (let k = -10; k <= 10; k++) {
      const x = -halfW + k * PITCH * 1.6;
      far.push(x, -0.31, -15, x, -0.31, 15);
      const z = -halfD + k * PITCH * 1.6;
      far.push(-17, -0.31, z, 17, -0.31, z);
    }
    const farGeo = new THREE.BufferGeometry();
    farGeo.setAttribute("position", new THREE.Float32BufferAttribute(far, 3));
    root.add(new THREE.LineSegments(farGeo, M.faint));

    const taped = (x0, z0, x1, z1) => {
      const g = new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(x0, -0.3, z0),
        new THREE.Vector3(x1, -0.3, z0),
        new THREE.Vector3(x1, -0.3, z1),
        new THREE.Vector3(x0, -0.3, z1),
        new THREE.Vector3(x0, -0.3, z0),
      ]);
      root.add(new THREE.Line(g, M.tape));
    };
    taped(-halfW - 1.05, -halfD - 1.05, halfW + 1.05, halfD + 1.05);

    // Edge scale: a tick per column along the front, per row along the left.
    const ticks = [];
    for (let c = 1; c < cfg.cols; c++) {
      const x = -halfW + c * PITCH;
      ticks.push(x, 0.004, halfD + 0.62, x, 0.004, halfD + 0.78);
    }
    for (let r = 1; r < cfg.rows; r++) {
      const z = -halfD + r * PITCH;
      ticks.push(-halfW - 0.78, 0.004, z, -halfW - 0.62, 0.004, z);
    }
    const tickGeo = new THREE.BufferGeometry();
    tickGeo.setAttribute("position", new THREE.Float32BufferAttribute(ticks, 3));
    root.add(new THREE.LineSegments(tickGeo, M.tape));

    // --- castings -------------------------------------------------------

    const cellOf = (idx) => [idx % cfg.cols, Math.floor(idx / cfg.cols)];
    const worldOf = (col, row) => [
      -halfW + (col + 0.5) * PITCH,
      -halfD + (row + 0.5) * PITCH,
    ];

    // A flying machine keeps its head above the work, so this cell stacks low
    // pallets rather than tall castings.
    const blockGeo = new THREE.BoxGeometry(PITCH * 0.84, 1, PITCH * 0.84);
    const tall = cfg.air ? 0.46 : 0.95;
    for (const idx of layout.blocked) {
      const [c, r] = cellOf(idx);
      const [x, z] = worldOf(c, r);
      const h = tall + ((idx * 37) % 5) * (cfg.air ? 0.07 : 0.13);
      const m = new THREE.Mesh(blockGeo, M.block);
      m.scale.y = h;
      m.position.set(x, h / 2, z);
      root.add(m);

      const cap = box(THREE, PITCH * 0.84, 0.012, PITCH * 0.84, M.cap);
      cap.position.set(x, h + 0.007, z);
      root.add(cap);

      shade(x, z, PITCH * 1.9, PITCH * 1.9, 0.42);
    }

    // Blanks on cells the route keeps clear, so the tool never cuts through one.
    const routeSet = new Set(layout.path);
    const near = (idx) => {
      const [c, r] = cellOf(idx);
      for (let dc = -1; dc <= 1; dc++) {
        for (let dr = -1; dr <= 1; dr++) {
          const cc = c + dc;
          const rr = r + dr;
          if (cc < 0 || rr < 0 || cc >= cfg.cols || rr >= cfg.rows) continue;
          if (routeSet.has(rr * cfg.cols + cc)) return true;
        }
      }
      return false;
    };
    const blockedSet = new Set(layout.blocked);
    let blanks = 0;
    for (let idx = 0; idx < cfg.cols * cfg.rows && blanks < 3; idx += 3) {
      if (routeSet.has(idx) || blockedSet.has(idx) || near(idx)) continue;
      const [c, r] = cellOf(idx);
      const [x, z] = worldOf(c, r);
      const blank = box(THREE, 0.5, 0.18, 0.5, M.steel);
      blank.position.set(x, 0.09, z);
      root.add(blank);
      shade(x, z, 1.1, 1.1, 0.34);
      blanks++;
    }

    // --- route ----------------------------------------------------------

    const nodes = layout.path.map((idx) => {
      const [c, r] = cellOf(idx);
      const [x, z] = worldOf(c, r);
      return new THREE.Vector3(x, 0.04, z);
    });

    // A path drawn as a ribbon, not a hairline: a one-pixel line disappears on
    // a bed this size, and the cut has to read as material removed.
    function ribbon(path, width, opacity) {
      const n = path.length;
      const pos = new Float32Array(n * 6);
      const idx = [];
      for (let i = 0; i < n; i++) {
        const a = path[Math.max(0, i - 1)];
        const b = path[Math.min(n - 1, i + 1)];
        let dx = b.x - a.x;
        let dz = b.z - a.z;
        const len = Math.hypot(dx, dz) || 1;
        dx /= len;
        dz /= len;
        const nx = -dz * width;
        const nz = dx * width;
        pos[i * 6] = path[i].x + nx;
        pos[i * 6 + 1] = 0.045;
        pos[i * 6 + 2] = path[i].z + nz;
        pos[i * 6 + 3] = path[i].x - nx;
        pos[i * 6 + 4] = 0.045;
        pos[i * 6 + 5] = path[i].z - nz;
      }
      for (let i = 0; i < n - 1; i++) {
        const a = i * 2;
        idx.push(a, a + 1, a + 2, a + 1, a + 3, a + 2);
      }
      const geo = new THREE.BufferGeometry();
      geo.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3));
      geo.setIndex(idx);
      const m = new THREE.MeshBasicMaterial({
        color: new THREE.Color(colors.amber),
        transparent: true,
        opacity,
        side: THREE.DoubleSide,
        depthWrite: false,
      });
      painted.push([m, "amber", "color"]);
      root.add(new THREE.Mesh(geo, m));
      return { geo, count: idx.length };
    }

    // The delta never touches the bed between stations, so its trace is the
    // flight itself: one tube through the hops, revealed as the tool flies.
    const fly = cfg.air ? hops(nodes) : null;
    const planned = ribbon(nodes, 0.03, 0.12);
    planned.geo.setDrawRange(0, planned.count);

    let halo = null;
    let cut = null;
    let tube = null;
    if (fly) {
      const points = [];
      const times = [];
      for (const arc of fly.list) {
        const n = 9;
        for (let i = 0; i <= n; i++) {
          if (i === 0 && points.length) continue; // the station is shared
          const t = arc.t0 + (arc.dur * i) / n;
          const { s } = sampleAt(arc.prof, (arc.dur * i) / n);
          const f = Math.min(1, Math.max(0, s / arc.span));
          points.push(
            new THREE.Vector3(
              nodes[arc.a].x + (nodes[arc.b].x - nodes[arc.a].x) * f,
              AIR_TOOL_Y + Math.sin(Math.PI * f) * arc.lift,
              nodes[arc.a].z + (nodes[arc.b].z - nodes[arc.a].z) * f,
            ),
          );
          times.push(t);
        }
      }
      const curve = new THREE.CatmullRomCurve3(points);
      const geo = new THREE.TubeGeometry(curve, (points.length - 1) * 2, 0.048, 6, false);
      const m = new THREE.MeshBasicMaterial({
        color: new THREE.Color(colors.amber),
        transparent: true,
        opacity: 0.95,
        depthWrite: false,
      });
      painted.push([m, "amber", "color"]);
      root.add(new THREE.Mesh(geo, m));
      geo.setDrawRange(0, 0);
      tube = { geo, count: geo.index.count, times };
    } else {
      halo = ribbon(nodes, 0.14, 0.2);
      cut = ribbon(nodes, 0.065, 1);
      halo.geo.setDrawRange(0, 0);
      cut.geo.setDrawRange(0, 0);
    }

    const goalRing = new THREE.Mesh(new THREE.TorusGeometry(0.3, 0.014, 8, 40), M.accent);
    goalRing.rotation.x = -Math.PI / 2;
    goalRing.position.copy(nodes[nodes.length - 1]).setY(0.05);
    root.add(goalRing);

    const startMark = box(THREE, 0.34, 0.01, 0.07, M.accent);
    startMark.position.copy(nodes[0]).setY(0.05);
    root.add(startMark);
    const startMark2 = startMark.clone();
    startMark2.rotation.y = Math.PI / 2;
    root.add(startMark2);

    // --- the machine ----------------------------------------------------

    const dims = { halfW, halfD, bedW, bedD };
    const machine =
      cfg.id === "portal"
        ? portal(THREE, M, dims, root)
        : cfg.id === "scara"
          ? scara(THREE, M, dims, root, shade)
          : cfg.id === "delta"
            ? delta(THREE, M, dims, root, colors)
            : cfg.id === "rover"
              ? rover(THREE, M, dims, root, shade)
              : arm(THREE, M, dims, root, shade);

    // --- motion ---------------------------------------------------------

    const distance = (nodes.length - 1) * PITCH;
    const track =
      poses || fly
        ? null
        : (profile(distance) ?? [
            [0, 0, 0],
            [1.5, distance, 0],
          ]);
    const total = poses
      ? poses[poses.length - 1][0] + 0.5
      : fly
        ? fly.total
        : track[track.length - 1][0];

    // Station pads: the stops the delta hops between, marked on the bed.
    if (fly) {
      for (const idx of fly.stops) {
        const ring = new THREE.Mesh(new THREE.TorusGeometry(0.23, 0.012, 6, 30), M.ring);
        ring.rotation.x = -Math.PI / 2;
        ring.position.set(nodes[idx].x, 0.04, nodes[idx].z);
        root.add(ring);
      }
    }

    function sampleAt(prof, t) {
      const last = prof.length - 1;
      let lo = 0;
      let hi = last;
      while (hi - lo > 1) {
        const mid = (lo + hi) >> 1;
        if (prof[mid][0] <= t) lo = mid;
        else hi = mid;
      }
      const a = prof[lo];
      const b = prof[hi];
      const span = b[0] - a[0] || 1;
      const f = Math.min(1, Math.max(0, (t - a[0]) / span));
      return { s: a[1] + (b[1] - a[1]) * f, v: a[2] + (b[2] - a[2]) * f };
    }

    function update(t) {
      let px;
      let pz;
      let speed;

      if (poses) {
        const i = Math.min(poses.length - 1, Math.max(0, Math.floor(t / 0.05)));
        const row = poses[i];
        px = row[1];
        pz = row[2];
        speed = row[4];
        machine.update(px, pz, row[3], row[4], row[5], 0.05);
      } else if (fly) {
        let arc = fly.list[fly.list.length - 1];
        for (const a of fly.list) {
          if (t >= a.t0) arc = a;
        }
        const { s, v } = sampleAt(arc.prof, Math.max(0, t - arc.t0));
        const f = Math.min(1, Math.max(0, s / arc.span));
        px = nodes[arc.a].x + (nodes[arc.b].x - nodes[arc.a].x) * f;
        pz = nodes[arc.a].z + (nodes[arc.b].z - nodes[arc.a].z) * f;
        speed = v;
        machine.update(px, pz, machine.toolY + Math.sin(Math.PI * f) * arc.lift);
      } else {
        const { s, v } = sampleAt(track, t);
        const at = Math.min(distance, Math.max(0, s));
        const k = Math.min(nodes.length - 2, Math.floor(at / PITCH));
        const f = Math.min(1, Math.max(0, at / PITCH - k));
        px = nodes[k].x + (nodes[k + 1].x - nodes[k].x) * f;
        pz = nodes[k].z + (nodes[k + 1].z - nodes[k].z) * f;
        speed = v;
        machine.update(px, pz, v);
      }

      // The cut ends where the tool is: the nearest route node is the one just
      // left behind.
      let near = 0;
      let best = Infinity;
      for (let i = 0; i < nodes.length; i++) {
        const dx = nodes[i].x - px;
        const dz = nodes[i].z - pz;
        const d2 = dx * dx + dz * dz;
        if (d2 < best) {
          best = d2;
          near = i;
        }
      }
      if (tube) {
        let k = 0;
        while (k < tube.times.length && tube.times[k] <= t) k++;
        const f = k / (tube.times.length - 1);
        tube.geo.setDrawRange(0, Math.round((f * tube.count) / 6) * 6);
      } else {
        cut.geo.setDrawRange(0, near * 6);
        halo.geo.setDrawRange(0, near * 6);
      }

      goalRing.scale.setScalar(1 + Math.sin(t * 2.4) * 0.06);

      return { s: near * PITCH, v: speed, k: near };
    }

    function repaint(next) {
      for (const [m, key, prop] of painted) m[prop].set(next[key]);
      renderer.render(scene, camera);
    }

    function dispose() {
      const geos = new Set();
      const mats = new Set();
      root.traverse((o) => {
        if (o.geometry) geos.add(o.geometry);
        if (o.material) {
          for (const m of [].concat(o.material)) mats.add(m);
        }
      });
      for (const g of geos) g.dispose();
      for (const m of mats) {
        if (m.map && !m.map.userData.shared) m.map.dispose();
        m.dispose();
      }
    }

    return {
      cfg,
      root,
      nodes,
      total,
      distance,
      update,
      repaint,
      dispose,
      tip: machine.tip,
      hold: Math.min(34, Math.max(MIN_HOLD, total + (poses ? 2.6 : fly ? 1.8 : DWELL + 2.8))),
    };
  }

  // --- machines ---------------------------------------------------------

  function portal(THREE, M, d, root) {
    const postX = d.halfW + 0.85;
    const beamY = 3.5;
    const span = d.bedD + 2.4;

    for (const sx of [-1, 1]) {
      const rail = box(THREE, 0.22, 0.15, span, M.steel);
      rail.position.set(sx * postX, 0.075, 0);
      root.add(rail);
      for (const sz of [-1, 1]) {
        const stop = box(THREE, 0.34, 0.26, 0.16, M.frame);
        stop.position.set(sx * postX, 0.12, (sz * span) / 2);
        root.add(stop);
      }
    }

    const group = new THREE.Group();
    root.add(group);

    for (const sx of [-1, 1]) {
      const foot = box(THREE, 0.52, 0.16, 0.52, M.steel);
      foot.position.set(sx * postX, 0.1, 0);
      group.add(foot);
      const post = box(THREE, 0.32, beamY, 0.4, M.frame);
      post.position.set(sx * postX, beamY / 2, 0);
      group.add(post);
      // A dark web down each post, for depth.
      const web = box(THREE, 0.1, beamY - 0.5, 0.09, M.steel);
      web.position.set(sx * (postX - 0.19), beamY / 2, 0.16);
      group.add(web);
    }

    const beam = box(THREE, postX * 2 + 0.4, 0.36, 0.44, M.frame);
    beam.position.set(0, beamY, 0);
    group.add(beam);

    const strip = box(THREE, postX * 2 - 0.2, 0.02, 0.02, M.accent);
    strip.position.set(0, beamY + 0.19, 0.23);
    group.add(strip);

    const carriage = box(THREE, 0.7, 0.42, 0.6, M.steel);
    carriage.position.set(0, beamY - 0.21, 0);
    group.add(carriage);

    const status = box(THREE, 0.16, 0.06, 0.02, M.beacon);
    status.position.set(0.2, beamY - 0.15, 0.31);
    carriage.add(status);

    const ram = box(THREE, 0.13, 1, 0.13, M.steel);
    group.add(ram);

    const spindle = cyl(THREE, 0.11, 0.055, 0.32, M.steel, 20);
    group.add(spindle);

    const tip = new THREE.Object3D();
    group.add(tip);

    // Beacon on the far post.
    const lamp = cyl(THREE, 0.085, 0.085, 0.2, M.frame, 12);
    lamp.position.set(-postX, beamY + 0.28, 0);
    group.add(lamp);
    const lens = new THREE.Mesh(new THREE.SphereGeometry(0.085, 12, 10), M.beacon);
    lens.position.set(-postX, beamY + 0.42, 0);
    group.add(lens);

    // The energy chain, a line from the beam's fixed anchor to the carriage.
    const CABLE = 12;
    const cablePos = new Float32Array(CABLE * 3);
    const cableGeo = new THREE.BufferGeometry();
    cableGeo.setAttribute("position", new THREE.BufferAttribute(cablePos, 3));
    const cable = new THREE.Line(cableGeo, M.cable);
    group.add(cable);
    const anchor = new THREE.Vector3(-postX + 0.3, beamY + 0.22, 0);

    function update(x, z, v) {
      group.position.z = z;
      carriage.position.x = x;

      const toolY = 0.36 - Math.min(0.1, v * 0.016);
      const top = beamY - 0.42;
      const len = top - toolY - 0.26;
      ram.scale.y = len;
      ram.position.set(x, top - len / 2, 0);
      spindle.position.set(x, toolY + 0.2, 0);
      tip.position.set(x, toolY, 0);

      for (let i = 0; i < CABLE; i++) {
        const f = i / (CABLE - 1);
        cablePos[i * 3] = anchor.x + (x - anchor.x) * f;
        cablePos[i * 3 + 1] = anchor.y - Math.sin(Math.PI * f) * 0.5;
        cablePos[i * 3 + 2] = 0;
      }
      cableGeo.attributes.position.needsUpdate = true;
    }

    return { update, tip };
  }

  function scara(THREE, M, d, root, shade) {
    const baseZ = -d.halfD - 0.62;
    const planeY = 2.35;
    const need = Math.hypot(d.halfW, d.halfD - baseZ) + 0.3;
    const L1 = need * 0.56;
    const L2 = need * 0.5;

    const plate = box(THREE, 1.9, 0.18, 1.9, M.rim);
    plate.position.set(0, 0.09, baseZ);
    root.add(plate);
    const column = cyl(THREE, 0.54, 0.66, 2.3, M.frame, 24);
    column.position.set(0, 1.15, baseZ);
    root.add(column);
    const collar = cyl(THREE, 0.72, 0.72, 0.16, M.steel, 24);
    collar.position.set(0, 2.28, baseZ);
    root.add(collar);
    const lamp = new THREE.Mesh(new THREE.SphereGeometry(0.06, 10, 8), M.beacon);
    lamp.position.set(0, 1.9, baseZ + 0.56);
    root.add(lamp);
    shade(0, baseZ, 3, 3, 0.5);

    const group = new THREE.Group();
    group.position.set(0, planeY, baseZ);
    root.add(group);

    const shoulder = cyl(THREE, 0.4, 0.4, 0.52, M.steel, 20);
    group.add(shoulder);
    const shoulderHouse = box(THREE, 0.68, 0.46, 0.68, M.frame);
    group.add(shoulderHouse);

    const link1 = box(THREE, L1 - 0.5, 0.38, 0.54, M.frame);
    link1.position.set((L1 - 0.5) / 2 + 0.25, 0, 0);
    group.add(link1);
    const rib1 = box(THREE, L1 - 1, 0.08, 0.34, M.steel);
    rib1.position.set((L1 - 0.5) / 2 + 0.25, 0.22, 0);
    group.add(rib1);
    const duct = box(THREE, L1 - 1.1, 0.07, 0.14, M.steel);
    duct.position.set((L1 - 0.5) / 2 + 0.25, -0.23, 0.18);
    group.add(duct);

    const stripe1 = box(THREE, L1 - 1.9, 0.05, 0.02, M.accent);
    stripe1.position.set((L1 - 0.5) / 2 + 0.25, 0.09, 0.28);
    group.add(stripe1);

    // Counterweight behind the shoulder, the way a SCARA carries its motor.
    const weight = box(THREE, 0.82, 0.4, 0.52, M.steel);
    weight.position.set(-0.72, 0, 0);
    group.add(weight);

    const elbow = new THREE.Group();
    elbow.position.set(L1, 0, 0);
    group.add(elbow);
    const elbowHouse = cyl(THREE, 0.32, 0.32, 0.5, M.steel, 18);
    elbow.add(elbowHouse);

    const link2 = box(THREE, L2 - 0.4, 0.32, 0.44, M.frame);
    link2.position.set((L2 - 0.4) / 2 + 0.2, 0, 0);
    elbow.add(link2);
    const rib2 = box(THREE, L2 - 1, 0.07, 0.28, M.steel);
    rib2.position.set((L2 - 0.4) / 2 + 0.2, 0.19, 0);
    elbow.add(rib2);

    const wrist = cyl(THREE, 0.24, 0.24, 0.4, M.steel, 18);
    wrist.position.set(L2, 0, 0);
    elbow.add(wrist);

    const quillLen = planeY - 0.32;
    const quill = cyl(THREE, 0.1, 0.1, quillLen, M.steel, 14);
    quill.position.set(L2, -quillLen / 2, 0);
    elbow.add(quill);

    const head = box(THREE, 0.34, 0.16, 0.34, M.steel);
    head.position.set(L2, -quillLen + 0.04, 0);
    elbow.add(head);
    for (const sx of [-1, 1]) {
      const finger = box(THREE, 0.05, 0.18, 0.13, M.steel);
      finger.position.set(L2 + sx * 0.11, -quillLen - 0.06, 0);
      elbow.add(finger);
    }

    const tip = new THREE.Object3D();
    tip.position.set(L2, -quillLen - 0.02, 0);
    elbow.add(tip);

    let prevT1 = null;
    let prevE = null;
    function wrapDiff(a, b) {
      let d = a - b;
      while (d > Math.PI) d -= 2 * Math.PI;
      while (d < -Math.PI) d += 2 * Math.PI;
      return Math.abs(d);
    }

    function update(x, z) {
      const dx = x;
      const dz = z - baseZ;
      const raw = Math.hypot(dx, dz);
      const reach = L1 + L2 - 0.05;
      const floor = Math.abs(L1 - L2) + 0.05;
      const dist = Math.min(reach, Math.max(floor, raw));
      const cosE = (dist * dist - L1 * L1 - L2 * L2) / (2 * L1 * L2);
      const e = Math.acos(Math.min(1, Math.max(-1, cosE)));

      // Pick the rear-elbow solution on the first pose, then stay on the
      // nearest joint-space branch so the arm never snaps across mid-path.
      const pick = (s) => {
        const t1 =
          Math.atan2(dz, dx) - Math.atan2(L2 * Math.sin(s * e), L1 + L2 * Math.cos(s * e));
        const ez = baseZ + Math.sin(t1) * L1;
        return { t1, s, e: s * e, ez };
      };
      const a = pick(1);
      const b = pick(-1);
      let chosen;
      if (prevT1 === null) {
        chosen = a.ez < b.ez ? a : b;
      } else {
        const ca = wrapDiff(a.t1, prevT1) + wrapDiff(a.e, prevE);
        const cb = wrapDiff(b.t1, prevT1) + wrapDiff(b.e, prevE);
        chosen = ca <= cb ? a : b;
      }
      prevT1 = chosen.t1;
      prevE = chosen.e;

      group.rotation.y = -chosen.t1;
      elbow.rotation.y = -chosen.e;
    }

    return { update, tip };
  }

  function arm(THREE, M, d, root, shade) {
    const baseZ = -d.halfD - 0.72;
    const shoulderY = 2.6;
    const toolY = 0.6;
    const wristDown = 1.05;
    const need = Math.hypot(d.halfW, d.halfD - baseZ) + 0.25;
    const L1 = need * 0.54;
    const L2 = need * 0.47;

    const plate = box(THREE, 1.9, 0.18, 1.9, M.rim);
    plate.position.set(0, 0.09, baseZ);
    root.add(plate);
    const plinth = cyl(THREE, 0.64, 0.84, 1.75, M.frame, 24);
    plinth.position.set(0, 0.95, baseZ);
    root.add(plinth);
    const waist = cyl(THREE, 0.6, 0.6, 0.52, M.steel, 24);
    waist.position.set(0, 2.05, baseZ);
    root.add(waist);
    const lamp = new THREE.Mesh(new THREE.SphereGeometry(0.06, 10, 8), M.beacon);
    lamp.position.set(0, 1.1, baseZ + 0.64);
    root.add(lamp);
    shade(0, baseZ, 3.2, 3.2, 0.5);

    const yaw = new THREE.Group();
    yaw.position.set(0, shoulderY, baseZ);
    root.add(yaw);

    const shoulder = cyl(THREE, 0.4, 0.4, 0.7, M.steel, 20);
    shoulder.rotation.x = Math.PI / 2;
    yaw.add(shoulder);

    const upper = new THREE.Group();
    yaw.add(upper);

    const link1 = box(THREE, L1 - 0.3, 0.42, 0.5, M.frame);
    link1.position.set((L1 - 0.3) / 2 + 0.15, 0, 0);
    upper.add(link1);
    const rib1 = box(THREE, L1 - 0.9, 0.08, 0.34, M.steel);
    rib1.position.set((L1 - 0.3) / 2 + 0.15, 0.25, 0);
    upper.add(rib1);
    const duct1 = box(THREE, L1 - 1, 0.08, 0.16, M.steel);
    duct1.position.set((L1 - 0.3) / 2 + 0.15, -0.26, 0.16);
    upper.add(duct1);
    const motor = box(THREE, 0.5, 0.34, 0.42, M.steel);
    motor.position.set(-0.5, 0, 0);
    upper.add(motor);

    const stripe1 = box(THREE, L1 - 1.7, 0.05, 0.02, M.accent);
    stripe1.position.set((L1 - 0.3) / 2 + 0.15, 0.09, 0.26);
    upper.add(stripe1);

    const forearm = new THREE.Group();
    forearm.position.set(L1, 0, 0);
    upper.add(forearm);
    const elbowHouse = cyl(THREE, 0.29, 0.29, 0.52, M.steel, 18);
    elbowHouse.rotation.x = Math.PI / 2;
    forearm.add(elbowHouse);

    const link2 = box(THREE, L2 - 0.3, 0.34, 0.42, M.frame);
    link2.position.set((L2 - 0.3) / 2 + 0.15, 0, 0);
    forearm.add(link2);
    const rib2 = box(THREE, L2 - 0.9, 0.07, 0.26, M.steel);
    rib2.position.set((L2 - 0.3) / 2 + 0.15, 0.21, 0);
    forearm.add(rib2);
    const stripe2 = box(THREE, L2 - 1.5, 0.05, 0.02, M.accent);
    stripe2.position.set((L2 - 0.3) / 2 + 0.15, 0.07, 0.22);
    forearm.add(stripe2);

    const wrist = new THREE.Group();
    wrist.position.set(L2, 0, 0);
    forearm.add(wrist);
    const wristHouse = cyl(THREE, 0.21, 0.21, 0.36, M.steel, 16);
    wristHouse.rotation.x = Math.PI / 2;
    wrist.add(wristHouse);

    const tool = box(THREE, 0.17, 0.87, 0.17, M.steel);
    tool.position.set(0, -0.455, 0);
    wrist.add(tool);
    const head = box(THREE, 0.3, 0.12, 0.3, M.steel);
    head.position.set(0, -0.92, 0);
    wrist.add(head);
    for (const sx of [-1, 1]) {
      const finger = box(THREE, 0.045, 0.16, 0.11, M.steel);
      finger.position.set(sx * 0.1, -1.04, 0);
      wrist.add(finger);
    }

    const tip = new THREE.Object3D();
    tip.position.set(0, -1.05, 0);
    wrist.add(tip);

    function update(x, z) {
      const dx = x;
      const dz = z - baseZ;
      const r0 = Math.max(0.4, Math.hypot(dx, dz));
      const dy = toolY + wristDown - shoulderY;
      const limit = L1 + L2 - 0.05;
      const r = Math.min(r0, Math.sqrt(Math.max(1e-4, limit * limit - dy * dy)));
      const dist = Math.hypot(r, dy);
      const cosE = (dist * dist - L1 * L1 - L2 * L2) / (2 * L1 * L2);
      const e = Math.acos(Math.min(1, Math.max(-1, cosE)));

      // Elbow up: of the two solutions, take the one whose elbow rides higher.
      const pick = (s) => {
        const a2 = s * e;
        const a1 = Math.atan2(dy, r) - Math.atan2(L2 * Math.sin(a2), L1 + L2 * Math.cos(a2));
        return { a1, a2, y: L1 * Math.sin(a1) };
      };
      const a = pick(1);
      const b = pick(-1);
      const chosen = a.y > b.y ? a : b;

      yaw.rotation.y = -Math.atan2(dz, dx);
      upper.rotation.z = chosen.a1;
      forearm.rotation.z = chosen.a2;
      wrist.rotation.z = -(chosen.a1 + chosen.a2);
    }

    return { update, tip };
  }

  // A delta: three upper arms from a cast base, three forearms meeting a plate
  // that only ever translates. The inverse kinematics are closed-form but they
  // are not the serial arm's — each arm solves its own plane, and the plate is
  // held by all three at once, which is why this cell flies rather than cuts.
  function delta(THREE, M, d, root, colors) {
    const need = Math.hypot(d.halfW, d.halfD);
    const f = need * 0.26; // base joint radius
    const e = need * 0.16; // plate joint radius
    const rf = need * 0.6; // upper arm
    const re = need * 1.02; // forearm
    const baseY = need * 1.14;
    const toolY = AIR_TOOL_Y;
    const beamY = baseY + 0.52;
    const ANGLES = [0, (2 * Math.PI) / 3, (4 * Math.PI) / 3];
    const UP = new THREE.Vector3(0, 1, 0);

    // --- the frame -------------------------------------------------------

    // Three posts round the cell carrying a triangular top frame, and three
    // struts meeting over the centre, where the robot hangs. Nothing stands
    // in the bed, and the front of the triangle stays open.
    const postR = Math.max(d.halfW, d.halfD) + 1.15;
    const legs = [Math.PI / 6, (5 * Math.PI) / 6, (3 * Math.PI) / 2];
    const hubY = beamY;
    const tops = legs.map((a) => [Math.cos(a) * postR, Math.sin(a) * postR]);

    for (let i = 0; i < legs.length; i++) {
      const [x, z] = tops[i];
      const post = box(THREE, 0.19, beamY + 0.5, 0.28, M.frame);
      post.position.set(x, (beamY - 0.3) / 2, z);
      post.rotation.y = -legs[i];
      root.add(post);

      const foot = box(THREE, 0.62, 0.07, 0.62, M.steel);
      foot.position.set(x, -0.27, z);
      foot.rotation.y = -legs[i];
      root.add(foot);

      // The strut from this post to the hub the robot hangs from.
      const strut = box(THREE, Math.hypot(x, z) - 0.5, 0.2, 0.22, M.frame);
      strut.position.set(x / 2, hubY, z / 2);
      strut.rotation.y = -Math.atan2(z, x);
      root.add(strut);

      const [nx, nz] = tops[(i + 1) % tops.length];
      const side = box(THREE, Math.hypot(nx - x, nz - z), 0.22, 0.18, M.frame);
      side.position.set((x + nx) / 2, beamY - 0.02, (z + nz) / 2);
      side.rotation.y = -Math.atan2(nz - z, nx - x);
      root.add(side);
    }

    const hub = cyl(THREE, 0.55, 0.55, 0.26, M.steel, 18);
    hub.position.y = hubY + 0.02;
    root.add(hub);

    const lampMast = cyl(THREE, 0.045, 0.045, 0.3, M.frame, 8);
    lampMast.position.set(0.55, hubY + 0.2, 0);
    root.add(lampMast);
    const lens = new THREE.Mesh(new THREE.SphereGeometry(0.09, 12, 10), M.beacon);
    lens.position.set(0.55, hubY + 0.38, 0);
    root.add(lens);

    // The crown: a cast hub between the frame and the shoulder plate.
    const crown = cyl(THREE, 0.7, 0.92, hubY - baseY - 0.24, M.frame, 18);
    crown.position.y = (hubY + baseY - 0.3) / 2;
    root.add(crown);

    const plateY = baseY + 0.16;
    const head = cyl(THREE, f + 0.42, f + 0.3, 0.22, M.frame, 6);
    head.position.y = plateY;
    head.rotation.y = Math.PI / 2;
    root.add(head);

    const cap = cyl(THREE, 0.46, 0.46, 0.1, M.steel, 18);
    cap.position.y = plateY + 0.15;
    root.add(cap);

    // A cell needs its own light: the machine stands five metres up, well out
    // of reach of the work light that follows the tool. One lamp inside the
    // arms, two outside them, so every face of a link gets something.
    const under = new THREE.PointLight(new THREE.Color(colors.amber), 2.4, 12, 1.5);
    under.position.set(0, baseY - 0.5, 0);
    root.add(under);

    const above = new THREE.PointLight(new THREE.Color(0xffffff), 1.4, 9, 1.8);
    above.position.set(0, hubY - 0.3, 0);
    root.add(above);

    for (const [x, y, z, i] of [
      [5.4, 3.6, 6.2, 26],
      [-5.8, 3.4, 4.2, 15],
    ]) {
      const lamp = new THREE.PointLight(new THREE.Color(0xfff2df), i, 24, 1.35);
      lamp.position.set(x, y, z);
      root.add(lamp);
    }

    // --- three arms ------------------------------------------------------

    const rodGeo = new THREE.CylinderGeometry(0.06, 0.06, 1, 8);
    const ballGeo = new THREE.SphereGeometry(0.095, 10, 8);

    const arms = ANGLES.map((A) => {
      const frame = new THREE.Group();
      frame.position.y = baseY;
      frame.rotation.y = -A;
      root.add(frame);

      const house = box(THREE, 0.6, 0.44, 0.58, M.frame);
      house.position.set(f, 0.02, 0);
      frame.add(house);
      const badge = box(THREE, 0.05, 0.16, 0.3, M.accent);
      badge.position.set(f + 0.29, 0.02, 0);
      frame.add(badge);

      const upper = new THREE.Group();
      upper.position.set(f, 0, 0);
      frame.add(upper);

      const shaft = box(THREE, rf, 0.32, 0.42, M.frame);
      shaft.position.set(rf / 2, 0, 0);
      upper.add(shaft);
      const web = box(THREE, rf - 0.44, 0.09, 0.2, M.frame);
      web.position.set(rf / 2, 0.19, 0);
      upper.add(web);
      const stripe = box(THREE, rf - 1.2, 0.04, 0.02, M.accent);
      stripe.position.set(rf / 2, 0.092, 0.2);
      upper.add(stripe);

      const elbow = new THREE.Group();
      elbow.position.set(rf, 0, 0);
      upper.add(elbow);
      const knuckle = cyl(THREE, 0.16, 0.16, 0.52, M.steel, 12);
      knuckle.rotation.x = Math.PI / 2;
      elbow.add(knuckle);

      const rods = [-1, 1].map((s) => {
        const rod = new THREE.Mesh(rodGeo, M.steel);
        frame.add(rod);
        const cap = new THREE.Mesh(ballGeo, M.steel);
        frame.add(cap);
        const cap2 = new THREE.Mesh(ballGeo, M.steel);
        frame.add(cap2);
        return { rod, cap, cap2, s };
      });

      return { A, frame, upper, rods };
    });

    // --- the plate -------------------------------------------------------

    const plate = new THREE.Group();
    root.add(plate);

    const disc = cyl(THREE, e + 0.46, e + 0.46, 0.16, M.steel, 3);
    disc.rotation.y = Math.PI / 2;
    plate.add(disc);

    // A body under the plate, and a lit band round it, so the head reads even
    // when it is seen edge on against the bed.
    const body = cyl(THREE, e + 0.24, e + 0.14, 0.34, M.frame, 3);
    body.rotation.y = Math.PI / 2;
    body.position.y = -0.22;
    plate.add(body);
    const band = cyl(THREE, e + 0.26, e + 0.26, 0.045, M.accent, 3);
    band.rotation.y = Math.PI / 2;
    band.position.y = -0.12;
    plate.add(band);

    const boss = cyl(THREE, 0.17, 0.17, 0.26, M.frame, 12);
    boss.position.y = 0.14;
    plate.add(boss);
    const lamp = new THREE.Mesh(new THREE.SphereGeometry(0.08, 10, 8), M.beacon);
    lamp.position.set(0, 0.29, 0);
    plate.add(lamp);

    for (const A of ANGLES) {
      const clevis = box(THREE, 0.2, 0.26, 0.26, M.frame);
      clevis.position.set(Math.cos(A) * e, -0.06, Math.sin(A) * e);
      clevis.rotation.y = -A;
      plate.add(clevis);
    }

    const neck = cyl(THREE, 0.15, 0.15, 0.2, M.frame, 12);
    neck.position.y = -0.42;
    plate.add(neck);
    const cup = cyl(THREE, 0.16, 0.11, 0.12, M.steel, 12);
    cup.position.y = -0.52;
    plate.add(cup);
    for (const s of [-1, 1]) {
      const finger = box(THREE, 0.04, 0.2, 0.11, M.steel);
      finger.position.set(s * 0.11, -0.6, 0);
      plate.add(finger);
    }

    const tip = new THREE.Object3D();
    tip.position.set(0, -0.66, 0);
    plate.add(tip);

    // The umbilical from the crown down to the plate.
    const bellowGeo = new THREE.CylinderGeometry(0.105, 0.085, 1, 10);
    const bellow = new THREE.Mesh(bellowGeo, M.block);
    root.add(bellow);

    // --- inverse kinematics ---------------------------------------------

    const reach = new THREE.Vector3();
    const anchor = new THREE.Vector3(0, baseY - 0.12, 0);
    const joint = new THREE.Vector3();

    // The bellow is the arm's own shadow: it hangs from the crown and has to
    // stretch and tilt with the plate.
    function stretch(mesh, from, to) {
      reach.subVectors(to, from);
      const len = reach.length() || 1;
      mesh.position.copy(from).addScaledVector(reach, 0.5);
      mesh.quaternion.setFromUnitVectors(UP, reach.clone().multiplyScalar(1 / len));
      mesh.scale.y = len;
    }

    function update(x, z, y = toolY) {
      plate.position.set(x, y, z);
      const z0 = y - baseY;

      for (const arm of arms) {
        const c = Math.cos(arm.A);
        const s = Math.sin(arm.A);
        const x0 = x * c + z * s;

        // Each arm lives in its own vertical plane: the target, pulled into
        // that plane, and the shoulder's own offset decide the angle.
        const g = f - e - x0;
        const k = (re * re - rf * rf - g * g - z0 * z0) / (2 * rf);
        const r = Math.hypot(g, z0);
        const phi = Math.atan2(z0, g);
        const ratio = r > 1e-6 ? Math.min(1, Math.max(-1, k / r)) : 1;
        const theta = phi + Math.acos(ratio);

        arm.upper.rotation.z = -theta;

        const ex = f + Math.cos(theta) * rf;
        const ey = -Math.sin(theta) * rf;

        for (const { rod, cap, cap2, s: side } of arm.rods) {
          // The two rods of a forearm run side by side, offset across the
          // arm's own plane, which is what keeps the plate from spinning.
          const a = new THREE.Vector3(ex, ey, side * 0.085);
          const b = new THREE.Vector3(x0 + e, z0, side * 0.085);
          stretch(rod, a, b);
          cap.position.copy(a);
          cap2.position.copy(b);
        }
      }

      joint.set(x, y + 0.06, z);
      stretch(bellow, anchor, joint);
    }

    return { update, tip, toolY };
  }

  function rover(THREE, M, d, root, shade) {
    const group = new THREE.Group();
    group.scale.setScalar(1.25);
    root.add(group);

    const deck = box(THREE, 0.92, 0.15, 0.72, M.frame);
    deck.position.y = 0.4;
    group.add(deck);

    const top = box(THREE, 0.74, 0.05, 0.56, M.frame);
    top.position.y = 0.5;
    group.add(top);

    const load = box(THREE, 0.42, 0.2, 0.42, M.steel);
    load.position.set(-0.1, 0.62, 0);
    group.add(load);

    const skirt = box(THREE, 0.78, 0.16, 0.58, M.steel);
    skirt.position.y = 0.26;
    group.add(skirt);

    for (const sz of [-1, 1]) {
      const stripe = box(THREE, 0.66, 0.035, 0.015, M.accent);
      stripe.position.set(0, 0.44, sz * 0.365);
      group.add(stripe);
    }

    // Wheels: the cylinder is baked onto the lateral axis so it can simply
    // roll about z.
    const tyre = new THREE.CylinderGeometry(0.2, 0.2, 0.13, 20);
    tyre.rotateX(Math.PI / 2);
    const hub = new THREE.CylinderGeometry(0.075, 0.075, 0.15, 12);
    hub.rotateX(Math.PI / 2);
    const wheels = [];
    for (const sz of [-1, 1]) {
      const wheel = new THREE.Mesh(tyre, M.block);
      wheel.position.set(0, 0.2, sz * 0.37);
      group.add(wheel);
      wheels.push(wheel);
      const cap = new THREE.Mesh(hub, M.steel);
      cap.position.copy(wheel.position);
      group.add(cap);
    }

    const caster = new THREE.Mesh(new THREE.SphereGeometry(0.07, 12, 10), M.steel);
    caster.position.set(0.36, 0.09, 0);
    group.add(caster);

    const sensor = box(THREE, 0.16, 0.13, 0.22, M.steel);
    sensor.position.set(0.34, 0.52, 0);
    group.add(sensor);

    const mast = cyl(THREE, 0.028, 0.028, 0.56, M.steel, 10);
    mast.position.set(-0.3, 0.74, 0);
    group.add(mast);

    const lamp = new THREE.Mesh(new THREE.SphereGeometry(0.1, 12, 10), M.beacon);
    lamp.position.set(-0.3, 1.04, 0);
    group.add(lamp);

    for (const sx of [-1, 1]) {
      const lamp2 = box(THREE, 0.05, 0.05, 0.16, M.beacon);
      lamp2.position.set(0.45, 0.36, sx * 0.2);
      group.add(lamp2);
    }

    const tip = new THREE.Object3D();
    tip.position.set(-0.3, 1.04, 0);
    group.add(tip);

    shade(0, 0, 1.9, 1.5, 0.45, group);

    function update(x, z, theta, v, w, dt) {
      group.position.set(x, 0, z);
      group.rotation.y = -theta;
      const roll = (v * dt) / 0.2;
      for (const wheel of wheels) wheel.rotation.z -= roll;
    }

    return { update, tip };
  }

  // --- the synchronising gantry -----------------------------------------

  // A two-axis gantry over a conveyor. This is the one cell whose problem is
  // not where to go but when to arrive: the part is already moving, and the
  // run has to end with the tool over it, travelling at the belt's speed.
  // `sync` plans that in the belt's own frame, where the moving part is a
  // stationary setpoint, and the receding-horizon controller closes the gap
  // without overrunning it. What the stage draws is the sum of the two
  // motions: the carriage's planned offsets added to the part's own travel.

  function gantry(THREE, cfg, seed, colors, shadowTex) {
    const painted = [];
    const root = new THREE.Group();
    const M = materials(THREE, colors, painted);

    const shadowMat = new THREE.MeshBasicMaterial({
      map: shadowTex,
      transparent: true,
      opacity: 0.5,
      depthWrite: false,
    });
    shadowTex.userData.shared = true;

    function shade(x, z, w, d, opacity = 0.5, y = 0.012) {
      const m = new THREE.Mesh(new THREE.PlaneGeometry(w, d), shadowMat.clone());
      m.material.opacity = opacity;
      m.rotation.x = -Math.PI / 2;
      m.position.set(x, y, z);
      root.add(m);
    }

    const BELT_Y = 0.9; // top of the belt
    const HALF_W = 1.6; // half the belt width, in z
    const END = 6.2; // half the belt length, in x
    const RAIL_Y = 3.25; // top of the runways the bridge rides on
    // The run sits over the middle of the belt rather than at its start.
    const X0 = -2.4;

    // --- the run --------------------------------------------------------

    // A conveyor is never unloaded twice the same way, so each visit draws its
    // own line speed and its own head start. All three arrive within the run.
    const presets = [
      { belt: 1.2, lag: -2.6, horizon: 40, q: 10000 },
      { belt: 1.1, lag: -2.4, horizon: 38, q: 10000 },
      { belt: 0.9, lag: -2.2, horizon: 36, q: 9000 },
    ];
    const pick = presets[Math.floor(rng(seed)() * presets.length)];
    const raw = ask(
      `sync;${pick.belt};${pick.lag};${pick.horizon};46;${pick.q};${pick.q / 100};1;2`,
    );
    if (!raw) return null;
    const rows = raw
      .split("\n")
      .filter(Boolean)
      .map((row) => row.split(",").map(Number));
    if (rows.length < 2) return null;

    const DT = 0.1;
    const last = rows[rows.length - 1];
    // Once the gap closes, the run keeps gliding: the belt does not stop for a
    // photograph, and a cell that froze at the catch would read as a stall.
    const ride = 1.2;
    const total = last[0] + ride;
    const startX = X0 + rows[0][1];
    const endX = X0 + last[1] + pick.belt * ride;

    // --- the conveyor ----------------------------------------------------

    const deck = box(THREE, END * 2, 0.1, HALF_W * 2, M.block);
    deck.position.y = BELT_Y - 0.05;
    root.add(deck);

    for (const sz of [-1, 1]) {
      const stringer = box(THREE, END * 2 + 0.24, 0.46, 0.22, M.frame);
      stringer.position.set(0, BELT_Y - 0.3, sz * (HALF_W + 0.11));
      root.add(stringer);
    }

    for (const sx of [-1, 1]) {
      const roller = cyl(THREE, 0.19, 0.19, HALF_W * 2, M.steel, 16);
      roller.rotation.x = Math.PI / 2;
      roller.position.set(sx * END, BELT_Y - 0.07, 0);
      root.add(roller);
      const bearing = box(THREE, 0.16, 0.3, 0.3, M.frame);
      bearing.position.set(sx * END, BELT_Y - 0.07, 0);
      root.add(bearing);
    }

    for (let i = -2; i <= 2; i++) {
      for (const sz of [-1, 1]) {
        const x = i * 2.7;
        const leg = box(THREE, 0.15, 0.66, 0.15, M.frame);
        leg.position.set(x, 0.02, sz * (HALF_W + 0.11));
        root.add(leg);
        const foot = box(THREE, 0.44, 0.06, 0.44, M.steel);
        foot.position.set(x, -0.27, sz * (HALF_W + 0.11));
        root.add(foot);
        const bolt = cyl(THREE, 0.045, 0.045, 0.05, M.steel, 6);
        bolt.position.set(x, -0.22, sz * (HALF_W + 0.11));
        root.add(bolt);
      }
    }

    // Cleats ride with the belt, so the surface is never still even when the
    // machine is only holding station.
    const cleats = [];
    const cleatGeo = new THREE.BoxGeometry(0.05, 0.022, HALF_W * 2 - 0.08);
    const SPACING = 0.48;
    const CLEATS = Math.round((END * 2) / SPACING);
    for (let i = 0; i < CLEATS; i++) {
      const c = new THREE.Mesh(cleatGeo, M.rim);
      c.position.set(-END + i * SPACING, BELT_Y + 0.012, 0);
      root.add(c);
      cleats.push(c);
    }

    // --- the gantry ------------------------------------------------------

    const postZ = HALF_W + 0.95;
    for (const sx of [-1, 1]) {
      for (const sz of [-1, 1]) {
        const post = box(THREE, 0.3, RAIL_Y, 0.34, M.plate);
        post.position.set(sx * (END - 0.3), RAIL_Y / 2, sz * postZ);
        root.add(post);
        const pad = box(THREE, 0.66, 0.08, 0.66, M.steel);
        pad.position.set(sx * (END - 0.3), -0.28, sz * postZ);
        root.add(pad);
        const bolt = cyl(THREE, 0.06, 0.06, 0.08, M.frame, 6);
        bolt.position.set(sx * (END - 0.3), -0.2, sz * postZ);
        root.add(bolt);

        // A gusset keeps the tower from reading as a bare stick.
        const brace = new THREE.Mesh(new THREE.BoxGeometry(0.1, 1, 0.1), M.steel);
        const from = new THREE.Vector3(sx * (END - 0.3), RAIL_Y - 0.2, sz * postZ);
        const to = new THREE.Vector3(sx * (END - 0.3), RAIL_Y - 1.5, sz * (postZ - 0.55));
        const dir = to.clone().sub(from);
        brace.position.copy(from).addScaledVector(dir, 0.5);
        brace.quaternion.setFromUnitVectors(
          new THREE.Vector3(0, 1, 0),
          dir.clone().normalize(),
        );
        brace.scale.y = dir.length();
        root.add(brace);
      }

      const runway = box(THREE, (END - 0.3) * 2, 0.2, 0.28, M.steel);
      runway.position.set(0, RAIL_Y - 0.1, sx * postZ);
      root.add(runway);

      const tie = box(THREE, 0.22, 0.18, postZ * 2, M.plate);
      tie.position.set(sx * (END - 0.3), RAIL_Y - 0.22, 0);
      root.add(tie);
    }

    // A luminaire under the frame: the cell has to be lit to be worked in, and
    // a machine this long cannot be lit by the head alone.
    const ceiling = new THREE.PointLight(new THREE.Color(0xfff1de), 5.2, 18, 1.35);
    ceiling.position.set(0, RAIL_Y - 1.1, 1.1);
    root.add(ceiling);

    const bridge = new THREE.Group();
    root.add(bridge);

    const girder = box(THREE, 0.4, 0.46, postZ * 2 + 0.3, M.steel);
    girder.position.y = RAIL_Y - 0.16;
    bridge.add(girder);

    for (const sz of [-1, 1]) {
      const shoe = box(THREE, 0.66, 0.24, 0.52, M.steel);
      shoe.position.set(0, RAIL_Y + 0.08, sz * postZ);
      bridge.add(shoe);
      const wiper = box(THREE, 0.06, 0.1, 0.4, M.accent);
      wiper.position.set(0.36, RAIL_Y - 0.1, sz * postZ);
      bridge.add(wiper);
    }

    const sleeve = box(THREE, 0.32, 0.62, 0.32, M.plate);
    sleeve.position.y = RAIL_Y - 0.6;
    bridge.add(sleeve);

    const ramLen = RAIL_Y - 0.9 - 1.5;
    const ram = box(THREE, 0.24, 1, 0.24, M.steel);
    ram.scale.y = ramLen;
    ram.position.y = RAIL_Y - 0.9 - ramLen / 2;
    bridge.add(ram);

    const head = new THREE.Group();
    head.position.y = 1.5;
    bridge.add(head);

    const palm = box(THREE, 0.56, 0.18, 0.72, M.steel);
    head.add(palm);
    for (const sz of [-1, 1]) {
      const finger = box(THREE, 0.17, 0.56, 0.06, M.steel);
      finger.position.set(0, -0.36, sz * 0.41);
      head.add(finger);
      const pad2 = box(THREE, 0.025, 0.34, 0.44, M.accent);
      pad2.position.set(0, -0.36, sz * 0.37);
      head.add(pad2);
    }
    const lamp = new THREE.Mesh(new THREE.SphereGeometry(0.065, 10, 8), M.beacon);
    lamp.position.set(0, 0.16, 0);
    head.add(lamp);

    // The head carries its own light, so the belt under it is the brightest
    // thing in the frame wherever the run has got to.
    const worklamp = new THREE.PointLight(new THREE.Color(colors.amber), 5.5, 11, 1.5);
    worklamp.position.set(0, -0.18, 0);
    head.add(worklamp);

    // --- the part --------------------------------------------------------

    const crate = new THREE.Group();
    root.add(crate);

    const shell = box(THREE, 0.74, 0.56, 0.74, M.block);
    shell.position.y = BELT_Y + 0.28;
    crate.add(shell);
    for (const y of [0.16, 0.42]) {
      const band = box(THREE, 0.76, 0.07, 0.76, M.accent);
      band.position.y = BELT_Y + y;
      crate.add(band);
    }
    const lid = box(THREE, 0.68, 0.03, 0.68, M.steel);
    lid.position.y = BELT_Y + 0.57;
    crate.add(lid);
    for (const sx of [-1, 1]) {
      for (const sz of [-1, 1]) {
        const post = box(THREE, 0.07, 0.54, 0.07, M.steel);
        post.position.set(sx * 0.35, BELT_Y + 0.28, sz * 0.35);
        crate.add(post);
      }
    }

    // The gap the controller is closing, drawn where it is: between the tool
    // and the part, along the belt. It vanishes when the two are one.
    const barMat = new THREE.MeshBasicMaterial({
      color: new THREE.Color(colors.amber),
      transparent: true,
      opacity: 0.7,
      depthWrite: false,
    });
    painted.push([barMat, "amber", "color"]);
    const bar = new THREE.Mesh(new THREE.BoxGeometry(1, 0.014, 0.09), barMat);
    bar.position.y = BELT_Y + 0.03;
    root.add(bar);

    const lockMat = new THREE.MeshBasicMaterial({
      color: new THREE.Color(colors.amber),
      transparent: true,
      opacity: 0,
      depthWrite: false,
    });
    painted.push([lockMat, "amber", "color"]);
    const lock = new THREE.Mesh(new THREE.TorusGeometry(0.66, 0.016, 6, 40), lockMat);
    lock.rotation.x = -Math.PI / 2;
    lock.position.y = BELT_Y + 0.02;
    root.add(lock);

    // Floor tape, so the cell has an envelope like the others.
    const tapedOutline = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(-END - 0.9, -0.287, -HALF_W - 1.5),
      new THREE.Vector3(END + 0.9, -0.287, -HALF_W - 1.5),
      new THREE.Vector3(END + 0.9, -0.287, HALF_W + 1.5),
      new THREE.Vector3(-END - 0.9, -0.287, HALF_W + 1.5),
      new THREE.Vector3(-END - 0.9, -0.287, -HALF_W - 1.5),
    ]);
    root.add(new THREE.Line(tapedOutline, M.tape));

    // The machine's own shadow, and one that follows the part so it never
    // looks pasted on.
    shade(0, 0, END * 2 + 1.6, HALF_W * 2 + 1.4, 0.26, -0.29);
    const cast = new THREE.Mesh(new THREE.PlaneGeometry(1.7, 1.3), shadowMat.clone());
    cast.material.opacity = 0.42;
    cast.rotation.x = -Math.PI / 2;
    cast.position.y = BELT_Y + 0.008;
    root.add(cast);

    const tip = new THREE.Object3D();
    tip.position.set(0, -0.52, 0);
    head.add(tip);

    // --- motion ----------------------------------------------------------

    function pose(t) {
      if (t >= last[0]) {
        const over = t - last[0];
        return {
          gx: X0 + last[1] + pick.belt * over,
          px: X0 + last[2] + pick.belt * over,
          v: pick.belt,
        };
      }
      const f = t / DT;
      const i = Math.min(rows.length - 2, Math.max(0, Math.floor(f)));
      const k = Math.min(1, Math.max(0, f - i));
      const a = rows[i];
      const b = rows[i + 1];
      return {
        gx: X0 + a[1] + (b[1] - a[1]) * k,
        px: X0 + a[2] + (b[2] - a[2]) * k,
        v: a[3] + (b[3] - a[3]) * k,
      };
    }

    function update(t) {
      const p = pose(t);
      bridge.position.x = p.gx;
      crate.position.x = p.px;

      const gap = p.px - p.gx;
      const d = Math.abs(gap);
      bar.scale.x = Math.max(0.001, d);
      bar.position.x = (p.gx + p.px) / 2;
      bar.visible = d > 0.035;

      const locked = d < 0.035;
      lock.position.x = p.px;
      lockMat.opacity = locked ? 0.9 : 0;
      lock.scale.setScalar(locked ? 1 : 1 + (1 - Math.min(1, d)) * 0.5);

      const travel = t * pick.belt;
      for (let i = 0; i < cleats.length; i++) {
        cleats[i].position.x = -END + ((i * SPACING + travel) % (END * 2));
      }

      cast.position.x = p.px;

      return {
        s: Math.min(endX - startX, Math.max(0, p.gx - startX)),
        v: p.v,
        k: Math.round(t / DT),
        seg: `${Math.round(d * 1000)} mm`,
        route: `${pick.belt.toFixed(2)} m/s`,
      };
    }

    function repaint(next) {
      for (const [m, key, prop] of painted) m[prop].set(next[key]);
      renderer.render(scene, camera);
    }

    function dispose() {
      const geos = new Set();
      const mats = new Set();
      root.traverse((o) => {
        if (o.geometry) geos.add(o.geometry);
        if (o.material) {
          for (const m of [].concat(o.material)) mats.add(m);
        }
      });
      for (const g of geos) g.dispose();
      for (const m of mats) {
        if (m.map && !m.map.userData.shared) m.map.dispose();
        m.dispose();
      }
    }

    return {
      cfg,
      root,
      nodes: rows,
      total,
      distance: endX - startX,
      env: `x ±${END.toFixed(2)} · belt ${pick.belt.toFixed(2)} m/s`,
      update,
      repaint,
      dispose,
      tip,
      hold: total + 1.6,
    };
  }

  // --- the stage --------------------------------------------------------
  let THREE;
  let renderer;
  let scene;
  let camera;
  const look = { x: 0, y: 1, z: 0 };
  const cam = { x: 0, y: 0, z: 0 };
  let camTarget = { pos: [11.8, 10.2, 13.2], look: [0, 1, 0] };

  let cell = null;
  let cellIndex = -1;
  let rev = 0;
  let elapsed = 0;
  let hold = 20;
  let running = true;
  let first = true;

  const sparks = { count: 0, pos: null, vel: null, life: null, geo: null, points: null };
  const tipWorld = { position: null };

  (async () => {
    try {
      THREE = await import("three");
    } catch {
      return; // the static drawing stays
    }
    tipWorld.position = new THREE.Vector3();
    const colors = palette();
    const shadowTex = shadowTexture(THREE);

    scene = new THREE.Scene();
    scene.environment = environment(THREE, colors);
    scene.environmentIntensity = 0.6;
    renderer = new THREE.WebGLRenderer({
      canvas,
      antialias: true,
      alpha: true,
      powerPreference: "high-performance",
    });
    renderer.setClearColor(0x000000, 0);

    camera = new THREE.PerspectiveCamera(37, 1, 0.1, 140);
    camera.position.set(...camTarget.pos);

    const hemi = new THREE.HemisphereLight(
      new THREE.Color(colors.paper),
      new THREE.Color(colors.ink),
      0.55,
    );
    scene.add(hemi);
    const key = new THREE.DirectionalLight(new THREE.Color(colors.paper), 2.4);
    key.position.set(6, 14, 8);
    scene.add(key);
    const fill = new THREE.DirectionalLight(new THREE.Color(colors.paper), 0.45);
    fill.position.set(-9, 6, 11);
    scene.add(fill);
    const rim = new THREE.DirectionalLight(new THREE.Color(colors.amber2), 0.95);
    rim.position.set(-10, 5, -9);
    scene.add(rim);
    const work = new THREE.PointLight(new THREE.Color(colors.amber), 1.7, 5.4, 2);
    scene.add(work);

    // --- sparks ---------------------------------------------------------

    const SPARKS = innerWidth < 640 ? 56 : 120;
    sparks.count = SPARKS;
    sparks.pos = new Float32Array(SPARKS * 3);
    sparks.vel = new Float32Array(SPARKS * 3);
    sparks.life = new Float32Array(SPARKS);
    sparks.geo = new THREE.BufferGeometry();
    sparks.geo.setAttribute("position", new THREE.BufferAttribute(sparks.pos, 3));
    sparks.points = new THREE.Points(
      sparks.geo,
      new THREE.PointsMaterial({
        color: new THREE.Color(colors.amber2),
        size: 0.055,
        transparent: true,
        opacity: 0.9,
        depthWrite: false,
        blending: THREE.AdditiveBlending,
        sizeAttenuation: true,
      }),
    );
    sparks.points.frustumCulled = false;
    scene.add(sparks.points);

    // --- mounting -------------------------------------------------------

    const params = new URLSearchParams(location.search);
    const query = params.get("cell");
    let startIndex = CELLS.findIndex((c) => c.id === query);
    if (startIndex < 0) startIndex = 0;
    // `?t=0.4` freezes the cell at that fraction of its move, which is how the
    // page is photographed; without it the cell runs on its own. Note that
    // `Number(null)` is 0, so an absent parameter has to be rejected by hand
    // rather than passed through the range test.
    const frozenRaw = params.get("t");
    const frozen = frozenRaw === null || frozenRaw === "" ? NaN : Number(frozenRaw);
    const frozenPose =
      frozenRaw !== null && Number.isFinite(frozen) && frozen >= 0 && frozen <= 1;

    function chipState() {
      for (const btn of chips) {
        btn.setAttribute(
          "aria-pressed",
          btn.dataset.cell === CELLS[cellIndex].id ? "true" : "false",
        );
      }
    }

    function mount(index, snap = false) {
      const cfg = CELLS[index];
      const seed = (cfg.seed + rev * 7919) >>> 0;
      const built =
        cfg.id === "gantry"
          ? gantry(THREE, cfg, seed, palette(), shadowTex)
          : buildCell(THREE, cfg, seed, palette(), shadowTex);
      if (!built) return;

      if (cell) {
        scene.remove(cell.root);
        cell.dispose();
      }

      cell = built;
      cellIndex = index;
      rev += 1;
      scene.add(cell.root);

      elapsed = 0;
      hold = cell.hold;
      camTarget = cfg.camera;
      if (frozenPose) elapsed = Math.min(1, frozen) * cell.total;

      // Every cell is composed at its own angle, so a new machine starts from
      // that angle rather than from wherever the last one was turned to.
      orbit.raw = 0;
      orbit.rawTilt = 0;
      orbit.a = 0;
      orbit.t = 0;

      if (snap) {
        cam.x = cfg.camera.pos[0];
        cam.y = cfg.camera.pos[1];
        cam.z = cfg.camera.pos[2];
        look.x = cfg.camera.look[0];
        look.y = cfg.camera.look[1];
        look.z = cfg.camera.look[2];
      }

      if (note) note.textContent = `${cfg.label} · ${cfg.sub ?? `${cfg.cols} × ${cfg.rows}`}`;
      if (algo) {
        algo.textContent = `${cfg.algo} · rev ${String(rev).padStart(2, "0")}`;
        algo.title = cfg.sub
          ? `${cfg.sub}, revision ${rev}`
          : `${cfg.cols} × ${cfg.rows} grid, revision ${rev}`;
      }
      if (env) {
        env.textContent =
          cell.env ??
          `x ±${((cell.cfg.cols * PITCH) / 2).toFixed(2)} · z ±${((cell.cfg.rows * PITCH) / 2).toFixed(2)}`;
      }
      if (cfg.hud) {
        const base = ["progress", "feed", "segment", "route"];
        hud.labels.forEach((dt, i) => {
          dt.textContent = cfg.hud[i] ?? base[i];
        });
      } else if (hud.labels.length) {
        ["progress", "feed", "segment", "route"].forEach((label, i) => {
          if (hud.labels[i]) hud.labels[i].textContent = label;
        });
      }
      if (reticle) reticle.classList.toggle("bare", cfg.bare === true);
      chipState();
      placeStatic();
    }

    function placeStatic() {
      if (!cell) return;
      cell.update(cell.total * 0.58);
      cell.tip.getWorldPosition(tipWorld.position);
      renderer.render(scene, camera);
    }

    function advance(dir) {
      mount((cellIndex + dir + CELLS.length) % CELLS.length);
    }

    for (const btn of chips) {
      btn.addEventListener("click", () => {
        const index = CELLS.findIndex((c) => c.id === btn.dataset.cell);
        if (index >= 0 && index !== cellIndex) mount(index);
        else if (index === cellIndex) elapsed = 0;
      });
      // The rail is a group of buttons, so the arrows should walk it the way
      // a press would.
      btn.addEventListener("keydown", (e) => {
        const step = e.key === "ArrowRight" ? 1 : e.key === "ArrowLeft" ? -1 : 0;
        if (!step) return;
        e.preventDefault();
        const index = (CELLS.findIndex((c) => c.id === btn.dataset.cell) + step + CELLS.length) % CELLS.length;
        mount(index);
        chips[index].focus();
      });
    }

    // --- frame ----------------------------------------------------------

    function resize() {
      const rect = stage.getBoundingClientRect();
      const w = Math.max(240, rect.width);
      const h = Math.max(240, rect.height);
      const dpr = Math.min(2, devicePixelRatio || 1);
      renderer.setPixelRatio(dpr);
      renderer.setSize(w, h, false);
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
    }

    const pointer = { x: 0, y: 0, tx: 0, ty: 0 };

    // The plate is a control surface, so it takes the pointer gestures away from
    // the browser: left drag swings the eye round the cell, right drag tilts it,
    // and a right click with no travel puts the authored view back. The angle is
    // left where the visitor put it rather than springing home, which is what
    // makes the reset worth having; `tanh` gives the swing a soft stop at about
    // 75 degrees so a long drag cannot flip the scene over.
    const orbit = { raw: 0, rawTilt: 0, a: 0, ta: 0, t: 0, tt: 0 };
    const ORBIT_LIMIT = 1.3;
    const TILT_LIMIT = 0.34;
    let gesture = "none";
    let hovering = false;
    let dragX = 0;
    let dragY = 0;
    let travel = 0;

    function grab(e) {
      if (e.target.closest("button, a")) return;
      // A control-click on macOS arrives as a left press carrying `ctrlKey`, so
      // it has to be read as the right-hand gesture rather than a plain drag.
      gesture = e.button === 2 || e.ctrlKey ? "tilt" : "orbit";
      dragX = e.clientX;
      dragY = e.clientY;
      travel = 0;
      stage.setPointerCapture(e.pointerId);
    }

    function swing(e) {
      const dx = e.clientX - dragX;
      const dy = e.clientY - dragY;
      dragX = e.clientX;
      dragY = e.clientY;
      travel += Math.abs(dx) + Math.abs(dy);
      // Six pixels of slack, so a click on the plate never nudges the view.
      if (travel < 6) return;
      if (gesture === "orbit") orbit.raw += dx * 0.0075;
      orbit.rawTilt += dy * 0.0022;
      stage.dataset.dragged = "1";
    }

    stage.addEventListener("pointerdown", grab);

    stage.addEventListener("pointermove", (e) => {
      if (gesture !== "none") {
        swing(e);
        return;
      }
      if (reduceMotion.matches) return;
      const rect = stage.getBoundingClientRect();
      pointer.tx = ((e.clientX - rect.left) / rect.width - 0.5) * 2;
      pointer.ty = ((e.clientY - rect.top) / rect.height - 0.5) * 2;
    });

    function release(e) {
      if (gesture === "none") return;
      // A right click that never moved is the reset: the plate goes back to the
      // angle the cell was composed at.
      if (e && gesture === "tilt" && travel < 6) {
        orbit.raw = 0;
        orbit.rawTilt = 0;
      }
      gesture = "none";
      if (e && stage.hasPointerCapture(e.pointerId)) stage.releasePointerCapture(e.pointerId);
    }

    stage.addEventListener("pointerup", release);
    stage.addEventListener("pointercancel", release);
    // A mouse resting on the plate holds the cell that is on show; a finger
    // does not, because its "hover" never ends and would stall the cycle.
    stage.addEventListener("pointerenter", (e) => {
      if (e.pointerType === "mouse") hovering = true;
    });
    stage.addEventListener("pointerleave", () => {
      hovering = false;
      if (gesture !== "none") return;
      pointer.tx = 0;
      pointer.ty = 0;
    });

    // The rest of the plate's native gestures are noise over a live view: an
    // image drag leaves a ghost of the canvas, a selection drag paints a
    // highlight across the readouts, and the context menu covers the machine.
    stage.addEventListener("dragstart", (e) => e.preventDefault());
    stage.addEventListener("selectstart", (e) => e.preventDefault());
    stage.addEventListener("contextmenu", (e) => e.preventDefault());

    function reticleAt() {
      if (!reticle || !cell) return;
      cell.tip.getWorldPosition(tipWorld.position);
      const v = tipWorld.position.clone().project(camera);
      const w = stage.clientWidth;
      const h = stage.clientHeight;
      const x = Math.min(w - 78, Math.max(34, (v.x * 0.5 + 0.5) * w));
      const y = Math.min(h - 62, Math.max(30, (-v.y * 0.5 + 0.5) * h));
      reticle.style.transform = `translate(${x.toFixed(1)}px, ${y.toFixed(1)}px)`;
      if (retX) retX.textContent = `x ${signed(tipWorld.position.x)}`;
      if (retZ) retZ.textContent = `z ${signed(tipWorld.position.z)}`;
    }

    function signed(v) {
      const s = v.toFixed(2);
      return v >= 0 ? `+${s}` : s.replace("-", "\u2212");
    }

    let prev = performance.now();
    let lastHud = 0;
    let raf = 0;

    const hud = {
      progress: document.querySelector("[data-hud='progress']"),
      feed: document.querySelector("[data-hud='feed']"),
      segment: document.querySelector("[data-hud='segment']"),
      route: document.querySelector("[data-hud='length']"),
      labels: [...document.querySelectorAll(".hud dt")],
    };

    function frame(now) {
      raf = requestAnimationFrame(frame);
      // The first stamp of a requestAnimationFrame callback can predate the
      // `performance.now()` taken at start-up, so the delta is floored at zero
      // rather than allowed to run elapsed time backwards.
      const dt = Math.min(0.05, Math.max(0, (now - prev) / 1000));
      prev = now;
      if (!cell) return;

      if (running && !reduceMotion.matches && !frozenPose) {
        elapsed += dt;
        if (elapsed > hold) {
          // A hand on the plate wins: the cell that is being inspected keeps its
          // final pose until the pointer leaves, then the cycle resumes.
          if (gesture !== "none" || hovering) elapsed = hold;
          else {
            advance(1);
            return;
          }
        }
      }

      const t = Math.min(cell.total, elapsed);
      const state = cell.update(t);

      // HUD, at about twelve updates a second.
      if (now - lastHud > 80) {
        lastHud = now;
        const pct = Math.round((state.s / cell.distance) * 100);
        if (hud.progress) hud.progress.textContent = `${pct}%`;
        if (hud.feed) hud.feed.textContent = `${state.v.toFixed(2)} m/s`;
        if (hud.segment) {
          hud.segment.textContent =
            state.seg ?? `${Math.min(cell.nodes.length - 1, state.k + 1)}/${cell.nodes.length - 1}`;
        }
        if (hud.route) {
          hud.route.textContent = state.route ?? `${cell.nodes.length} cells`;
        }
        if (meter) meter.style.transform = `scaleX(${(elapsed / hold).toFixed(4)})`;
      }

      // Sparks off the tool, while it is cutting and low enough to strike.
      cell.tip.getWorldPosition(tipWorld.position);
      work.position.copy(tipWorld.position).y +=
        cell.cfg.id === "rover" ? 1.5 : cell.cfg.air ? -0.34 : 0.32;

      for (let i = 0; i < sparks.count; i++) {
        if (sparks.life[i] > 0) {
          sparks.life[i] -= dt;
          sparks.vel[i * 3 + 1] -= 5.2 * dt;
          sparks.pos[i * 3] += sparks.vel[i * 3] * dt;
          sparks.pos[i * 3 + 1] += sparks.vel[i * 3 + 1] * dt;
          sparks.pos[i * 3 + 2] += sparks.vel[i * 3 + 2] * dt;
          if (sparks.pos[i * 3 + 1] < 0.01) sparks.life[i] = 0;
        } else {
          sparks.pos[i * 3 + 1] = -99;
        }
      }
      if (!cell.cfg.air && state.v > 0.25 && elapsed < cell.total && tipWorld.position.y < 0.6) {
        for (let n = 0; n < 3; n++) {
          const i = Math.floor(Math.random() * sparks.count);
          sparks.life[i] = 0.4 + Math.random() * 0.5;
          sparks.pos[i * 3] = tipWorld.position.x + (Math.random() - 0.5) * 0.07;
          sparks.pos[i * 3 + 1] = tipWorld.position.y;
          sparks.pos[i * 3 + 2] = tipWorld.position.z + (Math.random() - 0.5) * 0.07;
          sparks.vel[i * 3] = (Math.random() - 0.5) * 1.6;
          sparks.vel[i * 3 + 1] = 0.6 + Math.random() * 1.2;
          sparks.vel[i * 3 + 2] = (Math.random() - 0.5) * 1.6;
        }
      }
      sparks.geo.attributes.position.needsUpdate = true;

      // Camera: glide to the cell's angle, then add the pointer's offset. A
      // cell that names `follow` keeps part of its aim on the tool, which is
      // what holds a rover of this size in frame as it crosses the bed.
      const narrow = stage.clientWidth < 620;
      const k = first ? 1 : 0.055;
      const scale = narrow ? 1.2 : 1.06;
      cam.x += (camTarget.pos[0] * scale - cam.x) * k;
      cam.y += (camTarget.pos[1] * scale - cam.y) * k;
      cam.z += (camTarget.pos[2] * scale - cam.z) * k;

      let lx = camTarget.look[0];
      const ly = camTarget.look[1];
      let lz = camTarget.look[2];
      if (camTarget.follow) {
        cell.tip.getWorldPosition(tipWorld.position);
        lx += (tipWorld.position.x - lx) * camTarget.follow;
        lz += (tipWorld.position.z - lz) * camTarget.follow;
      }
      look.x += (lx - look.x) * (first ? 1 : 0.045);
      look.y += (ly - look.y) * (first ? 1 : 0.045);
      look.z += (lz - look.z) * (first ? 1 : 0.045);
      first = false;

      pointer.x += (pointer.tx - pointer.x) * 0.05;
      pointer.y += (pointer.ty - pointer.y) * 0.05;
      const drift = reduceMotion.matches ? 0 : Math.sin(elapsed * 0.17) * 0.05;

      let eyeX = cam.x + pointer.x * 0.7 + drift * 6;
      let eyeY = cam.y - pointer.y * 0.45;
      let eyeZ = cam.z - drift * 2.2;

      // The drag angle eases toward its target and springs back to zero when the
      // pointer lets go, which is why the cell looks the same after every visit.
      orbit.ta = ORBIT_LIMIT * Math.tanh(orbit.raw / ORBIT_LIMIT);
      orbit.tt = TILT_LIMIT * Math.tanh(orbit.rawTilt / TILT_LIMIT);
      orbit.a += (orbit.ta - orbit.a) * 0.16;
      orbit.t += (orbit.tt - orbit.t) * 0.16;
      if (Math.abs(orbit.a) > 1e-4 || Math.abs(orbit.t) > 1e-4) {
        const dx = eyeX - look.x;
        const dy = eyeY - look.y;
        const dz = eyeZ - look.z;
        const reach = Math.hypot(Math.hypot(dx, dz), dy);
        const azimuth = Math.atan2(dx, dz) + orbit.a;
        const elevation = Math.max(
          -0.06,
          Math.min(1.34, Math.atan2(dy, Math.hypot(dx, dz)) + orbit.t),
        );
        const ring = Math.cos(elevation) * reach;
        eyeX = look.x + Math.sin(azimuth) * ring;
        eyeZ = look.z + Math.cos(azimuth) * ring;
        eyeY = look.y + Math.sin(elevation) * reach;
      }

      camera.position.set(eyeX, eyeY, eyeZ);
      camera.lookAt(look.x, look.y, look.z);

      renderer.render(scene, camera);
      reticleAt();
    }

    function updateTheme() {
      const next = palette();
      sparkColor(next);
      if (scene.environment) {
        paintEnv(scene.environment.image, next);
        scene.environment.needsUpdate = true;
      }
      hemi.color.set(next.paper);
      hemi.groundColor.set(next.ink);
      key.color.set(next.paper);
      fill.color.set(next.paper);
      rim.color.set(next.amber2);
      work.color.set(next.amber);
      if (cell) cell.repaint(next);
      renderer.render(scene, camera);
    }

    function sparkColor(next) {
      sparks.points.material.color.set(next.amber2);
    }

    resize();
    mount(startIndex, true);
    stage.dataset.live = cell ? "1" : "0";
    renderer.render(scene, camera);

    new ResizeObserver(() => {
      resize();
      if (!running) renderer.render(scene, camera);
    }).observe(stage);
    document.addEventListener("themechange", updateTheme);

    const io = new IntersectionObserver((entries) => {
      running = entries[0].isIntersecting;
      prev = performance.now();
    });
    io.observe(stage);
    document.addEventListener("visibilitychange", () => {
      running = !document.hidden;
      prev = performance.now();
    });

    if (reduceMotion.matches) {
      renderer.render(scene, camera);
    } else {
      raf = requestAnimationFrame(frame);
    }

    reduceMotion.addEventListener("change", () => {
      cancelAnimationFrame(raf);
      prev = performance.now();
      if (reduceMotion.matches) {
        placeStatic();
        if (meter) meter.style.transform = "scaleX(0.58)";
      } else {
        raf = requestAnimationFrame(frame);
      }
    });
  })();
}
