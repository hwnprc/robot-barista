/* planner.js - the robot barista's brain, ported from the Python project so the
   website can plan live while you move things around the counter.

   Same ideas as the Python files:
     kinematics.py  -> fk, ik
     scene.py       -> collides (2-D version of PyBullet's closest-points test)
     cspace.py      -> buildGrid
     planners.py    -> astar, rrt, shortcut
     route.py       -> planRoute
     order_logic.py -> decide (the Python copy of the Prolog rules)
   Works in the browser (window.Barista) and in Node (module.exports) for testing. */
(function (root) {
  const L1 = 0.45, L2 = 0.35, HEIGHT = 0.16, THETA2_LIMIT = 2.7, MARGIN = 0.02;
  const HOME = [2.35, -2.45];
  // half-widths of the collision shapes (link boxes are 5 cm and 4 cm wide, the cup is 3.5 cm radius)
  const LINK1_R = 0.025, LINK2_R = 0.02, CUP_R = 0.035;
  const SPOTS = {cup_stack: [0.48, -0.55], espresso_machine: [0.12, -0.70], pantry: [0.70, -0.22],
                 table_1: [0.70, 0.24], table_2: [0.45, 0.58], table_3: [0.05, 0.72]};
  const RADIUS = {kettle: 0.09, milk_jug: 0.06, sugar_jar: 0.06, syrup: 0.05};

  /* ---------------- kinematics ---------------- */
  const wrap = a => { a = (a + Math.PI) % (2 * Math.PI); if (a < 0) a += 2 * Math.PI; return a - Math.PI; };
  function fk(t1, t2) {
    const ex = L1 * Math.cos(t1), ey = L1 * Math.sin(t1);
    return [ex, ey, ex + L2 * Math.cos(t1 + t2), ey + L2 * Math.sin(t1 + t2)];
  }
  function ik(x, y) {               // 0, 1 or 2 answers, like the IK table from class
    let c2 = (x * x + y * y - L1 * L1 - L2 * L2) / (2 * L1 * L2);
    if (c2 < -1 - 1e-9 || c2 > 1 + 1e-9) return [];
    c2 = Math.max(-1, Math.min(1, c2));
    const out = [];
    for (const s2 of [Math.sqrt(1 - c2 * c2), -Math.sqrt(1 - c2 * c2)]) {
      const t2 = Math.atan2(s2, c2), t1 = wrap(Math.atan2(y, x) - Math.atan2(L2 * s2, L1 + L2 * c2));
      if (!out.some(([a, b]) => Math.abs(a - t1) < 1e-9 && Math.abs(b - t2) < 1e-9)) out.push([t1, t2]);
    }
    return out;
  }
  const dist = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);

  /* ---------------- the world: obstacles on the counter ---------------- */
  function segDist(ax, ay, bx, by, px, py) {        // distance from point P to segment AB
    const vx = bx - ax, vy = by - ay, L = vx * vx + vy * vy;
    let t = L ? ((px - ax) * vx + (py - ay) * vy) / L : 0; t = Math.max(0, Math.min(1, t));
    return Math.hypot(ax + t * vx - px, ay + t * vy - py);
  }
  function makeWorld(obstacles) {
    const w = {obstacles: obstacles.map(o => ({...o})), checks: 0};
    w.collides = q => {
      w.checks++;
      if (Math.abs(q[1]) > THETA2_LIMIT || Math.abs(q[0]) > Math.PI) return true;   // elbow limit / wall
      const [ex, ey, hx, hy] = fk(q[0], q[1]);
      for (const o of w.obstacles) {
        const R = o.r + MARGIN;
        if (segDist(0, 0, ex, ey, o.x, o.y) < R + LINK1_R) return true;
        if (segDist(ex, ey, hx, hy, o.x, o.y) < R + LINK2_R) return true;
        if (Math.hypot(hx - o.x, hy - o.y) < R + CUP_R) return true;
      }
      return false;
    };
    w.edgeFree = (a, b, step = 0.03) => {
      const n = Math.max(1, Math.ceil(dist(a, b) / step));
      for (let i = 1; i <= n; i++) { const t = i / n; if (w.collides([a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])])) return false; }
      return true;
    };
    // where the cup stands to use each object (just in front of it, facing the robot)
    w.spots = () => {
      const s = {...SPOTS};
      for (const o of w.obstacles) { const d = Math.hypot(o.x, o.y), k = (d - (o.r + 0.075)) / d; s[o.kind] = [o.x * k, o.y * k]; }
      return s;
    };
    return w;
  }

  /* ---------------- C-space grid ---------------- */
  function buildGrid(world, n = 90) {
    const t0 = now(), c0 = world.checks, cell = 2 * Math.PI / n, blocked = new Uint8Array(n * n);
    const toAngles = (i, j) => [-Math.PI + (i + .5) * cell, -Math.PI + (j + .5) * cell];
    for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) blocked[i * n + j] = world.collides(toAngles(i, j)) ? 1 : 0;
    const toCell = q => [Math.min(n - 1, Math.max(0, Math.floor((q[0] + Math.PI) / cell))), Math.min(n - 1, Math.max(0, Math.floor((q[1] + Math.PI) / cell)))];
    let free = 0; for (const b of blocked) free += 1 - b;
    return {n, cell, blocked, toAngles, toCell, free: free / (n * n), ms: now() - t0, checks: world.checks - c0};
  }

  /* ---------------- A* on the grid ---------------- */
  function astar(grid, start, goal) {
    const t0 = now(), {n, blocked} = grid, [si, sj] = grid.toCell(start), [gi, gj] = grid.toCell(goal);
    const fail = (nodes = 0, explored = []) => ({ok: false, path: null, nodes, ms: now() - t0, checks: 0, explored});
    if (blocked[si * n + sj] || blocked[gi * n + gj]) return fail();
    const ga = grid.toAngles(gi, gj), h = k => Math.hypot(grid.toAngles((k / n) | 0, k % n)[0] - ga[0], grid.toAngles((k / n) | 0, k % n)[1] - ga[1]);
    const g = new Float64Array(n * n).fill(Infinity), from = new Int32Array(n * n).fill(-1), closed = new Uint8Array(n * n);
    const heap = [];                     // binary heap of [f, counter, cell]
    const push = it => { heap.push(it); let i = heap.length - 1; while (i) { const p = (i - 1) >> 1; if (less(heap[p], heap[i])) break; [heap[p], heap[i]] = [heap[i], heap[p]]; i = p; } };
    const pop = () => { const top = heap[0], last = heap.pop(); if (heap.length) { heap[0] = last; let i = 0; for (;;) { const l = 2 * i + 1, r = l + 1; let m = i; if (l < heap.length && less(heap[l], heap[m])) m = l; if (r < heap.length && less(heap[r], heap[m])) m = r; if (m === i) break; [heap[m], heap[i]] = [heap[i], heap[m]]; i = m; } } return top; };
    const less = (a, b) => a[0] < b[0] || (a[0] === b[0] && a[1] < b[1]);
    const s = si * n + sj, goalK = gi * n + gj; let counter = 0, nodes = 0; const explored = [];
    g[s] = 0; push([h(s), 0, s]);
    while (heap.length) {
      const [, , k] = pop(); if (closed[k]) continue; closed[k] = 1; nodes++; explored.push(k);
      if (k === goalK) {
        const cells = []; for (let c = k; c !== -1; c = from[c]) cells.push(c); cells.reverse();
        const path = [start.slice(), ...cells.map(c => grid.toAngles((c / n) | 0, c % n)), goal.slice()];
        return {ok: true, path, nodes, ms: now() - t0, checks: 0, explored};
      }
      const i = (k / n) | 0, j = k % n;
      for (let di = -1; di <= 1; di++) for (let dj = -1; dj <= 1; dj++) {
        if (!di && !dj) continue; const a = i + di, b = j + dj;
        if (a < 0 || b < 0 || a >= n || b >= n) continue; const nb = a * n + b; if (blocked[nb]) continue;
        const ng = g[k] + Math.hypot(di, dj) * grid.cell;
        if (ng < g[nb]) { g[nb] = ng; from[nb] = k; push([ng + h(nb), ++counter, nb]); }
      }
    }
    return fail(nodes, explored);
  }

  /* ---------------- RRT ---------------- */
  function rng(seed) { let a = seed >>> 0 || 1; return () => { a = (a + 0x6D2B79F5) >>> 0; let t = a; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; }; }
  function rrt(world, start, goal, {maxNodes = 3000, step = 0.15, goalBias = 0.1, seed = 1, smooth = true} = {}) {
    const t0 = now(), c0 = world.checks, rand = rng(seed), edges = [];
    const fail = nodes => ({ok: false, path: null, nodes, ms: now() - t0, checks: world.checks - c0, edges});
    if (world.collides(start) || world.collides(goal)) return fail(0);
    const nodes = [start.slice()], parent = [-1];
    while (nodes.length < maxNodes) {
      const qr = rand() < goalBias ? goal : [-Math.PI + 2 * Math.PI * rand(), -Math.PI + 2 * Math.PI * rand()];
      let ni = 0, nd = Infinity; for (let i = 0; i < nodes.length; i++) { const d = dist(nodes[i], qr); if (d < nd) { nd = d; ni = i; } }
      if (nd < 1e-9) continue;
      const qn = nodes[ni], t = Math.min(1, step / nd), qnew = [qn[0] + t * (qr[0] - qn[0]), qn[1] + t * (qr[1] - qn[1])];
      if (!world.edgeFree(qn, qnew)) continue;
      nodes.push(qnew); parent.push(ni); edges.push([qn, qnew]);
      if (dist(qnew, goal) <= step && world.edgeFree(qnew, goal)) {
        nodes.push(goal.slice()); parent.push(nodes.length - 2); edges.push([qnew, goal]);
        let path = []; for (let i = nodes.length - 1; i !== -1; i = parent[i]) path.push(nodes[i]); path.reverse();
        const raw = length(path);
        if (smooth) path = shortcut(world, path, rand);
        return {ok: true, path, nodes: nodes.length, ms: now() - t0, checks: world.checks - c0, edges, raw};
      }
    }
    return fail(nodes.length);
  }
  function shortcut(world, path, rand, tries = 100) {
    path = path.slice();
    for (let k = 0; k < tries && path.length >= 3; k++) {
      let i = Math.floor(rand() * path.length), j = Math.floor(rand() * path.length); if (i > j) [i, j] = [j, i];
      if (j - i < 2) continue;
      if (world.edgeFree(path[i], path[j])) path = path.slice(0, i + 1).concat(path.slice(j));
    }
    return path;
  }
  const length = p => { let s = 0; for (let i = 1; i < p.length; i++) s += dist(p[i - 1], p[i]); return s; };

  /* ---------------- a whole order: several legs ---------------- */
  function planLeg(planner, world, grid, q, goal, seed) {
    if (planner === "A*") return astar(grid, q, goal);
    // RRT is random: if one tree runs out of nodes, grow a fresh one with a new seed (up to 3 tries)
    let r, tries = 0, total = {nodes: 0, ms: 0, checks: 0};
    while (tries < 3) {
      r = rrt(world, q, goal, {seed: seed * 7 + tries * 101}); tries++;
      total.nodes += r.nodes; total.ms += r.ms; total.checks += r.checks;
      if (r.ok) break;
    }
    return Object.assign(r, total, {tries});
  }
  function planRoute(planner, world, grid, targets, start = HOME, seed = 1) {
    const spots = world.spots(), legs = []; let q = start.slice();
    for (let k = 0; k < targets.length; k++) {
      const target = targets[k];
      let cands = typeof target === "string" ? ik(...spots[target]).filter(g => !world.collides(g)) : [target.slice()];
      cands.sort((a, b) => dist(q, a) - dist(q, b));
      let res = null;
      for (const g of cands) { const r = planLeg(planner, world, grid, q, g, seed + k); if (!res || r.ok) res = r; if (r.ok) break; }
      if (!res) res = {ok: false, path: null, nodes: 0, ms: 0, checks: 0, why: "no collision-free pose reaches it"};
      res.to = typeof target === "string" ? target : "home"; res.length = res.ok ? length(res.path) : NaN;
      legs.push(res);
      if (!res.ok) return {ok: false, legs};
      q = res.path[res.path.length - 1];
    }
    return {ok: true, legs};
  }

  /* ---------------- the rules (Python copy of barista_rules.pl) ---------------- */
  const RECIPE = {latte: ["espresso", "milk"], americano: ["espresso", "hot_water"], tea: ["tea_bag", "hot_water"], hot_chocolate: ["cocoa", "milk"]};
  const SOURCE = {espresso: "espresso_machine", hot_water: "kettle", milk: "milk_jug", tea_bag: "pantry", cocoa: "pantry", sugar: "sugar_jar", syrup: "syrup"};
  const BUILT_IN = ["cup_stack", "espresso_machine", "pantry"];
  function decide(drink, extras, table, present) {
    const facts = [`ordered(${drink})`, ...extras.map(e => `wants(${e})`), `at_table(${table})`];
    const onCounter = new Set([...BUILT_IN, ...present]);       // on_counter(S) :- built_in(S) ; present(S).
    const problems = [];
    if (!RECIPE[drink]) problems.push(`unknown_drink(${drink})`);
    if (![1, 2, 3].includes(table)) problems.push(`no_table(${table})`);
    if (problems.length) return {facts, task: null, problems, notes: []};
    const ingredients = RECIPE[drink].concat(extras);
    const missing = [...new Set(ingredients.map(x => SOURCE[x]).filter(s => !onCounter.has(s)))];
    if (missing.length) return {facts, task: null, problems: missing.map(s => `missing(${s})`), notes: []};
    const notes = [];
    if (["latte", "americano", "hot_chocolate"].includes(drink)) notes.push(`needs a lid (${drink})`);
    if (ingredients.includes("milk")) notes.push(`contains milk (${drink})`);
    return {facts, task: {stations: ["cup_stack", ...ingredients.map(x => SOURCE[x])], table: `table_${table}`, ingredients}, problems: [], notes};
  }

  function now() { return (typeof performance !== "undefined" ? performance : Date).now(); }

  const api = {L1, L2, HEIGHT, HOME, THETA2_LIMIT, SPOTS, RADIUS, RECIPE, SOURCE, fk, ik, wrap, dist, length, makeWorld, buildGrid, astar, rrt, planRoute, decide};
  if (typeof module !== "undefined") module.exports = api; else root.Barista = api;
})(this);
