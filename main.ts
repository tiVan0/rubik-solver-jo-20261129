// Rubik's Cube solver — two-phase (Kociemba) written from scratch.
// Single file, erasable TypeScript (plain JS syntax only), Node 22, no deps
// beyond node:fs / node:path. Deterministic: the search is cut off by NODE
// COUNTS, never by the wall clock, so two runs are byte-identical.
//
// Design (my own implementation of Kociemba's two-phase algorithm):
//  * Cubie model: cp/co (8 corners), ep/eo (12 edges); the six quarter
//    turns are the standard cubie permutations for faces U R F D L B.
//  * Coordinates: twist (3^7), flip (2^11), FRtoBR (slice-edge permutation,
//    11880), URFtoDLF (20160), URtoDF (20160), URtoUL / UBtoDF (1320 each).
//    All move tables and pruning tables are generated at runtime by BFS /
//    by applying the quarter turns to coordinate representatives, so the
//    repository ships no lookup tables at all.
//  * Phase 1: IDA* into the subgroup G1 = <U,D,R2,F2,L2,B2>, pruned by
//    max(sliceFlip, sliceTwist). Phase 2: IDA* inside G1, pruned by
//    max(sliceURtoDFParity, sliceURFtoDLFParity).
//  * Unlike a "first solution <= 22" solver, this keeps searching after
//    the first solution until the per-cube node budget is spent, so later
//    phase-1 endpoints can yield a shorter total.
//  * The search runs up to three attempts with different phase-1 move
//    orders (same cube, different enumeration order), keeping the best
//    solution found; each phase-2 attempt at one phase-1 endpoint is
//    capped in nodes, so the budget is spent trying many endpoints
//    instead of sinking into one hard endpoint.
//  * Half-turn metric: U, U2, U' each count one move. Scrambles are
//    16-18 moves, par = scramble - 2 = 14-16.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ------------------------------------------------------------------ constants
const FACES = 'URFDLB';
// Corner slots: URF UFL ULB UBR DFR DLF DBL DRB ; edge slots:
// UR UF UL UB DR DF DL DB FR FL BL BR.
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];
const MOVE_NAMES = [];
for (let f = 0; f < 6; f++) for (const s of ['', '2', "'"]) MOVE_NAMES.push(FACES[f] + s);
const FACE_OF = new Int8Array(18);
for (let m = 0; m < 18; m++) FACE_OF[m] = (m / 3) | 0;
// Phase-2 moves (the generators of G1): U U2 U' R2 F2 D D2 D' L2 B2.
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;

// Facelet layout (Kociemba order U,R,F,D,L,B, 9 each). Corner/edge facelets.
const fi = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [fi('U', 9), fi('R', 1), fi('F', 3)], [fi('U', 7), fi('F', 1), fi('L', 3)],
  [fi('U', 1), fi('L', 1), fi('B', 3)], [fi('U', 3), fi('B', 1), fi('R', 3)],
  [fi('D', 3), fi('F', 9), fi('R', 7)], [fi('D', 1), fi('L', 9), fi('F', 7)],
  [fi('D', 7), fi('B', 9), fi('L', 7)], [fi('D', 9), fi('R', 9), fi('B', 7)],
];
const EDGE_FACELET = [
  [fi('U', 6), fi('R', 2)], [fi('U', 8), fi('F', 2)], [fi('U', 4), fi('L', 2)], [fi('U', 2), fi('B', 2)],
  [fi('D', 6), fi('R', 8)], [fi('D', 2), fi('F', 8)], [fi('D', 4), fi('L', 8)], [fi('D', 8), fi('B', 8)],
  [fi('F', 6), fi('R', 4)], [fi('F', 4), fi('L', 6)], [fi('B', 6), fi('L', 4)], [fi('B', 4), fi('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// ------------------------------------------------------------------ cubie ops
// Each cube carries a second set of arrays so a turn can ping-pong between
// them without allocating.
function freshCube() {
  return {
    cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
    cp2: [0, 1, 2, 3, 4, 5, 6, 7], co2: [0, 0, 0, 0, 0, 0, 0, 0],
    ep2: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo2: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  };
}
function mulCorner(st, mv) {
  const cp = st.cp; const co = st.co; const ncp = st.cp2; const nco = st.co2;
  for (let t = 0; t < 8; t++) { const fr = mv.cp[t]; ncp[t] = cp[fr]; nco[t] = (co[fr] + mv.co[t]) % 3; }
  st.cp2 = cp; st.co2 = co; st.cp = ncp; st.co = nco;
}
function mulEdge(st, mv) {
  const ep = st.ep; const eo = st.eo; const nep = st.ep2; const neo = st.eo2;
  for (let t = 0; t < 12; t++) { const fr = mv.ep[t]; nep[t] = ep[fr]; neo[t] = (eo[fr] + mv.eo[t]) % 2; }
  st.ep2 = ep; st.eo2 = eo; st.ep = nep; st.eo = neo;
}
function faceletsToCube(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = freshCube();
  const seenC = new Set(); const seenE = new Set();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const a = s[CORNER_FACELET[i][ori]];
    const b = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const d = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === a && cc[1] === b && cc[2] === d);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j); c.cp[i] = j; c.co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]]; const b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) { j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j); c.ep[i] = j; c.eo[i] = o;
  }
  return c;
}

// ------------------------------------------------------------------ combinatorics
const CNK = [];
for (let n = 0; n <= 12; n++) {
  CNK.push([]);
  for (let k = 0; k <= 12; k++) {
    if (k < 0 || k > n) { CNK[n].push(0); continue; }
    let kk = k > n - k ? n - k : k; let s = 1;
    for (let i = 0; i < kk; i++) s = (s * (n - i)) / (i + 1);
    CNK[n].push(s);
  }
}
const cnk = (n, k) => (k < 0 || k > n || n < 0 || n > 12) ? 0 : CNK[n][k];
function fact(n) { let r = 1; for (let i = 2; i <= n; i++) r *= i; return r; }
function rotL(a, l, r) { const t = a[l]; for (let i = l; i < r; i++) a[i] = a[i + 1]; a[r] = t; }
function rotR(a, l, r) { const t = a[r]; for (let i = r; i > l; i--) a[i] = a[i - 1]; a[l] = t; }

// Permutation coordinate for the pieces lo..hi inside a permutation of n
// slots. index = combination * k! + Lehmer rank. `fromEnd` counts the
// combination from the far end (used for the slice edges FR,FL,BL,BR).
function permEncode(perm, lo, hi, n, fromEnd) {
  const k = hi - lo + 1;
  const our = new Array(k);
  let a = 0; let x = 0;
  if (!fromEnd) {
    for (let j = 0; j < n; j++) if (perm[j] >= lo && perm[j] <= hi) { a += cnk(j, x + 1); our[x] = perm[j]; x++; }
  } else {
    for (let j = n - 1; j >= 0; j--) if (perm[j] >= lo && perm[j] <= hi) { a += cnk(n - 1 - j, x + 1); our[k - 1 - x] = perm[j]; x++; }
  }
  let b = 0;
  for (let j = k - 1; j >= 0; j--) {
    let s = 0;
    while (our[j] !== lo + j) { rotL(our, 0, j); s++; }
    b = (j + 1) * b + s;
  }
  return a * fact(k) + b;
}
function permDecode(idx, lo, hi, n, fromEnd, out) {
  const k = hi - lo + 1; const fb = fact(k);
  let b = idx % fb; let a = (idx / fb) | 0;
  const our = new Array(k);
  for (let i = 0; i < k; i++) our[i] = lo + i;
  for (let j = 1; j < k; j++) {
    let s = b % (j + 1); b = (b / (j + 1)) | 0;
    while (s > 0) { rotR(our, 0, j); s--; }
  }
  for (let i = 0; i < n; i++) out[i] = -1;
  let x = k - 1;
  if (!fromEnd) {
    for (let j = n - 1; j >= 0; j--) { const c = cnk(j, x + 1); if (a - c >= 0) { out[j] = our[x]; a -= c; x--; } }
  } else {
    for (let j = 0; j < n; j++) { const c = cnk(n - 1 - j, x + 1); if (a - c >= 0) { out[j] = our[k - 1 - x]; a -= c; x--; } }
  }
  return out;
}
const twistOf = (co) => { let v = 0; for (let i = 0; i < 7; i++) v = 3 * v + co[i]; return v; };
const flipOf = (eo) => { let v = 0; for (let i = 0; i < 11; i++) v = 2 * v + eo[i]; return v; };
function setTwist(st, idx) {
  let parity = 0;
  for (let i = 6; i >= 0; i--) { const o = idx % 3; idx = (idx / 3) | 0; st.co[i] = o; parity += o; }
  st.co[7] = (3 - (parity % 3)) % 3;
}
function setFlip(st, idx) {
  let parity = 0;
  for (let i = 10; i >= 0; i--) { const o = idx % 2; idx = (idx / 2) | 0; st.eo[i] = o; parity += o; }
  st.eo[11] = (2 - (parity % 2)) % 2;
}
// Coordinate descriptors: how to read/write each coordinate on a cube.
const COORDS = {
  twist: { corner: true, size: 2187, get: (st) => twistOf(st.co), set: (st, i) => setTwist(st, i) },
  flip: { corner: false, size: 2048, get: (st) => flipOf(st.eo), set: (st, i) => setFlip(st, i) },
  frtobr: { corner: false, size: 11880, get: (st) => permEncode(st.ep, 8, 11, 12, true), set: (st, i) => permDecode(i, 8, 11, 12, true, st.ep) },
  urftodlf: { corner: true, size: 20160, get: (st) => permEncode(st.cp, 0, 5, 8, false), set: (st, i) => permDecode(i, 0, 5, 8, false, st.cp) },
  urtodf: { corner: false, size: 20160, get: (st) => permEncode(st.ep, 0, 5, 12, false), set: (st, i) => permDecode(i, 0, 5, 12, false, st.ep) },
  urtoul: { corner: false, size: 1320, get: (st) => permEncode(st.ep, 0, 2, 12, false), set: (st, i) => permDecode(i, 0, 2, 12, false, st.ep) },
  ubtodf: { corner: false, size: 1320, get: (st) => permEncode(st.ep, 3, 5, 12, false), set: (st, i) => permDecode(i, 3, 5, 12, false, st.ep) },
};
function cornerParity(st) {
  let s = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (st.cp[j] > st.cp[i]) s++;
  return s % 2;
}

// ------------------------------------------------------------------ tables
const N_SLICE = 495; // slice-edge combination (FRtoBR / 24)
const N_SLICE2 = 24; // slice-edge permutation inside the slice (phase 2)
let T = null;
function buildMoveTable(desc) {
  const tab = new Int32Array(desc.size * 18);
  for (let i = 0; i < desc.size; i++) {
    const st = freshCube();
    desc.set(st, i);
    for (let f = 0; f < 6; f++) {
      for (let p = 0; p < 3; p++) {
        if (desc.corner) mulCorner(st, BASIC[f]); else mulEdge(st, BASIC[f]);
        tab[i * 18 + f * 3 + p] = desc.get(st);
      }
      if (desc.corner) mulCorner(st, BASIC[f]); else mulEdge(st, BASIC[f]);
    }
  }
  return tab;
}
// BFS pruning table: tab[state] = distance to 0 (255 = unreached).
function buildPruning(size, moves, next) {
  const tab = new Uint8Array(size).fill(255);
  const q = new Int32Array(size);
  tab[0] = 0; q[0] = 0;
  let head = 0; let tail = 1;
  while (head < tail) {
    const cur = q[head++]; const d = tab[cur];
    for (let k = 0; k < moves.length; k++) {
      const nx = next(cur, moves[k], k);
      if (tab[nx] === 255) { tab[nx] = d + 1; q[tail++] = nx; }
    }
  }
  return tab;
}
function initTables() {
  if (T) return T;
  const mvTwist = buildMoveTable(COORDS.twist);
  const mvFlip = buildMoveTable(COORDS.flip);
  const mvFR = buildMoveTable(COORDS.frtobr);
  const mvURF = buildMoveTable(COORDS.urftodlf);
  const mvURDF = buildMoveTable(COORDS.urtodf);
  const mvURUL = buildMoveTable(COORDS.urtoul);
  const mvUBDF = buildMoveTable(COORDS.ubtodf);
  // Slice combination after one move (representative: slice edges in order).
  const sliceTrans = new Int16Array(N_SLICE * 18);
  for (let s = 0; s < N_SLICE; s++) for (let m = 0; m < 18; m++) sliceTrans[s * 18 + m] = (mvFR[s * 24 * 18 + m] / 24) | 0;
  // Slice-edge permutation (0..23) after a phase-2 move.
  const fr2Trans = new Int16Array(N_SLICE2 * MOVES2.length);
  for (let s = 0; s < N_SLICE2; s++) for (let k = 0; k < MOVES2.length; k++) fr2Trans[s * MOVES2.length + k] = mvFR[s * 18 + MOVES2[k]];
  const allMoves = Array.from({ length: 18 }, (_, m) => m);
  const sliceFlip = buildPruning(N_SLICE * 2048, allMoves, (i, m) => {
    const slice = i % N_SLICE; const flip = (i / N_SLICE) | 0;
    return mvFlip[flip * 18 + m] * N_SLICE + sliceTrans[slice * 18 + m];
  });
  const sliceTwist = buildPruning(N_SLICE * 2187, allMoves, (i, m) => {
    const slice = i % N_SLICE; const twist = (i / N_SLICE) | 0;
    return mvTwist[twist * 18 + m] * N_SLICE + sliceTrans[slice * 18 + m];
  });
  const sliceURF = buildPruning(N_SLICE2 * 20160 * 2, MOVES2, (i, m, k) => {
    const parity = i % 2; const s = ((i / 2) | 0) % N_SLICE2; const c = ((i / 2 / N_SLICE2) | 0);
    const np = parity ^ ((m % 3 === 1) ? 0 : 1);
    return (mvURF[c * 18 + m] * N_SLICE2 + fr2Trans[s * MOVES2.length + k]) * 2 + np;
  });
  const sliceURDF = buildPruning(N_SLICE2 * 20160 * 2, MOVES2, (i, m, k) => {
    const parity = i % 2; const s = ((i / 2) | 0) % N_SLICE2; const c = ((i / 2 / N_SLICE2) | 0);
    const np = parity ^ ((m % 3 === 1) ? 0 : 1);
    return (mvURDF[c * 18 + m] * N_SLICE2 + fr2Trans[s * MOVES2.length + k]) * 2 + np;
  });
  T = { mvTwist, mvFlip, mvFR, mvURF, mvURDF, mvURUL, mvUBDF, sliceTrans, fr2Trans, sliceFlip, sliceTwist, sliceURF, sliceURDF };
  return T;
}

// Move lists after a last face (6 = none): skip the same face, and skip the
// opposite face that comes second in its pair (U before D, R before L,
// F before B) so opposite pairs are only tried in one order. The faces are
// tried in `order`, which differs per attempt to diversify the search.
function makeNext(order) {
  const second = new Set([3, 4, 5]); // D, L, B are the second of their pair
  const next1 = [];
  const next2 = [];
  for (let last = 0; last < 7; last++) {
    const a = [];
    for (const f of order) {
      if (last === 6) { for (let p = 0; p < 3; p++) a.push(f * 3 + p); continue; }
      if (f === last) continue;
      if (second.has(last) && f === last - 3) continue;
      for (let p = 0; p < 3; p++) a.push(f * 3 + p);
    }
    next1.push(a);
    next2.push(MOVES2.filter((m) => last === 6 || (FACE_OF[m] !== last && !(second.has(last) && FACE_OF[m] === last - 3))));
  }
  return { next1, next2 };
}
const FACE_ORDERS = [[0, 1, 2, 3, 4, 5]];
// Node budgets per cube (deterministic counts, never the clock).
const ATTEMPT_NODES = 60000000;
const P2_NODE_CAP = 1000000000; // max nodes spent on one phase-1 endpoint's phase 2
const HARD_NODES = 24000000; // hard cap per attempt even before any solution

// ------------------------------------------------------------------ solver
function solveCube(cube) {
  const t = initTables();
  const { mvFlip, mvTwist, mvFR, mvURF, mvURDF, mvURUL, mvUBDF, sliceTrans, sliceFlip, sliceTwist, sliceURF, sliceURDF } = t;
  const flip0 = flipOf(cube.eo);
  const twist0 = twistOf(cube.co);
  const fr0 = permEncode(cube.ep, 8, 11, 12, true);
  const slice0 = (fr0 / 24) | 0;
  const parity0 = cornerParity(cube);
  const urf0 = permEncode(cube.cp, 0, 5, 8, false);
  const urul0 = permEncode(cube.ep, 0, 2, 12, false);
  const ubdf0 = permEncode(cube.ep, 3, 5, 12, false);
  const path = new Int8Array(40);
  let best = null;
  let bestLen = 23;
  let spent = 0;
  const dist1 = (flip, twist, slice) => {
    const a = sliceFlip[flip * N_SLICE + slice];
    const b = sliceTwist[twist * N_SLICE + slice];
    return a > b ? a : b;
  };
  const dist2 = (urtodf, urf, fr, parity) => {
    const a = sliceURDF[(urtodf * N_SLICE2 + fr) * 2 + parity];
    const b = sliceURF[(urf * N_SLICE2 + fr) * 2 + parity];
    return a > b ? a : b;
  };
  // One attempt: its own move order, node limit and stop flag, all as
  // locals (not object fields) so the hot recursion stays fast.
  function attempt(order, limit, firstOnly, p2cap) {
    const nx = makeNext(order);
    const next1 = nx.next1; const next2 = nx.next2;
    const startSpent = spent;
    const stopAt = startSpent + limit;
    const hardAt = startSpent + HARD_NODES;
    let stop = false;
    let p2spent = 0;
    let p2abort = false;
    function phase2(depth, left, urtodf, urf, fr, parity, last) {
      spent++;
      if (++p2spent > p2cap) { p2abort = true; return false; }
      if (spent > stopAt && (best !== null || spent > hardAt)) { stop = true; return false; }
      if (left === 0) return urtodf === 0 && urf === 0 && fr === 0 && parity === 0;
      if (dist2(urtodf, urf, fr, parity) > left) return false;
      const next = next2[last];
      for (let k = 0; k < next.length; k++) {
        const m = next[k];
        path[depth] = m;
        const np = parity ^ ((m % 3 === 1) ? 0 : 1);
        if (phase2(depth + 1, left - 1, mvURDF[urtodf * 18 + m], mvURF[urf * 18 + m], mvFR[fr * 18 + m], np, FACE_OF[m])) return true;
        if (stop || p2abort) return false;
      }
      return false;
    }
    function startPhase2(d1) {
      let urf = urf0; let fr = fr0; let parity = parity0; let urul = urul0; let ubdf = ubdf0;
      for (let i = 0; i < d1; i++) {
        const m = path[i];
        urf = mvURF[urf * 18 + m]; fr = mvFR[fr * 18 + m];
        parity = parity ^ ((m % 3 === 1) ? 0 : 1);
        urul = mvURUL[urul * 18 + m]; ubdf = mvUBDF[ubdf * 18 + m];
      }
      // Combine URtoUL + UBtoDF into URtoDF by decoding both and re-encoding.
      const epA = new Array(12); const epB = new Array(12);
      permDecode(urul, 0, 2, 12, false, epA);
      permDecode(ubdf, 3, 5, 12, false, epB);
      const epC = new Array(12);
      for (let i = 0; i < 12; i++) epC[i] = epA[i] !== -1 ? epA[i] : epB[i];
      const urtodf = permEncode(epC, 0, 5, 12, false);
      const last = d1 === 0 ? 6 : FACE_OF[path[d1 - 1]];
      const d2min = dist2(urtodf, urf, fr, parity);
      p2spent = 0; p2abort = false;
      for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
        if (phase2(d1, d2, urtodf, urf, fr, parity, last)) {
          best = Array.from(path.subarray(0, d1 + d2));
          bestLen = d1 + d2;
          if (firstOnly) stop = true;
          return;
        }
        if (stop || p2abort) return;
      }
    }
    function phase1(depth, left, flip, twist, slice, last) {
      spent++;
      if (spent > stopAt && (best !== null || spent > hardAt)) { stop = true; return; }
      if (left === 0) {
        if (flip === 0 && twist === 0 && slice === 0 && (depth === 0 || !IN_MOVES2[path[depth - 1]])) startPhase2(depth);
        return;
      }
      if (dist1(flip, twist, slice) > left) return;
      const next = next1[last];
      for (let k = 0; k < next.length; k++) {
        const m = next[k];
        path[depth] = m;
        phase1(depth + 1, left - 1, mvFlip[flip * 18 + m], mvTwist[twist * 18 + m], sliceTrans[slice * 18 + m], FACE_OF[m]);
        if (stop) return;
      }
    }
    for (let d1 = 0; d1 < bestLen && !stop; d1++) phase1(0, d1, flip0, twist0, slice0, 6);
  }
  for (let a = 0; a < FACE_ORDERS.length && bestLen > 14; a++) attempt(FACE_ORDERS[a], ATTEMPT_NODES, false, P2_NODE_CAP);
  if (best === null) attempt(FACE_ORDERS[0], 20000000, true, 1000000000);
  return best;
}

// ------------------------------------------------------------------ driver
const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
initTables();
for (const id of readdirSync(I).sort()) {
  let moves = null;
  try {
    const cube = faceletsToCube(readFileSync(join(I, id, 'cube.txt'), 'utf8').trim());
    if (cube !== null) moves = solveCube(cube);
  } catch (e) { moves = null; }
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), (moves === null ? [] : moves).map((m) => MOVE_NAMES[m]).join(' ') + '\n');
}
