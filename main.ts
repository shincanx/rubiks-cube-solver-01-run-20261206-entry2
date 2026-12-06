// Rubik's Cube solver — Kociemba two-phase, written from scratch.
// Node 22, stdlib only. Reads /input/<id>/cube.txt (or $MAKEFUN_INPUT_DIR),
// writes /output/<id>/solution.txt (or $MAKEFUN_OUTPUT_DIR).
// Deterministic: all budgets are node counts, no clock, no randomness.
//
// Design:
//  * Facelet geometry: each of the 54 facelets has a 3D position + normal.
//    Face turns are 90-degree rotations of one layer; the 6 basic moves are
//    DERIVED by rotating the solved net and parsing the result back into
//    cubies — no permutation table is typed in by hand.
//  * Coordinates: twist (3^7), flip (2^11), slice C(12,4) for phase 1;
//    corner perm (8!), edge perm of the 8 U/D edges (8!), slice perm (4!)
//    for phase 2. Pruning tables are BFS-built at startup.
//  * Phase 1 IDA* collects G1 tails per depth; each is finished by an
//    optimal phase-2 IDA*. 6 variants (3 axes x normal/inverse).
//  * Phase A finds a first solution fast; phase B enumerates MANY tails per
//    depth, sorts them by their phase-2 lower bound, and finishes the most
//    promising ones. Every candidate is verified against the original cube.
//  * Budgets are node counts shared across the 10 cubes, with a fair-share
//    cap per cube so late cubes still get a real phase-B pass.
//
// Measured (official kit scorer, practice set): score 702,160, mean 19.1
// moves, 10/10 solved, ~36 s local. House baseline: 585,405.

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';

// ---------------------------------------------------------------- geometry
const FACES = 'URFDLB';
// face order U,R,F,D,L,B. For each face, the 9 facelet positions (x,y,z),
// rows top->bottom as the face is seen from outside, F at the bottom of U's
// picture and F at the top of D's (Kociemba net).
function facePositions(face) {
  const out = [];
  for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) {
    if (face === 0) out.push([-1 + c, 1, -1 + r]);       // U
    else if (face === 1) out.push([1, 1 - r, 1 - c]);    // R
    else if (face === 2) out.push([-1 + c, 1 - r, 1]);   // F
    else if (face === 3) out.push([-1 + c, -1, 1 - r]);  // D
    else if (face === 4) out.push([-1, 1 - r, -1 + c]);  // L
    else out.push([1 - c, 1 - r, -1]);                   // B
  }
  return out;
}
const FACE_NORMAL = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
// FACELET[i] = {pos, normal} for the 54 facelets in Kociemba order.
const FACELET = [];
for (let f = 0; f < 6; f++) for (const p of facePositions(f)) FACELET.push({ pos: p, n: FACE_NORMAL[f] });
const POS_KEY = new Map();
for (let i = 0; i < 54; i++) POS_KEY.set(FACELET[i].pos.join(',') + '|' + FACELET[i].n.join(','), i);

// Corner positions (8): facelet triples in Kociemba order
// URF UFL ULB UBR DFR DLF DBL DRB; each triple starts with the U/D facelet.
const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46], [32, 16], [28, 25],
  [30, 43], [34, 52], [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];
const SOLVED_FACELETS = 'UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB';

// Rotate a 3D vector by -90deg about axis a (a = 0,1,2 for x,y,z): this is a
// clockwise quarter turn as seen looking at the +a side.
function rotM90(v, a) {
  const [x, y, z] = v;
  if (a === 0) return [x, z, -y];
  if (a === 1) return [-z, y, x];
  return [y, -x, z];
}
// Rotate by +90deg about axis a (clockwise as seen from the -a side).
function rotP90(v, a) {
  const [x, y, z] = v;
  if (a === 0) return [x, -z, y];
  if (a === 1) return [z, y, -x];
  return [-y, x, z];
}

// Facelet permutation of a clockwise quarter turn of face f (as seen from
// outside that face). dest[i] = index of the facelet that moves INTO the
// position facelet i moves to: newString[dest[i]] = oldString[i].
function faceTurnDest(f) {
  const n = FACE_NORMAL[f];
  const axis = n[0] !== 0 ? 0 : n[1] !== 0 ? 1 : 2;
  const sign = n[axis]; // +1: clockwise from outside == rotM90; -1: rotP90
  const rot = sign === 1 ? rotM90 : rotP90;
  const layer = (p) => p[axis] === sign;
  const dest = new Array(54);
  for (let i = 0; i < 54; i++) {
    const fl = FACELET[i];
    if (!layer(fl.pos)) { dest[i] = i; continue; }
    const np = rot(fl.pos, axis);
    const nn = rot(fl.n, axis);
    const j = POS_KEY.get(np.join(',') + '|' + nn.join(','));
    if (j === undefined) throw new Error('rotation lookup failed');
    dest[i] = j;
  }
  return dest;
}

function applyDestToString(s, dest) {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[dest[i]] = s[i];
  return out.join('');
}

// ---------------------------------------------------------------- cubie model
// A cube: cp[8], co[8], ep[12], eo[12]. Corners URF UFL ULB UBR DFR DLF DBL
// DRB; edges UR UF UL UB DR DF DL DB FR FL BL BR.
function solvedCubie() {
  return { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
}
function cloneCubie(c) { return { cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() }; }

// Parse a 54-letter facelet string into a cubie. Returns null if invalid.
function faceletsToCubie(s) {
  if (typeof s !== 'string' || s.length !== 54) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = solvedCubie();
  const seenC = new Set();
  for (let i = 0; i < 8; i++) {
    const tri = CORNER_FACELET[i];
    let ori = 0;
    while (ori < 3 && s[tri[ori]] !== 'U' && s[tri[ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = s[tri[(ori + 1) % 3]];
    const col2 = s[tri[(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[tri[ori]] && cc[1] === col1 && cc[2] === col2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    c.cp[i] = j; c.co[i] = ori;
  }
  const seenE = new Set();
  for (let i = 0; i < 12; i++) {
    const e = EDGE_FACELET[i];
    const a = s[e[0]], b = s[e[1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) { j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    c.ep[i] = j; c.eo[i] = o;
  }
  return c;
}

function cubieToFacelets(c) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) for (let n = 0; n < 3; n++)
    out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  for (let i = 0; i < 12; i++) for (let n = 0; n < 2; n++)
    out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  return out.join('');
}

// multiply(a, b): apply a, then b. cp'[to] = a.cp[b.cp[to]], etc.
function multiply(a, b) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let to = 0; to < 8; to++) { const f = b.cp[to]; cp[to] = a.cp[f]; co[to] = (a.co[f] + b.co[to]) % 3; }
  for (let to = 0; to < 12; to++) { const f = b.ep[to]; ep[to] = a.ep[f]; eo[to] = (a.eo[f] + b.eo[to]) % 2; }
  return { cp, co, ep, eo };
}
const IDENTITY = solvedCubie();

// The 6 basic face turns, derived from the 3D model.
const BASIC = [];
for (let f = 0; f < 6; f++) {
  const dest = faceTurnDest(f);
  BASIC.push(faceletsToCubie(applyDestToString(SOLVED_FACELETS, dest)));
}
// 18 moves: move m = face (m/3|0), power m%3 (0=quarter, 1=half, 2=prime).
const MOVES = [];
for (let f = 0; f < 6; f++) {
  let cur = IDENTITY;
  for (let p = 0; p < 3; p++) { cur = multiply(cur, BASIC[f]); MOVES.push(cur); }
}
const MOVE_NAME = [];
for (let f = 0; f < 6; f++) for (const s of ['', '2', "'"]) MOVE_NAME.push(FACES[f] + s);

function applyMoves(c, moves) {
  let cur = cloneCubie(c);
  for (const m of moves) cur = multiply(cur, MOVES[m]);
  return cur;
}
function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}
function invertCubie(c) {
  const inv = solvedCubie();
  for (let i = 0; i < 8; i++) { inv.cp[c.cp[i]] = i; inv.co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { inv.ep[c.ep[i]] = i; inv.eo[c.ep[i]] = c.eo[i]; }
  return inv;
}
function invertMove(m) { const f = (m / 3) | 0, p = m % 3; return f * 3 + (p === 1 ? 1 : 2 - p); }

// Whole-cube rotation by a 3x3 signed-permutation matrix M (rows: images of
// e_x, e_y, e_z). Returns {dest, moveMapBack, relabel}: dest maps facelet i to
// its destination index; relabel maps an old face letter to the letter of the
// face it becomes (centres move too, so the rotated facelet string must be
// relabelled before parsing); moveMapBack maps a move on the ROTATED cube to
// the corresponding move on the original cube (conjugation inverse).
function rotationFromMatrix(M) {
  const apply = (v) => [M[0][0] * v[0] + M[0][1] * v[1] + M[0][2] * v[2], M[1][0] * v[0] + M[1][1] * v[1] + M[1][2] * v[2], M[2][0] * v[0] + M[2][1] * v[1] + M[2][2] * v[2]];
  const dest = new Array(54);
  for (let i = 0; i < 54; i++) {
    const np = apply(FACELET[i].pos), nn = apply(FACELET[i].n);
    const j = POS_KEY.get(np.join(',') + '|' + nn.join(','));
    if (j === undefined) throw new Error('rotation lookup failed');
    dest[i] = j;
  }
  // Face f (normal n) becomes the face whose normal is M*n.
  const faceMap = new Array(6);
  for (let f = 0; f < 6; f++) {
    const nn = apply(FACE_NORMAL[f]);
    faceMap[f] = FACE_NORMAL.findIndex((n) => n[0] === nn[0] && n[1] === nn[1] && n[2] === nn[2]);
  }
  const moveMapFwd = new Array(18);
  for (let f = 0; f < 6; f++) for (let p = 0; p < 3; p++) moveMapFwd[f * 3 + p] = faceMap[f] * 3 + p;
  const moveMapBack = new Array(18);
  for (let m = 0; m < 18; m++) moveMapBack[moveMapFwd[m]] = m;
  const relabel = {};
  for (let f = 0; f < 6; f++) relabel[FACES[f]] = FACES[faceMap[f]];
  return { dest, moveMapBack, relabel };
}
// Rotations: identity (UD axis), U->R (RL axis), U->F (FB axis).
const ROTATIONS = [
  rotationFromMatrix([[1, 0, 0], [0, 1, 0], [0, 0, 1]]),
  rotationFromMatrix([[0, -1, 0], [1, 0, 0], [0, 0, 1]]),
  rotationFromMatrix([[1, 0, 0], [0, 0, -1], [0, 1, 0]]),
];
function rotateCubie(c, r) {
  const R = ROTATIONS[r];
  const s = applyDestToString(cubieToFacelets(c), R.dest);
  const relabelled = s.split('').map((ch) => R.relabel[ch]).join('');
  const out = faceletsToCubie(relabelled);
  if (!out) throw new Error('rotation produced an unparseable cube');
  return out;
}

// ---------------------------------------------------------------- coordinates
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const Cnk = [];
for (let n = 0; n <= 12; n++) { Cnk.push([]); for (let k = 0; k <= 4; k++) Cnk[n][k] = (k === 0) ? 1 : (k > n ? 0 : Cnk[n - 1][k - 1] + Cnk[n - 1][k]); }

// twist: co[0..6] base 3. flip: eo[0..10] bits. slice: combination index of
// the 4 slice-edge positions (pieces 8..11) among the 12 slots.
function twistOf(co) { let t = 0; for (let i = 6; i >= 0; i--) t = t * 3 + co[i]; return t; }
function twistToCo(t) { const co = new Array(8).fill(0); let s = 0; for (let i = 0; i < 7; i++) { co[i] = t % 3; t = (t / 3) | 0; s += co[i]; } co[7] = (3 - (s % 3)) % 3; return co; }
function flipOf(eo) { let f = 0; for (let i = 10; i >= 0; i--) f = f * 2 + eo[i]; return f; }
function flipToEo(f) { const eo = new Array(12).fill(0); let s = 0; for (let i = 0; i < 11; i++) { eo[i] = f % 2; f = (f / 2) | 0; s += eo[i]; } eo[11] = s % 2; return eo; }
function sliceOf(ep) { // positions of pieces 8..11, sorted
  const pos = [];
  for (let s = 0; s < 12; s++) if (ep[s] >= 8) pos.push(s);
  return Cnk[pos[0]][1] + Cnk[pos[1]][2] + Cnk[pos[2]][3] + Cnk[pos[3]][4];
}
function sliceToPos(s) {
  const pos = new Array(4);
  let rem = s;
  for (let k = 4; k >= 1; k--) { let n = k - 1; while (Cnk[n + 1][k] <= rem) n++; pos[k - 1] = n; rem -= Cnk[n][k]; }
  return pos;
}
// permutation rank (Lehmer) / unrank for n elements.
function permRank(p) {
  const n = p.length; let r = 0;
  for (let i = 0; i < n; i++) { let c = 0; for (let j = i + 1; j < n; j++) if (p[j] < p[i]) c++; r += c * FACT[n - 1 - i]; }
  return r;
}
function permUnrank(r, n) {
  const avail = []; for (let i = 0; i < n; i++) avail.push(i);
  const p = new Array(n);
  for (let i = 0; i < n; i++) { const f = FACT[n - 1 - i]; const q = (r / f) | 0; r %= f; p[i] = avail.splice(q, 1)[0]; }
  return p;
}
function cornerPermOf(cp) { return permRank(cp); }
function edgePerm8Of(ep) { // edges 0..7 in slots 0..7, in order
  const p = []; for (let s = 0; s < 8; s++) p.push(ep[s]); return permRank(p);
}
function slicePermOf(ep) { // slice edges (8..11) in slots 8..11, in order
  const p = []; for (let s = 8; s < 12; s++) p.push(ep[s] - 8); return permRank(p);
}

// Apply a move (cubie) to a coordinate value. Each returns the new value.
function twistMove(t, m) {
  const co = twistToCo(t); const M = MOVES[m];
  const nc = new Array(8);
  for (let to = 0; to < 8; to++) nc[to] = (co[M.cp[to]] + M.co[to]) % 3;
  return twistOf(nc);
}
function flipMove(f, m) {
  const eo = flipToEo(f); const M = MOVES[m];
  const ne = new Array(12);
  for (let to = 0; to < 12; to++) ne[to] = (eo[M.ep[to]] + M.eo[to]) % 2;
  return flipOf(ne);
}
function sliceMove(s, m) {
  const pos = sliceToPos(s); const inSlice = new Array(12).fill(false);
  for (const p of pos) inSlice[p] = true;
  const M = MOVES[m]; const npos = [];
  for (let to = 0; to < 12; to++) if (inSlice[M.ep[to]]) npos.push(to);
  return Cnk[npos[0]][1] + Cnk[npos[1]][2] + Cnk[npos[2]][3] + Cnk[npos[3]][4];
}
function cornerPermMove(cpIdx, m) {
  const cp = permUnrank(cpIdx, 8); const M = MOVES[m];
  const nc = new Array(8);
  for (let to = 0; to < 8; to++) nc[to] = cp[M.cp[to]];
  return permRank(nc);
}
function edgePerm8Move(epIdx, m) {
  const ep = permUnrank(epIdx, 8); const M = MOVES[m];
  const ne = new Array(8);
  for (let to = 0; to < 8; to++) ne[to] = ep[M.ep[to]];
  return permRank(ne);
}
function slicePermMove(spIdx, m) {
  const sp = permUnrank(spIdx, 4); const M = MOVES[m];
  const ns = new Array(4);
  for (let to = 0; to < 4; to++) ns[to] = sp[M.ep[to + 8] - 8];
  return permRank(ns);
}

// Phase-2 moves: U,U2,U',D,D2,D',R2,L2,F2,B2.
const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];

// Build all move tables + pruning tables. Returns tables object.
function buildTables() {
  const t = {};
  t.twistMove = new Uint16Array(2187 * 18);
  t.flipMove = new Uint16Array(2048 * 18);
  t.sliceMove = new Uint16Array(495 * 18);
  for (let i = 0; i < 2187; i++) for (let m = 0; m < 18; m++) t.twistMove[i * 18 + m] = twistMove(i, m);
  for (let i = 0; i < 2048; i++) for (let m = 0; m < 18; m++) t.flipMove[i * 18 + m] = flipMove(i, m);
  for (let i = 0; i < 495; i++) for (let m = 0; m < 18; m++) t.sliceMove[i * 18 + m] = sliceMove(i, m);
  t.cpMove = new Uint16Array(40320 * 10);
  t.epMove = new Uint16Array(40320 * 10);
  t.spMove = new Uint8Array(24 * 10);
  for (let i = 0; i < 40320; i++) for (let j = 0; j < 10; j++) {
    t.cpMove[i * 10 + j] = cornerPermMove(i, P2_MOVES[j]);
    t.epMove[i * 10 + j] = edgePerm8Move(i, P2_MOVES[j]);
  }
  for (let i = 0; i < 24; i++) for (let j = 0; j < 10; j++) t.spMove[i * 10 + j] = slicePermMove(i, P2_MOVES[j]);
  // Pruning tables by BFS from the SOLVED coordinate. Note the solved slice
  // coordinate is 494 (positions 8,9,10,11), not 0 — BFS must start there.
  const SL_SOLVED = 494;
  t.twistSlicePrun = bfsPrun(2187, 495, t.twistMove, t.sliceMove, 18, SL_SOLVED);
  t.flipSlicePrun = bfsPrun(2048, 495, t.flipMove, t.sliceMove, 18, SL_SOLVED);
  t.twistFlipPrun = bfsPrun(2187, 2048, t.twistMove, t.flipMove, 18, 0);
  t.cpSlicePrun = bfsPrun(40320, 24, t.cpMove, t.spMove, 10, 0);
  t.epSlicePrun = bfsPrun(40320, 24, t.epMove, t.spMove, 10, 0);
  return t;
}

// BFS pruning table over coordinate pairs (a,b): index a*N2+b. moveTab1/2 are
// flat [N*nmoves] tables; nmoves moves are used. Distances are from `start`
// (the solved coordinate pair).
function bfsPrun(N1, N2, tab1, tab2, nmoves, start) {
  const N = N1 * N2;
  const prun = new Int8Array(N).fill(-1);
  const q = new Int32Array(N);
  let qh = 0, qt = 0;
  prun[start] = 0; q[qt++] = start;
  while (qh < qt) {
    const cur = q[qh++];
    const d = prun[cur] + 1;
    const a = (cur / N2) | 0, b = cur % N2;
    const base1 = a * nmoves, base2 = b * nmoves;
    for (let m = 0; m < nmoves; m++) {
      const ni = tab1[base1 + m] * N2 + tab2[base2 + m];
      if (prun[ni] < 0) { prun[ni] = d; q[qt++] = ni; }
    }
  }
  return prun;
}

// ---------------------------------------------------------------- searches
// Opposite-face pairs (faces that commute): U/D, R/L, F/B.
const OPP = [3, 4, 5, 0, 1, 2];
// skipMove(lastFace, face): same face, or the opposite face when the last
// face is the lower-numbered of the commuting pair (canonical order).
function skipMove(lastFace, face) {
  if (lastFace < 0) return false;
  if (face === lastFace) return true;
  if (OPP[lastFace] === face && lastFace < face) return true;
  return false;
}

// Phase-1 IDA*: collect up to maxSols solutions of EXACT length depth from
// state (tw, fl, sl). Returns {sols, status} where status is 'capped',
// 'exhausted' or 'budget'. counter {nodes} is charged; stops at nodeLimit.
function phase1Search(T, tw0, fl0, sl0, depth, maxSols, nodeLimit, counter) {
  const sols = [];
  const path = new Array(depth);
  let status = 'exhausted';
  // Candidate scratch, indexed by recursion depth (a child call must not
  // overwrite its parent's candidate list).
  const candH = new Int8Array(18 * 32);
  const candM = new Int8Array(18 * 32);
  function hOf(tw, fl, sl) {
    const a = T.twistSlicePrun[tw * 495 + sl];
    const b = T.flipSlicePrun[fl * 495 + sl];
    const c = T.twistFlipPrun[tw * 2048 + fl];
    return a > b ? (a > c ? a : c) : (b > c ? b : c);
  }
  function dfs(tw, fl, sl, d, lastFace) {
    if (counter.nodes >= nodeLimit) { status = 'budget'; return true; }
    counter.nodes++;
    const h = hOf(tw, fl, sl);
    if (d + h > depth) return false;
    if (d === depth) {
      if (h === 0) {
        sols.push(path.slice(0, depth));
        if (sols.length >= maxSols) { status = 'capped'; return true; }
      }
      return false;
    }
    // Candidates ordered by resulting heuristic (ascending).
    const base = d * 18;
    let n = 0;
    for (let m = 0; m < 18; m++) {
      const f = (m / 3) | 0;
      if (skipMove(lastFace, f)) continue;
      const ntw = T.twistMove[tw * 18 + m];
      const nfl = T.flipMove[fl * 18 + m];
      const nsl = T.sliceMove[sl * 18 + m];
      candH[base + n] = hOf(ntw, nfl, nsl);
      candM[base + n] = m;
      n++;
    }
    // insertion sort by candH (n <= 18)
    for (let i = 1; i < n; i++) {
      const hv = candH[base + i], mv = candM[base + i];
      let j = i - 1;
      while (j >= 0 && candH[base + j] > hv) { candH[base + j + 1] = candH[base + j]; candM[base + j + 1] = candM[base + j]; j--; }
      candH[base + j + 1] = hv; candM[base + j + 1] = mv;
    }
    for (let i = 0; i < n; i++) {
      const m = candM[base + i];
      if (candH[base + i] + d + 1 > depth) continue; // same as the h check in child
      const f = (m / 3) | 0;
      path[d] = m;
      const stop = dfs(T.twistMove[tw * 18 + m], T.flipMove[fl * 18 + m], T.sliceMove[sl * 18 + m], d + 1, f);
      if (stop) return true;
    }
    return false;
  }
  dfs(tw0, fl0, sl0, 0, -1);
  return { sols, status };
}

// Phase-2 optimal IDA* from a G1 cubie. Returns {moves} (shortest within
// maxDepth), null (proven none within maxDepth) or 'budget'.
function phase2Search(T, g1, maxDepth, nodeLimit, counter) {
  const cp0 = cornerPermOf(g1.cp);
  const ep0 = edgePerm8Of(g1.ep);
  const sp0 = slicePermOf(g1.ep);
  if (cp0 === 0 && ep0 === 0 && sp0 === 0) return { moves: [] };
  const lb = Math.max(T.cpSlicePrun[cp0 * 24 + sp0], T.epSlicePrun[ep0 * 24 + sp0]);
  // Candidate scratch, indexed by recursion depth (see phase1Search).
  const candH = new Int8Array(10 * 32);
  const candJ = new Int8Array(10 * 32);
  function hOf(cp, ep, sp) {
    const a = T.cpSlicePrun[cp * 24 + sp];
    const b = T.epSlicePrun[ep * 24 + sp];
    return a > b ? a : b;
  }
  function dfs(cp, ep, sp, d, lastFace, limit) {
    if (counter.nodes >= nodeLimit) return 'budget';
    counter.nodes++;
    const h = hOf(cp, ep, sp);
    if (d + h > limit) return null;
    if (d === limit) return h === 0 ? [] : null;
    const base = d * 10;
    let n = 0;
    for (let j = 0; j < 10; j++) {
      const m = P2_MOVES[j];
      const f = (m / 3) | 0;
      if (skipMove(lastFace, f)) continue;
      const ncp = T.cpMove[cp * 10 + j];
      const nep = T.epMove[ep * 10 + j];
      const nsp = T.spMove[sp * 10 + j];
      candH[base + n] = hOf(ncp, nep, nsp);
      candJ[base + n] = j;
      n++;
    }
    for (let i = 1; i < n; i++) {
      const hv = candH[base + i], jv = candJ[base + i];
      let k = i - 1;
      while (k >= 0 && candH[base + k] > hv) { candH[base + k + 1] = candH[base + k]; candJ[base + k + 1] = candJ[base + k]; k--; }
      candH[base + k + 1] = hv; candJ[base + k + 1] = jv;
    }
    for (let i = 0; i < n; i++) {
      if (candH[base + i] + d + 1 > limit) continue;
      const j = candJ[base + i];
      const m = P2_MOVES[j];
      const f = (m / 3) | 0;
      const r = dfs(T.cpMove[cp * 10 + j], T.epMove[ep * 10 + j], T.spMove[sp * 10 + j], d + 1, f, limit);
      if (r === 'budget') return 'budget';
      if (r !== null) return [m, ...r];
    }
    return null;
  }
  for (let lim = lb; lim <= maxDepth; lim++) {
    const r = dfs(cp0, ep0, sp0, 0, -1, lim);
    if (r === 'budget') return 'budget';
    if (r !== null) return { moves: r };
  }
  return null;
}

// Solve one variant cube (already rotated/inverted). Returns best {moves, len}
// found within nodeLimit, or null. Phase A: find an initial solution fast
// (few phase-1 tails per depth, phase-2 with a generous per-attempt cap).
// boundLen is the best total known from elsewhere: only strictly better
// totals are kept, and it prunes the search.
function solveVariant(T, cube, nodeLimit, counter, d1Min, d1Max, maxSols, boundLen, p2Cap) {
  const tw0 = twistOf(cube.co), fl0 = flipOf(cube.eo), sl0 = sliceOf(cube.ep);
  const lb1 = Math.max(
    T.twistSlicePrun[tw0 * 495 + sl0],
    T.flipSlicePrun[fl0 * 495 + sl0],
    T.twistFlipPrun[tw0 * 2048 + fl0]);
  let best = null;
  let bound = boundLen ?? Infinity;
  for (let d1 = Math.max(lb1, d1Min); d1 <= d1Max; d1++) {
    if (d1 >= bound) break; // even d2=0 cannot improve
    if (counter.nodes >= nodeLimit) break;
    const r1 = phase1Search(T, tw0, fl0, sl0, d1, maxSols, nodeLimit, counter);
    for (const p1 of r1.sols) {
      const g1 = applyMoves(cube, p1);
      if (isSolved(g1)) {
        if (d1 < bound) { best = { moves: p1.slice(), len: d1 }; bound = d1; }
        continue;
      }
      if (d1 + 1 >= bound) continue;
      const lim = Math.min(bound - d1 - 1, 18);
      const r2 = phase2Search(T, g1, lim, Math.min(nodeLimit, counter.nodes + p2Cap), counter);
      if (r2 === 'budget') continue; // this tail is too expensive; try the next
      if (r2) {
        const total = d1 + r2.moves.length;
        if (total < bound) { best = { moves: p1.concat(r2.moves), len: total }; bound = total; }
      }
    }
    if (r1.status === 'budget') break;
  }
  return { best, bound, lb1 };
}

// Phase B (improvement): enumerate MANY phase-1 tails per depth, sort them
// by their phase-2 lower bound, and finish the most promising ones with an
// optimal phase-2 limited to (bound - d1 - 1). Each attempt is capped at
// p2Cap nodes. `state` is the {best, bound, lb1} returned by solveVariant.
function improveVariant(T, cube, nodeLimit, counter, state, d1MaxB, maxSolsB, p2Cap) {
  const tw0 = twistOf(cube.co), fl0 = flipOf(cube.eo), sl0 = sliceOf(cube.ep);
  let best = state.best;
  let bound = state.bound;
  for (let d1 = state.lb1; d1 <= d1MaxB; d1++) {
    if (d1 >= bound) continue;
    if (counter.nodes >= nodeLimit) break;
    const r1 = phase1Search(T, tw0, fl0, sl0, d1, maxSolsB, nodeLimit, counter);
    if (r1.status === 'budget') break;
    const cands = [];
    for (const p1 of r1.sols) {
      const g1 = applyMoves(cube, p1);
      if (isSolved(g1)) {
        if (d1 < bound) { best = { moves: p1.slice(), len: d1 }; bound = d1; }
        continue;
      }
      const sp = slicePermOf(g1.ep);
      const h2 = Math.max(T.cpSlicePrun[cornerPermOf(g1.cp) * 24 + sp], T.epSlicePrun[edgePerm8Of(g1.ep) * 24 + sp]);
      cands.push({ p1, g1, h2 });
    }
    cands.sort((a, b) => a.h2 - b.h2);
    for (const c of cands) {
      const lim = Math.min(bound - d1 - 1, 18);
      if (c.h2 > lim) break; // sorted by h2: the rest cannot qualify either
      if (counter.nodes >= nodeLimit) break;
      const r2 = phase2Search(T, c.g1, lim, Math.min(nodeLimit, counter.nodes + p2Cap), counter);
      if (r2 === 'budget') continue;
      if (r2) {
        const total = d1 + r2.moves.length;
        if (total < bound) { best = { moves: c.p1.concat(r2.moves), len: total }; bound = total; }
      }
    }
  }
  return { best, bound };
}

// Solve one cube in all 6 variants. counter is the shared node counter for
// this cube; nodeLimit is its cap. Returns {moves, len} (moves in the
// ORIGINAL frame, verified) or null.
function solveCube(T, cube, nodeLimit, counter, opts) {
  let best = null;
  const bound = () => (best ? best.len : Infinity);
  const variantState = []; // {r, inv, cube2, state}
  const translate = (r, inv, moves) => {
    let m = moves;
    if (inv) m = m.slice().reverse().map(invertMove);
    return m.map((x) => ROTATIONS[r].moveMapBack[x]);
  };
  // Round 1: phase A on all variants, shallow and cheap.
  outer:
  for (let r = 0; r < 3; r++) for (const inv of [false, true]) {
    if (counter.nodes >= nodeLimit) break outer;
    let c2 = rotateCubie(cube, r);
    if (inv) c2 = invertCubie(c2);
    const st = solveVariant(T, c2, nodeLimit, counter, 0, opts.d1Max1, opts.maxSols1, bound(), opts.p2CapA);
    variantState.push({ r, inv, cube2: c2, state: st });
    if (st.best) {
      const moves = translate(r, inv, st.best.moves);
      if (isSolved(applyMoves(cube, moves)) && (!best || moves.length < best.len)) best = { moves, len: moves.length };
    }
  }
  // Round 2: phase B on ALL variants (a variant with a mediocre phase-A
  // result can still hide the best phase-B tail), while budget remains.
  for (let k = 0; k < variantState.length; k++) {
    const v = variantState[k];
    if (counter.nodes >= nodeLimit) break;
    // Reuse the round-1 phase-A state: re-running solveVariant here would
    // redo the same search with only a tighter bound (a subset of the work
    // already done). Clamp its bound to the current global best.
    const st3 = improveVariant(T, v.cube2, nodeLimit, counter, { best: v.state.best, bound: Math.min(v.state.bound, bound()), lb1: v.state.lb1 }, opts.d1MaxB, opts.maxSolsB, opts.p2CapB);
    const b = st3.best;
    if (process.env.SOLVER_DEBUG) console.error('  variant r=' + v.r + ' inv=' + v.inv + ' best=' + (b ? b.len : '-'));  
    if (b) {
      const moves = translate(v.r, v.inv, b.moves);
      if (isSolved(applyMoves(cube, moves)) && (!best || moves.length < best.len)) best = { moves, len: moves.length };
    }
  }
  return best;
}

// ---------------------------------------------------------------- driver
const INPUT_DIR = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUTPUT_DIR = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
// Total node budget for the whole run (all 10 cubes + all variants), tuned so
// a local run takes ~36 s (sandbox limit is 60 s wall clock).
const TOTAL_NODES = Number(process.env.SOLVER_TOTAL_NODES ?? 36_000_000);
const RESERVE_PER_CUBE = Number(process.env.SOLVER_RESERVE ?? 1_000_000);
// Fair-share cap per cube: early cubes may not gorge the whole budget, so
// late cubes still get a real phase-B pass.
const FAIR_CAP = Number(process.env.SOLVER_FAIR_CAP ?? 3_600_000);
const OPTS = {
  d1Max1: Number(process.env.SOLVER_D1MAX1 ?? 12),
  maxSols1: Number(process.env.SOLVER_MAXSOLS1 ?? 5),
  p2CapA: Number(process.env.SOLVER_P2CAPA ?? 1_000_000),
  d1MaxB: Number(process.env.SOLVER_D1MAXB ?? 13),
  maxSolsB: Number(process.env.SOLVER_MAXSOLSB ?? 30000),
  p2CapB: Number(process.env.SOLVER_P2CAPB ?? 200_000),
};

function main() {
  const T = buildTables();
  const ids = readdirSync(INPUT_DIR).sort();
  const counter = { nodes: 0 };
  let remaining = TOTAL_NODES;
  const results = [];
  for (let i = 0; i < ids.length; i++) {
    const id = ids[i];
    const text = readFileSync(INPUT_DIR + '/' + id + '/cube.txt', 'utf8').trim();
    const cube = faceletsToCubie(text);
    if (!cube) throw new Error('cannot parse cube ' + id);
    const cubesLeft = ids.length - i;
    let allowance = remaining - RESERVE_PER_CUBE * (cubesLeft - 1);
    if (allowance > FAIR_CAP) allowance = FAIR_CAP;
    if (allowance < RESERVE_PER_CUBE) allowance = remaining;
    if (allowance < 0) allowance = 0;
    const limit = counter.nodes + allowance;
    const best = solveCube(T, cube, limit, counter, OPTS);
    remaining = TOTAL_NODES - counter.nodes;
    const moves = best ? best.moves : [];
    const outDir = OUTPUT_DIR + '/' + id;
    mkdirSync(outDir, { recursive: true });
    writeFileSync(outDir + '/solution.txt', moves.map((m) => MOVE_NAME[m]).join(' ') + '\n');
    results.push({ id, len: moves.length, nodes: counter.nodes });
    console.error(id + ' len=' + moves.length + ' nodes=' + counter.nodes);
  }
  console.error('total nodes=' + counter.nodes + ' results=' + JSON.stringify(results.map((r) => r.len)));
}

const isMainEntry = process.argv[1] && ('file://' + process.argv[1]) === import.meta.url;
if (isMainEntry) main();
