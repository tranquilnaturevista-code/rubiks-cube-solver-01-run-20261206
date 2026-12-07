// Rubik's Cube solver for make.fun rubiks-cube-solver-01-run-20261206.
//
// My own implementation of Herbert Kociemba's two-phase algorithm:
// phase 1 drives the cube into the subgroup <U, D, R2, F2, L2, B2>, phase 2
// finishes inside it, both as iterative deepening guided by pruning tables
// built at startup. Unlike the house baseline, which stops at its first
// solution of at most 22 moves, this solver keeps improving until a fixed,
// deterministic node budget is spent, and it searches several views of each
// cube (forward, inverse, and the two other subgroup axes obtained by
// conjugating with a whole-cube rotation), keeping the shortest solution.
//
// Determinism and safety: paths are hardcoded (/input, /output), the budget
// is a global node count shared by all ten cubes (never the clock, never the
// environment), there are no retries, and every candidate solution is
// verified by replaying it on the original cube before it is accepted. A
// first quick pass finds a valid fallback solution for every cube and writes
// it out before the improvement pass spends the rest of the budget.

import { existsSync, mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// Global deterministic work budget for the whole set of ten cubes, in search
// nodes (one node = one visited search state, phase 1 or phase 2). Table
// building is fixed work on top of this. Calibrated locally so the whole run
// stays well inside the 60-second harness wall (see README).
const TOTAL_NODES = 50000000;
// Per-cube cap for the first fallback pass (forward view only).
const FALLBACK_NODES = 250000;

// ------------------------------------------------------------------ cubies
// Faces U R F D L B = 0..5. Corners URF UFL ULB UBR DFR DLF DBL DRB = 0..7.
// Edges UR UF UL UB DR DF DL DB FR FL BL BR = 0..11.
// A clockwise quarter turn of a face, as {cp, co, ep, eo}: the cubie now at
// position `to` came from position cp[to] / ep[to], orientation += co/eo.
const TURNS = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // U
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // R
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] }, // F
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // D
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // L
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] }, // B
];
const FACES = 'URFDLB';
// Move m = face * 3 + power, power 0 = quarter, 1 = half, 2 = counter-quarter.
const moveName = (m: number): string => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];
const invMove = (m: number): number => m - (m % 3) + (m % 3 === 1 ? 1 : m % 3 === 0 ? 2 : 0);

type Cube = { cp: number[]; co: number[]; ep: number[]; eo: number[] };
function solvedCube(): Cube {
  return { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
}
function cloneCube(c: Cube): Cube {
  return { cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() };
}
function applyMove(c: Cube, m: number): void {
  const t = TURNS[(m / 3) | 0];
  for (let k = 0, times = (m % 3) + 1; k < times; k++) {
    const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
    for (let to = 0; to < 8; to++) { const f = t.cp[to]; cp[to] = c.cp[f]; co[to] = (c.co[f] + t.co[to]) % 3; }
    for (let to = 0; to < 12; to++) { const f = t.ep[to]; ep[to] = c.ep[f]; eo[to] = (c.eo[f] + t.eo[to]) % 2; }
    c.cp = cp; c.co = co; c.ep = ep; c.eo = eo;
  }
}
function isSolved(c: Cube): boolean {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}
function invertCube(c: Cube): Cube {
  const inv = solvedCube();
  for (let i = 0; i < 8; i++) { inv.cp[c.cp[i]] = i; inv.co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { inv.ep[c.ep[i]] = i; inv.eo[c.ep[i]] = c.eo[i]; }
  return inv;
}
const invertMoves = (moves: number[]): number[] => moves.slice().reverse().map(invMove);

// ---------------------------------------------------------------- facelets
// Kociemba order: faces U R F D L B, nine facelets each, row by row as seen
// from outside. Corner/edge facelet triples/pairs in cubie order above.
const fi = (face: string, n: number): number => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FL = [
  [fi('U', 9), fi('R', 1), fi('F', 3)], [fi('U', 7), fi('F', 1), fi('L', 3)],
  [fi('U', 1), fi('L', 1), fi('B', 3)], [fi('U', 3), fi('B', 1), fi('R', 3)],
  [fi('D', 3), fi('F', 9), fi('R', 7)], [fi('D', 1), fi('L', 9), fi('F', 7)],
  [fi('D', 7), fi('B', 9), fi('L', 7)], [fi('D', 9), fi('R', 9), fi('B', 7)],
];
const EDGE_FL = [
  [fi('U', 6), fi('R', 2)], [fi('U', 8), fi('F', 2)], [fi('U', 4), fi('L', 2)], [fi('U', 2), fi('B', 2)],
  [fi('D', 6), fi('R', 8)], [fi('D', 2), fi('F', 8)], [fi('D', 4), fi('L', 8)], [fi('D', 8), fi('B', 8)],
  [fi('F', 6), fi('R', 4)], [fi('F', 4), fi('L', 6)], [fi('B', 6), fi('L', 4)], [fi('B', 4), fi('R', 6)],
];
const CORNER_COL = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COL = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

function cubeToFacelets(c: Cube): string {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) for (let n = 0; n < 3; n++) out[CORNER_FL[i][(n + c.co[i]) % 3]] = CORNER_COL[c.cp[i]][n];
  for (let i = 0; i < 12; i++) for (let n = 0; n < 2; n++) out[EDGE_FL[i][(n + c.eo[i]) % 2]] = EDGE_COL[c.ep[i]][n];
  return out.join('');
}
function cubeFromFacelets(s: string): Cube | null {
  if (!/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = solvedCube();
  const seenC = new Set<number>(), seenE = new Set<number>();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FL[i][ori]] !== 'U' && s[CORNER_FL[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const a = s[CORNER_FL[i][ori]], b = s[CORNER_FL[i][(ori + 1) % 3]], d = s[CORNER_FL[i][(ori + 2) % 3]];
    const j = CORNER_COL.findIndex((cc) => cc[0] === a && cc[1] === b && cc[2] === d);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j); c.cp[i] = j; c.co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FL[i][0]], b = s[EDGE_FL[i][1]];
    let j = EDGE_COL.findIndex((ec) => ec[0] === a && ec[1] === b), o = 0;
    if (j < 0) { j = EDGE_COL.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j); c.ep[i] = j; c.eo[i] = o;
  }
  return cubeToFacelets(c) === s ? c : null;
}

// ------------------------------------------------- rotation-conjugated views
// Rotating the whole cube and renaming colours so the centres are restored
// conjugates the scramble: solving the rotated cube with the U/D subgroup
// axis amounts to solving the original with the R/L or F/B axis. Geometry:
// x right, y up, z front; each facelet has a 3-D position and outward normal.
const NORMALS = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
function faceletGeom(): { pos: number[][]; nor: number[][] } {
  const pos: number[][] = [], nor: number[][] = [];
  for (let f = 0; f < 6; f++) for (let r = 0; r < 3; r++) for (let col = 0; col < 3; col++) {
    const a = col - 1, b = 1 - r;
    if (f === 0) pos.push([a, 1, -b]);       // U: back row first
    else if (f === 1) pos.push([1, b, -a]);  // R: front column first
    else if (f === 2) pos.push([a, b, 1]);   // F
    else if (f === 3) pos.push([a, -1, b]);  // D: front row first
    else if (f === 4) pos.push([-1, b, a]);  // L: back column first
    else pos.push([-a, b, -1]);              // B: right column first
    nor.push(NORMALS[f]);
  }
  return { pos, nor };
}
// Rotation matrices (rows) for the three subgroup axes: identity (U/D),
// quarter turn about z (U/D axis becomes R/L), quarter turn about x (F/B).
const ROTATIONS = [
  [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
  [[0, -1, 0], [1, 0, 0], [0, 0, 1]],
  [[1, 0, 0], [0, 0, -1], [0, 1, 0]],
];
type View = { perm: number[]; rename: string[]; faceBack: number[] };
function buildView(rot: number[][]): View {
  const apply = (v: number[]): number[] => rot.map((row) => row[0] * v[0] + row[1] * v[1] + row[2] * v[2]);
  const { pos, nor } = faceletGeom();
  const key = (p: number[], n: number[]): string => p.join(',') + '|' + n.join(',');
  const index = new Map<string, number>();
  for (let i = 0; i < 54; i++) index.set(key(pos[i], nor[i]), i);
  const perm = new Array(54);
  for (let i = 0; i < 54; i++) perm[i] = index.get(key(apply(pos[i]), apply(nor[i]))) as number;
  // Colour of face f is renamed to the face its normal rotates to; a solution
  // move on face g of the rotated cube is the original face mapping to g.
  const rename: string[] = [], faceBack = new Array(6);
  for (let f = 0; f < 6; f++) {
    const n = apply(NORMALS[f]);
    const g = NORMALS.findIndex((m) => m[0] === n[0] && m[1] === n[1] && m[2] === n[2]);
    rename[f] = FACES[g];
    faceBack[g] = f;
  }
  return { perm, rename, faceBack };
}
const VIEWS = ROTATIONS.map(buildView);
function rotateFacelets(s: string, view: View): string {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[view.perm[i]] = view.rename[FACES.indexOf(s[i])];
  return out.join('');
}

// ------------------------------------------------------------- combinatorics
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
function cnk(n: number, k: number): number {
  if (k < 0 || k > n) return 0;
  if (k > n - k) k = n - k;
  let s = 1;
  for (let i = 0; i < k; i++) s = (s * (n - i)) / (i + 1);
  return s;
}
function combUnrank(r: number, k: number, n: number): number[] {
  const pos: number[] = [];
  let x = k;
  for (let j = n - 1; j >= 0 && x > 0; j--) {
    const c = cnk(j, x);
    if (r >= c) { pos.push(j); r -= c; x--; }
  }
  return pos.reverse();
}
function permUnrank(r: number, items: number[]): number[] {
  const rem = items.slice(), out: number[] = [];
  for (let len = items.length; len > 0; len--) {
    const idx = (r / FACT[len - 1]) | 0;
    r -= idx * FACT[len - 1];
    out.push(rem.splice(idx, 1)[0]);
  }
  return out;
}

// -------------------------------------------------------------- coordinates
// A permutation coordinate tracks cubies `items` among the first n positions:
// value = combinationRank * k! + permutationRank. With fromEnd, positions are
// counted from the far end, so 0 means the tracked cubies sit in the last k
// positions (the slice edges FR FL BL BR in the slice).
type Desc = { items: number[]; n: number; corner: boolean; fromEnd: boolean; set: Set<number>; mask: number; base: number };
const mkDesc = (items: number[], n: number, corner: boolean, fromEnd = false): Desc =>
  ({ items, n, corner, fromEnd, set: new Set(items), mask: items.reduce((s, v) => s | (1 << v), 0), base: items[0] });
const DESC = {
  slice: mkDesc([8, 9, 10, 11], 12, false, true), // 11880
  corner: mkDesc([0, 1, 2, 3, 4, 5], 8, true),    // 20160
  edge: mkDesc([0, 1, 2, 3, 4, 5], 8, false),     // 20160
  edgeA: mkDesc([0, 1, 2], 12, false),            // 1320
  edgeB: mkDesc([3, 4, 5], 12, false),            // 1320
};
const CNK: number[][] = Array.from({ length: 13 }, (_, n) => Array.from({ length: 13 }, (_, k) => cnk(n, k)));
function permGet(c: Cube, d: Desc): number {
  // Tracked cubies are a contiguous id range in every descriptor used here,
  // so membership is a bitmask test and the permutation rank is Lehmer code
  // via popcounts; this runs ~1M times while building move tables.
  const arr = d.corner ? c.cp : c.ep;
  const k = d.items.length;
  let a = 0, found = 0, rank = 0, used = 0;
  for (let p = 0; p < d.n; p++) {
    const id = arr[p];
    if (id < 0 || !(d.mask & (1 << id))) continue;
    a += d.fromEnd ? 0 : CNK[p][found + 1];
    if (d.fromEnd) a += CNK[d.n - 1 - p][k - found];
    const norm = id - d.base;
    let smaller = norm;
    for (let u = used & ((1 << norm) - 1); u; u &= u - 1) smaller--;
    rank = rank * (k - found) + smaller;
    used |= 1 << norm;
    found++;
  }
  return a * FACT[k] + rank;
}
function permSet(c: Cube, d: Desc, value: number): Cube {
  const k = d.items.length, f = FACT[k];
  const a = (value / f) | 0;
  let pos = combUnrank(a, k, d.n);
  if (d.fromEnd) pos = pos.map((p) => d.n - 1 - p).sort((x, y) => x - y);
  const ids = permUnrank(value % f, d.items);
  const arr = d.corner ? c.cp : c.ep;
  const total = d.corner ? 8 : 12;
  const rest: number[] = [];
  for (let v = 0; v < total; v++) if (!d.set.has(v)) rest.push(v);
  for (let p = 0; p < d.n; p++) arr[p] = -1;
  for (let j = 0; j < k; j++) arr[pos[j]] = ids[j];
  let ri = 0;
  for (let p = 0; p < total; p++) if (p >= d.n || arr[p] === -1) arr[p] = rest[ri++];
  if (d.corner) c.co.fill(0); else c.eo.fill(0);
  return c;
}
function twistGet(c: Cube): number { let v = 0; for (let i = 0; i < 7; i++) v = 3 * v + c.co[i]; return v; } // 2187
function twistSet(c: Cube, v: number): Cube {
  let s = 0;
  for (let i = 6; i >= 0; i--) { c.co[i] = v % 3; s += c.co[i]; v = (v / 3) | 0; }
  c.co[7] = (3 - (s % 3)) % 3;
  return c;
}
function flipGet(c: Cube): number { let v = 0; for (let i = 0; i < 11; i++) v = 2 * v + c.eo[i]; return v; } // 2048
function flipSet(c: Cube, v: number): Cube {
  let s = 0;
  for (let i = 10; i >= 0; i--) { c.eo[i] = v % 2; s += c.eo[i]; v = (v / 2) | 0; }
  c.eo[11] = (2 - (s % 2)) % 2;
  return c;
}
function cornerParity(c: Cube): number {
  let s = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (c.cp[j] > c.cp[i]) s++;
  return s % 2;
}

// ------------------------------------------------------------------- tables
const N_TWIST = 2187, N_FLIP = 2048, N_SLICE = 11880, N_SLICE_COMB = 495;
const N_CORNER = 20160, N_EDGE = 20160, N_EDGE3 = 1320;
// Phase-2 moves: U U2 U' R2 F2 D D2 D' L2 B2.
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const ALL_MOVES = Array.from({ length: 18 }, (_, m) => m);
// After a move on face `last` (6 = none yet) the next move may not repeat
// that face, and the opposite face may only follow in canonical order
// (U before D, R before L, F before B) because opposite turns commute.
function nextMoves(allowed: number[]): Int8Array[] {
  const out: Int8Array[] = [];
  for (let last = 0; last <= 6; last++) {
    out.push(Int8Array.from(allowed.filter((m) => {
      const face = (m / 3) | 0;
      return last === 6 || (face !== last && face !== last - 3);
    })));
  }
  return out;
}
const NEXT1 = nextMoves(ALL_MOVES);
const NEXT2 = nextMoves(MOVES2);
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;
// Quarter turns flip corner parity, half turns keep it.
const PARITY_FLIP = Uint8Array.from({ length: 18 }, (_, m) => (m % 3 === 1 ? 0 : 1));

// table[i * 18 + m] = coordinate after move m, built from a representative
// cube (the inverse move restores it, so the build allocates nothing hot).
function buildMoveTable(size: number, get: (c: Cube) => number, set: (c: Cube, v: number) => Cube): Int32Array {
  const tab = new Int32Array(size * 18);
  const c = solvedCube();
  const tmp = solvedCube();
  const turn = (m: number): void => {
    const t = TURNS[(m / 3) | 0];
    for (let k = 0, times = (m % 3) + 1; k < times; k++) {
      for (let i = 0; i < 8; i++) { tmp.cp[i] = c.cp[i]; tmp.co[i] = c.co[i]; }
      for (let i = 0; i < 12; i++) { tmp.ep[i] = c.ep[i]; tmp.eo[i] = c.eo[i]; }
      for (let to = 0; to < 8; to++) { const f = t.cp[to]; c.cp[to] = tmp.cp[f]; c.co[to] = (tmp.co[f] + t.co[to]) % 3; }
      for (let to = 0; to < 12; to++) { const f = t.ep[to]; c.ep[to] = tmp.ep[f]; c.eo[to] = (tmp.eo[f] + t.eo[to]) % 2; }
    }
  };
  for (let i = 0; i < size; i++) {
    set(c, i);
    for (let m = 0; m < 18; m++) {
      turn(m);
      tab[i * 18 + m] = get(c);
      turn(invMove(m));
    }
  }
  return tab;
}
// Breadth-first distances from (0, 0) for a pair coordinate a * nB + b whose
// parts move by moveA / moveB under all 18 moves.
function buildPruningPair(nA: number, nB: number, moveA: Int32Array, moveB: Int32Array): Uint8Array {
  const size = nA * nB;
  const tab = new Uint8Array(size).fill(255);
  const queue = new Int32Array(size);
  tab[0] = 0;
  let head = 0, tail = 1;
  queue[0] = 0;
  while (head < tail) {
    const i = queue[head++], d = tab[i] + 1;
    const aBase = ((i / nB) | 0) * 18, bBase = (i % nB) * 18;
    for (let m = 0; m < 18; m++) {
      const j = moveA[aBase + m] * nB + moveB[bBase + m];
      if (tab[j] === 255) { tab[j] = d; queue[tail++] = j; }
    }
  }
  if (tail !== size) throw new Error('pruning table incomplete');
  return tab;
}
// Breadth-first distances from (0, 0, 0) for (coord * 24 + slice) * 2 + parity
// under the phase-2 moves; slice is a slice permutation (0..23).
function buildPruningParity(nCoord: number, coordMove: Int32Array, sliceMove: Int32Array): Uint8Array {
  const size = nCoord * 48;
  const tab = new Uint8Array(size).fill(255);
  const queue = new Int32Array(size);
  tab[0] = 0;
  let head = 0, tail = 1;
  queue[0] = 0;
  while (head < tail) {
    const i = queue[head++], d = tab[i] + 1;
    const parity = i % 2, slice = ((i / 2) | 0) % 24;
    const cBase = ((i / 48) | 0) * 18, sBase = slice * 18;
    for (const m of MOVES2) {
      const j = (coordMove[cBase + m] * 24 + sliceMove[sBase + m]) * 2 + (parity ^ PARITY_FLIP[m]);
      if (tab[j] === 255) { tab[j] = d; queue[tail++] = j; }
    }
  }
  if (tail !== size) throw new Error('pruning table incomplete');
  return tab;
}

type Tables = {
  twistMove: Int32Array; flipMove: Int32Array; sliceMove: Int32Array;
  cornerMove: Int32Array; edgeMove: Int32Array; edgeAMove: Int32Array;
  edgeBMove: Int32Array; sliceCombMove: Int32Array; sliceFlip: Uint8Array;
  sliceTwist: Uint8Array; cornerSliceParity: Uint8Array;
  edgeSliceParity: Uint8Array; merge: Int32Array;
};
let T: Tables | null = null;
function initTables(): Tables {
  if (T) return T;
  const twistMove = buildMoveTable(N_TWIST, twistGet, twistSet);
  const flipMove = buildMoveTable(N_FLIP, flipGet, flipSet);
  const sliceMove = buildMoveTable(N_SLICE, (c) => permGet(c, DESC.slice), (c, v) => permSet(c, DESC.slice, v));
  const cornerMove = buildMoveTable(N_CORNER, (c) => permGet(c, DESC.corner), (c, v) => permSet(c, DESC.corner, v));
  const edgeMove = buildMoveTable(N_EDGE, (c) => permGet(c, DESC.edge), (c, v) => permSet(c, DESC.edge, v));
  const edgeAMove = buildMoveTable(N_EDGE3, (c) => permGet(c, DESC.edgeA), (c, v) => permSet(c, DESC.edgeA, v));
  const edgeBMove = buildMoveTable(N_EDGE3, (c) => permGet(c, DESC.edgeB), (c, v) => permSet(c, DESC.edgeB, v));
  // Slice combination (0..494) transitions depend only on the combination.
  const sliceCombMove = new Int32Array(N_SLICE_COMB * 18);
  for (let s = 0; s < N_SLICE_COMB; s++)
    for (let m = 0; m < 18; m++) sliceCombMove[s * 18 + m] = (sliceMove[s * 24 * 18 + m] / 24) | 0;
  const sliceFlip = buildPruningPair(N_FLIP, N_SLICE_COMB, flipMove, sliceCombMove);
  const sliceTwist = buildPruningPair(N_TWIST, N_SLICE_COMB, twistMove, sliceCombMove);
  // Phase 2: slice permutation (0..23) transitions are sliceMove below 24.
  const cornerSliceParity = buildPruningParity(N_CORNER, cornerMove, sliceMove);
  const edgeSliceParity = buildPruningParity(N_EDGE, edgeMove, sliceMove);
  // Merge edgeA (UR UF UL) and edgeB (UB DR DF) placements, each below 336
  // inside phase 2, into the UR..DF coordinate; -1 when they overlap.
  const merge = new Int32Array(336 * 336);
  const scratch = solvedCube();
  const placementsA = Array.from({ length: 336 }, (_, x) => [combUnrank((x / 6) | 0, 3, 12), permUnrank(x % 6, [0, 1, 2])]);
  const placementsB = Array.from({ length: 336 }, (_, y) => [combUnrank((y / 6) | 0, 3, 12), permUnrank(y % 6, [3, 4, 5])]);
  for (let x = 0; x < 336; x++) {
    const [posA, idsA] = placementsA[x];
    for (let y = 0; y < 336; y++) {
      const [posB, idsB] = placementsB[y];
      scratch.ep.fill(-1);
      let bad = false;
      for (let j = 0; j < 3 && !bad; j++) { if (scratch.ep[posA[j]] !== -1) bad = true; else scratch.ep[posA[j]] = idsA[j]; }
      for (let j = 0; j < 3 && !bad; j++) { if (scratch.ep[posB[j]] !== -1) bad = true; else scratch.ep[posB[j]] = idsB[j]; }
      merge[x * 336 + y] = bad ? -1 : permGet(scratch, DESC.edge);
    }
  }
  T = { twistMove, flipMove, sliceMove, cornerMove, edgeMove, edgeAMove, edgeBMove, sliceCombMove, sliceFlip, sliceTwist, cornerSliceParity, edgeSliceParity, merge };
  return T;
}

// ------------------------------------------------------------------- search
// Two-phase IDA*: phase-1 depth grows from its pruning lower bound; at each
// cube in the subgroup, phase 2 is tried at increasing depth, but only while
// the total can beat `bestLen` (the length to improve on, 23 = accept at most
// 22). The search stops when the node budget is spent or a solution of at
// most 14 moves is found (14 is the lowest possible par, so no shorter
// solution can score more). Returns the best moves found (or null) and the
// nodes actually used, so unused budget can roll over to other cubes.
function search(cube: Cube, budget: number, bestLen: number): { moves: number[] | null; nodes: number } {
  const t = initTables();
  const flip0 = flipGet(cube), twist0 = twistGet(cube);
  const sliceFull0 = permGet(cube, DESC.slice), slice0 = (sliceFull0 / 24) | 0;
  const parity0 = cornerParity(cube), corner0 = permGet(cube, DESC.corner);
  const edgeA0 = permGet(cube, DESC.edgeA), edgeB0 = permGet(cube, DESC.edgeB);
  const { sliceFlip, sliceTwist, edgeSliceParity, cornerSliceParity } = t;
  const { flipMove, twistMove, sliceCombMove, edgeMove, cornerMove, sliceMove, edgeAMove, edgeBMove, merge } = t;
  const path = new Int8Array(64);
  let best: number[] | null = null;
  let nodes = 0, stop = false;

  const dist1 = (flip: number, twist: number, slice: number): number => {
    const a = sliceFlip[flip * N_SLICE_COMB + slice];
    const b = sliceTwist[twist * N_SLICE_COMB + slice];
    return a > b ? a : b;
  };
  const dist2 = (edge: number, corner: number, slice2: number, parity: number): number => {
    const a = edgeSliceParity[(edge * 24 + slice2) * 2 + parity];
    const b = cornerSliceParity[(corner * 24 + slice2) * 2 + parity];
    return a > b ? a : b;
  };

  function phase2(depth: number, togo: number, edge: number, corner: number, slice2: number, parity: number, last: number): boolean {
    if (++nodes > budget) { stop = true; return false; }
    if (togo === 0) return dist2(edge, corner, slice2, parity) === 0;
    const next = NEXT2[last];
    const eBase = edge * 18, cBase = corner * 18, sBase = slice2 * 18, lim = togo - 1;
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      const e2 = edgeMove[eBase + m], c2 = cornerMove[cBase + m];
      const s2 = sliceMove[sBase + m], p2 = parity ^ PARITY_FLIP[m];
      if (edgeSliceParity[(e2 * 24 + s2) * 2 + p2] > lim || cornerSliceParity[(c2 * 24 + s2) * 2 + p2] > lim) continue;
      path[depth] = m;
      if (phase2(depth + 1, togo - 1, e2, c2, s2, p2, (m / 3) | 0)) return true;
      if (stop) return false;
    }
    return false;
  }

  function startPhase2(d1: number): void {
    let corner = corner0, slice = sliceFull0, parity = parity0, edgeA = edgeA0, edgeB = edgeB0;
    for (let i = 0; i < d1; i++) {
      const m = path[i];
      corner = cornerMove[corner * 18 + m];
      slice = sliceMove[slice * 18 + m];
      parity ^= PARITY_FLIP[m];
      edgeA = edgeAMove[edgeA * 18 + m];
      edgeB = edgeBMove[edgeB * 18 + m];
    }
    const edge = merge[edgeA * 336 + edgeB];
    if (edge < 0) return;
    const slice2 = slice % 24;
    const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    for (let d2 = dist2(edge, corner, slice2, parity); d1 + d2 < bestLen; d2++) {
      if (phase2(d1, d2, edge, corner, slice2, parity, last)) {
        best = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        if (bestLen <= 14) stop = true;
        return;
      }
      if (stop) return;
    }
  }

  function phase1(depth: number, togo: number, flip: number, twist: number, slice: number, last: number): void {
    if (++nodes > budget) { stop = true; return; }
    if (togo === 0) {
      // In the subgroup, and not ending on a phase-2 move (that move would
      // belong to phase 2; skipping it avoids duplicate decompositions).
      if (dist1(flip, twist, slice) === 0 && (depth === 0 || !IN_MOVES2[path[depth - 1]])) startPhase2(depth);
      return;
    }
    const next = NEXT1[last];
    const fBase = flip * 18, tBase = twist * 18, sBase = slice * 18, lim = togo - 1;
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      const f2 = flipMove[fBase + m], t2 = twistMove[tBase + m], s2 = sliceCombMove[sBase + m];
      if (sliceFlip[f2 * N_SLICE_COMB + s2] > lim || sliceTwist[t2 * N_SLICE_COMB + s2] > lim) continue;
      path[depth] = m;
      phase1(depth + 1, togo - 1, f2, t2, s2, (m / 3) | 0);
      if (stop) return;
    }
  }

  for (let d1 = dist1(flip0, twist0, slice0); d1 < bestLen && !stop; d1++)
    phase1(0, d1, flip0, twist0, slice0, 6);
  return { moves: best, nodes: Math.min(nodes, budget) };
}

// One view of a cube: subgroup axis `axis` (0 = U/D, 1 = R/L, 2 = F/B),
// optionally on the inverse cube. Candidate moves are mapped back to the
// original cube and accepted only if replaying them solves it.
function searchView(facelets: string, original: Cube, axis: number, inverse: boolean, budget: number, bestLen: number): { moves: number[] | null; nodes: number } {
  const view = VIEWS[axis];
  const rotated = cubeFromFacelets(rotateFacelets(facelets, view));
  if (rotated === null) return { moves: null, nodes: 0 };
  const { moves, nodes } = search(inverse ? invertCube(rotated) : rotated, budget, bestLen);
  if (moves === null) return { moves: null, nodes };
  const back = (inverse ? invertMoves(moves) : moves)
    .map((m) => view.faceBack[(m / 3) | 0] * 3 + (m % 3));
  const check = cloneCube(original);
  for (const m of back) applyMove(check, m);
  return { moves: isSolved(check) ? back : null, nodes };
}

// ------------------------------------------------------------------- driver
const INPUT_DIR = '/input';
const OUTPUT_DIR = '/output';

initTables();
const ids = readdirSync(INPUT_DIR).sort()
  .filter((id) => existsSync(join(INPUT_DIR, id, 'cube.txt')));
type Entry = { id: string; facelets: string; cube: Cube; best: number[] | null };
const entries: Entry[] = ids.map((id) => {
  const facelets = readFileSync(join(INPUT_DIR, id, 'cube.txt'), 'utf8').trim();
  const cube = cubeFromFacelets(facelets);
  if (cube === null) throw new Error(`${id}/cube.txt names no cube`);
  return { id, facelets, cube, best: isSolved(cube) ? [] : null };
});
const writeSolution = (e: Entry): void => {
  mkdirSync(join(OUTPUT_DIR, e.id), { recursive: true });
  writeFileSync(join(OUTPUT_DIR, e.id, 'solution.txt'), (e.best ?? []).map(moveName).join(' ') + '\n');
};

let used = 0;
// Pass 1: a valid fallback for every cube, written out immediately.
for (const e of entries) {
  if (e.best !== null) { writeSolution(e); continue; }
  const r = searchView(e.facelets, e.cube, 0, false, FALLBACK_NODES, 23);
  used += r.nodes;
  e.best = r.moves;
  if (e.best === null) {
    // Not expected on a 16-18 move scramble; spend more of the global budget
    // on the inverse view rather than leave the cube unanswered.
    const r2 = searchView(e.facelets, e.cube, 0, true, FALLBACK_NODES * 8, 23);
    used += r2.nodes;
    e.best = r2.moves;
  }
  writeSolution(e);
}
// Pass 2: spend the remaining global budget improving each cube, split over
// the other views first (fresh search trees), the forward U/D view last.
// Unused nodes (a view exhausting its tree, or reaching 14 moves) roll over
// to the cubes still to come; the split depends only on node counts, so the
// whole run is deterministic.
const VIEW_ORDER: [number, boolean][] = [[0, true], [1, false], [1, true], [2, false], [2, true], [0, false]];
for (let i = 0; i < entries.length; i++) {
  const e = entries[i];
  if (e.best !== null && e.best.length <= 14) continue;
  const cubesLeft = entries.length - i;
  let alloc = Math.floor((TOTAL_NODES - used) / cubesLeft);
  for (let v = 0; v < VIEW_ORDER.length && alloc > 0; v++) {
    if (e.best !== null && e.best.length <= 14) break;
    const share = Math.floor(alloc / (VIEW_ORDER.length - v));
    if (share <= 0) break;
    const [axis, inverse] = VIEW_ORDER[v];
    const r = searchView(e.facelets, e.cube, axis, inverse, share, e.best === null ? 23 : e.best.length);
    used += r.nodes;
    alloc -= r.nodes;
    if (r.moves !== null && (e.best === null || r.moves.length < e.best.length)) e.best = r.moves;
  }
  writeSolution(e);
}
