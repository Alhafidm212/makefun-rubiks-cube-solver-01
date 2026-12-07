// Rubik's Cube solver — Kociemba two-phase search, written from scratch.
//
// Approach: cubie-level cube model (corner/edge permutation + orientation),
// exact coordinate tables (twist/flip/slice for phase 1; corner/edge/slice
// permutation for phase 2), BFS pruning tables built deterministically at
// startup, and IDA* search in both phases. The solver tries many phase-1
// solutions and keeps the shortest total, so it lands near 19-21 moves on
// 16-18 move scrambles. No wall-clock use anywhere: every limit is a
// node/depth budget, so two runs on the same set produce identical output.
//
// I/O contract (competition rules): read /input/<id>/cube.txt (54-letter
// facelet string, Kociemba order, faces U, R, F, D, L, B) for i001..i010 and
// write /output/<id>/solution.txt (space-separated moves, half-turn metric).
// Optional argv: node main.ts [inputDir] [outputDir] (defaults /input /output).

import * as fs from "node:fs";
import * as path from "node:path";

// ---------------------------------------------------------------------------
// Constants and cube model
// ---------------------------------------------------------------------------

const MOVE_NAMES = [
  "U", "U2", "U'", "R", "R2", "R'", "F", "F2", "F'",
  "D", "D2", "D'", "L", "L2", "L'", "B", "B2", "B'",
];
// Faces: 0=U 1=R 2=F 3=D 4=L 5=B. move index = face*3 + (0: cw, 1: 2x, 2: ccw)
const FACE_OF_MOVE = [0, 0, 0, 1, 1, 1, 2, 2, 2, 3, 3, 3, 4, 4, 4, 5, 5, 5];
// Phase-2 moves: U, U2, U', D, D2, D', R2, L2, F2, B2
const PHASE2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];

// Corner cubies: 0=URF 1=UFL 2=ULB 3=UBR 4=DFR 5=DLF 6=DBL 7=DRB
// Edge cubies:   0=UR 1=UF 2=UL 3=UB 4=DR 5=DF 6=DL 7=DB 8=FR 9=FL 10=BL 11=BR
// Facelet indices: face order U(0-8) R(9-17) F(18-26) D(27-35) L(36-44) B(45-53).
const CORNER_FACELET: number[][] = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELET: number[][] = [
  [5, 10], [7, 19], [3, 37], [1, 46],
  [32, 16], [28, 25], [30, 43], [34, 52],
  [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLOR: string[][] = [
  ["U", "R", "F"], ["U", "F", "L"], ["U", "L", "B"], ["U", "B", "R"],
  ["D", "F", "R"], ["D", "L", "F"], ["D", "B", "L"], ["D", "R", "B"],
];
const EDGE_COLOR: string[][] = [
  ["U", "R"], ["U", "F"], ["U", "L"], ["U", "B"],
  ["D", "R"], ["D", "F"], ["D", "L"], ["D", "B"],
  ["F", "R"], ["F", "L"], ["B", "L"], ["B", "R"],
];

// Clockwise quarter-turn tables for the six faces (Kociemba's cubie model).
// cpX[i] = cubie that moves to position i; coX[i] = orientation added there.
const CP: number[][] = [
  [3, 0, 1, 2, 4, 5, 6, 7], // U
  [4, 1, 2, 0, 7, 5, 6, 3], // R
  [1, 5, 2, 3, 0, 4, 6, 7], // F
  [0, 1, 2, 3, 5, 6, 7, 4], // D
  [0, 2, 6, 3, 4, 1, 5, 7], // L
  [0, 1, 3, 7, 4, 5, 2, 6], // B
];
const CO: number[][] = [
  [0, 0, 0, 0, 0, 0, 0, 0], // U
  [2, 0, 0, 1, 1, 0, 0, 2], // R
  [1, 2, 0, 0, 2, 1, 0, 0], // F
  [0, 0, 0, 0, 0, 0, 0, 0], // D
  [0, 1, 2, 0, 0, 2, 1, 0], // L
  [0, 0, 1, 2, 0, 0, 2, 1], // B
];
const EP: number[][] = [
  [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], // U
  [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], // R
  [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], // F
  [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], // D
  [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], // L
  [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], // B
];
const EO: number[][] = [
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], // U
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], // R
  [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0], // F
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], // D
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], // L
  [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1], // B
];

type Cube = {
  cp: number[]; // corner permutation, cp[i] = cubie at corner position i
  co: number[]; // corner orientation 0..2
  ep: number[]; // edge permutation
  eo: number[]; // edge orientation 0..1
};

function solvedCube(): Cube {
  return {
    cp: [0, 1, 2, 3, 4, 5, 6, 7],
    co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11],
    eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  };
}

function cloneCube(c: Cube): Cube {
  return { cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() };
}

function isSolved(c: Cube): boolean {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

// Apply a single face's clockwise quarter turn (face 0..5) to a cube, in place
// on a fresh copy. move tables are the face's cp/co/ep/eo rows above.
function applyFace(c: Cube, face: number): Cube {
  const cp = CP[face], co = CO[face], ep = EP[face], eo = EO[face];
  const ncp = new Array<number>(8), nco = new Array<number>(8);
  const nep = new Array<number>(12), neo = new Array<number>(12);
  for (let i = 0; i < 8; i++) {
    ncp[i] = c.cp[cp[i]];
    nco[i] = (c.co[cp[i]] + co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    nep[i] = c.ep[ep[i]];
    neo[i] = (c.eo[ep[i]] + eo[i]) % 2;
  }
  return { cp: ncp, co: nco, ep: nep, eo: neo };
}

// Compose two moves: apply a, then b. (Used to build 2x and ' moves.)
function compose(a: Cube, b: Cube): Cube {
  const ncp = new Array<number>(8), nco = new Array<number>(8);
  const nep = new Array<number>(12), neo = new Array<number>(12);
  for (let i = 0; i < 8; i++) {
    ncp[i] = a.cp[b.cp[i]];
    nco[i] = (a.co[b.cp[i]] + b.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    nep[i] = a.ep[b.ep[i]];
    neo[i] = (a.eo[b.ep[i]] + b.eo[i]) % 2;
  }
  return { cp: ncp, co: nco, ep: nep, eo: neo };
}

// The 18 moves as cubie cubes: for each face, [cw, 2x, ccw].
const MOVES: Cube[] = [];
for (let f = 0; f < 6; f++) {
  const base: Cube = {
    cp: CP[f].slice(), co: CO[f].slice(), ep: EP[f].slice(), eo: EO[f].slice(),
  };
  const twice = compose(base, base);
  const thrice = compose(twice, base);
  MOVES.push(base, twice, thrice);
}

function applyMove(c: Cube, move: number): Cube {
  return compose(c, MOVES[move]);
}

function applyMoves(c: Cube, moves: number[]): Cube {
  let cur = c;
  for (const m of moves) cur = applyMove(cur, m);
  return cur;
}

// ---------------------------------------------------------------------------
// Facelet string <-> cubie cube
// ---------------------------------------------------------------------------

function faceletsToCube(facelets: string): Cube {
  const f = facelets.trim();
  if (f.length !== 54) throw new Error("cube.txt must hold 54 facelets");
  const cp = new Array<number>(8), co = new Array<number>(8);
  const ep = new Array<number>(12), eo = new Array<number>(12);
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    for (let o = 0; o < 3; o++) {
      const ch = f[CORNER_FACELET[i][o]];
      if (ch === "U" || ch === "D") { ori = o; break; }
    }
    const col1 = f[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = f[CORNER_FACELET[i][(ori + 2) % 3]];
    let found = -1;
    for (let j = 0; j < 8; j++) {
      if (CORNER_COLOR[j][1] === col1 && CORNER_COLOR[j][2] === col2) { found = j; break; }
    }
    if (found < 0) throw new Error("invalid corner at position " + i);
    cp[i] = found;
    co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    let found = -1, o = 0;
    for (let j = 0; j < 12; j++) {
      if (f[EDGE_FACELET[i][0]] === EDGE_COLOR[j][0] && f[EDGE_FACELET[i][1]] === EDGE_COLOR[j][1]) {
        found = j; o = 0; break;
      }
      if (f[EDGE_FACELET[i][0]] === EDGE_COLOR[j][1] && f[EDGE_FACELET[i][1]] === EDGE_COLOR[j][0]) {
        found = j; o = 1; break;
      }
    }
    if (found < 0) throw new Error("invalid edge at position " + i);
    ep[i] = found;
    eo[i] = o;
  }
  return { cp, co, ep, eo };
}

function cubeToFacelets(c: Cube): string {
  // Centers never move: U=4, R=13, F=22, D=31, L=40, B=49.
  const f = new Array<string>(54);
  f[4] = "U"; f[13] = "R"; f[22] = "F"; f[31] = "D"; f[40] = "L"; f[49] = "B";
  for (let i = 0; i < 8; i++) {
    for (let k = 0; k < 3; k++) {
      f[CORNER_FACELET[i][(k + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][k];
    }
  }
  for (let i = 0; i < 12; i++) {
    for (let k = 0; k < 2; k++) {
      f[EDGE_FACELET[i][(k + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][k];
    }
  }
  return f.join("");
}

// ---------------------------------------------------------------------------
// Coordinates
// ---------------------------------------------------------------------------

const FACTORIAL = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];

function binom(n: number, k: number): number {
  if (k < 0 || k > n) return 0;
  if (k === 0 || k === n) return 1;
  let r = 1;
  for (let i = 0; i < k; i++) r = (r * (n - i)) / (i + 1);
  return r;
}

// Corner twist: base-3 number over the first 7 corners.
function twistOf(c: Cube): number {
  let t = 0;
  for (let i = 6; i >= 0; i--) t = t * 3 + c.co[i];
  return t;
}

// Edge flip: base-2 number over the first 11 edges.
function flipOf(c: Cube): number {
  let f = 0;
  for (let i = 10; i >= 0; i--) f = f * 2 + c.eo[i];
  return f;
}

// UD-slice coordinate: 494 minus the colex rank of the 4 slice-edge
// positions, so the solved cube (slice edges home) has coordinate 0.
function sliceOf(c: Cube): number {
  let s = 0, k = 0;
  for (let i = 0; i < 12; i++) {
    if (c.ep[i] >= 8) {
      s += binom(i, k + 1);
      k++;
      if (k === 4) break;
    }
  }
  return 494 - s;
}

// Corner permutation index (factorial number system, 0..40319).
function cornerPermOf(c: Cube): number {
  let idx = 0;
  for (let i = 0; i < 7; i++) {
    let smaller = 0;
    for (let j = i + 1; j < 8; j++) if (c.cp[j] < c.cp[i]) smaller++;
    idx += smaller * FACTORIAL[7 - i];
  }
  return idx;
}

// Edge permutation of the 8 U/D edges (0..40319).
function edgePermOf(c: Cube): number {
  let idx = 0;
  for (let i = 0; i < 7; i++) {
    let smaller = 0;
    for (let j = i + 1; j < 8; j++) if (c.ep[j] < c.ep[i]) smaller++;
    idx += smaller * FACTORIAL[7 - i];
  }
  return idx;
}

// Permutation of the 4 slice edges among the slice positions (0..23).
function slicePermOf(c: Cube): number {
  let idx = 0;
  for (let i = 0; i < 3; i++) {
    let smaller = 0;
    for (let j = i + 1; j < 4; j++) if (c.ep[8 + j] < c.ep[8 + i]) smaller++;
    idx += smaller * FACTORIAL[3 - i];
  }
  return idx;
}

// --- Inverse mappings: build a cube holding one coordinate, rest solved. ---

function cubeWithTwist(t: number): Cube {
  const c = solvedCube();
  let sum = 0;
  for (let i = 0; i < 7; i++) {
    c.co[i] = t % 3;
    sum += c.co[i];
    t = Math.floor(t / 3);
  }
  c.co[7] = (3 - (sum % 3)) % 3;
  return c;
}

function cubeWithFlip(f: number): Cube {
  const c = solvedCube();
  let sum = 0;
  for (let i = 0; i < 11; i++) {
    c.eo[i] = f % 2;
    sum += c.eo[i];
    f = Math.floor(f / 2);
  }
  c.eo[11] = sum % 2;
  return c;
}

function cubeWithSlice(s: number): Cube {
  const c = solvedCube();
  // Decode colex rank 494 - s into 4 positions, largest k first.
  const pos: number[] = [0, 0, 0, 0];
  let rem = 494 - s;
  let upper = 12;
  for (let k = 3; k >= 0; k--) {
    let p = upper - 1;
    while (binom(p, k + 1) > rem) p--;
    pos[k] = p;
    rem -= binom(p, k + 1);
    upper = p;
  }
  // pos is ascending; assign slice edges FR,FL,BL,BR in that order.
  const others = [0, 1, 2, 3, 4, 5, 6, 7];
  let oi = 0, si = 0;
  for (let i = 0; i < 12; i++) {
    if (si < 4 && pos[si] === i) { c.ep[i] = 8 + si; si++; }
    else { c.ep[i] = others[oi++]; }
  }
  return c;
}

function permFromIndex(idx: number, n: number): number[] {
  const items: number[] = [];
  for (let i = 0; i < n; i++) items.push(i);
  const perm = new Array<number>(n);
  let rest = idx;
  for (let i = 0; i < n; i++) {
    const f = FACTORIAL[n - 1 - i];
    const pick = Math.floor(rest / f);
    rest = rest % f;
    perm[i] = items.splice(pick, 1)[0];
  }
  return perm;
}

function cubeWithCornerPerm(idx: number): Cube {
  const c = solvedCube();
  c.cp = permFromIndex(idx, 8);
  return c;
}

function cubeWithEdgePerm(idx: number): Cube {
  const c = solvedCube();
  const p = permFromIndex(idx, 8);
  for (let i = 0; i < 8; i++) c.ep[i] = p[i];
  return c;
}

function cubeWithSlicePerm(idx: number): Cube {
  const c = solvedCube();
  const p = permFromIndex(idx, 4);
  for (let i = 0; i < 4; i++) c.ep[8 + i] = 8 + p[i];
  return c;
}

// --- Move tables, computed from the cubie model. ---

function buildMoveTable(
  size: number,
  build: (v: number) => Cube,
  read: (c: Cube) => number,
): Int32Array {
  const table = new Int32Array(size * 18);
  for (let v = 0; v < size; v++) {
    const base = build(v);
    for (let m = 0; m < 18; m++) {
      table[v * 18 + m] = read(applyMove(base, m));
    }
  }
  return table;
}

const TWIST_MOVE = buildMoveTable(2187, cubeWithTwist, twistOf);
const FLIP_MOVE = buildMoveTable(2048, cubeWithFlip, flipOf);
const SLICE_MOVE = buildMoveTable(495, cubeWithSlice, sliceOf);
const CORNER_MOVE = buildMoveTable(40320, cubeWithCornerPerm, cornerPermOf);
const EDGE_MOVE = buildMoveTable(40320, cubeWithEdgePerm, edgePermOf);
const SLICE_PERM_MOVE = buildMoveTable(24, cubeWithSlicePerm, slicePermOf);

// ---------------------------------------------------------------------------
// Pruning tables (BFS from solved, deterministic)
// ---------------------------------------------------------------------------

function buildPruneTable(
  sizeA: number, sizeB: number,
  moveA: Int32Array, moveB: Int32Array,
  moves: number[],
): Int8Array {
  const total = sizeA * sizeB;
  const table = new Int8Array(total);
  table.fill(-1);
  table[0] = 0;
  let depth = 0;
  let frontier: number[] = [0];
  while (frontier.length > 0) {
    depth++;
    const next: number[] = [];
    for (const state of frontier) {
      const a = Math.floor(state / sizeB);
      const b = state % sizeB;
      for (const m of moves) {
        const na = moveA[a * 18 + m];
        const nb = moveB[b * 18 + m];
        const ns = na * sizeB + nb;
        if (table[ns] < 0) {
          table[ns] = depth;
          next.push(ns);
        }
      }
    }
    frontier = next;
  }
  return table;
}

const ALL_MOVES = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17];
// Phase-1 tables: (slice, twist) and (slice, flip). Layout: index = slice*size + coord.
const TWIST_SLICE_PRUN = buildPruneTable(495, 2187, SLICE_MOVE, TWIST_MOVE, ALL_MOVES);
const FLIP_SLICE_PRUN = buildPruneTable(495, 2048, SLICE_MOVE, FLIP_MOVE, ALL_MOVES);
// Phase-2 tables: (slicePerm, cornerPerm) and (slicePerm, edgePerm).
const CORNER_SLICE_PRUN = buildPruneTable(24, 40320, SLICE_PERM_MOVE, CORNER_MOVE, PHASE2_MOVES);
const EDGE_SLICE_PRUN = buildPruneTable(24, 40320, SLICE_PERM_MOVE, EDGE_MOVE, PHASE2_MOVES);

// ---------------------------------------------------------------------------
// Search: IDA* in both phases
// ---------------------------------------------------------------------------

// Opposite face pairs: U(0)-D(3), R(1)-L(4), F(2)-B(5).
function oppositeFace(face: number): number {
  return face < 3 ? face + 3 : face - 3;
}

// Search node budget (counted, never wall-clock: deterministic output).
let nodeCount = 0;
let nodeLimit = 30000000;

type Phase1State = {
  twist: number;
  flip: number;
  slice: number;
};

function phase1Heuristic(s: Phase1State): number {
  const a = TWIST_SLICE_PRUN[s.slice * 2187 + s.twist];
  const b = FLIP_SLICE_PRUN[s.slice * 2048 + s.flip];
  return a > b ? a : b;
}

// Depth-first phase-1 search collecting solutions of exactly `depth` moves.
// `onSolution` is called with each solution found; returns false to stop early.
function phase1DFS(
  s: Phase1State,
  depth: number,
  prevFace: number,
  path: number[],
  onSolution: (sol: number[]) => boolean,
): boolean {
  nodeCount++;
  if (nodeCount > nodeLimit) return false;
  if (depth === 0) {
    if (s.twist === 0 && s.flip === 0 && s.slice === 0) {
      return onSolution(path.slice());
    }
    return true;
  }
  const h = phase1Heuristic(s);
  if (h > depth) return true;
  // Prune: even with perfect play the remaining depth must cover h.
  for (let m = 0; m < 18; m++) {
    const face = FACE_OF_MOVE[m];
    if (face === prevFace) continue;
    // Skip the reverse order of opposite faces (U D vs D U duplicates).
    if (prevFace >= 0 && face === oppositeFace(prevFace) && face < prevFace) continue;
    const ns: Phase1State = {
      twist: TWIST_MOVE[s.twist * 18 + m],
      flip: FLIP_MOVE[s.flip * 18 + m],
      slice: SLICE_MOVE[s.slice * 18 + m],
    };
    path.push(m);
    const ok = phase1DFS(ns, depth - 1, face, path, onSolution);
    path.pop();
    if (!ok) return false;
  }
  return true;
}

type Phase2State = {
  corner: number;
  edge: number;
  slicePerm: number;
};

function phase2Heuristic(s: Phase2State): number {
  const a = CORNER_SLICE_PRUN[s.slicePerm * 40320 + s.corner];
  const b = EDGE_SLICE_PRUN[s.slicePerm * 40320 + s.edge];
  return a > b ? a : b;
}

// Phase-2 IDA*: find the shortest solution up to maxDepth; null if none.
function phase2Search(
  start: Phase2State,
  maxDepth: number,
  prevFace: number,
): number[] | null {
  const h0 = phase2Heuristic(start);
  for (let depth = h0; depth <= maxDepth; depth++) {
    const path: number[] = [];
    const found = phase2DFS(start, depth, prevFace, path);
    if (found) return found;
    if (nodeCount > nodeLimit) return null;
  }
  return null;
}

function phase2DFS(
  s: Phase2State,
  depth: number,
  prevFace: number,
  path: number[],
): number[] | null {
  nodeCount++;
  if (nodeCount > nodeLimit) return null;
  if (depth === 0) {
    if (s.corner === 0 && s.edge === 0 && s.slicePerm === 0) return path.slice();
    return null;
  }
  const h = phase2Heuristic(s);
  if (h > depth) return null;
  for (const m of PHASE2_MOVES) {
    const face = FACE_OF_MOVE[m];
    if (face === prevFace) continue;
    if (prevFace >= 0 && face === oppositeFace(prevFace) && face < prevFace) continue;
    const ns: Phase2State = {
      corner: CORNER_MOVE[s.corner * 18 + m],
      edge: EDGE_MOVE[s.edge * 18 + m],
      slicePerm: SLICE_PERM_MOVE[s.slicePerm * 18 + m],
    };
    path.push(m);
    const found = phase2DFS(ns, depth - 1, face, path);
    path.pop();
    if (found) return found;
    if (nodeCount > nodeLimit) return null;
  }
  return null;
}

// Solve one cube. Returns the move list (indices into MOVE_NAMES).
function solveCube(cube: Cube): number[] {
  if (isSolved(cube)) return [];
  const start1: Phase1State = {
    twist: twistOf(cube),
    flip: flipOf(cube),
    slice: sliceOf(cube),
  };
  const h0 = phase1Heuristic(start1);
  let best: number[] | null = null;
  let bestLen = 99;
  nodeCount = 0;
  // Try phase-1 depths from the heuristic lower bound upward.
  for (let d1 = h0; d1 <= 12; d1++) {
    if (d1 >= bestLen) break; // phase 1 alone already >= best total
    const solutions: number[][] = [];
    let stopped = false;
    phase1DFS(start1, d1, -1, [], (sol) => {
      solutions.push(sol);
      if (solutions.length >= 500) { stopped = true; return false; }
      return true;
    });
    for (const sol1 of solutions) {
      if (sol1.length >= bestLen) continue;
      // Apply phase-1 moves to get phase-2 start coordinates.
      const mid = applyMoves(cube, sol1);
      const start2: Phase2State = {
        corner: cornerPermOf(mid),
        edge: edgePermOf(mid),
        slicePerm: slicePermOf(mid),
      };
      const h2 = phase2Heuristic(start2);
      if (sol1.length + h2 >= bestLen) continue;
      const sol2 = phase2Search(start2, bestLen - sol1.length - 1, FACE_OF_MOVE[sol1[sol1.length - 1]]);
      if (sol2) {
        const total = sol1.concat(sol2);
        if (total.length < bestLen) {
          bestLen = total.length;
          best = total;
        }
      }
      if (nodeCount > nodeLimit) break;
    }
    if (nodeCount > nodeLimit) break;
    // If even the shortest phase-1 at the next depth cannot beat best, stop.
    if (d1 + 1 >= bestLen) break;
  }
  if (!best) throw new Error("no solution found within node budget");
  return best;
}

function solveFacelets(facelets: string): string {
  const cube = faceletsToCube(facelets);
  const moves = solveCube(cube);
  return moves.map((m) => MOVE_NAMES[m]).join(" ");
}

// ---------------------------------------------------------------------------
// Entry point: solve /input/i001..i010 into /output/<id>/solution.txt
// ---------------------------------------------------------------------------

function main(): void {
  const inputDir = process.argv[2] ?? process.env.MAKEFUN_INPUT_DIR ?? "/input";
  const outputDir = process.argv[3] ?? process.env.MAKEFUN_OUTPUT_DIR ?? "/output";
  for (let n = 1; n <= 10; n++) {
    const id = "i" + String(n).padStart(3, "0");
    const inFile = path.join(inputDir, id, "cube.txt");
    if (!fs.existsSync(inFile)) continue;
    const facelets = fs.readFileSync(inFile, "utf8");
    const solution = solveFacelets(facelets);
    const outDir = path.join(outputDir, id);
    fs.mkdirSync(outDir, { recursive: true });
    fs.writeFileSync(path.join(outDir, "solution.txt"), solution + "\n", "utf8");
  }
}

if (process.argv[1] && process.argv[1].endsWith("main.ts")) main();

export {
  solvedCube, cloneCube, isSolved, applyFace, applyMove, applyMoves,
  faceletsToCube, cubeToFacelets, solveCube, solveFacelets,
  twistOf, flipOf, sliceOf, cornerPermOf, edgePermOf, slicePermOf,
  cubeWithTwist, cubeWithFlip, cubeWithSlice,
  cubeWithCornerPerm, cubeWithEdgePerm, cubeWithSlicePerm,
  MOVE_NAMES, PHASE2_MOVES,
  TWIST_MOVE, FLIP_MOVE, SLICE_MOVE, CORNER_MOVE, EDGE_MOVE, SLICE_PERM_MOVE,
  TWIST_SLICE_PRUN, FLIP_SLICE_PRUN, CORNER_SLICE_PRUN, EDGE_SLICE_PRUN,
};
