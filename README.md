# Rubik's Cube Solver — make.fun bounty entry

A from-scratch 3x3x3 Rubik's Cube solver written in TypeScript (Node.js,
standard library only), built for the make.fun competition
`rubiks-cube-solver-01-run-20261206`.

## Approach

Kociemba's two-phase algorithm, implemented from scratch:

- Cubie model (corner/edge permutation + orientation) with all 18 moves
  built from the 6 face turns.
- Phase 1 (IDA\* over twist / flip / slice coordinates with BFS pruning
  tables) reaches the subgroup H.
- Phase 2 (IDA\* over corner / edge / slice permutations, 10 moves) solves
  the cube inside H.
- Deterministic: search is budgeted by node count, never by wall clock.

## Run

```sh
MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

Reads `/input/<id>/cube.txt` (54-letter facelet string, Kociemba order) for
`i001`–`i010` and writes `/output/<id>/solution.txt` with space-separated
moves (`U R F D L B`, with `2` and `'` suffixes).

## Practice score

`grade-local` on the kit practice set (drand round 34540713):
**629,132 / 1,000,000** — all 10 instances answered, ~3 s of the 60 s wall
budget. House baseline (two-phase 1.0.0): 585,405.

## License

MIT
