[![make.fun](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/c/rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/tranquilnaturevista-code/rubiks-cube-solver-01-run-20261206/rank.svg)](https://make.fun/c/rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/tranquilnaturevista-code/rubiks-cube-solver-01-run-20261206/reward.svg)](https://make.fun/c/rubiks-cube-solver-01-run-20261206)

# Rubik's Cube Solver

A deterministic two-phase (Kociemba) solver for the 3x3x3 cube, in plain
TypeScript with no dependencies, written for the
[make.fun bounty "Build the best Rubik's Cube solver, 6 December 2026"](https://make.fun/c/rubiks-cube-solver-01-run-20261206)
($150, 50 places, closes 2026-12-08 00:00 UTC).

## How it works

`main.ts` (Node 22, erasable TypeScript only) reads `/input/<id>/cube.txt`
for each instance — a 54-letter facelet string in Kociemba order
(U, R, F, D, L, B) — and writes `/output/<id>/solution.txt`, a move string
in half-turn metric, creating the output directory itself.

- **Two-phase search.** Phase 1 drives the cube into the subgroup
  `<U, D, R2, F2, L2, B2>`; phase 2 finishes inside it. Both phases are
  iterative deepening guided by pruning tables built at startup
  (slice/flip, slice/twist, and corner/edge/slice/parity tables).
- **Improvement, not first solution.** Unlike the house baseline, which
  stops at its first solution of at most 22 moves, this solver keeps
  searching for strictly shorter solutions until a fixed node budget is
  spent.
- **Several views per cube.** Each cube is searched forward and on its
  inverse, and also conjugated by whole-cube rotations so the subgroup axis
  becomes R/L and F/B. The views explore different trees; the shortest
  verified solution wins. Every candidate is replayed on the original cube
  before it is accepted.
- **Deterministic, bounded work.** One global node budget covers all ten
  cubes: a quick first pass writes a valid fallback solution for every
  cube, then the remaining budget is split over improvement searches, with
  unused nodes rolling over to later cubes. The program reads no clock and
  no environment, uses hardcoded `/input` and `/output` paths, and makes no
  retries, so two executions write byte-identical output well inside the
  60-second harness wall. A solved cube gets an empty solution.

## Run

```sh
node main.ts   # reads /input/<id>/cube.txt, writes /output/<id>/solution.txt
```
