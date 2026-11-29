[![Bounty](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)
[![Rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/TiVan0/rubik-solver-jo-20261129/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)
[![Reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/TiVan0/rubik-solver-jo-20261129/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)

# Rubik's Cube Solver — Jo's entry

A from-scratch two-phase Kociemba-style solver for the [make.fun Rubik's Cube solver bounty](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129) (29 November 2026, $175, 50 paid places).

## How it works

- Cubie model (`cp`/`co` corners, `ep`/`eo` edges); 54-letter facelet input (Kociemba order U, R, F, D, L, B) converted to cubie coordinates.
- Coordinates: twist 2187, flip 2048, FRtoBR 11880, URFtoDLF 20160, URtoDF 20160, URtoUL/UBtoDF 1320 — all move and pruning tables generated at runtime via BFS (no tables shipped, repo stays ~20 KB).
- Phase 1: IDA* into subgroup G1; phase 2: IDA* inside G1. Search continues after the first solution until the deterministic node budget (60M nodes/cube) is spent — this is the edge over the house baseline, which stops at the first solution ≤ 22 moves.
- Fully deterministic (node-count cutoff only — no clock, no randomness), erasable TypeScript, only `node:fs` / `node:path`. No network, no dependencies.

## Practice-set result (grade-local, kit level 63)

| | Score | Avg moves |
|---|---|---|
| This solver | **670,078** | 19.3 |
| House baseline two-phase 1.0.0 | 564,967 | ~21.5 |

10/10 cubes solved, two executions byte-identical, ~28.5 s CPU for 10 cubes (limit 60 s).

## Run

```sh
node main.ts
```

Reads cubes from `MAKEFUN_INPUT_DIR` (default `/input`), writes move strings to `MAKEFUN_OUTPUT_DIR` (default `/output`). One run answers all 10 instances.

## License

See [LICENSE](LICENSE).
