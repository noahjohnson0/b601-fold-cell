# Review: claims check and cell docs (2026-12-13)

Change under review: `scripts/check_claims.py`, its tests, `scripts/install_hooks.sh`, and
README.md and docs/. This repository has no CI; the pre-push hook is the only automatic run.

After this change the docs publish no measured numbers, so the check reads 0 claims and
reports no problems. `docs/real_cell_spec.md` and `docs/xr_assembly.md` are design
documents: dimensions, masses, forces and angles there are design values labelled by
source (C computed, D design, E estimate, V vendor). Times and rates are not exempt there;
headset hold and poll times carry `<!--spec:FILE-->` pointing at the constant in
`quest_app/app/src/main/cpp/assembly.cpp`.

## Claims cut or corrected

| id | where | change |
|---|---|---|
| X1 | README.md | "Designed for folding"; added that no fold has been run (no policy, scorer or recorded fold). |
| X2 | README.md | Latency table and paragraph cut: the record names commit `b87d7af`, which is not in history. The record stays committed but uncited. |
| X3 | README.md | t7 described as OpenXR's predicted display time, not an observed display; the clock mapping's symmetric-path assumption stated. |
| X4 | README.md | "Streamed exactly as" replaced by "JPEG frames rendered by cameras.py". |
| X5 | docs/real_cell_spec.md | Cut the 78 / 52 / 1 / 9% coverage figures and "estimated shake 10 to 13 Hz". |
| X6 | docs/real_cell_spec.md | Cut the 20-pose / 88% wrist claims; added the camera_study.py pointer. |
| X7 | docs/real_cell_spec.md | Cut "Arm reach 767 mm" (hard-coded in check_system.py with no source); 500 / 450 mm reach labelled C with check_reach.py and its 10 mm grid. |
| X8 | docs/real_cell_spec.md | "About 70 deg" pole contact and the 180 deg wrist contact labelled C (clearance scripts). |
| X9 | docs/real_cell_spec.md | "Both arm bases" corrected to "both arm base axes". |
| X10 | docs/real_cell_spec.md | Camera field of view labelled C, from the 78 deg diagonal at 16:9. |
| X11 | docs/real_cell_spec.md | "Estimated to a few mm" cut from the wrist lens position. |
| X12 | docs/xr_assembly.md | "Reloads within 2 s" reworded to the poll interval, with its source constant. |
| X13 | AGENTS.md | Incident sentence cut; claims-check section describes a lint, not a guarantee. |

## Reviewer findings

| id | where | finding | severity | resolution |
|---|---|---|---|---|
| D1 | results/latency | Record names a commit not in history | high | cited nowhere; rerun needed to restore the table |
| D2 | README.md latency | t7 is predicted, clock offset assumes symmetry | medium | fixed, X3 |
| D3 | xr_assembly.md | "Within 2 s" is a poll interval | low | fixed, X12 |
| D4 | real_cell_spec.md | 767 mm reach unsourced; 500 / 450 mm unlabelled | medium | fixed, X7 |
| D5 | real_cell_spec.md | Contact angles unlabelled | low | fixed, X8 |
| D6 | real_cell_spec.md | "Arm bases" should be base axes | low | fixed, X9 |
| D7 | real_cell_spec.md | FOV source unclear | low | fixed, X10 |
| D8 | real_cell_spec.md | Joint table from the vendor file | low | kept, labelled V |
| D9 | real_cell_spec.md | Towel values are estimates | low | kept, labelled E |
| D10 | real_cell_spec.md | "A few mm" unsupported | low | fixed, X11 |
| D11 | README.md | "Exactly as" overstated | low | fixed, X4 |
| D12 | README.md | Scope of what has run | low | fixed, X1 |
| C1 | check | Dimension exemption applied in every doc and to any unit | high | fixed: only in design docs, and only for unitless or dimension units |
| C2 | check | Constant or arithmetic expressions | high | fixed: an expression must read a field; literals only as powers of ten |
| C3 | check | String dirty flags; untracked records | high | fixed |
| C4 | check | cmp keys did not match the record schema; equal sides | medium | fixed: keys now `segment`, `feedback_hz`, `threshold_rad`, `manifest.params`; equal sides fail |
| C5 | check | Comparison words; mixing backends across paragraphs | medium | fixed: more words; numbers from different backends under one heading need a cmp |
| C6 | check | Spacing, `.5`, word units, ranges, more units | medium | fixed |
| C7 | check | Bare decimals off | medium | fixed: on, with design docs exempt |
| C8 | check | Header words; tables without leading pipes | medium | fixed |
| C9 | check | `<!--spec-->` accepted s and Hz | medium | fixed: spec units are W, GB, GiB; `<!--spec:FILE-->` for settings |
| C10 | check | Fences, comments in code spans, lone numbers in code | medium | fixed |
| C11 | check | Statistic named in text not checked | medium | fixed: median, mean, p9x, min, max must match the expression |
| C12 | review gate | Only number lines triggered it | low | fixed: any change to a scoped doc needs a review |
| C13 | review gate, hook | Empty review; working-tree script | medium | fixed: findings table required; hook runs the pushed revision's script. `--no-verify` remains |

## Not resolved

- `results/latency/step_response_sim_20261213T194753Z.json` names a commit outside this
  history. It is no longer cited; the latency table returns only with a rerun.
- `cad/README.md` is outside the check's scope.
