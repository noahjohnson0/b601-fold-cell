# Rules for contributors and coding agents

## Measurements: full control, full record, provable

Every number in README.md, docs/ and results/ (latency, timing, fold scores, fits) has to be
reproducible by someone else from what is committed.

- **Control the environment.** Know the machine, OS, package versions and repository commit of
  every run. Change one variable at a time and interleave A/B variants within the same rounds.
- **Record every variable with the result.** Raw records go under `results/` and are committed
  with the claim that uses them. A record names its commit (which must exist in this
  repository's history), the machine, the inputs, the settings and the timing boundary.
  Numbers that live only in a scratch directory, another repository or someone's notes do not
  count.
- **Measure the shipped path.** A published number comes from code a user can run, and the
  commands that produce it are documented next to it.
- **Scientific method, no shortcuts.** State the hypothesis, keep negative results, and never
  report a number that was not measured. A simulated result is labelled as simulated.

## Before a claim goes public


- **An unequal comparison is not published, with or without a caveat.** A ratio, "x faster",
  or a table beside another GPU, backend or implementation needs both sides run by our own
  harness at the same timing boundary, on the same inputs and initial state, with the same
  settings and the same amount of work (or the work reported per unit, such as per solver
  iteration or per flow step). A caveat sentence does not repair an unequal comparison;
  leave the comparison out until it can be measured properly.
- **The author does not sign off alone.** Any change to a public claim (README, docs, a
  results table) gets an independent skeptical review before it reaches main: a fresh agent
  that did not do the work is given only the diff and the committed records, and is asked to
  find every claim an expert reader would reject (unequal comparisons, missing records,
  cherry-picked runs, numbers from a path users cannot run, wording stronger than the
  evidence). Its findings and how each was resolved are committed under
  `docs/reviews/<date>-<topic>.md`. No review file, no merge.
- **When in doubt, cut.** A missing number costs nothing; a wrong one costs the repository's
  credibility.

## Claims check

`scripts/check_claims.py` enforces the rules above mechanically on README.md and docs/: every
measurement carries a `<!--rec:...-->` reference to the record field it came from and must
equal it at the printed precision; the records it reads, and commits cited in the docs, must
be in this repository's history; a comparison needs a `<!--cmp:...-->` marker whose records
agree on boundary, inputs and work; caveat phrases next to a comparison and wording that points at
evidence outside the repository fails; and a change to claim lines must add a review under
`docs/reviews/`. The script's docstring gives the marker syntax. This repository has no CI, so the pre-push hook is the gate. Install the pre-push
hook once per clone with `bash scripts/install_hooks.sh`, and run
`python3 scripts/check_claims.py --base origin/main --rev HEAD` before opening a pull request.
