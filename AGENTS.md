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

`scripts/check_claims.py` is a lint for the rules above on README.md and docs/. It fails
when a measurement has no `<!--rec:...-->` reference to the record field it came from or
does not equal it at the printed precision; when a record is uncommitted, names a commit
outside this repository's history or a dirty tree; when the statistic or unit in the text
differs from the one computed; when numbers from different machines or implementations
share a section without a `<!--cmp:...-->` marker whose records agree on boundary, inputs
and work; when a caveat phrase sits next to a comparison; when wording points at evidence
outside the repository; and, with `--base`, when a change to the docs has no review table
under `docs/reviews/`. The script's docstring gives the marker syntax.

It cannot tell whether a record is honest, whether the rows chosen are the fair ones, or
whether a qualitative sentence is true, so an independent review is still required. This repository has no
CI, so nothing runs it on the server side.
Install the pre-push hook once per clone with `bash scripts/install_hooks.sh`; it runs the
checker as committed in the pushed revision, and `git push --no-verify` skips it. Run
`python3 scripts/check_claims.py --base origin/main --rev HEAD` before opening a pull request.
