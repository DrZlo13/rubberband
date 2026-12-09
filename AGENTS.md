# AGENTS.md

Orientation for AI agents working in this repository. Keep it short and factual: `README.md`,
`CONTRIBUTING.md`, `PLAN.md` and `test_data/README.md` own the details, so link them instead of
repeating them.

## What this is

A topological PCB autorouter and part placer for KiCad. The core is Rust (`src/`, binary `rb`)
and knows nothing about KiCad; the scripts in `kicad/` convert boards to and from JSON with
KiCad's Python (`pcbnew`). Status: research prototype.

## Layout, build and check

Layout, build and the route/place commands: [README.md](README.md). The work plan, in order:
[PLAN.md](PLAN.md). Test boards and how to fetch the extended set:
[test_data/README.md](test_data/README.md).

There are no unit tests. A change to the router is checked on boards: route, then run
`tools/clearance.py` and KiCad DRC through `kicad/drc_route.sh` (commands in the README). Get one
board right before running the whole set.

Two Pythons: the `kicad/` scripts and `tools/audit_boards.py` need KiCad's bundled Python (`$PY`
in the README); `tools/clearance.py` needs Python 3.12 with `shapely`.

## Opening a pull request

Follow the pull request steps in [CONTRIBUTING.md](CONTRIBUTING.md#pull-requests). On top of
them:

- `gh pr create --body` skips a PR template if the repository gets one; copy it in by hand and
  leave any contributor checklist unticked: the human author ticks it.
- Self-review: use a fresh subagent on the most capable model available. Give it the PR number
  and ask it to review the PR and report back to you without posting anything on GitHub. Add
  nothing from your session: no memory, no notes (what the harness loads into every agent by
  itself is fine). If you are not sure which model is the most capable, ask the user; either
  way, tell the user which model reviewed. If serious remarks were fixed, run one more round with
  a new subagent. Fix the serious remarks of the second round too, but run no third round.
- Never mark the PR ready yourself: when the checks are done, tell the user what is still open
  and leave marking it ready to them.

## Rules that are easy to get wrong

- Everything in the repository is in English: code, comments, docs, commit messages.
- New source files start with the SPDX header from [CONTRIBUTING.md](CONTRIBUTING.md#source-files).
- `test_data/` holds third-party boards, each under its own `LICENSE`. Add a board only with a
  licence that allows redistribution, and record it in `test_data/manifest.json`; otherwise add
  it to the manifest as an extended board fetched by `tools/fetch_test_data.py`. Never commit
  private boards.
- The source `.kicad_pcb` is never modified: results go to a copy.
- `out/`, `target/` and `test_data/extended/` are generated or fetched and ignored by git.
- `rb/` is the first Python version, kept only as a reference for cross-checking; new work goes
  into `src/`.
- The code is not `rustfmt`-clean as a whole: don't reformat code you are not changing.
- Markdown prose is wrapped at about 100 columns, like the existing files.
