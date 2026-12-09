# AGENTS.md

Orientation for AI agents working in this repository. Keep it short and factual: `README.md`,
`CONTRIBUTING.md`, `PLAN.md` and `test_data/README.md` own the details, so link them instead of
repeating them.

## What this is

A topological PCB autorouter and part placer for KiCad. The Rust core knows nothing about
KiCad; the scripts in `kicad/` convert boards to and from JSON.

## Layout, build and check

Layout, build and the route/place commands: [README.md](README.md). The work plan, in order:
[PLAN.md](PLAN.md). Test boards and how to fetch the extended set:
[test_data/README.md](test_data/README.md).

A change to the router is also checked on boards: route, then the clearance check and KiCad DRC
(commands and the Python each script needs are in the README). Get one board right before
running the whole set.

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
- `test_data/` holds third-party boards under their own licences: never commit a board whose
  licence does not allow redistribution, and never commit private boards. Details:
  [test_data/README.md](test_data/README.md).
- The source `.kicad_pcb` is never modified: results go to a copy.
- Don't reformat code you are not changing.
- Markdown prose is wrapped at about 100 columns, like the existing files.
