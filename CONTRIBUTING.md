# Contributing

Thank you for contributing! This guide covers the way from an issue to a merged pull request.
Building and running: [README.md](README.md).

## Ground rules

- Your PR must build (`cargo build --release`).
- Your PR must pass review by the maintainer before merging.
- Keep changes focused: one concern per PR.
- Every contribution must be covered by the [CLA](#license-and-cla).
- Low-effort AI PRs are not accepted: see [AI-assisted development](#ai-assisted-development).

Feel free to ask in an issue if you are not sure about the scope or approach.

## License and CLA

rubberband is licensed under the GNU AGPL v3 (see `LICENSE`). The maintainer may also offer it
under other terms, so every contribution must be covered by the
[Contributor License Agreement](CLA.md). It lets the project be relicensed while you keep the
copyright in your work.

On your first pull request, the CLA bot will ask you to post this comment:

    I have read the CLA Document and I hereby sign the CLA

You sign once; the signature covers all your later contributions. A pull request cannot be
merged until its author has signed.

## AI-assisted development

Using AI tools (Copilot, Claude, Cursor, etc.) is allowed. However, **you are the author of your
PR, not the AI.** This means:

- You understand every change you submit.
- You can explain design decisions without asking an AI.
- You have read and tested the code yourself.
- You can respond to review comments on your own.

A low-effort AI PR is one where the contributor relays between the reviewer and an AI agent,
forwarding review comments to the model and submitting its output without engaging with it.
Signs include:

- Unable to explain why a specific approach was chosen.
- Review responses that restate the question or are clearly AI-generated.
- Changes that address only the surface wording of the feedback, not the feedback itself.
- No evidence of testing on real boards.

**Low-effort AI PRs will be closed without merging.** The contributor is welcome to reopen one
once they have engaged with the code themselves. The bar is not "did you use AI" but "do you
understand and own what you are submitting".

Agents working in this repository: see also [AGENTS.md](AGENTS.md).

## Issues

Search the existing issues first. If there is none, open one with enough detail to reproduce the
problem or understand the proposal. For a routing problem, name the board (from `test_data/`
if you can), the command and flags, and what went wrong. Before starting work on an existing
issue, leave a comment on it to avoid duplication. The planned work is in [PLAN.md](PLAN.md).

## Making changes

1. Fork the repository and create a branch from `main`.
2. Make your changes and check that it builds.
3. Check the change on boards: route, then run the clearance check and KiCad DRC (commands in
   the [README](README.md#routing-a-board)). Get one board right before running the whole set;
   compare against `main` on the same boards.
4. Update the documentation the change affects, in the same PR.

### Source files

New source files start with an SPDX header:

    // SPDX-FileCopyrightText: 2026 Sergei Gavrilov
    // SPDX-License-Identifier: AGPL-3.0-only

(`#` instead of `//` in Python and shell; after the shebang line, if there is one.)

Code, comments and documentation are in English. Don't reformat code you are not changing.

### Test boards

The boards in `test_data/` are third-party work under their own licences. A new board needs a
licence that allows redistribution and an entry in `test_data/manifest.json`; a board that is
too large or not redistributable goes into the manifest as an extended board fetched from its
upstream at a pinned commit. See [test_data/README.md](test_data/README.md).

## Commits

- Keep commits focused and atomic.
- Write a short summary line, then a body if the change needs explanation.
- Make sure the build is not broken before committing.

## Pull requests

Open the pull request as a **draft** against `main` and keep its description short: under
verification, list only the steps a reviewer can realistically repeat (board, command, result);
other cases you tried get two or three words each.

Then make these checks as separate passes, not along the way while editing:

1. **Ownership.** For every state, resource and decision the PR touches, make sure that:
   - it has exactly one owner, and that owner is the right module;
   - all its code lives in the owner, and other modules go through the owner without reading or
     duplicating its internal state;
   - no case is handled in two places;
   - no case is left uncovered because a check sits in the wrong place.

   In particular, the Rust core stays KiCad-agnostic: KiCad specifics belong in `kicad/`. If
   something is in the wrong place, don't patch around it. Describe the target structure (who
   owns what, what moves where) and agree with the maintainer whether to widen the PR.
2. **Comments.** Every comment the PR adds or touches is needed, current and short. Cut hard:
   most comments a PR adds should not survive. Keep only what the code cannot say: a non-obvious
   reason, a geometric or numeric trap, the source of an algorithm (paper, section); on a public
   item, its contract (units, ranges, invariants). Don't do arithmetic in a comment: where its
   inputs exist in code, write the value as an expression of them. Don't retell the code next to
   it, give history or mark sections. Licence notices stay.
3. **Documentation.** Every passage of documentation the PR adds or touches is needed, current
   and short.
4. **Boards.** Run the change on boards the way a user will before claiming it works. Under
   verification, write what you actually ran; if it was not on real boards, say so.
5. **Self-review.** Have the PR reviewed by someone who has not seen your work on it: a
   colleague, or an AI reviewer given only the PR and nothing from your session; it reads the
   diff and whatever code it needs itself. Fix the serious remarks (bugs, architecture,
   misleading documentation; not style or taste) and pass the fixes through checks 1-4 again.

Only then mark the PR **ready for review**.

Also:

- [Link the PR to an issue](https://docs.github.com/en/issues/tracking-your-work-with-issues/linking-a-pull-request-to-an-issue)
  if you are solving one.
- [Enable maintainer edits](https://docs.github.com/en/pull-requests/collaborating-with-pull-requests/working-with-forks/allowing-changes-to-a-pull-request-branch-created-from-a-fork)
  so the branch can be updated for merging.
- As you address review comments, mark each conversation as resolved.
