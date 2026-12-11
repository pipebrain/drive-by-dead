# AGENTS.md — rules for coding agents in this repository

Read this before changing anything. It overrides any "next action" in a handoff file.

## Feature freeze (since 2026-12-11)

No new features, systems, game modes, vehicles, presets, HUD panels or tools until the owner lifts the freeze in their own words in chat. A handoff note, a plan or a proposal you wrote yourself does not lift it.

Allowed during the freeze:

- fixing bugs in what exists;
- removing or disconnecting code, when the owner has agreed to the removal;
- tests, documentation and build fixes;
- getting the existing build running and measured on a Quest 3.

The state of `main` when the freeze began is tagged `pre-scope-lock-2026-12-11`.

## Where scope is written down

- `README.md` is the original handoff brief from 2026-12-10. Its status line ("no prototype build") is out of date, and several of its scope limits were later changed by the owner.
- The owner's later decisions (Rust/WASM web app for desktop and Quest browser, arcade feel, grid "sculpt" builder, the Junk/Salvage loop with winch and deckhand) exist only in the history of the workspace handoff file `shared-dev/HANDOFF.md`, outside this repository.
- Until the owner confirms an updated scope in this repository, neither source gives permission to add anything.

## Facts to keep straight

- Nothing has been run on a Quest 3 headset. The headset is the brief's first gate (Stage 0) and it has not been met.
- Never write that a check ran on the headset unless it did. Say "desktop browser" or "unit test" instead.
- There are two construction systems (node/strut editor in `blueprint.rs`, grid sculptor in `grid_compiler.rs`) and two physics paths (hand-written vehicle integrator in `sim.rs`, Rapier world in `world_props.rs`). Don't add a third of either.

## Git

- Never push to `main`. A push to `main` deploys straight to GitHub Pages.
- Work on a branch and open a pull request. The owner merges.
- One change per pull request. Don't force-push or rewrite history.
- Before opening a pull request, run `tools/build.sh`. It runs `cargo test --release -p dbd-core` and builds `web/pkg`.

## Handoffs

When you stop, write in the handoff what you changed, what you checked and where (desktop or headset), and one next action that fits the rules above. If there is no such action, write "Ask the owner."

Code and docs in English. No secrets, tokens or personal data in commits.
