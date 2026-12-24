# Build instructions

- Use Python 3.11+ and Rust 1.95+ with `../pcb-viewer-rust` beside this checkout.
  See [README.md](README.md). Use `python3` on Linux and WSL.
- Check `python ../pcb-dev.py --help` for v2 and the `autorouter` alias. Preview just
  this workspace with `python ../pcb-dev.py autorouter --preview check`. For ordinary
  development use `python ../pcb-dev.py autorouter check ::: test --workspace`.
  Keep related stages together. Only PCB Copilot maintains the launcher and
  `../.pcb-cache`. Never run `cargo clean` against shared outputs.
- For CI, a release gate or explicit fallback when the launcher is absent, use
  `python scripts/clean-build.py`. It passes `WORKSPACE` to the sibling viewer
  runner with `runpy` and cleans this checkout's private `target` once per call.
  Use `--preview` before the first stage to inspect the plan. The delegate rejects
  redirected checkouts and scripts. Never fall back
  after a failed safety check. Direct Cargo is for formatting and inspection only.
- Before a commit, run
  `python scripts/clean-build.py clippy --locked --workspace --all-targets --all-features -- -D warnings ::: test --locked --workspace`.
  A change in `gpu/` also needs the tests that are ignored by default, see [specs/GPU.md](specs/GPU.md#testing).
- Wait for conflicting builds to finish. Investigate unknown files, locked outputs and redirects before
  retrying. Never bypass a failed cleanup or clean a sibling target. Keep reports outside `target`.

- Test the delegate with `python -B scripts/test-clean-build.py`. Use the fixture helper
  for synthetic spool files. Never prune PCBWorld data, input boards, reference routes,
  benchmark histories or user outputs. Keep `CORPUS_OUT` unset unless explicitly
  exporting a new comparison report.

# Rules

- The library knows no design tool. Reading and writing a tool's files or its live board belongs in the
  repository of that tool.
- Follow the [code quality rules](https://github.com/FlamboyantEngineer/pcb-viewer-rust/blob/dev/docs/code-quality.md): finished work, comments that give reasons, no hidden
  failures, no copied blocks. Run `python3 scripts/check-slop.py` before every commit; CI runs it too.
- A change of behaviour updates its requirement in [specs/](specs/README.md) in the same pull request.
- The same request must give the same reply. Do not iterate over a hash map where the order can reach the
  result.
- A change that is meant to keep the results compares them before and after, on many boards.
- Write tests against made-up boards. This repository is public: no name, number, net or shape of a private
  design in files, commit messages or pull requests.
- Material from elsewhere goes in [THIRD-PARTY.md](THIRD-PARTY.md) with its license. Do not copy or closely
  follow GPL source.

## Local storage

Local launcher v2.2 runs incremental dev and test builds without debugging symbols.
Use `python ../pcb-dev.py autorouter --full-debug test` for breakpoints.
Inspect `python ../pcb-dev.py storage` or `python ../pcb-dev.py doctor` for cache
pressure. Keep the managed lease through all consumers. Use the normal launcher
for linked checkouts. Reserve private cold builds for explicit verification or CI.
