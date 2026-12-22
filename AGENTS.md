# Build instructions

- Use Python 3.11+ and Rust 1.95+ from this repository root. Cargo needs
  `../pcb-viewer-rust/crates/ecad-model`, and the build script is in that repository too. Read the commands in [README.md](README.md).
- Run every top-level compile, check, test, lint, benchmark, release and WASM build through
  `python scripts/clean-build.py` (use `python3` on Linux and WSL). It runs the script of the same name in
  `../pcb-viewer-rust` for this checkout; change and test it there. Only formatting and other non-compiling
  inspections can run directly.
- Before a commit, run
  `python scripts/clean-build.py clippy --locked --workspace --all-targets --all-features -- -D warnings ::: test --locked --workspace`.
  A change in `gpu/` also needs the tests that are ignored by default, see [specs/GPU.md](specs/GPU.md#testing).
- Wait for conflicting builds to finish. Investigate unknown files, locked outputs and redirects before
  retrying. Never bypass a failed cleanup or clean a sibling target. Keep reports outside `target`.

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
