# ARM64 build smoke (Phase 0)

Status: **passed on GitHub Actions**, run 48303459268 (9 Dec 2026, triggered by the single Phase 0 push).
- `aarch64-pc-windows-msvc`: native `windows-11-arm` runner (image `windows-11-vs2026-arm64`). `cargo test --workspace --locked` passed (8 sim + 2 render tests).
- `x86_64-pc-windows-msvc`: `windows-latest` runner (image `windows-2025-vs2026`). Passed, same tests.

Scope of that result: compile-and-test smoke of the Phase 0 skeleton, which has no wgpu, no egui and no GPU work. It does not show anything about runtime or graphics on the Surface Laptop 7.

Not done on this Linux box (cross-compile):
- Host is `x86_64-unknown-linux-gnu`.
- `rustup` is not installed; `rustc 1.85.1` ships only the host std.
- No `aarch64-pc-windows-msvc` std, no Windows SDK, no MSVC/lld-link/clang-cl.

Note: this file was updated locally after the push. The copy on GitHub still says the smoke was "documented only". It will be corrected in the next push.
