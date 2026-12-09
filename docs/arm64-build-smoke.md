# ARM64 build smoke (Phase 0)

Status: **documented only, not attempted.**

Why not attempted on this box:
- Host is `x86_64-unknown-linux-gnu`.
- `rustup` is not installed; `rustc 1.85.1` ships only the host std (`lib/rustlib/` contains `etc` and `x86_64-unknown-linux-gnu`).
- No `aarch64-pc-windows-msvc` std, no Windows SDK, no MSVC/lld-link/clang-cl, no MinGW cross compiler.

What would run the smoke:
1. GitHub Actions `windows-11-arm` runner (native), via `.github/workflows/ci.yml`, once the repo is pushed and Actions is enabled.
2. Or on the Surface Laptop 7 itself: install Rust MSVC toolchain, `cargo test --workspace`.
3. Cross from Linux would need the target std plus the MSVC CRT/SDK (e.g. cargo-xwin). Not set up, and a cross-compile would not prove it runs on Adreno.

No Windows or ARM64 build is claimed to have passed.
