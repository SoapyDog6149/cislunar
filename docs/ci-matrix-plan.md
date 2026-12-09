# CI matrix plan (Phase 0)

Shipping targets (plan §3, §7):

| Target | Runner (planned) | Purpose |
|---|---|---|
| `x86_64-pc-windows-msvc` | `windows-latest` | RTX 3060 laptop, RTX 5080 desktop |
| `aarch64-pc-windows-msvc` | `windows-11-arm` | Surface Laptop 7 (Windows-on-ARM), native ARM64 |

Dev host: `x86_64-unknown-linux-gnu` (this box). Used for compile/test only; not a shipping target.

Workflow: `.github/workflows/ci.yml` runs `cargo test --workspace --locked` on both Windows targets. No third-party crates in Phase 0, so no dependency downloads.

Not verified: neither Windows target has been built. The box has no rustup, only the `x86_64-unknown-linux-gnu` std, and no Windows SDK or MSVC/clang-cl cross toolchain. See `docs/arm64-build-smoke.md`.

Later phases: wgpu DX12 on Windows will add build dependencies (and possibly the DXC shader compiler for ARM64); revisit the matrix then.
