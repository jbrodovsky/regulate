# Local mirror of .github/workflows/ci.yml. `just ci` runs every CI job; keep the two in sync.
#
# The toolchain comes from rust-toolchain.toml, exactly as in CI, so lints match.

# Same flags as the CI `env:` block: any rustc, clippy or rustdoc warning fails. RUSTDOCFLAGS
# replaces `build.rustdocflags` in .cargo/config.toml, so the KaTeX header is repeated here.
export RUSTFLAGS := "-D warnings"
export RUSTDOCFLAGS := "-D warnings --html-in-header regulate/katex-header.html"

# List recipes.
default:
    @just --list

# Every CI job, in order.
ci: fmt clippy test coverage rustdoc doc-lint api-audit user-guide bare-metal

# rustfmt: check formatting.
fmt:
    cargo fmt --all --check

# Apply formatting (not a CI job; the fix for a failing `fmt`).
fmt-fix:
    cargo fmt --all

# clippy: the full feature matrix.
clippy: clippy-default clippy-no-std clippy-no-std-alloc clippy-no-std-libm clippy-serde

# clippy (default)
clippy-default:
    cargo clippy --workspace --all-targets

# clippy (no_std)
clippy-no-std:
    cargo clippy --workspace --all-targets --no-default-features

# clippy (no_std + alloc)
clippy-no-std-alloc:
    cargo clippy --workspace --all-targets --no-default-features --features alloc

# clippy (no_std + libm)
clippy-no-std-libm:
    cargo clippy --workspace --all-targets --no-default-features --features libm

# clippy (serde)
clippy-serde:
    cargo clippy --workspace --all-targets --features serde

# test (unit tests, property tests and doctests)
test:
    cargo test --workspace
    cargo test -p regulate --features serde

# coverage: unit and property tests of the core, gated at 90% (tarpaulin.toml). Report in
# target/coverage/tarpaulin-report.html. Needs `cargo install cargo-tarpaulin`.
coverage:
    CARGO_PROFILE_TEST_OPT_LEVEL=0 cargo tarpaulin --config tarpaulin.toml

# rustdoc
rustdoc:
    cargo doc --workspace --no-deps

# doc comments: every public item follows the template in AGENTS.md ("Doc comments").
doc-lint:
    cargo xtask doc-lint

# public API audit: no unapproved crate in the API (design.md decision 12). Needs a nightly
# toolchain and `cargo install cargo-public-api`. CI also reports an API diff and semver check.
api-audit:
    cargo +nightly public-api -p regulate --all-features --simplified > target/public-api.txt
    cargo xtask api-audit target/public-api.txt

# user guide (mkdocs), strict build.
user-guide:
    uvx --with-requirements docs/requirements.txt mkdocs build --strict

# bare metal (thumbv7em-none-eabihf): any std use in the core fails to link.
bare-metal:
    cargo build -p regulate --no-default-features --features libm --target thumbv7em-none-eabihf
    cargo build -p regulate --no-default-features --features libm,serde --target thumbv7em-none-eabihf
