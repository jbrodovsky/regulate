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
ci: fmt deny clippy test examples coverage rustdoc doc-lint api-audit semver user-guide bare-metal qemu

# rustfmt: check formatting.
fmt:
    cargo fmt --all --check

# Apply formatting (not a CI job; the fix for a failing `fmt`).
fmt-fix:
    cargo fmt --all

# Rules and reasons are in deny.toml. Needs `cargo install cargo-deny`.
# dependencies: no GPL, LGPL or AGPL, crates.io sources only, one copy of the shared crates.
deny:
    cargo deny --locked check bans licenses sources

# Not in `just ci`: the Audit workflow runs it weekly and when dependencies change.
# Security advisories, yanked versions and unmaintained direct dependencies.
audit:
    cargo deny --locked check advisories

# clippy: the full feature matrix.
clippy: clippy-default clippy-no-std clippy-no-std-alloc clippy-no-std-libm clippy-serde

# clippy (default)
clippy-default:
    cargo clippy --workspace --all-targets

# The examples and the firmware are excluded from the no_std rows so their dependencies on the core
# do not unify extra features in; `bare-metal` lints the firmware for the target.
# clippy (no_std)
clippy-no-std:
    cargo clippy --workspace --exclude regulate-examples --exclude regulate-firmware --exclude regulate-motor-drive --exclude regulate-benchmarks --all-targets --no-default-features

# clippy (no_std + alloc)
clippy-no-std-alloc:
    cargo clippy --workspace --exclude regulate-examples --exclude regulate-firmware --exclude regulate-motor-drive --exclude regulate-benchmarks --all-targets --no-default-features --features alloc

# clippy (no_std + libm)
clippy-no-std-libm:
    cargo clippy --workspace --exclude regulate-examples --exclude regulate-firmware --exclude regulate-motor-drive --exclude regulate-benchmarks --all-targets --no-default-features --features libm

# clippy (serde)
clippy-serde:
    cargo clippy --workspace --all-targets --features serde

# test (unit tests, property tests and doctests)
test:
    cargo test --workspace
    cargo test -p regulate --features serde
    cargo test -p regulate --no-default-features
    cargo test -p regulate --no-default-features --features serde

# examples: run every example; each exits non-zero if a result leaves its bounds.
examples:
    cargo build --release -p regulate-examples --examples
    for file in regulate-examples/examples/*.rs; do cargo run --quiet --release -p regulate-examples --example "$(basename "$file" .rs)" || exit 1; done

# Redraw every figure in the user guide (docs/examples/figures). Output is deterministic, so a diff
# means that a result changed.
figures:
    cargo build --release -p regulate-examples --examples
    for file in regulate-examples/examples/*.rs; do cargo run --quiet --release -p regulate-examples --example "$(basename "$file" .rs)" -- --figure > /dev/null || exit 1; done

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

# public API audit: no unapproved crate in the API (design.md decision 16). Needs a nightly
# toolchain and `cargo install cargo-public-api`. CI also reports an API diff.
api-audit:
    mkdir -p target
    cargo +nightly public-api -p regulate --all-features --simplified > target/public-api.txt
    cargo xtask api-audit target/public-api.txt

# The flags exported above are cleared: the path of the KaTeX header is relative to the workspace root,
# and cargo-semver-checks runs rustdoc from elsewhere.
# semver: no breaking change since the latest release on crates.io that the version doesn't declare.
# Needs `cargo install cargo-semver-checks`.
semver:
    RUSTFLAGS= RUSTDOCFLAGS= cargo semver-checks -p regulate --all-features

# user guide (mkdocs), strict build.
user-guide:
    uvx --with-requirements docs/requirements.txt mkdocs build --strict

# Not a CI job. Opening site/index.html directly doesn't work: the pages link to directories, which
# only a server turns into pages. `just serve 8123` picks another port. The snippets extension pulls
# code from the examples and the core's tests, so those are watched as well as docs/.
# Serve the user guide at http://localhost:8000/regulate/, rebuilding on save.
serve port="8000":
    uvx --with-requirements docs/requirements.txt mkdocs serve --livereload --dev-addr localhost:{{port}} --watch regulate-examples --watch regulate/tests

# Any std use in the core fails to link. Then the PID firmware example is linted for the target,
# built and measured.
# bare metal (thumbv7em-none-eabihf): the core and the PID firmware.
bare-metal:
    cargo build -p regulate --no-default-features --features libm --target thumbv7em-none-eabihf
    cargo build -p regulate --no-default-features --features libm,serde --target thumbv7em-none-eabihf
    cargo clippy -p regulate-firmware --target thumbv7em-none-eabihf
    cargo build --profile firmware -p regulate-firmware --target thumbv7em-none-eabihf
    cargo clippy -p regulate-benchmarks --target thumbv7em-none-eabihf
    cargo clippy -p regulate-motor-drive --target thumbv7em-none-eabihf
    cargo build --profile firmware -p regulate-motor-drive --target thumbv7em-none-eabihf
    size -A target/thumbv7em-none-eabihf/firmware/regulate-firmware target/thumbv7em-none-eabihf/firmware/regulate-motor-drive

# Needs `qemu-system-arm` (Debian and Ubuntu: `sudo apt install qemu-system-arm`).
# Everything CI runs under QEMU.
qemu: qemu-firmware qemu-benchmarks

# PID firmware under QEMU (Cortex-M4F), checked against the same loop on the host.
qemu-firmware:
    cargo build --profile firmware -p regulate-firmware --target thumbv7em-none-eabihf
    timeout 300 qemu-system-arm -machine mps2-an386 -nographic -semihosting-config enable=on,target=native -icount shift=0 -kernel target/thumbv7em-none-eabihf/firmware/regulate-firmware > target/firmware-qemu.txt
    cat target/firmware-qemu.txt
    cargo run --release -p regulate-firmware -- --compare target/firmware-qemu.txt

# To accept an intended change, copy target/benchmarks-qemu.md over the baseline.
# Instructions per controller update under QEMU, checked against the table in the user guide.
qemu-benchmarks:
    cargo build --release -p regulate-benchmarks --target thumbv7em-none-eabihf
    timeout 300 qemu-system-arm -machine mps2-an386 -nographic -semihosting-config enable=on,target=native -icount shift=0 -kernel target/thumbv7em-none-eabihf/release/regulate-benchmarks > target/benchmarks-qemu.md
    cat target/benchmarks-qemu.md
    cargo run --release -p regulate-benchmarks -- --compare target/benchmarks-qemu.md regulate-examples/benchmarks/baseline.md
