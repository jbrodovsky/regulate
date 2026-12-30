# Contributing to regulate

Thanks for your interest in **regulate**. This guide covers how to set up, what the code has to
look like, and what a pull request needs before it can merge.

Before starting on anything large, read the [README](README.md), especially the thesis, the
[scope and non-goals](README.md#scope-and-non-goals), and the design principles. Some work is
outside v1 scope on purpose, such as state estimation (that is `estimate`'s job), guidance,
system identification and domain-specific vehicle models. If you want to propose something like that, or change a public trait,
open an issue first so we can agree on the shape before you write the code.

## Ways to contribute

- **Report a bug**, using the bug report issue form. A reachable panic in library code is always
  a bug.
- **Propose a feature or controller**, using the feature request form. Equations are welcome.
- **Improve the docs**: the rustdoc, or the user guide in [`docs/`](docs/).
- **Add a worked example** from a new domain, in `regulate-examples`. Examples that reuse the same
  building blocks are the best demonstration of the thesis.
  [AGENTS.md § Examples and the user guide](AGENTS.md#examples-and-the-user-guide) has the
  conventions.
- **Send a pull request** for an open issue.

For security vulnerabilities, follow [SECURITY.md](SECURITY.md) and don't open a public issue.

## Setup

- **Rust:** the toolchain is pinned in [`rust-toolchain.toml`](rust-toolchain.toml). With
  [rustup](https://rustup.rs) installed, the first `cargo` command in the repo installs the
  pinned version, its components (clippy, rustfmt, rust-src) and the `thumbv7em-none-eabihf`
  target. Use the pinned toolchain: pedantic and nursery lints change between releases, so any
  other version will disagree with CI.
- **[just](https://github.com/casey/just)** runs the task recipes in the [`justfile`](justfile).
- **[uv](https://docs.astral.sh/uv/)** builds the MkDocs user guide (`just user-guide`). Preview
  it with `just serve`.
- **[cargo-tarpaulin](https://github.com/xd009642/tarpaulin)** measures coverage
  (`just coverage`): `cargo install cargo-tarpaulin`.
- **[cargo-deny](https://github.com/EmbarkStudios/cargo-deny)** checks dependency licenses and
  advisories (`just deny`, `just audit`): `cargo install cargo-deny`.
- **The rest of `just ci`**, QEMU for the firmware among it, is in the README under
  [Running the full CI locally](README.md#running-the-full-ci-locally).

## Before you open a pull request

Run the full CI suite locally:

```bash
just ci
```

`just ci` mirrors [`.github/workflows/ci.yml`](.github/workflows/ci.yml) job for job:

| Recipe       | Checks                                                                 |
| ------------ | ---------------------------------------------------------------------- |
| `fmt`        | `rustfmt` formatting (fix with `just fmt-fix`)                         |
| `deny`       | cargo-deny: no GPL, LGPL or AGPL, crates.io sources only ([`deny.toml`](deny.toml)) |
| `clippy`     | clippy across the feature matrix: default, `no_std`, `+alloc`, `+libm` |
| `test`       | unit tests, property tests and doctests                                |
| `examples`   | every example runs and stays within the bounds it states               |
| `coverage`   | line coverage of the core with cargo-tarpaulin, at least 90%           |
| `rustdoc`    | `cargo doc` with every rustdoc lint denied                             |
| `doc-lint`   | `cargo xtask doc-lint`: every public item follows the doc template     |
| `api-audit`  | no type of an unapproved crate in the public API                       |
| `semver`     | no breaking change since the last release that the version doesn't declare |
| `user-guide` | strict MkDocs build of the user guide                                  |
| `bare-metal` | the core and both example firmwares build for `thumbv7em-none-eabihf`  |

Every warning is an error, both locally and in CI. Run `just` with no arguments to list all
recipes, so you can run one job at a time.

## Test coverage

`just coverage` (CI job `coverage`) measures line coverage of the `regulate` crate with
cargo-tarpaulin and fails below 90%. Settings live in [`tarpaulin.toml`](tarpaulin.toml).

- **What it counts:** unit tests, property tests and the integration tests in `regulate/tests/`.
- **What it doesn't:** doctests. Tarpaulin measures them only on nightly, and the toolchain is
  pinned to stable. A line exercised only by a doctest shows as uncovered; add a unit test only
  if the branch matters, such as an error path or the unchanged-on-`Err` contract.
- **Reading the report:** open `target/coverage/tarpaulin-report.html` (in CI, download the
  `coverage-report` artifact). Red lines never ran. Most gaps worth closing are `ControlError`
  branches.
- **Exclusions** need a real reason and a comment, in the same spirit as lint relaxations. Don't
  exclude code to reach the number.

## Code rules

[AGENTS.md](AGENTS.md) holds the full rules, and it is the source of truth. In short:

- **Code reads like the equations.** Put the equation in a doc comment above the code that
  implements it. Name variables after the quantity they represent, not the symbol: `state`, not
  `x`; `covariance`, not `p`.
- **No panics in library code.** Don't use `unwrap`, `expect`, `panic!`, `todo!`,
  `unimplemented!` or `[]` indexing. Return a `ControlError` instead. Tests are exempt.
- **No `unsafe`.** It is forbidden workspace-wide.
- **The core is `no_std`.** Anything that needs allocation goes behind the `alloc` feature.
- **Lints are relaxed only in `[workspace.lints]`** in [`Cargo.toml`](Cargo.toml), with a
  comment giving the reason. Never use `#[allow]` at a call site.
- **Prefer larger single-file modules** (`foo.rs`). Move to a `foo/` directory only when several
  submodules are clearly coming.
- **Keep the MSRV in sync.** If the toolchain changes, `rust-toolchain.toml`, `rust-version` in
  `Cargo.toml` and `msrv` in `clippy.toml` all change together. Raising the MSRV is a breaking
  change.

### Documentation

Every public item follows the doc-comment template in
[AGENTS.md § Doc comments](AGENTS.md#doc-comments): a summary line, `# Arguments`, `# Returns`,
`# Errors`, then a runnable `# Examples` block that asserts something. Equations are KaTeX
(`$...$` inline, ` ```math ` blocks for display). `cargo xtask doc-lint` enforces the structure.
Never use ` ```ignore ` doctests.

### Public traits and design decisions

Read [docs/design.md](docs/design.md) before changing a public trait, and record any new design
decision there in the same pull request.

### Verification

Correctness is verified, not claimed. A new controller merges only with evidence that it does
what its equation says, following the README's
[verification strategy](README.md#verification-strategy):

- **Analytic ground truth:** closed-loop poles, reference LQR gains, or the continuous frequency
  response of a discretized compensator.
- **Closed-loop metrics:** step-response rise time, overshoot, settling time and steady-state
  error on the canonical plants in `regulate::plants`.
- **Safety properties:** `proptest` checks that outputs stay finite and within limits, that the
  integrator does not wind up under saturation, and that a failed step leaves the controller
  unchanged.

## Pull requests

- Keep each pull request to one logical change, and explain *why* it is needed as well as what
  it changes.
- Add an entry under `## [Unreleased]` in [CHANGELOG.md](CHANGELOG.md) for any user-visible
  change.
- Fill in the checklist in the pull request template.

## Versioning

`regulate` follows [Semantic Versioning](https://semver.org/), with the same rules as
[`estimate`](https://github.com/jbrodovsky/estimate/blob/main/CONTRIBUTING.md#versioning).

nalgebra is part of the public API: gains, states and models are its types, and `regulate` re-exports the
crate. Moving to a semver-incompatible release of nalgebra is therefore a breaking change for `regulate`.
Both are 0.x, and `regulate` stays 0.x at least until nalgebra is not
([design.md, decision 16](docs/design.md)).

CI runs [cargo-semver-checks](https://github.com/obi1kenobi/cargo-semver-checks) against the latest release on
crates.io, so an accidental breaking change fails. The first pull request with an intended one raises the minor
version in `Cargo.toml`. The check does not notice a new nalgebra version.

### What a release may change

A patch release (0.x.**y**) never breaks code that compiles, and only fixes bugs or adds things. A minor
release (0.**x**.0) may break it. Every such change is listed in the changelog under **Breaking**, with what to
write instead. A change that is only a nicer name isn't worth a break on its own.

These can change in any release, so don't depend on them:

- **Last digits.** Results stay the same within rounding, not bit for bit. The same build on the same target
  does give the same bits for the same input.
- **Which error.** An input that fails may fail with a more fitting `ControlError`. New variants may appear, as in
  every enum marked `#[non_exhaustive]`.
- **`Debug` output** and the text of error messages.
- **Size and speed** of a controller.

Raising the minimum Rust version takes a minor release.

## Releasing

The [`Publish`](.github/workflows/publish.yml) workflow uploads `regulate` to crates.io. Nothing is
published from a desktop.

1. In a pull request, set the new version in `Cargo.toml` and `CITATION.cff`, run `cargo check` so
   that `Cargo.lock` follows, and move the `## [Unreleased]` entries in `CHANGELOG.md` under
   `## [x.y.z] - date`. Every dependency has to be on crates.io, not git.
2. Merge it, and wait for CI on `main`. To check the package first, run the `Publish` workflow by
   hand from the Actions tab; that never uploads.
3. Create a GitHub release with the new tag `vx.y.z` on `main`, or push the tag.
4. The workflow runs CI and a dry run, and checks that the tag, the manifest and the changelog agree.
   Then it waits: approve the `release` environment in the workflow run, and it publishes.

A version on crates.io can be yanked but never replaced, so fix a bad release with a new one.

## Code of conduct

Everyone taking part is expected to follow the [Code of Conduct](CODE_OF_CONDUCT.md).

## License

Unless you explicitly state otherwise, any contribution intentionally submitted for inclusion in
the work by you, as defined in the Apache-2.0 license, shall be dual licensed under the
[MIT](LICENSE-MIT) and [Apache-2.0](LICENSE-APACHE) licenses, without any additional terms or
conditions.
