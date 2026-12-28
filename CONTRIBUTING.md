# Contributing

## Commit conventions

This repository uses Conventional Commits via `cocogitto`.

Format:

```text
type(scope)!: short imperative summary
```

Rules:

- Use a type from the conventional set: `feat`, `fix`, `docs`, `refactor`, `perf`, `test`, `build`, `ci`, `chore`, `style`, `revert`.
- Keep the scope short and domain-based when useful, for example `dcc`, `net`, `display`, `hw`, `docs`.
- Write the subject in the imperative mood.
- Keep the subject lowercase after the colon.
- Do not end the subject with a period.
- Use `!` only for breaking changes.
- Put details in the body when the change is not obvious from the subject alone.

Examples:

```text
feat(dcc): add packet validation for service mode writes
fix(net): handle empty UDP keepalive frames
docs(hw): clarify GPIO2 signal path
refactor(engine): split packet scheduling from RMT encoding
```

Tools:

- Create a compliant commit with `cog commit`.
- Validate a range with `cog check origin/main..HEAD`.
- Install the local git hook with `cog install-hook`.

## Pull requests

- Keep changes scoped to one logical change.
- Include verification evidence for firmware, host tests, and hardware where relevant.
- Prefer small follow-up commits over one large mixed commit.

## Embedded web pages

Edit the HTML and CSS in `crates/dcc-web/pages/`. Open the HTML directly
in a browser to preview the styles. Cargo embeds minified CSS in the
firmware at build time. Node.js is used only for the CSS quality check.

Run `bash scripts/check-all.sh stylelint` with Node.js 22 installed
to check the styles locally.

## Firmware releases

Firmware tags use `fw-vMAJOR.MINOR.PATCH`. PCB tags have a separate
namespace. The firmware package version is the version reported by the OTA
service. Choose a version greater than any installed bench build, since OTA
rejects equal and older versions.

On a clean release branch based on main, use Cocogitto and cargo-edit (which
provides `cargo set-version`):

```sh
cog bump --auto --dry-run
cog bump --version 1.2.0
```

Replace the example version with the intended release version. The bump hook
updates the firmware package manifest and lockfile, and Cocogitto generates
the changelog, bump commit and local tag. Review the bump in a pull request.
Publish the firmware tag only after the release commit is merged and verified.
For a release, build the selected feature configuration from the tagged
commit, verify the ISR RAM gate and sign the application image with the
offline OTA signing key. Publish the signed package and its SHA-256 digest
with the GitHub release. Record the board revision and feature configuration.
