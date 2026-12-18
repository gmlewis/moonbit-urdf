# Project Agents.md Guide

This is a [MoonBit](https://docs.moonbitlang.com) project: `gmlewis/urdf`, a
typed URDF model, parser/serializer, inertia/kinematics library, and ROS package
bundle exporter.

## Project Structure

- MoonBit packages are organized per directory. Each directory has a `moon.pkg`
  file listing its dependencies, blackbox tests ending in `_test.mbt`, and
  whitebox tests ending in `_wbtest.mbt`.
- The toplevel `moon.mod` lists the module metadata and dependencies.
- Keep the root workspace as the only `moon.mod` unless a separate module is
  genuinely required by a large external dependency.

## Architecture

- `types.mbt` / `builders.mbt`: immutable typed URDF model and fluent builders.
  Every builder returns a new value; never mutate shared state.
- Units: builder APIs that take dimensions use meters for URDF values; helpers
  with `_mm` / `from_mm_deg` names accept millimeters and degrees. Preserve that
  boundary.
- `mate.mbt`: mate-connector snapping and joint construction. The canonical
  `MateConnector` / `MatePair` types live in
  `gmlewis/step/components/common`; this package aliases them. Joint axes follow
  the shared `MatePair::resolve` anti-parallel convention.
- `xml.mbt` / `parse.mbt`: deterministic serialization and lossless parsing.
  Unknown elements are preserved in `extra` fields and must survive a
  round-trip.
- `inertia.mbt`: analytical inertia, triangle-mesh inertia, Parallel Axis
  Theorem, and `Inertial::combine`.
- `diagnostics.mbt`: topological and physical validation. Do not weaken checks
  to make a fixture pass; fix the model or the diagnostic.
- `bundle.mbt`: multi-file ROS 2 package export (`package.xml`,
  `CMakeLists.txt`, URDF, MJCF, and mesh assets). Mesh assets are supplied as
  bytes or text by the caller.

## Coding convention

- All source code and markdown files should end in a newline.
- MoonBit code is organized in block style; each block is separated by `///|`.
  Block order is irrelevant.
- Prefer functional-style programming:
  - Use `map`, `filter`, `fold`, etc., over manual `for i = 0...` loops.
  - For simple iteration, use `for x in array { ... }` or `for i in 0..<n { ... }`.
  - Use explicit parentheses in ranges so `moon fmt` cannot change the logic:
    `0..<(n - 1)`.
- Keep deprecated blocks in a file named `deprecated.mbt` in each directory.
- Keep filenames relatively short and consistent; 30+ characters is long.
- Keep `using` statements lexicographically sorted.
- Keep imports in `moon.pkg` and dependencies in `moon.mod` sorted
  lexicographically.

## Tooling & Verification

- `moon fmt` formats the code.
- `./test-all.sh` runs `moon fmt`, `moon info`, and the unit tests. Run it
  frequently.
- **Pure-MoonBit CI invariant (`check.yml`)**: `check.yml` (and `moon test`)
  must remain pure-MoonBit with no external CAD kernel (`occt-draw`, `DRAWEXE`,
  `solidcraft-cli`, or Python OCP) and stay pinned to `ubuntu-24.04`.
- New repo automation (helper scripts, checkers, codemods) is written in
  MoonBit `.mbtx` script mode and run with `moon run scripts/<name>.mbtx`;
  import `gmlewis/urdf` for library logic instead of re-implementing it.
  Convert an existing Python/shell script only when you are already touching
  it and it has no OCCT/OCCT-subprocess dependency.
- `moon test -p gmlewis/urdf/scripts/validate-urdf` runs the validator
  self-tests.
- `moon run scripts/validate-urdf -- <file.urdf>` checks XML syntax, links,
  joints, topology, physics, and optionally mesh references
  (`--check-meshes --package-root <dir>`).
- Do not run `./update.sh`; it is a maintainer-only dependency update script.
- Do not add generated URDF/STEP/mesh artifacts to the repository; write
  temporary validation output to `/tmp`.

## Documentation & IDE

- `moon doc` builds a static site from `///` doc comments into
  `_build/doc/<module>/` (one HTML page per source file plus a sidebar and a
  copy of `README.md`). It **never fails** on missing docs, so coverage is
  enforced separately: `moon run scripts/check-doc-coverage --all` must
  print 0 problems. Serve the site locally with `moon doc --serve` (e.g.
  `moon doc --serve --bind 127.0.0.1 --port 3000`) and open the printed URL.
- `moon ide doc` is the fastest way to inspect API docs from a terminal:
  ```
  moon ide doc ''                        # symbols in the current package
  moon ide doc 'Robot'                   # the Robot type and its methods
  moon ide doc 'Robot::new'              # one constructor
  moon ide doc 'parse_urdf_from_string'  # one free function
  ```
  Also useful: `moon ide outline <file>`, `moon ide peek-def`,
  `moon ide find-references`, `moon ide hover`. Prefer these over ad-hoc
  grep for "where is/uses X".
- `moon info` regenerates `pkg.generated.mbti`. Review its diff like an API
  changelog; CI runs `moon info && git diff --exit-code`. Never hand-edit
  `.mbti` files.
- `README.mbt.md` is a symlink to `README.md`, making `README.md` both Markdown
  and a black-box test file whose fenced ` ```mbt check ` blocks run under
  `moon test`. Use `mbt nocheck` for snippets that must not execute.
- Every new `pub`/`pub(all)` declaration and every `pub(all)` field ships
  with a real `///` doc: state the contract, units, and error behavior, not
  a restatement of the name. New or non-obvious public APIs also get at
  least one `mbt check` doc example.

## Error Handling

- **CLI/Main**: Never use `println` for errors. Use `@cli.eprintln("msg")`
  followed by `abort("")` so the process exits non-zero and short-circuits shell
  chains.
- **Library**: Use `Result` or `raise` for internal logic errors.
