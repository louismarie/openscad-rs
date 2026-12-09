    # openscad-rs

    > **Independent clean-room Rust reimplementation targeting compatibility with openscad/openscad (C++/CGAL).**
    > Not affiliated with or endorsed by the upstream project or trademark holders.

    Parallel Rust `.scad` compiler and CSG mesh engine compatible with OpenSCAD scripts.
    **Why:** OpenSCAD CSG rendering and previewing stalls on complex parametric models, loops, and high-`$fn` meshes.

    ---

    ## Copy-Paste Prompt to Accelerate Development (Claude Code / Codex / Gemini CLI / Antigravity / Cursor)

    Paste this prompt directly into your coding agent after cloning the repo to implement the next highest-impact feature and prove 100% parity automatically:

    ```text
    Clone and work on https://github.com/louismarie/openscad-rs.

    1. Read AGENTS.md, PARITY.md, and parity/manifest.json first.
    2. Run `./scripts/verify-parity.sh` to see the current parity score, failing/unimplemented cases, and stability checks.
    3. Pick the highest-priority unimplemented parity category from PARITY.md (or add real edge-case fixtures recorded from the upstream oracle: `openscad -o out.stl input.scad`).
    4. Implement the missing behavior in pure, idiomatic Rust inside `crates/openscad_rs-core` and wire it into `crates/openscad_rs-cli`:
       - Zero `unsafe` code, zero `.unwrap()`/`.expect()` in library code, deterministic outputs.
       - Add unit tests, proptest fuzz/property tests, and differential parity cases proving exact behavioral equivalence.
    5. Run `./scripts/verify-parity.sh` (which runs `cargo fmt --check`, `cargo clippy --workspace --all-targets -- -D warnings`, `cargo test --workspace`, the differential parity harness, and updates `PARITY.md`).
    6. Do not mark the task done until every gate passes with zero regressions. Open a PR with the before/after PARITY.md diff and benchmark numbers (`./scripts/bench.sh`).
    ```

    ---

    ## Parity & Stability Verification Harness

    Every feature in this repository is gated by a **differential parity harness** (`crates/openscad_rs-parity`) and **property-based stability tests** (`proptest`):

    - **Oracle:** Official `openscad` CLI oracle comparing compiled STL meshes (bounding box, signed volume, surface area, watertightness, manifold invariants, and exact AST/expression evaluation)
    - **Modes:**
      - `cargo run -p openscad_rs-parity -- verify` — runs the Rust engine against all recorded fixtures & invariants, regenerates `PARITY.md` and `parity/parity-report.json`.
      - `cargo run -p openscad_rs-parity -- verify --live-oracle` — runs both the upstream oracle and the Rust binary side-by-side and diffs outputs/side-effects directly.
      - `./scripts/verify-parity.sh` — full local & CI quality gate (`fmt`, `clippy -D warnings`, unit tests, `proptest` fuzzing, parity harness).
      - `./scripts/bench.sh` — reproducible latency and peak-RSS comparison against upstream.

    ### Parity Matrix Targets

    - [ ] Full `.scad` lexer, parser, and evaluator: variables, functions, modules, `for`/`if`/`let`, list comprehensions, `include`/`use`, `$fn`/`$fa`/`$fs`
- [ ] 3D primitives (`cube`, `sphere`, `cylinder`, `polyhedron`) & 2D primitives (`square`, `circle`, `polygon`) + `linear_extrude`/`rotate_extrude`
- [ ] Transforms: `translate`, `rotate`, `scale`, `mirror`, `multmatrix`, `hull`, `minkowski`, `offset`
- [ ] Exact CSG booleans: `union`, `difference`, `intersection` producing watertight manifold meshes
- [ ] STL (binary + ASCII), OBJ, 3MF, and SVG export parity + CLI flags (`-o`, `-D`, `--export-format`)
- [ ] Differential geometric gate against upstream `openscad` CLI (AABB, volume, surface area, manifold check)

    See [PARITY.md](./PARITY.md) for the live auto-generated scoreboard.

    ## Workspace Layout

    ```text
    openscad-rs/
    ├── crates/
    │   ├── openscad_rs-core/     # Pure Rust engine + unit tests + proptest fuzzing
    │   ├── openscad_rs-cli/      # Drop-in CLI binary (`openscad-rs`)
    │   └── openscad_rs-parity/   # Differential oracle runner, normalizers, PARITY.md generator
    ├── parity/
    │   ├── manifest.json          # Fixture registry, categories, tolerances
    │   └── fixtures/              # Real inputs & golden oracle outputs
    ├── scripts/
    │   ├── verify-parity.sh       # Complete verification gate (used by CI & agents)
    │   └── bench.sh               # Upstream vs Rust performance & RSS benchmark
    ├── AGENTS.md                  # Rules & workflow for AI coding agents
    ├── PARITY.md                  # Auto-generated parity scoreboard
    └── .github/workflows/ci.yml   # Automated CI gate
    ```

    ## Quickstart

    ```bash
    cargo test --workspace
    ./scripts/verify-parity.sh
    ```

    ## License

    [MIT](./LICENSE)
