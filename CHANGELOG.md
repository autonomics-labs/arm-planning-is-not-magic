# Changelog

All notable changes to this project will be documented in this file.

## [Unreleased]


## [0.9.0] - 2026-12-07

- One numbered course: chapter N is `docs/NN_*` plus its notebook and demos. Docs, notebooks and demos are renamed to match (`demos/00_start_here.py` is the entry point; appendices `A1`/`A2`, with the `seidel` typo fixed), and every link, Colab badge, test path and the README course map follow the new names (#38)
- New chapter 02, forward kinematics: homogeneous transforms along the real URDF chain, the geometric Jacobian, manipulability and singularities, with a notebook and tests (#38)
- Course figures in `docs/figures/` are regenerated deterministically from the real code by `tools/make_figures.py`; a CI `figures` job runs `--check` so they can't drift (#38)
- Every chapter follows one shape: "At a glance", figures with alt text, "Run it" (Colab badge and verified demo commands), "Break it" experiments with measured results, "Check yourself", exercises, and Previous/Next links (#38, #39)
- Auto-checked exercises for chapters 01 to 09 (`python -m exercises check NN`, or pytest) with fix-it hints and untouched stubs reported as "waiting"; reference solutions in `exercises/solutions/`; three scored challenges against par (`python -m exercises challenge`: fewest collision checks, shortest path, fastest trajectory within limits); a CI `exercises` job proves the solutions pass (#39)
- Add `demos/10_tracking_controller.py` for chapter 10: a 1 kHz joint-space PD + feedforward controller tracking a TOPP-RA trajectory, with `--no-feedforward`, `--waypoint-dt` and `--latency` flags showing how execution degrades a perfect plan (#38, #39)
- Demos 07 and 09 print the numbers their chapters quote: demo 07 runs plan, smooth and time on a seeded scene with `--mode`, `--shortcut-iterations` and `--v-max` flags; demo 09 times one path with TOPP-RA (smooth and stop) and Ruckig, with `--j-max` and `--a-max` flags; demo 07's plot tour shortcuts first, so its TOPP-RA vs Ruckig comparison is fair
- `ToppraTimeParameterizer` documents that limits hold exactly at TOPP-RA gridpoints and can overshoot about 6 % between them on sharp corners
- Docs and metadata point at the new home, `autonomics-labs/arm-planning-is-not-magic`
- Add a Sponsor button (`.github/FUNDING.yml`) for the autonomics-labs and sshaizkhan GitHub Sponsors listings
- Issue chooser sends questions to Discussions Q&A (blank issues off); release-check is covered by a test showing Dependabot PRs (no box, no version change) pass as `none`; the 0.7.0 section now lists all of that round's changes (#36, #41, #42, #43); Dependabot no longer proposes Ubuntu base-image bumps (upgraded by hand, LTS to LTS)
- Update pre-commit-hooks to v6.0.0 (#64)


## [0.8.0] - 2026-12-07

- Releases travel inside the pull request: `python .github/scripts/release.py bump <patch|minor|major>` sets the version and moves the [Unreleased] entries into a version section, the `release-check` job verifies the PR's release box against them, and Post-Merge only tags and publishes a GitHub Release, never pushing to master (#26)


## [0.7.0] - 2026-12-07

- Replace mismatched OPW IK with exact UR-specific closed-form IK, verified singular/unreachable handling, and executed teaching examples (#33).
- Derive robot geometry, limits and capsule radii from one URDF; simplify the model interface and reduce FK/collision-query allocations (#40).
- Rewrite collision checking as readable capsule-distance code (exact sphere/box, searched cylinder, broadphase + narrowphase), add a floor check and self-collision with a geometric allowed-collision rule, use URDF capsule radii, raise errors instead of reporting them as collisions, bound the collision log, and fix a missed-collision bug in the old box test (#42)
- Add from-scratch NumPy planners (`rrt`, `rrt_connect`, `rrt_star`, `prm`, `ScratchPlanner`) on `JointStateSpace` with seeded `np.random.Generator` and `on_event` hooks (#36)
- Standardize 3D visualization on Meshcat: remove PyBullet demos 06/07 and `pybullet_visualizer.py`, dedupe demo helpers via shared `Scene`/`benchmark`, add `--headless` mode, and terminate owned Meshcat `zmqserver` subprocesses on exit (#41)
- TOPP-RA times paths as one smooth curve by default (no stop at every waypoint); mode="stop_at_waypoints" is the explicit fallback; smooth_path checks the curve against collisions and joint limits; docs 05/06/07/11, notebook 04 and the README example updated (#43)
- Package the UR5 URDF in wheels, remove the PyBullet extra and mentions, run every demo headless in CI, add the collision-shape contributor guide (#40, #41, #42)


## [0.6.2] - 2026-12-07

- Rewrite README as a runnable learner front page: one-command install, deterministic first example, course map, demo/notebook tables with Colab badges, references and citation; remove false claims and the stale file tree (#50)


## [0.6.1] - 2026-12-07

- Repair and re-execute all four notebooks with saved plot outputs, correct link-based C-obstacles and waypoint-preserving Ruckig exercises, add Colab setup and notebook execution CI, and cover geometry/rendering regressions (#37).
- Correct OPW/UR5 accuracy claims in doc 02 and notebook 02 with measured position errors and independent FK validation; keep the IK solver replacement pending (#33, documentation only).


## [0.6.0] - 2026-12-07

- Consolidate all real OMPL planners into `planners/ompl.py` (`PLANNERS`, `OMPLPlanner`, `benchmark`, `compute_path_length`) with `ompl.util.RNG.setSeed` support and drop the fake `BiTRRT`/`EST` classes (#35)
- Wire Demo 08's drawn obstacles into `ShapeCollisionManager` and print the live Meshcat `viz.url` in Demos 09 and 10 (#41)


## [0.5.0] - 2026-12-07

- Add Code of Conduct, CITATION.cff and issue forms; fill in the LICENSE holder; fix CHANGELOG ordering and add the missing 0.3.0 section (#44)
- One-line install `pip install -e ".[all]"` with OMPL from pip wheels; new planning/all/notebooks extras, scipy declared, PyBullet optional; setup guide and Docker docs/Makefile fixed; CI runs the full suite with OMPL on Linux (3.10-3.13) and macOS (#34)


## [0.4.0] - 2026-12-07

- Post-merge only bumps for a checked version box, fails on more than one, and pushes the bump commit and tag atomically (#24)
- CI lint runs pre-commit on all files with ruff 0.17.6 pinned in one place; lint fixes in notebooks, docs and tests, including a syntax error in notebook 03 (#25)
- Post-merge runs only after CI succeeds on master (workflow_run) (#26)
- Publish a GitHub Release with sdist and wheel for every version bump; CI checks the package builds (#27)
- Test on Python 3.10, 3.11 and 3.12; Docker job deliberately covers numpy 1.x, pip jobs numpy 2.x (#28)
- Docker CI job uses the buildx GitHub Actions layer cache; .dockerignore now applies (#29)
- Cancel superseded PR runs, cache pip, slim test extra, coverage summary (#30)
- Read-only default token, SHA-pinned actions, Dependabot for actions, pre-commit, pip and docker (#31)


## [0.3.2] - 2026-12-07

- Reject colliding smoothing splines and validate a corner-preserving linear fallback; raise when the original path is blocked (#13).
- Preserve every Ruckig waypoint and straight joint-space segment using shared scalar progress and full stops (#14).
- Reject invalid IK candidate sets and check collisions in distance order with early exit (#15).
- Preserve TOPP-RA polyline corners without joint-limit or output-spline acceleration overshoot (#16).
- Reject invalid Ruckig intervals, limits, and paths; replace the unbounded update loop with duration-bounded offline sampling (#17).
- Include exact Ruckig final configurations and continuous durations, including motions shorter than a sample interval (#18).
- Speed up smoothing with midpoint-first collision checks, cached deltas, in-place shortcut deletion, and vectorized cumulative distances (#21).
- Remove duplicated parameterization contract tests and their F811 redefinition errors (owned test cleanup for #25).


## [0.3.1] - 2026-12-07

- Add upper-arm endpoint and wrist_1/2/3 URDF collision capsules to `URDFKinematics.link_positions` and `ShapeCollisionManager._link_radii` (#11)
- Replace 11-point capsule sampling in `Box` and `Cylinder` with exact analytic segment-to-primitive distance checks and scalar `Sphere.check_capsule` (#12)
- Cache typed shape dispatch, scene-wide AABB broadphase, and unpacked scalar coordinates in `ShapeCollisionManager.in_collision` (#19)
- Precompute static URDF frame rotations and use a scalar 3x3 chain walk in `URDFKinematics` (#20)
- Use scalar 4-branch IK and shared FK intermediates in `OPWKinematics` (#22)
- Vectorize `JointStateSpace.discretize` and scalarize `JointStateSpace.within_limits` and `UR5RobotModel.distance` (#23)


## [0.3.0] - 2026-06-03

- Add MeshcatVisualizer with FK, trajectory replay, color-coded trails, and link label support
- Add link_transforms() to URDFKinematics for per-link forward kinematics
- Add demo 08: basic meshcat browser visualization
- Add demo 09: collision-aware planning with meshcat
- Add demo 10: multi-planner comparison with --execute flag and immediate per-planner feedback
- Fix RRT paths via pre-TOPP-RA shortcut smoothing (200 iterations)
- Fix approximate OMPL solutions rejected via hasExactSolution() check
- Fix RRT* with goal_bias=0.2 and 4x timeout multiplier for single-tree planners
- Fix lazy-load PyBullet/Meshcat visualizers to suppress pybullet banner at import
- Fix planner typos: OMPLESTPLanner -> OMPLESTPlanner, OMPLKPiece1Planner -> OMPLKPIECE1Planner
- Fix API call bugs in demos 04, 08, 09
- Fix Docker setup: meshcat ports, mesa-utils, matplotlib TkAgg backend, docker-compose version field
- Add API contract and demo smoke tests


## [0.2.2] - 2026-05-31

- Fix OMPL Python bindings compatibility for Ubuntu 22.04 system package
- Add CI job to run OMPL tests inside Docker


## [0.2.1] - 2026-05-30

- Fix post-merge workflow: retry PR detection up to 5x with 3s delay to handle GitHub API lag
- Backfill PR6 FK fix changelog entries into [0.2.0] section


## [0.2.0] - 2026-05-30

- Fix UR5 FK: replace OPW approximation with URDFKinematics that walks the exact URDF joint chain
- Add core/kinematics/urdf_kinematics.py with URDFKinematics class
- UR5RobotModel.fk() and link_positions() now match PyBullet at floating-point precision (0.0000mm error)
- Correct OPW parameters: a1=0.0, b=0.01615, offsets=[0,-π/2,0,0,0,0], sign_corrections=[1,1,-1,1,1,1]
- OPW retained as _opw_kinematics for IKSolver use in demos
- Add .github/PULL_REQUEST_TEMPLATE.md with description, type checkbox, changelog block, and testing checklist
- Add .github/workflows/post-merge.yml: auto-bumps version in pyproject.toml and appends changelog entries on merge to master
- Post-merge workflow supports manual retrigger via workflow_dispatch


## [0.1.0] - 2026-05-30

### Changed
- Refactored all 7 OMPL planners to inherit `BaseOMPLPlanner` — each planner is now ~20 lines focused on the algorithm, not boilerplate
- `CollisionManager` is now a proper ABC with `@abstractmethod`
- `ShapeCollisionManager` now checks all 5 link positions (base, shoulder, elbow, wrist, EE), not just the end-effector
- Removed `SimpleSelfCollisionManager` placeholder
- Fixed monkey-patching anti-pattern in all demos — use `robot.set_collision_manager()` consistently
- Added `n_samples` parameter to `ToppraTimeParameterizer` (default: 100)
- Added `link_positions(q)` to `RobotModel` interface and UR5 implementation via OPW

### Added
- `tests/` — pytest suite with 5 test files covering all major modules
- `notebooks/` — 4 interactive Jupyter notebooks
- `docs/00_setup.md` — installation guide
- `docs/11_path_smoothing.md` — explains shortcutting and spline fitting
- Exercises sections in all 10 concept docs
- `CONTRIBUTING.md`, `CHANGELOG.md`
- GitHub Actions CI (lint + test without OMPL)
- `.pre-commit-config.yaml`
