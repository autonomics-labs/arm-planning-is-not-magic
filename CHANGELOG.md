# Changelog

All notable changes to this project will be documented in this file.

## [Unreleased]
- Add the `gentlest-trajectory` challenge to minimise peak joint acceleration within a 3.0 s deadline (#70).
- **DOI:** Zenodo archives each release; the concept DOI 10.5281/zenodo.25690391 (always the latest) is in `CITATION.cff`, the README's badges and Cite section, and the paper.


## [2.3.1] - 2026-12-27

- **Licenses and a JOSE paper:** the course text and figures are offered under MIT or CC BY 4.0 (`LICENSE-docs`, the official legal text; the code stays MIT only), with a third-party list in the README's License section and a note in CONTRIBUTING. `paper/paper.md` and `paper/paper.bib` are a draft learning-module paper for the Journal of Open Source Education.
- **Clips for chapters 13, 14 and 15:** `tools/videos.json` refreshed from the videos site (16 clips), and each of those chapters has its "Watch the N-second clip" line in "At a glance". The README says there is a clip for nearly every chapter (chapter 12 has none).
- **Site navigation:** a Previous | Next bar of two buttons at the top of every page below the home page (the footer keeps its own; on a phone the buttons read "Previous" and "Next" at the two edges), top-level tabs with a **Video clips** tab to the videos site, and a "Watch the short video clips" link beside "Try it now" on the home page. Each chapter's clip line moved from "Run it" into "At a glance".
- **Videos are labelled as short clips:** each chapter's line reads "Watch the 20-second clip" (the length is `duration_s` from `tools/videos.json`, written by `refresh_videos.py --links`; no length is shown when the list has none), and the README says so.


## [2.3.0] - 2026-12-26

- **2.3.0 in short:** an optional Advanced track (chapters 13 to 15: Informed RRT\*, optimisation-based planning beyond CHOMP, why production planners are so much faster), each with text, demo, figure and exercise; notebooks for chapters 11, 13, 14 and 15; and an opt-in live 3D view in the notebooks. Chapters 01 to 12, the appendices and the capstone are unchanged apart from the corrections listed below.
- **Live 3D view runs where a viewer can: local Jupyter, VS Code and JupyterHub.** Colab and JupyterLite show a one-line note instead of the view (see the notebook entry below).
- **CI flake fixes:** tests set one BLAS thread per test process so the two xdist workers stop fighting over the cores in scipy's SVD (`tests/conftest.py`); the slowest STOMP, TrajOpt-lite and figure tests are marked slow with a 300 s timeout or made faster, each figure has its own test and timeout, and chapter 14's demo 00 check runs once instead of in every class variant.
- **Dependency bumps:** ruff 0.17.6 to 0.17.8 (`pyproject.toml` and the pre-commit hook), pytest-xdist 3.8.0 to 3.9.0, `actions/upload-pages-artifact` v5.0.0 to v5.0.1, the `ompl` lower bound 2.0.1 to 2.0.3 (`pyproject.toml` and the requirements file), and the web tooling in `web/` (`@types/node` ^26.6.12, `jsdom` ^31.3.0, `typescript` ^7.1.2, `vite` ^8.4.4).

- **Notebook for chapter 11 (constrained and Cartesian motion):** `notebooks/11_constrained_motion.ipynb` walks through demo 11 a plot at a time (the four straight lines and where each stops, how far the tool leaves the line between solved poses, why uniform samples miss "upright", the plain planner's 138° tilt, then OMPL's atlas plan and what chapter 06's shortcut does to it) with a "change this and predict" cell and a last cell that checks every number against the chapter. It runs in the browser beta (its two OMPL cells skip themselves without OMPL), and `tools/build_lite.py`, the chapter page, the README row and the Notebooks nav list it.
- **Notebook for chapter 13 (Informed RRT\*):** `notebooks/13_informed_rrt_star.ipynb` runs demo 13's three variants on demo 00's scene, then takes the idea apart (the ellipsoid in 2-D with a check that every sample stays inside it, why the unit-ball radius is U^(1/n), the 6-D volume table, and a "change this and predict" cell on `informed` and `max_neighbors`), and ends with a cell that asserts every number the chapter quotes for seed 1. It takes about 10 s and runs in the browser beta. Demo 13 now takes `UR5OneTurn` from `demos/05_planners_3d.py` instead of `05_compare_planners.py`, which imports Ruckig and so could not load in the browser; the class is the same.
- **Live 3D view in notebooks (opt-in):** `ViserVisualizer.for_notebook()` (closes the kernel's previous viewer, so re-running a cell reuses the port) and `notebook_view()` (the viewer as an IFrame, through jupyter-server-proxy on JupyterHub and Binder). Notebooks 02, 03, 04, 06, 07, 09 and A5 end with two cells: `LIVE_VIEW = False` by default, so a normal run needs no viser and opens no server; set it to `True` in local Jupyter, VS Code or JupyterHub. In Colab and JupyterLite `live_view_problem()` prints a one-line "not supported" instead.
- **Chapter 15 notebook:** `notebooks/15_production_speed.ipynb` walks through demo 15 (batch against scalar checks, whole edges, the sphere model, and a change-and-predict cell), with a Colab badge and a run-in-your-browser (beta) badge.
- **Chapter 14 notebook:** `notebooks/14_optimization_planning.ipynb` walks through demo 14 (a disk in 2-D, which side each optimizer ends on, a change-and-predict cell, then the UR5 comparison) with a Colab badge. It is not in the browser beta, so the lite test now covers chapters 00–12 only.
- **Chapter 14 demo and figure (Advanced track):** `python demos/14_optimization_planning.py` compares CHOMP, STOMP and TrajOpt-lite on demo 00 (`--toy`: a disk on the straight line; `--windows`: the UR5 and a wall; `--sweep N`: reliability on random problems), plus `docs/figures/14_optimization_planning.png`.
- **Chapter 15, why production planners are so much faster (advanced):** `docs/15_production_speed.md`, in the Advanced nav group and the README table: batching, whole-edge checking, a sphere model and the trade it makes. Demo, figure and exercises were added earlier.
- **TrajOpt-lite (chapter 14):** `planners/trajopt.py` adds `trajopt` and `TrajOptPlanner`: sequential convex optimisation with each clearance linearised and kept above its margin, a trust region, a growing penalty and a swept check between waypoints. Like CHOMP, it reports success only when the course's checker passes every 0.01 rad.
- **STOMP (chapter 14):** `planners/stomp.py` adds `stomp_update`, `stomp_path` (STOMP on any cost, no gradient) and `stomp` / `StompPlanner` on the arm, using the same obstacle cost and final 0.01 rad check as CHOMP.
- **A1, Break it 4 corrected:** CHOMP from the sampled path is not stuck in the seed's valley, its 600-iteration budget stops it on the way (7.70 rad after 600, 3.98 after 3,000, 2.30 after 10,000, at the same cost). New `python demos/A1_chomp_ur5.py --budget` prints those numbers; the default run is unchanged.
- **Chapter 13, Informed RRT\* (advanced track):** `docs/13_informed_rrt_star.md`, in a new `Advanced` nav group and README table, with three glossary entries and a test that recomputes the chapter's volume table from `ellipsoid_volume_ratio`. Every other number is pasted from demo 13 or from the chapter's Break it script.
- **`ObstacleCost.cost` and `ObstacleCost.rows`:** two additive methods in `planners/chomp.py` for chapter 14: the obstacle cost without its gradient, and every clearance with its own Jacobian row. `gradient` is unchanged; a test checks both against it exactly.
- **Exercises for advanced chapter 15:** `python -m exercises check 15` checks `capsules_hit_sphere_batch` (a capsule-sphere test over a whole batch, no Python loop) and `edge_free_chunked` (an edge checked in two batch calls, endpoint and bisection samples first).
- **Demo and figure for advanced chapter 15:** `demos/15_production_speed.py` prints every number the chapter will quote (scalar vs batched checks, whole-edge cost, batched RRT-Connect, the sphere model and how many paths planned with it the capsule checker accepts), and `docs/figures/15_production_speed.png` plots them (`tools/make_figures.py`, key `15`).
- **Sphere model of the robot (advanced chapter 15):** `core/sphere_model.py` covers each capsule with k equal spheres and checks configurations in a batch, to show what production checkers' thinner models cost and miss. The spheres lie inside the capsules, so they can miss a collision but never invent one (`tests/test_sphere_model.py`).
- **Edge checking in batches (advanced chapter 15):** set `state_space.batch_edges = True` and the scratch planners check each edge's samples in two `is_valid_batch` calls (the endpoint and bisection samples first, so a blocked edge still exits early). Off by default; the planners find identical paths either way (`tests/test_batch_edges.py`).
- **Batch collision checking (for the advanced chapter 15):** `ShapeCollisionManager.in_collision_batch`, `JointStateSpace.is_valid_batch` and `capsule_segments_batch` (UR layout batched, other chains loop) check many configurations in one NumPy call; they agree with `in_collision` on every configuration (`tests/test_batch_collision.py`), and the existing single-configuration paths are unchanged.
- **Chapter 13 figure:** `tools/make_figures.py` draws `docs/figures/13_informed_rrt_star.png` (registered in `FIGURES`, so `--check` covers it): the ellipse that can hold a shorter path on the 2-joint scene, and cost against collision checks (6,000, 3 seeds) for `rrt_star` as shipped (it stops early), the same loop kept going and Informed RRT* on demo 00's scene. Demo 13's plot and the figure share `draw_curves`.
- **Chapter 13 exercise:** `exercises/ch13_informed_rrt_star.py` asks for `informed_sample`, one uniform point in the ellipsoid that can hold a shorter path; the six checks end by plugging it into `rrt_star` on demo 00's scene. `python -m exercises check 13` (and `check all`) run it, with the reference solution in `exercises/solutions/`.
- **Chapter 14 exercise:** `exercises/ch14_optimization_planning.py` asks for `stomp_update`, STOMP's probability-weighted noise at every waypoint; the five checks end by plugging it into `stomp` on demo 00's scene. `python -m exercises check 14` (and `check all`) run it, with the reference solution in `exercises/solutions/`.
- **Chapter 14, Optimization-based planning beyond CHOMP (advanced track):** `docs/14_optimization_planning.md`, in the `Advanced` nav group and README table: STOMP, TrajOpt-lite, which side of an obstacle each optimizer ends on, and how often each works. It also corrects A1's reading of CHOMP's seed (a budget, not a valley). A doc-claims test re-runs the chapter's default table, disk table and Break it numbers.
- **Informed RRT\* demo and OMPL anytime planners (chapter 13, second step):** `demos/13_informed_rrt_star.py` runs chapter 05's `rrt_star`, the same loop kept going with uniform samples, and Informed RRT\*, and prints each one's path length after a fixed number of collision checks (`--plot` draws the curves; `--ompl` adds OMPL's Informed RRT\* and BIT\* on the one-turn box; `--full` uses demo 00's own box). `planners/ompl.py` gains `ANYTIME_PLANNERS` (`"Informed RRT*"`, `"BIT*"`), accepted by `OMPLPlanner` and kept out of `PLANNERS`, so `benchmark()` is unchanged. `tests/test_informed.py` is about 40 % faster.
- **Informed RRT\* (chapter 13, first step):** `planners/informed.py` adds `informed_rrt_star`, `informed_sample` and `ellipsoid_volume_ratio`: after its first path, RRT* samples only inside the ellipsoid that can hold a shorter one, and keeps going. `rrt_star` gains three opt-in keywords (`anytime`, `sampler`, `max_neighbors`); with the defaults its draws, paths, stats and check counts are byte-identical, so the README hero and `web/fixtures/planners_2link.json` don't change.
- **Faster scratch planners:** `Tree.nearest` and `Tree.near` in `planners/scratch.py` read the nodes from a growing NumPy buffer instead of rebuilding an array from the node list on every call; paths and `web/fixtures/planners_2link.json` are byte-identical.
- **README hero shows raw → smoothed path length:** the hero scoreboard and overlay now read `raw X → Y rad` (the planner's unsmoothed path, then the smoothed one), `--hero-seeds` prints median raw length, and the caption under the hero says why RRT* has the shorter raw path yet does not end shortest.
- **README hero labels `planning …` and `execution … s`:** renamed the hero scoreboard and overlay labels from `planned in …` / `moves in … s` / `ranked by motion time` to `planning …` / `execution … s` / `ranked by execution time`, and updated the README caption to match.
- **README hero shows planning time alongside motion time:** the hero animation (`docs/assets/hero.gif`, `hero.mp4`, `hero_still.png`), its captions and `tools/capture_readme_media.py` now label both `planned in …` (wall-clock `ScratchPlanner.plan()` compute time) and `moves in … s` (TOPP-RA motion duration), and say "shortest motion" instead of "fastest" wherever motion duration is meant.
- **Refreshed video list:** all 13 companion videos were re-voiced (ElevenLabs, stock voice Bill); the course's copy of the videos list (`tools/videos.json`) follows the videos site.


## [2.2.2] - 2026-12-09

- **Three small fixes:** `rrt_star`'s docstring no longer calls it asymptotically optimal: it uses RRT*'s best-parent choice and rewiring, but with at most 5 neighbours and 50 iterations of refinement it isn't (chapter 05's "How far from optimal?" box). `ToppraTimeParameterizer` can check the curve smooth mode times (`collision_check`, opt-in): that spline is fitted within 0.01 rad of the collision-checked path, not on it, so if it clips anything the path is timed stopping at each waypoint instead (`used_fallback` says so). Demo 00 and the capstone's referee use it; on demo 00's seeds and the challenge and capstone pars the output is byte-identical. `JointStateSpace.within_limits` raises a `ValueError` for the wrong number of values, where a single `[0.0]` was broadcast against every joint's limits and passed.


## [2.2.1] - 2026-12-09

The browser notebooks and the demos stop printing false alarms, macOS runner shortages stop marking master red, and the social preview no longer changes with the README animation. Nothing a class is graded on changed.

- **The social preview is frozen:** `tools/capture_readme_media.py` no longer rewrites `docs/assets/social-preview.png` with every hero capture, so the file stays the one uploaded in the repo's Settings → Social preview, which GitHub actually shows. Rebuilding it is a separate, explicit `--social-preview` command that reminds you to re-upload it, and a test fails if the file changes without its pinned sha256 being updated.
- **macOS runner shortages no longer put a red X on master's merge commits:** `CI (macOS)` and `toppra from source` still run on every pull request, but on `master` they run nightly (03:17 UTC) and by hand instead of on each merge. On `master` a failure no longer fails the commit's check either: the run opens one issue per workflow labelled `ci-nightly`, updates it while runs keep failing, and closes it when one passes. A nightly run GitHub gives no runner still shows as cancelled on the commit it ran on. The toppra macOS job's timeout is 5 minutes, about 3x its measured running time; its 15-minute cancellations were GitHub giving it no runner, which no timeout changes.
- **Fewer false alarms in the notebooks and demos:** in the browser notebooks, timing a path no longer shows a warning box that pointed at the course's own file and suggested `pip install toppra`; one plain line says the browser uses toppra-lite, the course's port of TOPP-RA. Pyodide's build of matplotlib 3.10 warned that the integers it is given are floats, at the learner's `plt.tight_layout()` (notebooks 02 and 07): the course now hides exactly those messages, in the browser only. OMPL no longer prints its `Debug:` and `Info:` lines between a demo's output (its warnings still show), and `demos/07_trajectory_plots.py --headless` no longer ends with matplotlib's "Animation was deleted" warning. A real install without toppra is still an error.


## [2.2.0] - 2026-12-09

The teaching guide is now shared with instructors on request: its old address is a short For instructors page with an access form, and the guide itself lives in a private repository. Everything students use, the instructor kit and the reference solutions stay public, and no chapter, exercise, check or par number changes.

- **The teaching guide is for instructors on request:** the syllabi, graded assignments, lab setup and student pitfalls move to a private repository that instructors are invited to after a short access form. At the same address, `docs/teaching_guide.md` is now a short **For instructors** page: what the guide holds, a link to request access, and where the public instructor kit, reference solutions and printable lab handouts are. The instructor kit, the grader, the deck generator and `exercises/solutions/` stay public and unchanged. Releases before 2.2.0 keep the full guide, including their PDFs and the `/v1/` site.
- **The support window names 2.2:** pin a class to the newest `v2.2.x`. 2.1 keeps getting fixes for six months, so a class already on it can finish its term.

## [2.1.1] - 2026-12-09

The chapters' equations render on GitHub as written, the figures are readable on the site in one colour-blind-safe palette, and on a phone a widget's picture, controls and result fit on one screen. `round_corners=True` no longer leaves a path TOPP-RA can't time, the README's animation shortcuts its paths between any two points on them, and the challenges no longer promise a monthly thread. The defaults, checks, answers and par numbers are unchanged.

- **The chapters' equations render on GitHub as written:** GitHub's Markdown reached `$...$` and `$$` maths before its renderer did. It ate the backslash of `\,` `\;` `\|` `\{` `\\`, so chapter 02's matrices lost their rows and its thin spaces became commas. It left 24 formulas unrendered and showed `\operatorname` as an error. The 11 chapters with maths now write it as `` $`...`$ `` and ```` ```math ```` fences, which GitHub renders as written and its mobile app shows as code instead of mangling. `tools/site_prep.py` turns them back into the maths the site renders, so the site's pages are unchanged, and a test keeps new maths in these forms.
- **`round_corners=True` no longer leaves a path TOPP-RA can't time:** where two rounded corners met in the middle of the edge between them, the path could step 1e-16 rad from one to the next, and TOPP-RA refused it ("`x` must be strictly increasing"). When it didn't refuse, the hair-width step bent its arc-length spline and slowed the arm: in the README's race with point shortcuts, 3 of the 8 rounded paths are now 5–14 % faster (RRT-Connect on seed 9: 4.65 → 3.99 s), so chapter 06's range is 9–21 %, not 2–21 %. They now meet at one point. The defaults are unchanged.
- **The README's animation shortcuts every path between points on it:** the four planners' paths are smoothed with `shortcuts="points"` and `round_corners=True`, so RRT\* no longer draws its loop behind the base. On seed 1 RRT is now the fastest (2.09 rad, 2.33 s; RRT\* 2.88 rad, 3.12 s, was 6.65 rad, 5.37 s), and over 30 seeds RRT-Connect is fastest on 11, RRT on 9, RRT\* and PRM on 5 each. The caption says the paths are shortcut this way and that RRT\* stops 50 iterations after its first path. It no longer calls Informed RRT\*'s 2.06 rad, 2.43 s path the best-timed one: chapter 05's "How far from optimal?" box now says that was the quickest with waypoint shortcuts alone, and that the README's RRT reaches 2.33 s. The social preview and the gallery frame are recaptured to match.
- **No monthly challenge:** the challenges promise no monthly thread, secret seeds or maintainer re-scoring and ranking any more. Run `python -m exercises challenge` and share your results and approach in the Show and tell Discussions category; `MAINTAINING.md` says how a maintainer can try a posted entry safely, in the sandbox.
- **The chapters' figures are readable on the site, in one colour-blind-safe palette:** their text was about 8 px in the 688 px content column of a desktop browser, and it is now at least 12 px. The figures are drawn narrower, not with bigger fonts, and `tools/make_figures.py` refuses a figure whose text would come out smaller. Every figure uses the Okabe-Ito colours in the widgets' roles (start green, goal a yellow star, obstacles and collisions vermillion, the path black), from one module that notebooks can import too: `visualization/palette.py`, which a test holds to the widgets' colours. It is an internal helper for the course's figures and notebooks, not a supported API. The 12 figures are 32 % smaller (1.70 to 1.17 MB). The README gallery's thumbnails keep the yellow goal star, which they used to turn olive, and the home page downloads 37 kB less.
- **On a phone, a widget's picture, controls and result fit on one screen (#158):** chapters 01, 04 and 06 show the first plot, then the sliders and the readout, then the second plot, once the two plots stack (they were 800 px apart on a 390 px screen); chapter 05's Step, Play and counters come right under the picture; chapters 07 and 10 put the readout under the plot, above their tall controls. Visual order only, and desktop is unchanged.


## [2.1.0] - 2026-12-08

Smoothing can now shorten a path between any two points on it, not only between its waypoints, and the README and chapter 05 say how far the animation's RRT\* is from optimal. The new smoothing steps are opt-in, so the defaults and every published number are unchanged.

- **The three 3D videos show viser:** start here, chapter 11 and the capstone were re-recorded in the viser viewer on course 2.0.0; the course's copy of the videos list (`tools/videos.json`) follows the videos site.
- **Smoothing can shortcut between points on the path, and round corners one by one (opt-in):**
  - `smooth_path(..., shortcuts="points")` (`point_shortcut_smoothing`) joins random points anywhere along the path, not only waypoints. It checks everything new 5× more finely (every 0.01 rad by default). Demo 00's RRT\* path from the README's animation has 4 waypoints, and waypoint shortcuts can't shorten it at all; with this option it drops from 6.05 to 2.88 rad, and from 5.37 to 3.12 s.
  - `round_corners=True` (`round_polyline_corners`) rounds each corner on its own when the curve through all of them hits something, instead of falling back to the sharp polyline.
  - Both are off by default, so every published number is unchanged. Chapter 06 explains both, and why the shortest path is not the fastest.
- **How far from optimal the README's RRT\* is:** the animation's caption says that RRT\* stops 50 iterations after its first path, that its 6.65 rad is the best of four on one seed rather than near-optimal (the shortest path found is about 1.9 rad), and that the lengths are in joint space while the drawn line is the tool's path. Chapter 05 has a table of how close this repo's and OMPL's planners get on demo 00, and shows that joint length and tool travel rank the planners differently.
- **The support window names 2.1:** pin a class to the newest `v2.1.x`. 2.0 keeps getting fixes for six months, so a class already on it can finish its term.


## [2.0.0] - 2026-12-08

The 3D viewer is now viser, and the names deprecated since 1.1.0 are gone. The chapters, notebooks, exercises, checks and challenges are unchanged.

### Breaking

- **Meshcat is replaced by viser.** `visualization.meshcat_visualizer`, `MeshcatVisualizer`, `MESHCAT_AVAILABLE` and the `[meshcat]` extra are removed. Use `visualization.viser_visualizer.ViserVisualizer` (same methods) and the `[viser]` extra; `[all]` includes it. The viewer is at http://localhost:8080 (was 7000, and 7001 in Docker). Demos `03_ik_goal_meshcat.py` and `05_planners_meshcat.py` are now `03_ik_goal_3d.py` and `05_planners_3d.py`.
- **The names deprecated in 1.1.0 are removed:** the package-level imports from `core` and `visualization` (import from the modules), `quaternion_to_rotation_matrix`, `rotation_matrix_to_quaternion`, `euler_to_rotation_matrix`, `transform_to_pose` and `IKSolver.solve_from_position` (use SciPy's `Rotation` and `IKSolver.solve`), `make_transform` with a quaternion or Euler angles (pass a 3x3 matrix), the visualizers' `get_end_effector_pose`, `visualize_trajectory_path` and `add_text`, and `plot_multi_planner_3d`, `plot_multi_planner_grid` and `plot_ee_components_over_time`.

### Changed

- **The 3D viewer shows the tool's frame and its distance from the goal:** RGB axes ride on the tool, the goal pose is a larger frame with a ring, and the panel reads the position error in mm and the orientation error in degrees, green within 1 mm and 0.5°. The arm is drawn from its own URDF and meshes by viser's loader. The viewer runs inside the demo's process (no server subprocess), listens on this machine only unless `VISER_HOST` says otherwise, and its page loads nothing from any other server. Demo 05 labels each planner's path.
- **Docker:** the viewer's port is published on `127.0.0.1:8080`, and the URL the demo prints is the one to open.
- **The support window names 2.0:** pin a class to the newest `v2.0.x`.
- **The README's first screen is easier to scan:** its four answers (what you'll learn, what's different, whether you can try it now, whether it is for you) each have their own heading, with short bullets under them. The facts are the same. The first is titled "What will I learn?", so that its link doesn't take the anchor of the "What you'll learn" checklist further down.
- **The README's pictures come from the new viewer:** the hero, the gallery views and the social preview are captures of the same scenes and plans in the demos' 3D viewer, tool and goal axes included, and `tools/capture_readme_media.py` remakes them.
- **C-space plots show that the angles wrap round:** where a C-obstacle band runs off one edge of a [−π, π]² plot and comes back on the opposite edge, matching arrowheads now mark both ends, the axes are ticked in fractions of π, and chapters 01, 05 and 06 say why (−π and +π are the same angle). This holds in the figures and in the interactive C-space widgets. Notebook 05 says its square doesn't wrap.
- **Every figure checked, and the real problems fixed:**
  - Chapter 09's Ruckig jerk no longer shows a spike above its limit. It came from differencing unevenly spaced samples, so the figure now uses Ruckig's own velocity and acceleration.
  - Notebook 07's legend now gives the real durations: it read 17.59 s where the run takes 17.63 s. Its fourth panel shows the fastest joint, which is the one that reaches v_max.
  - Legends no longer cover the data they describe (chapters 02, 08 and A1, notebooks 02, 03 and 10).
  - Chapter 05's figure has a key, and lines that differed only by red and green also differ in style.
  - Joints that move identically are named once in the tracking-error plot, and are dashed in notebooks 08 and 10.
  - The README's terminal captures show today's output, including demo 05's settings block.
  - Chapter 06's alt text describes the figure that is there.


## [1.5.1] - 2026-12-08

What a class can rely on, and how to report a security problem. Nothing in the course content changes.

- **A support window for classes:** pin your class to the newest `v1.5.x` and finish the term on it. Only fixes ship as `v1.5.x`, none of them changes a check's inputs, an exercise's answer, a challenge's par or the chapters' order, and 1.5.x keeps getting fixes for six months after 1.6.0. MAINTAINING says so, and the README, the teaching guide and the instructor kit link to it.
- **SECURITY.md:** how to report a way out of the grading or challenge sandbox, or a faked grade or score, privately through GitHub's private vulnerability reporting, and what is in and out of scope. The issue form links it.
- **`python -m exercises progress` shows the whole main path:** chapter 12 is listed after chapter 10 as reading only, and the summary counts the 10 chapters with exercises on the path 00–10 and 12.


## [1.5.0] - 2026-12-08

A smaller course to maintain, a last chapter that takes the course to a production robot, and a second arm you can bring: the SO-101. Claims a reviewer flagged are now qualified where you read them, and the dependencies' lower bounds are raised to the versions CI tests, which is why this is a minor release. The main path is now chapters 00–10 and 12, about 7 hours.

- **Cut, to keep the course maintainable:**
  - the leaderboard validator (`tools/validate_challenge.py`): monthly challenge entries are now re-scored by hand, in the sandbox, on three new seeds picked after the deadline. The challenge itself is unchanged.
  - the `benchmarks/` timings and their CI job. Demo 05's planner comparison stays.
  - the offline site zip: a release now carries the course as a PDF and the lab handouts.
  - the social-preview generator (`tools/make_social_preview.py`); the image stays.
- **Frozen:** the widgets, their fixtures, the browser notebooks, the instructor kit, the versioned docs and the videos get fixes, not new features.
- **A rule for contributors:** CONTRIBUTING's "What a change may touch" says a new concept touches only five places: 2–8 files, in Python and Markdown. Anything more needs an issue first, and the default answer is no. The PR template has a Scope checkbox for it.
- **The widgets are listed once,** in `web/src/widgets.json`; the loader, the site tools and the tests read it, where nine places kept their own lists before.
- **Chapter 12, from this course to a production robot,** ends the main path. It says where each piece you wrote lives in MoveIt 2, ros2_control and an industrial controller, and what differs there. It follows demo 00's plan to the message a robot's trajectory controller receives, and says what the course simplified on purpose. It takes in appendix A4, whose page now points there. Chapter 11 stays optional.
- **Bring your own arm, starting with the SO-101** (fixes #157): a 5-joint desktop arm from TheRobotStudio's SO-ARM100 (Apache-2.0, at a pinned commit). `robot_model("so101")` loads it with capsules fitted around its full meshes; the repository carries decimated copies of them, under 1 MB.
  - `URDFKinematics(urdf, tip_link=...)` loads any serial chain of revolute joints, and gives its Jacobian.
  - `NumericalIK` solves IK by damped least squares for arms without a closed form. The UR arms keep their exact solver. "Not found" from a numerical solver doesn't mean "unreachable".
  - `tools/fit_capsules.py --tip` fits capsules to any chain.
  - **The capsules cover the gripper only when it is closed.** Plans assume a closed gripper, so open it at the goal: fully open, the jaw reaches up to 51 mm outside its capsule.
- **Optional appendix A5, bring your own arm:** load the SO-101's URDF, look at its closed-jaw capsules, solve IK numerically, plan, time and resample a motion, then prepare its position targets in degrees. It has an executed notebook and a checked exercise (`python -m exercises check A5`), in which you write the damped-least-squares step.
- **"Collision-free" means free at every point checked:** the README's animation, chapter 05's RRT step, chapter 07's definition of a path, notebook 06 and the glossary now say that a planner checks each move at points a fixed step apart (0.1 rad on its edges, 0.05 rad on the smoothed curve), and point to chapter 04's thin wall that slips between two of them. Demo 04 used to say "Path is collision-free!" after checking only the waypoints; it now checks every edge between them too.
- **Where the path can still change after it was checked:** chapter 07 has a table of every step after the planner (shortcutting, the spline, TOPP-RA, Ruckig, the robot's controller), whether it changes the geometry, and whether anything checks it again. Where nothing can, it gives the size of the change and the margin that covers it; TOPP-RA's 0.01 rad, for example, can move the UR5's tool by up to about 11 mm.
- **Planner comparisons say what they rest on:** every comparison table (demo 05 and its Meshcat view) lists each planner's settings under its ranking: step, goal bias, iteration or time budget, RRT*'s rewiring rule, and how finely it checks edges. Chapter 05 has a new section on reading a planner comparison, and no longer says the from-scratch planners check edges as finely as OMPL's: they check every 0.1 rad, OMPL's every 0.05 rad. The challenges' README says what settings par uses.
- **The README's animation is one seed's race:** RRT* is the fastest on seed 1, and the animation now says "fastest on seed 1". Over seeds 1–30 of the same problem it was fastest on 7, RRT-Connect on 12, RRT on 10 and PRM on 1, and the caption says so. `python tools/capture_readme_media.py --hero-seeds 30` reruns that race.
- **Chapter 10 says what its controller simulation leaves out:** a box before the Break-it experiments says each joint is simulated alone, with no gravity and no coupling, and what that changes on a real UR5. Gravity alone would sag a controller without a gravity model by 1.2–4.1° against the 0.03° shown, and the shoulder's inertia changes about 4× with the pose (the base's about 13×). The widget's caption and notebook 10 say it too, and a test recomputes the numbers from the URDF.
- **Smoothing can take a generator of its own:** `shortcut_smoothing` and `smooth_path` take an optional `rng` (`rng=np.random.default_rng(0)`, or just `rng=0`), which no other code can shift. Without one they use NumPy's global random state as before, so `np.random.seed(n)` still makes them repeatable. Every figure, demo, notebook and par number is unchanged; the README Quickstart now uses `default_rng(1)`, and its table was re-measured.
- **Dependency versions you can rely on (changed):** numpy, scipy, matplotlib, toppra and ruckig now require versions that are tested (numpy 1.26.4, scipy 1.15.3, toppra 0.6.3 and ruckig 0.19.4, the oldest CI installs; matplotlib 3.10.0, the version Google Colab preinstalls, so the notebooks' first cell doesn't make Colab restart), instead of older ones nobody tested, some of which could not even be installed. If you pinned an older version of one of them, upgrade it. CONTRIBUTING says where the bounds come from, and that none may be above what Colab preinstalls. CI's Python 3.10 job now installs exactly these minimums, so every bound is tested on every run.
- **Python versions:** the course is tested on Python 3.10–3.13, and the package now says so. On Python 3.14, which OMPL has no build for yet, `pip install -e ".[all]"` used to fail outright; it now installs everything but OMPL, and the course uses its own NumPy planners there (not tested in CI).
- **Formulas on a local release build:** building the site from a path with a symbolic link in it (any `/tmp` checkout on macOS) used to leave every formula as raw TeX. It now renders them, and the build fails instead of silently skipping them.
- **Follow-ups to 1.4.2:** chapter 08's summary and the glossary keep TOPP-RA's "within O(Δ) where a joint turns around" condition (#148); notebooks 07–09 and chapter 08's figure use plain words instead of idioms too (#154); and chapter 02 links a refresher for the transpose (#155).


## [1.4.2] - 2026-12-08

Corrections and clearer pages, from a round of simulated reader testing. Chapters 00–10 stay the main course path, with the same times.

These issues came from **simulated persona testing**: AI agents role-played a range of readers (students, a researcher, a MoveIt engineer, instructors, a screen-reader user, a reader whose first language isn't English) against the 1.4 site and repository. They are not reports from real users. Each finding was checked against its source, or reproduced, before it was fixed.

- **Claims checked against their sources:**
  - chapter 08 states TOPP-RA's optimality with the paper's conditions (a fine enough grid; within O(Δ) where a joint turns around) (fixes #148);
  - appendix A1 says its CHOMP simplifies the paper's objective, and how (fixes #149);
  - appendix A4 says it is MoveIt's default pipeline, not MoveIt, that has no continuous collision checking (fixes #150);
  - chapters 08 and 09 say it is TOPP-RA's path acceleration that is piecewise constant, not the joints' (fixes #151);
  - appendix A3 shows how a k-d tree handles a joint that wraps around and a weighted metric (fixes #152).
- **Easier to read:** chapters 07–09 use plain words instead of idioms such as "what binds" (fixes #154), and chapter 02 says which linear algebra it uses, with free refreshers and glossary entries for the transpose, cross product, rank, singular values and condition number (fixes #155).
- **Formulas:** five display formulas in chapters 02 and 03 that showed as raw `$$` text now render (fixes #141); page translators leave formulas alone (fixes #146); `max` and `min` subscripts no longer break the MathML that screen readers read (fixes #147).
- **Screen readers:** the chapter 01 and 02 widgets say what a key press changed, once, and chapter 01's twin says how much of C-space the obstacles block; headings no longer end in "¶"; the version menu shows keyboard focus; `python -m exercises check` prints one plain line per failing check (fixes #160).
- **Setup:** the Windows route works as written, with WSL2 step by step and a Docker route that doesn't need `make` (fixes #142); the course site's Quickstart clones the release instead of a URL that doesn't exist (fixes #140); contributors on Python 3.10 can run pre-commit again (fixes #159).
- **Your own UR arm:** demo 00 fits its scene to any UR arm, so a new arm needs no edit to the demos or the tests, and CONTRIBUTING says how to add one (fixes #156, #159).
- **Chapter 10** shows how to write the trajectory file a real robot's controller reads (fixes #153).
- **For instructors:** the lab-setup table offers the browser notebooks, which need no install and no account (fixes #145); each release has the lab handouts as PDFs, `-handouts.zip` (fixes #144); generated lecture decks load the widgets and their figures (fixes #143).
- **Video links on GitHub:** each chapter's "Watch the video" line is now in its Markdown, written from the same list as the site's, so a chapter read on GitHub shows it too.
- **The README's first screen** says what you'll learn, what's different here, how to try it now in your browser, and who it's for, before the animation; the animation's long caption is folded under it.
- **Grading's sandbox test now runs in CI:** the instructor kit's test that a student's symlink or FIFO can't reach the host needs Docker, so CI skipped it; it now runs with the image CI builds, and that step fails if it is skipped. `classroom.sh collect` gives each student a fresh work folder. The grader (`tools/grade_class.py`) copies only the course files git tracks, so a cache or an untracked file in a teacher's checkout can neither stop grading nor reach the students' folders.


## [1.4.1] - 2026-12-08

Every chapter now links its video, and the docs describe 1.4 as it shipped. Nothing in the course code changes.

- **Every chapter links its narrated video:** chapters 02, 07, 09, 10, 11 and the capstone had videos on the videos site but no link to them. Now every chapter page has a "Watch the video" line under "Run it". The links come from the videos site's own list of videos, which the course keeps a copy of (`tools/videos.json`, refreshed by `python tools/refresh_videos.py`), so a new video can't be missed again: CI's weekly run fails when the copy is out of date. The lines no longer give each clip's length, which went stale when clips were re-recorded.
- **The docs say what 1.4 has:** the README and the teaching guide said only some chapters have a widget; since 1.4 every chapter from 01 to 10 has one, and the teaching guide now lists all ten and the videos.
- **The instructor kit's examples use the current release:** they pinned v1.3.0, which can't grade on a class variant (that needs 1.4.0 or later). They now pin this release, and `release.py bump` moves them to each new one.
- **What class variants stop, and what they don't:** the kit's README and the teaching guide now say plainly that a variant catches an answer tuned to the public inputs, but not a copied reference solution or code that detects or switches off the variant, and what to grade alongside it.


## [1.4.0] - 2026-12-08

See a timing change while you scrub one path, find out what Ruckig's extra time is made of, and check where you stand across the whole course with one command. Instructors can grade on a variant of the checks' random inputs. Chapters 00–10 stay the main course path, and no 1.3 function or class is removed or changed.

- **A new look for the site:** the course site now uses Zensical's modern theme, with a white header, and every page still passes the WCAG 2.2 AA accessibility checks in light and dark.
- **No page asks another server for anything:** the badges are now small images served by the site itself, and the header's repository link no longer fetches star and fork counts from GitHub, so reading the course makes no third-party request.
- **Chapter 07: scrub one path through time, timed three ways:** the `<trajectory-scrubber>` widget plays the same arc timed as one curve (TOPP-RA), with a stop at every waypoint, and with the speed scaled uniformly, at 10, 20 or 80 waypoints. One curve takes 2.20 s whatever the waypoint count; stopping at each waypoint takes 5.07, 7.39 and 15.09 s; uniform scaling takes 2.58 s. The timings come from the `ToppraTimeParameterizer` that `demos/07_plan_and_time.py` uses, with its default limits.
- **Chapter 09: what Ruckig's extra time is made of (fixes #109):** the `<ruckig-vs-toppra>` widget times demo 09's own path with TOPP-RA and with Ruckig for any jerk limit from 1 to 1000 rad/s³. It splits Ruckig's extra time into the stop at the middle waypoint (0.47 s) and the jerk limit (0.94 s at the demo's default of 5 rad/s³; almost nothing at 1000), and gives the `python demos/09_toppra_vs_ruckig.py --j-max N` command that prints the same numbers. Its Ruckig matches the course's Python Ruckig wrapper to rounding error. The chapter embeds it with its `chapter09` preset, and the `chapter09-break-it-1` and `chapter09-break-it-2` presets show the chapter's two Break-it experiments.
- **Appendix A2's widget shows TOPP-RA's grid of LPs:** a coarse grid of 8 intervals with a slider up to 200, a dot for each gridpoint where TOPP-RA solved its 3 small LPs, and the joint accelerations between gridpoints. Every joint stays within a_max at the dots, and goes up to 96 % over it between them with 8 intervals (24 LPs), 12 % with 64. A new figure shows the same for readers without JavaScript, and in the PDF.
- **Changed: chapter 08's phase-plane widget no longer has a jerk panel.** What a jerk limit costs is chapter 09's widget now, on demo 09's real path; chapter 08's caption and FAQ point there. `<toppra-phase-plane>` ignores a `data-j-max` attribute.
- **`python -m exercises progress` shows where you are:** every chapter's checks (done, how many pass, failing, not started, or can't import), your challenge entries against par, the capstone helpers and whether `pick_and_place` is written, and the next chapter to work on. It reads your files each time and stores nothing. A half-written file is reported on its line instead of stopping the overview.
- **Per-class variants of the checks, for instructors:** `python -m exercises check NN --class-seed N`, `tools/grade_class.py --class-seed N` and `CLASS_SEED=N instructor/classroom.sh collect` change the random inputs of the checks that test many of them (chapters 01, 02, 04 and 05). Seed 0, the default, keeps the public checks exactly as they were. An answer tuned to the public inputs fails a variant; a correct one passes every variant. It doesn't stop copying the public reference solution: that is what the grader's copy flag and the oral check are for (`instructor/README.md` section 6). A class seed must be a whole number of 0 or more, and grading with one needs a course tag of 1.4.0 or later; with an older tag, `collect` grades as before when no seed is set.
- **A fairer monthly leaderboard:** each month's scoring seeds stay secret until it closes. The thread publishes their SHA-256 commitment and the seeds are revealed at the close, so an entry tuned to the practice seeds can't win (`tools/validate_challenge.py --new-seeds`, `--scoring-seeds`).
- **Fixed before release (#123–#137):** chapter 09's widget works with the arrow keys, at 320 px wide and with any preset name; the trajectory scrubber announces every choice and plays again from its end; `progress` survives an empty or non-UTF-8 exercise file, Ctrl-C, and a console that can't print ✓; a submission can't switch its own class variant off, and a bad class seed is named instead of crashing; the site refuses or serves locally every off-site image however it is written; and a formula that only widens after the page loads can still be scrolled with the keyboard. The site's accessibility check now also runs at 320 px.
- **Smoother for readers:** every widget slider now tells a screen reader its value with a name and a unit; the browser-notebook badges say the first visit downloads about 55 MB; "Download this notebook" saves the `.ipynb` file from the course site itself; and phone pages no longer jump while widgets and formulas load.
- **Lighter pages:** a page without formulas no longer downloads the maths renderer (17 of 34 pages), figures and notebook plots keep their space before they arrive so the text doesn't jump, and the widgets' loader no longer forces a page layout for each widget.
- **Faster CI:** the test suites run on two workers, the site's checks run side by side on one runner, and notebook downloads are cached. Every check keeps its name, so required checks are unchanged.
- **Contributing:** `CONTRIBUTING.md` now covers setting up on macOS, running one demo's tests, preparing the docs preview, and which release files and notebook pins to commit with a version bump.
- **Maintaining:** a new `MAINTAINING.md` says what keeping the course running takes each week, each month (the leaderboard challenge, end to end) and after each release, and what not to change.


## [1.3.1] - 2026-12-07

Old links to the course website work again, and so do the release PDF's links and the offline site opened from disk; the site also rebuilds itself after a release is tagged.

- **Fixed: old and `/latest/` links to a page no longer 404 (fixes #119):** since the docs became versioned, pages lived only under a version folder (`/v1/`, `/dev/`), so the unversioned addresses used by the README, the video site, the wiki, bookmarks and search results, and every `/latest/<page>/` address, returned 404. The site now redirects `/<page>/` and `/latest/<page>/` to that page of the current release, keeping the `#section` and query; the redirects are hidden from search engines and name the real page. Links in the README and the docs now use `/latest/<page>/`, and the site's smoke test fails if any page of the current release can't be reached at either address.
- **Fixed: the release PDF's links to the site work (fixes #120):** 30 of the 1.3.0 PDF's 39 links to the site were 404, because they pointed at unversioned pages. A release's PDF now links to its own version of the site (`/v1/` for 1.x), which stays online after later releases.
- **Fixed: the offline site opens from disk (fixes #121):** links between pages in the site zip pointed at folders, which a browser opened from a file shows as a folder listing. They now name each page's `index.html`, so the pages can be read by opening `index.html`; the widgets and the search still need the folder served, as `OFFLINE.txt` says.
- **Fixed: the site showed the previous release after a release was merged:** the docs site was built from the merge commit before the new release's tag existed, so `/v1/` kept serving 1.2.2 after 1.3.0 merged until it was rebuilt by hand. Post-Merge now starts the site build once it has tagged the release. The smoke test no longer waits on off-site requests (badges, the GitHub API), one of which stalled a build.


## [1.3.0] - 2026-12-07

Run notebooks in your browser, carry a cup through an end-to-end project, and go further with constrained motion and a real trajectory optimizer when you want to. This release adds optional material and classroom tools; chapters 00–10 stay the main course path, and no 1.2 function or class is removed or changed.

- **Run notebooks in your browser, with nothing to install (part of #109):** a JupyterLite beta runs eight of the ten notebooks (01–07 and 10), with Python running in your browser through Pyodide. A small NumPy version of the TOPP-RA steps those notebooks use, `parameterization/toppra_lite`, stands in for the real solver there and says so when it does. Notebook 08 needs the real solver's internals and notebook 09 needs Ruckig, so both keep their Colab and local-install routes. Appendix A2 gets chapter 08's phase-plane widget with its own preset: with the velocity limit out of the way, you see TOPP-RA's two passes of small LPs decide the timing alone. Everything comes from the course site itself: the first visit downloads about 55 MB, a notebook is ready to run in about 12 s, and no request goes to any other server (the privacy page says so).
- **Optional chapter 11: move the tool in a straight line and keep a cup upright (fixes #110):** `core.cartesian.cartesian_line()` follows a straight tool path with IK, stays on the nearest continuous joint branch, and returns how much of the line it achieved, with the reason if it stops. `planners.constrained.plan_constrained()` plans on a constraint surface with OMPL's atlas or projection state space, takes an extra validity rule, and re-checks connecting edges for collision. A demo, a figure and a checked exercise show why an ordinary shortcut can leave the constraint surface.
- **A pick-and-place capstone joins the course together (fixes #111):** implement cup collision checks, straight-line approaches, grasp selection and a shelf-to-table transfer in `exercises/my_capstone.py`, then run `python -m exercises capstone`. The referee checks the connected motion, the cup, the timing and the motion the controller actually tracks. An optional no-spill badge rewards keeping the cup upright. Par is the reference's median over seeds 1–3: 16.85 s and 20,855 collision checks on Linux (20,854 on macOS arm64), without the badge.
- **Appendix A1 now has a runnable UR5 trajectory optimizer (fixes #112):** `planners/chomp.py` implements CHOMP in NumPy, using chapter 02's Jacobian for obstacle gradients and checking self-collision. `demos/A1_chomp_ur5.py` compares optimizing from a straight line with RRT-Connect, smoothing, and sample-then-optimize; `python -m exercises check A1` checks your obstacle cost inside the optimizer. On twelve reachable problems, straight-line CHOMP solved 11 and the sampling pipeline 12; the appendix explains the local-minimum trade-off behind that.
- **Chapter 10's controller is now interactive (fixes #113):** the lazy `<tracking-controller>` widget lets you change feedforward, the feedback gains, model error, command spacing and latency, and compare the plan with the motion the arm tracks. It is checked against demo 10's own numbers, reproduces the chapter's roughly 0.03° maximum tracking error with feedforward and 0.56° without it, and shows the equivalent demo command. Keyboard controls, dark mode and a static figure for browsers without JavaScript are included.
- **The released docs stay readable next to the development docs, and each release can be downloaded (fixes #108):** the site now keeps the newest release of each major version in its own folder, such as `/v1/`, next to `/dev/` for master, with a version selector and a `/latest/` link. In a release's docs, GitHub links, Colab links and notebook install lines point at that release. Older releases keep today's look and say they are archived, with a link to the current version. The browser notebooks stay one shared app at `/lite/`. Each GitHub Release now also carries the course as one PDF (`arm-planning-is-not-magic-<version>.pdf`, about 7 MB, with the math and every widget's figure) and the site as a zip to read offline (`-site.zip`, about 7 MB; serve the folder with `python3 -m http.server`, as its `OFFLINE.txt` says, and the widgets and search work without a network).
- **An instructor kit turns the chapters into a class (fixes #114):** `instructor/classroom.sh` sets up a release-pinned template and student repositories, and collects work at the deadline by the time GitHub recorded, not the student's clock. `instructor/exercise-checks.yml` gives students feedback on each push. `tools/grade_class.py` grades each student's exercise files against a clean copy of the course and writes a table and a CSV. Student code is untrusted, so `collect` grades each student in their own container from `tools/sandbox.py` (the leaderboard's sandbox, 1.2.2) and refuses to run without one; `--unsafe-host` grades on your machine, for code you trust. Each chapter is graded in its own fresh, read-only copy, so one student's code can't change what the next is graded with. Copy and checker-access flags are prompts for a conversation, not verdicts, and the guide is honest that a checker run in the same process can be fooled, which is why the auto-checked exercises are worth only about 20 % of the grade. `tools/teaching_materials.py` drafts Marp slides with speaker notes and printable A4 lab handouts.
- **Advanced material has its own Optional section:** chapter 11, the capstone and the appendices sit together in the navigation and the README, with their own time estimates. The numbered 00–10 path stays in order.
- **Why acceleration jumps, with an experiment:** chapters 08 and 10, notebook 08 and the phase-plane widget explain that TOPP-RA bounds velocity and acceleration, so acceleration can jump at starts, stops and constraint switches. Demo 10's `--jerk-limit` option runs Ruckig on the same waypoints for comparison. In the rigid-joint model, the maximum tracking error was 0.034° with TOPP-RA and 0.032° with Ruckig at `j_max = 10`, with the Ruckig motion 33 % slower; that model has none of the compliance and vibration that jerk limits address on a real arm.
- **A lighter home page:** the hero video drops from 206 to 116 kB, its two still images from 113 and 100 kB to 30 and 27 kB, and the README gallery now shows 800 px thumbnails (144 kB for the three) while the chapters keep the full figures. A phone that reads the whole home page downloads 850 kB, within its 900 kB budget. `python tools/make_figures.py --check` fails if a thumbnail no longer matches its figure.
- **Page weight measured the way a reader downloads it:** `tools/site_budget.py` used to stop counting before the larger images finished loading on its slow-phone profile, so the home page's total moved by up to 100 kB between identical builds and under-counted. It now waits until every image a reader would see and every widget's code has loaded, and gives the same number on every run. The budgets are unchanged.
- **Accessibility: the site passes an automated WCAG 2.2 AA check, and stays so:** axe-core checks every page on a phone and a desktop, in light and dark, and the site's smoke test now fails on any finding. To get there, highlighted code reaches 4.5:1 contrast for every kind of token (some comments, strings and names fell just short), the notebooks' dark-mode Download button is readable, appendix A4's table header is no longer empty, and the version selector's button is named by the text it shows.
- **Fixed: the capstone cup could pass through the arm (fixes #96):** the cup must stay clear of the arm before the grasp, while held and after release; only the gripper side may reach into it. The referee checks the planned and the tracked motion, and the supplied `plan_free()` helper follows the same rule. The reference stays valid, with its scores unchanged. Straight-line IK also unwraps equivalent angles before checking joint limits and continuity.
- **Fixed: an invalid constrained endpoint now fails at once (fixes #97):** `plan_constrained()` raises `ValueError` straight away for an endpoint off the constraint, a constraint error that isn't finite, or an invalid endpoint, instead of searching until the timeout and returning no path.
- **Documentation:** the home page's "Your first plan" numbers now come from the example's own printed table, and a test keeps them in step; chapter 00 says its demo scene is harder than the home page's, and that the raw path's waypoint count depends on your OS and CPU; appendix A4's comparison with MoveIt times the course's demo 00 as a median over 20 runs (5.3 s, range 3.4–6.5 s). The Cartesian helper's docstring separates a per-joint step limit from the course's Euclidean edge resolution, and says that checking sampled poses is not a continuous collision guarantee.
- **Tests:** the randomized atlas regression test allows three planning attempts before failing, and keeps its endpoint, constraint and validity checks. A new CI workflow builds toppra 0.6.3 from source on macOS and Linux arm64 and runs the timing tests with it: PyPI has toppra wheels for Linux x86_64 only, so that older version is the one Mac and ARM learners install, and CI had only ever tested 0.6.11.


## [1.2.2] - 2026-12-07

Two maintenance fixes: a submitted leaderboard entry is now re-scored inside a sandbox instead of on the maintainer's machine, and the macOS tests run in their own workflow, so a shortage of GitHub's macOS runners can no longer stop a release. Nothing in the course changes.

- **Leaderboard entries run in a sandbox (`tools/sandbox.py`):** `tools/validate_challenge.py --entry` re-scores an entry by running the learner's code, and it used to run it on the maintainer's machine, where it could read and write files and use the network. The entry, and par, now run in a throwaway Docker container: no network, a read-only copy of the course's tracked files, writable space only in memory, no Linux capabilities, the maintainer's user id, limits on memory (with no swap on top), CPUs, processes and output, and the container removed when it times out or is interrupted. Its result comes back on its output, so nothing it leaves on disk is read on the host, and its own messages stay out of the report. Build the course's image with `cd docker && docker compose build`, then pass `--sandbox-image` or set `SANDBOX_IMAGE`. **Changed:** without a sandbox, re-scoring an entry now refuses to run it; `--unsafe-host` runs it on your machine, for code you have read. Checking only an entry's format (`--schema-only`) runs no submitted code and works as before. CONTRIBUTING's new "Running the monthly challenge (maintainers)" section has the steps.
- **macOS tests in their own workflow (`CI (macOS)`):** when GitHub has no macOS runner free, the job is cancelled after about 15 minutes without running a single step. Inside the main CI run, that failed the whole run, and the release tag waited for a re-run (it delayed 1.2.0). The macOS tests now run in their own workflow, under the same check name, so a missing runner affects only that run. A real macOS test failure still shows red there. The test jobs also stop after 15 minutes (about 3 normally), so a hang outside the tests names its step instead of running for GitHub's default of 6 hours.


## [1.2.1] - 2026-12-07

The docs site moves to Zensical, the successor of Material for MkDocs, before Material's end of life. Nothing in the course changes, and the site looks the same.

- **Docs site built with Zensical (fixes #66):** the same look, in light and dark, on a phone and on a desktop. Search finds the right page first more often: for 75 % of 20 learner queries, up from 65 %, although two of them now land fourth or lower instead of in the top three. Notebook pages no longer show up in search; each is still in the navigation, one click from its chapter, with its download button. Contributors get `zensical serve`, a live preview that picks up a change about a second after `python tools/site_prep.py`. `python tools/site_pdf.py site` exports the whole course as one PDF (contents, chapters, appendices and notebook outputs, with the math rendered), with no plugin and no TeX install. The site's own JavaScript grows by about 22 kB on a phone, and its page-weight budget moves from 150 to 170 kB to match.


## [1.2.0] - 2026-12-07

First feature release after 1.1.1: a new front page that gets you to a running arm in three ways, a live Jacobian velocity-ellipse widget in chapter 02, UR3e and UR10e models alongside the UR5, fair multi-seed scoring for the first monthly challenge, derivative-preserving trajectory export, and a hands-on MoveIt 2 bridge in appendix A4. No 1.1.1 API is removed or changed (`compute()` keeps its `(t, q)` default return, `UR5RobotModel` and its demos keep their default behaviour, `from parameterization import RuckigTimeParameterizer` still works, and the 00–10 course order and 7½ h pace stay the same).

- **New animated README hero (`docs/assets/hero.gif`, `hero.mp4`, `hero_still.png`):** solves demo 00's scene on seed 1 with all four of the course's own planners (800 × 533, exact 12.000 s duration fixing the old GIF's 4 % fast rounding; 1.10 MB GIF, 206 kB MP4). RRT-Connect (9.51 rad, 7.12 s), PRM (7.68 rad, 6.49 s) and RRT (9.02 rad, 6.23 s) play at 5× speed, followed by RRT* (6.65 rad, 5.37 s — shortest and fastest on seed 1) at real speed; the caption notes that another seed can rank them differently. Includes a reduced-motion `hero_still.png` fallback and regenerated `social-preview.png`
- **Three doors on the front page:** the README now opens with a "Start here" link (`0.32` screens down on desktop, `0.52` on a phone) and a "Three ways in" guide: (1) read and drag a live widget in the browser (`0.39 s` cold cache unthrottled, `2.43 s` slow-4G), (2) run all 10 notebooks in Google Colab (`3.9 s` install cell + `0.1 s` first plot in a simulated x86-64 container), or (3) install locally (about `48 s` on macOS from `git clone` to demo 00, with a visible `xcode-select --install` / `build-essential` note above the unchanged Quickstart commands). `RuckigTimeParameterizer` is imported lazily on access (`PEP 562`), so TOPP-RA-only code runs even where Ruckig is absent
- **Live Jacobian velocity-ellipse widget (`<jacobian-ellipse>` in chapter 02):** lets you bend `Shoulder θ₁` and `Elbow θ₂` and tune Damped Least Squares damping `λ` to see how plain `J⁻¹` blows up near `q₃ = 0` against the UR5's `3.15 rad/s` limit while DLS bounds joint speed. Sits right after the existing `02_fk_jacobian.png` figure with an inline non-JS fallback, loads lazily (`4.39 kB` gzipped chunk on chapter 02 only; ~`30 ms` TBT, unchanged LCP and `0.037` CLS; `5.3:1` light / `9.4:1` dark contrast), and shares `Planar2LinkArm.fk` with the chapter 01 twin; tested against 25 URDF-derived golden poses (`web/fixtures/jacobian_2link.json`, 29 new tests)
- **Fair multi-seed challenges (`python -m exercises challenge`) and leaderboard validator (`tools/validate_challenge.py`):** `challenge` now scores the median over 3 seeded scene variants (`--scene-seed 1 2 3` by default; seed `0` is the public demo 00 practice scene), counts every call into `ShapeCollisionManager.in_collision`, removes wall-clock timing, and adds `--json` (`arm-planning-is-not-magic/challenge-result/1`). Measured Linux pars on seeds 1–3: `418` checks (`6320` starter), `9.48 rad` (`12.10`), `2.25 s` (`5.90`); Linux arm64 and x86-64 match bit-for-bit, while macOS Accelerate BLAS can differ by ~1 collision check. `tools/validate_challenge.py` extracts pasted JSON from Discussion comments, verifies `entry_sha256` and median arithmetic, and re-scores `my_challenges.py` without trusting it: the entry's process only returns its paths and trajectories, which the validator verifies and scores itself, and a fewest-checks count it can't trust (the entry touches the scorer or the collision checker) is shown as HELD for a maintainer to read, not ranked
- **UR3e and UR10e robot models (`robots/ur3e/`, `robots/ur10e/`, `core/robot_model.py`, `tools/fit_capsules.py`):** adds Universal Robots' official DH kinematics and BSD-3-Clause collision meshes (ROS 2 description 4.4.1 @ `0eb1a86`) through the same `URDFRobotModel` loader (`ROBOTS`, `robot_model()`), closed-form IK (1,000/1,000 round trips per arm, residual ~`2e-15`; FK matches DH to `1e-12`) and capsule checker (100 % collision-mesh containment verified; `tools/fit_capsules.py` fits e-series radii `[65, 73, 71, 71, 58, 60, 60, 38]` mm for UR3e and `[96, 113, 106, 106, 82, 81, 81, 53]` mm for UR10e with zero housings needed, and refuses `--write` on `ur5.urdf` to preserve #86). Shipped in wheels (24 entries); `demos/00_start_here.py` and `demos/07_plan_and_time.py` accept `--robot {ur5,ur3e,ur10e}` via `Scene.scaled()` and `scene_scale()`
- **Exact trajectory derivatives and ROS-free export (`parameterization.trajectory_export`):** `ToppraTimeParameterizer.compute(..., derivatives=True)` and `RuckigTimeParameterizer.compute(..., derivatives=True)` return `(t, q, qd, qdd)` using each parameterizer's own velocities and accelerations instead of a re-fitted spline (on demo 00 RRT-Connect seed 1 with `1.0 rad/s` and `2.0 rad/s²` limits, a re-fitted cubic spline overshoots to `1.0055 rad/s` and `2.156 rad/s²`, while TOPP-RA's own derivatives measure `1.0000` and `2.001`; central differences agree within `2e-3 × v_max`, integrals within `1e-4 rad` and `2e-3 rad/s`, and flag-off runtime is unchanged). `parameterization.trajectory_export` adds `joint_trajectory`, `save_joint_trajectory` (JSON using ROS 2 `trajectory_msgs/JointTrajectory` field names), `load_joint_trajectory` and `save_csv` (42 new tests; notes in chapters 07 §3 and 08 §12)
- **Appendix A4: bridging to MoveIt 2 (`docs/A4_moveit_bridge.md`, `tools/moveit_export.py`):** 14-row course-to-MoveIt concept map covering the two non-1:1 conversions (OMPL edge resolution divided by the `69.1 rad` joint-range sum vs `28.8 rad` Euclidean extent — up to `2.4×` on one joint — and cylinder `[radius, height]`), plus a ROS-free exporter for demo 00 (`.scene`, `joint_limits.yaml`, `ompl_planning.yaml`; 7 tests) and an optional Docker check against MoveIt 2.12.4/Jazzy (0 of MoveIt's contacts missed in 2,000 random poses; 11/20 raw OMPL paths clip at `0.001736` vs 4/20 at the exported `0.00072`)
- **Videos site links and GitHub Wiki links (`README.md`, chapters 00, 01, 03–06, 08):** links the narrated CC BY 4.0 screen recordings (synthetic voice: Kokoro-82M, Apache 2.0; WebVTT captions and transcripts) at https://autonomics-labs.github.io/arm-planning-videos/ from the home page and adds a `Watch the video` link to all 7 chapters with recordings (`videos.json`), with zero embeds and zero third-party requests (8 new tests); links the GitHub Wiki (FAQ, troubleshooting, roadmap, instructor notes, contributing paths) from `README.md`
- **Docs site build, search, accessibility and privacy (`tools/site_prep.py`, `tools/site_post.py`, `tools/search_eval.py`, `docs/privacy.md`):** replaces MkDocs hooks and `mkdocs-jupyter` with `site_prep.py` + `nbconvert` (`[site]` extra), dropping inline base64 from notebook HTML (about `10×` lighter, e.g. `935 kB → 94 kB`, keeping all `1,661` code lines and `31` PNG plots with title alt text); ranks chapter pages above their notebooks (`search: boost: 0.5`), evaluated on 20 learner queries by `tools/search_eval.py` in CI (`top-1` `45 % → 65 %`, `top-3` `100 %`, `MRR` `0.69 → 0.81`, search index `534 → 484 kB`); hides decorative home task-list checkboxes and code line-number anchors from screen readers (fixing 1 critical axe `label` violation); adds `docs/privacy.md` (zero cookies/analytics/telemetry, local-only search and theme preference, exact third-party badge/API hosts listed), a `"Was this chapter clear?"` feedback box on every chapter and appendix, and a weekly `traffic.yml` archive (`tools/traffic_archive.py`, no-op unless `TRAFFIC_TOKEN` is set). Keeps Material for MkDocs for 1.2 (evaluated Zensical 0.1.5; Material kept because Zensical ignores `search.boost` and exceeds mobile JS budgets)
- **Community triage, image optimization and test isolation:** issue forms auto-apply `needs-triage` and `CONTRIBUTING.md` adds maintainer triage/mentoring workflows and saved replies; `make_figures.py`, `capture_readme_media.py` and `make_social_preview.py` compress regenerated PNGs with `tools/optimize_images.py` (no-op for `pre-commit`'s hook); `tests/test_demo_imports.py` evicts repo modules first imported under `sys.modules` mocks so later tests stay isolated

- **Deprecated names now warn with a `FutureWarning`, shown by default (changed):** every name removed in 2.0.0 names its replacement and links the new "Upgrading to 2.0" page (`docs/migration-2.0.md`), which recommends staying on a 1.x release tag until you upgrade; `HeadlessVisualizer`'s three deprecated methods warn too. Python hides a `DeprecationWarning` from code it didn't come from, so 1.1.1's warnings were easy to miss.
- **Leaderboard integrity (fixes #94, #95, #98):** the validator verifies paths and trajectories outside the submitted entry's process, so an entry can no longer rewrite its own score, and it holds fewest-checks for a maintainer when the entry touches the scorer or the checker (#94); collision checks are counted inside `ShapeCollisionManager.in_collision`, however it is reached, even through a reference taken at import (#95); fastest-trajectory rejects non-finite time stamps or positions and clocks that don't start at 0 (#98). Par is unchanged.
- **Accessibility (fixes #92, #93):** 24 px targets for the home page's table links and the widgets' sliders, no duplicate navigation landmarks, and chapter 01's widget prompt names the square shoulder base (it said "black base", wrong in dark mode). `tools/site_smoke.py` now checks the link and slider sizes and the landmark names.
- **Documentation:** TOPP-RA's smooth-mode acceleration overshoot is stated as observed (about 6 % at the demo's corner, 9.4 % on random paths, not an upper bound).


## [1.1.1] - 2026-12-07

The collision model now encloses the real UR5, and OMPL checks its edges as finely as the rest of the course. Both fixes change some numbers the docs quote, which are re-measured. No API is removed or changed; `OMPLPlanner` gains an `edge_step` argument.

- Fixed: the collision capsules now enclose the real UR5. Universal Robots' collision meshes stuck out of them by up to 27 mm (the elbow and wrist housings, the upper-arm tube), so the checker called some real contacts free (demo 00's start pose touched its slab by about 11 mm) and missed about 1 in 4 real self-collisions. The URDF now models the upper arm as its real 60 mm tube and adds 6 short joint-housing capsules (`UR5RobotModel.housings`, `capsule_segments(q)`). Against FCL on the meshes, the checker now misses 0 of 1,033 real obstacle contacts in 10,000 configurations of demo 00's scene and 0 of 498 real self-collisions in 2,000, at about 10 µs more per collision-free check (about 4 µs more per colliding one). Demo 00's slab moves 50 mm, in every copy of the scene (#86)
- Why it slipped through, and what now prevents it: the capsules were fitted to the URDF's hand-written collision primitives, which are thinner than the real arm, and every test compared the checker with that same model. A new test checks that every point of each collision mesh lies inside its link's capsules, so any future change to the URDF, the meshes or the radii has to keep the model safe
- Chapter 04, figure 04 (now showing the joint housings), notebooks 03, 04, 06, 07 and 09, the README media and the numbers quoted in the docs are regenerated for the new model
- Fixed: OMPL now checks every edge at least every 0.05 rad, the resolution at which `smooth_path` re-checks a path (it checked every 1 % of the joint space's extent, about 0.3 rad; the scratch planners default to 0.1 rad). In the seeded regression test, 0 of 20 demo 00 paths clip an obstacle when re-checked every 0.05 rad. Like any discretely checked path, one can still graze an obstacle for less than one step. With the old, coarser checks, clipping happened to about 1 in 7 of demo 00's OMPL paths, already in 1.1.0. `OMPLPlanner` takes `edge_step=0.05`; its paths come back with more waypoints, since they are interpolated at that resolution. `benchmarks/run.py`'s `ompl_rrt_connect` takes about 2.5x longer for the same reason (not a regression); `benchmarks/results/baseline.json` is re-measured
- Demo 07 plans with seed 4 (was 1), so that chapter 06's Break-its still show the spline fallback and the diminishing returns of shortcutting under the new capsules
- CI: the Post-Merge (release) workflow no longer has a manual trigger, which closes CodeQL's two cache-poisoning alerts. To retry a failed release, use "Re-run jobs" on that Post-Merge run (same commit). Automatic releases behave as before
- Web widgets build with Vite 8, TypeScript 7 and jsdom 31 (replaces Dependabot #82): the widget JavaScript is 21 % smaller (275 → 217 kB gzipped), and the widget build takes 0.15 s instead of 1.3 s. Contributors need Node 22.22.2+, 24.15+ or 26+ for `npm --prefix web ci`


## [1.1.0] - 2026-12-07

Each idea now lives in one place across the docs, widgets and tools, the site loads faster with nothing from third parties, and the remaining fact-check findings are fixed. No library API is removed: names this release retires keep working with a `DeprecationWarning` and go in 2.0.0.

- Deprecated (removed in 2.0.0, each warning names the replacement): the package-level re-exports `from core import X` and `from visualization import X` (import from the module instead); three unused `visualization.path_3d` plot helpers; `MeshcatVisualizer.get_end_effector_pose`, `visualize_trajectory_path` and `add_text`; the `core.pose_utils` quaternion/Euler helpers, `transform_to_pose` and `IKSolver.solve_from_position` (use SciPy's `Rotation` or `make_transform` with a 3x3 matrix) (#75)
- Docs site: system fonts and KaTeX served from the site, so no third-party script or font loads; the home animation is a video; no layout shift (home page 1694 to 483 kB). Task-list checkboxes, a scroll cue on wide tables and equations, tap-to-zoom figures and notebook plots, numbered notebook titles, and GitHub-style lists rendered correctly
- Widgets: one shared stylesheet, canvas kit and base class replace copies in five widgets; on touch screens a plot scrolls the page until tapped; the TOPP-RA widget's "can still stop" curve is visible and its sliders sit under the plot on phones; the 3D UR5 viewer no longer builds a second WebGL scene when moved and releases its WebGL context when removed
- One idea, one place: repeated "What comes next" sections, intros, takeaways and "planning ignores time" passages cut to a sentence and a link; one chapter list in the README; setup checks in chapter 00; the teaching guide points to the course map, setup and challenge rules instead of repeating them, and gains a ready-made class material section
- Notebook 08 now walks through TOPP-RA on the phase plane: the maximum velocity curve, the backward and forward passes, and why the grid step matters
- Fact-check fixes in the README, chapters 00 to 02 and 06 to 09, and notebooks 01 to 10, with every number re-run; chapter 04 gains a safety-margin exercise
- Fixed: seeded from-scratch planners and path smoothing give the same results on linux/arm64 and amd64 (joint distances no longer go through BLAS)
- `RuckigTimeParameterizer`: the per-segment Ruckig work is one documented helper; behaviour unchanged
- Tests: property tests for timing invariants (time scaling, monotonicity in the limits, on-path samples) and seeded-planner independence from global state; regression tests for the 3D viewer's cleanup
- Packaging: SPDX license metadata (MIT AND BSD-3-Clause, both license files in the wheel); CITATION.cff now follows the package version (it said 0.4.0 until now), kept in step by `release.py bump`
- CI and tooling: a weekly run against fresh dependency releases, CI tools pinned and kept current by Dependabot, checkouts without stored credentials; a pre-commit hook re-encodes the images you commit losslessly; vitest 5 for the widget tests; one static server for the site tools; Docker's unused scripts removed


## [1.0.0] - 2026-12-07

The first release we consider complete and correct enough to teach from: every chapter 01–10 has a notebook, an auto-checked exercise and a demo, every chapter was fact-checked against the code and the literature, and the course is also a website with interactive widgets. Nothing in this release breaks an import or command that worked in 0.9.

- Docs site (MkDocs Material + mkdocs-jupyter + KaTeX) at https://autonomics-labs.github.io/arm-planning-is-not-magic/: chapters in course order, all 10 notebooks rendered with outputs, the README as home page, the exercises page, appendices A1 to A3, the glossary and the teaching guide. It is built with `--strict`, smoke-tested in headless Chromium on every PR (every page error-free, every embedded widget upgraded and drawing), checked against a page-weight budget, and deployed from master by the "Docs site" workflow (#45)
- Six interactive widgets on the site, each wrapping the chapter's figure (which stays as the fallback without JavaScript and on github.com): `<cspace-twin>` (ch01), `<ur5-viewer>` (the UR5 in 3D with its 8 IK branches, ch02/ch03), `<edge-tunnel>` (edge checks that tunnel through a thin wall, ch04/ch05), `<planner-stepper>` (RRT, RRT-Connect and PRM step by step, ch05), `<path-smoothing>` (shortcut + collision-checked spline, ch06) and `<toppra-phase-plane>` (the s–ṡ phase plane and a jerk-limited S-curve, ch08). Their TypeScript cores are tested against golden fixtures written by the Python code, toppra and Ruckig (`web/fixtures/`); each widget's code loads only when it comes near the screen (#45)
- Show the real UR5: Universal Robots' official meshes (BSD-3-Clause, release 4.4.1; LICENSE and NOTICE in `robots/ur5/meshes/`) replace the primitive shapes in the URDF visuals, Meshcat and the 3D widget, and are shipped in the wheel; planning still uses the capsule collision model (#67)
- Notebooks for every chapter: new 04 (collision checking), 06 (path smoothing), 07 (path vs trajectory), 09 (Ruckig vs TOPP-RA) and 10 (controllers and execution), each executed with outputs and a Colab badge. On Colab, every notebook's setup cell now installs only the base package, so it no longer swaps Jupyter packages inside Colab's running runtime
- New pages: a glossary of the course's terms, appendix A3 (nearest-neighbour search: why it, not collision checking, dominates big trees), a teaching guide for instructors (4-week and 10-week plans, grading, lab setup), and `demos/02_fk_jacobian.py` (FK and where the Jacobian loses rank)
- "Check your understanding" questions with answers in chapters 01 to 10 and A3, aimed at the common misconceptions
- Corrected what two fact-checks (the README, chapters 00 to 10, the notebooks, the appendices and the glossary; checked against the code and the literature) found wrong or overstated, with every number re-run: TOPP-RA computes controllable sets backward, then one greedy forward pass; it is time-optimal on its grid and enforces limits at the gridpoints; an interpolating spline is never shorter than its polyline; shortcutting can switch the side of an obstacle; Ruckig's jerk is bounded but piecewise constant; TOPP-RA accepts a moving start along a fixed path; RRT struggles with narrow passages; 77 % of uniform UR5 samples are in collision; the URDF `rpy` convention is extrinsic XYZ; the UR5's offset wrist keeps its pose only through q2, q3, q4 and q6 at the wrist singularity; notebook 05's toy RRT now checks its edges
- Chapter 10 exercise: `control_torque` (PD + feedforward) and `delay_error` (what command latency costs), checked against small simulations (#39)
- Faster collision checking: plain-float broadphase and per-shape narrowphase in the collision manager (collision-free checks about 1.4x and scratch RRT-Connect about 1.7x faster, identical decisions; the per-shape teaching code is unchanged), and a slightly faster FK
- Learner walkthrough fixes: every chapter's "Run it" links its notebook with a Colab badge; the 3D UR5 viewer fits a phone screen and keeps the ch03 target in view; the edge-tunnel and planner-stepper prompts match what the widgets show
- Faster start-up: heavy imports (Meshcat, SciPy's splines, toppra's plotting) load only when first used, so `demos/00_start_here.py --headless` starts in 0.80 s instead of 1.33 s
- Fix: IK returns no solution for reachable wrist-singular and near-singular poses (#78)
- Fix: `segment_segment_distance` is wrong when one segment is a few micrometres long (#79)
- Fix: `RuckigTimeParameterizer` crashes on tiny moves between waypoints (#80)
- Fix: `python -m exercises check NN` reported "✓ All 0 checks pass" and exit code 0 when the exercise file failed to import (a syntax error or a bad import); it now names the file and line and exits 1. A deleted or renamed function is named too
- Property-based tests (Hypothesis) for kinematics, collision, planning and timing; they found #78 to #80
- Accessibility on the docs site: underlined links, code highlighting at ≥ 4.5:1 contrast, equations and code that scroll inside their own keyboard-reachable box on phones, notebook plots described by their titles instead of a placeholder. In every widget: a keyboard equivalent for each drag, visible focus, badge text at ≥ 5:1, dark mode in every browser, screen-reader announcements once a change settles, `prefers-reduced-motion` respected, and no touch-scroll traps
- `pip install -e ".[all]"` now includes pytest, so `python -m exercises check NN` works right after the Quickstart; `.[notebooks]` now includes `notebook`, so `jupyter notebook notebooks/...` works; `.[meshcat]` no longer needs yourdfpy (the visualizer reads the URDF with the repo's own parser), so `.[all]` installs about a quarter less
- `demos/05_planners_meshcat.py` and `demos/05_compare_planners.py` plan within ±π per joint: every planner now succeeds (OMPL RRT* used to fail 7 of 10 runs) and the interactive demo is about 3x faster
- The Meshcat server no longer outlives a demo that was killed or whose terminal was closed
- Docker: `make demo` and `make test` work right after `make build` (they start a throwaway container, no `make up` needed); the container runs a real init so orphaned processes are reaped; the build context skips `web/node_modules` and the site build output
- CI: new `fixtures` job (web golden fixtures match the Python code, within float noise across platforms), `web` job (vitest + widget bundle build), a timed property-test step, and a non-blocking `benchmarks` job that posts hot-path timings to the job summary; coverage is measured on one matrix entry, and pre-commit and Playwright are cached
- CONTRIBUTING: how to add a chapter, a widget, a "Check your understanding" question, a Break-it and a good first issue
- Social preview image (`docs/assets/social-preview.png`, regenerated by `tools/make_social_preview.py`)
- Fix a math rendering error in chapter 06
- Known limitations: no native Windows OMPL wheels (use WSL2 or Docker); OMPL honours its seed only once per process, while the from-scratch planners are bit-for-bit reproducible; TOPP-RA's acceleration limit can be exceeded by about 6 % between gridpoints on sharp corners (documented, with a Break-it); the repo's `rrt_star` uses a fixed neighbourhood radius, so it is not asymptotically optimal; the model's `wrist_2` offset is 1.65 mm off the real UR5, kept so FK/IK numbers don't change; Material for MkDocs reaches end of life on 2027-05-05 (#66)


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
