# Contributing

## Setup

Use **Python 3.10–3.13** (what CI tests) and Git; see [chapter 00](docs/00_setup.md) for platform requirements.
On macOS, the system `python3` may be 3.9: use an installed supported Python (3.12 below), and install
Command Line Tools with `xcode-select --install` if needed for TOPP-RA's source build. On macOS and ARM Linux,
pip currently builds TOPP-RA 0.6.3; it is covered by CI while newer compatible wheels are unavailable.

Fork the repository on GitHub if you plan to submit a PR, and use your fork's URL in the clone command below.
The upstream URL is sufficient for local checks. Replace `python3.12` with your supported interpreter if different.

```bash
git clone https://github.com/autonomics-labs/arm-planning-is-not-magic.git
cd arm-planning-is-not-magic
git switch -c my-change
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -e ".[dev]"
pre-commit install
```

`[dev]` installs the test tools, OMPL, the 3D viewer (viser), the notebook tooling and the linters; the docs preview needs
the separate `[site]` extra below. Activate `.venv` in each new terminal. The first pre-commit run downloads
its own hook environments and may take longer than later runs. CI runs the same
pre-commit hooks on every file, so a clean `pre-commit run --all-files` means lint will pass.

For a good first issue, reply on the issue to claim it before starting and check the mentoring comment.
If no mentor is named, ask the commenting maintainer who will review your first draft.

By participating you agree to follow the [Code of Conduct](CODE_OF_CONDUCT.md).

Maintainers: the weekly and per-release routine is in [MAINTAINING.md](MAINTAINING.md).

## Running Tests

While working, run the tests named in the issue and the demo you changed. For example, for demo 00:

```bash
python -m pytest tests/test_demo_imports.py -q
HEADLESS=1 MPLBACKEND=Agg python demos/00_start_here.py --headless
pre-commit run --files demos/00_start_here.py docs/00_setup.md tests/test_demo_imports.py
```

To run one test, use `python -m pytest path/to/test_file.py::test_name -q`.
For a new demo CLI flag, copy the subprocess pattern in
`tests/test_demo_02_fk_jacobian.py::test_demo_02_headless_cli_runs_and_prints_singularity`;
`tests/test_demo_imports.py` checks imports and structure, and does not run demo 00's CLI.
The commands requesting new flags in an issue are acceptance checks for your implementation; they can fail
before you make the change. List your exact test command and result in the PR's Testing section.

Quick run (no OMPL required):

```bash
pytest tests/ -m "not ompl"
```

Full suite, including OMPL tests (`[dev]` already includes OMPL through `[all]`; see `docs/00_setup.md`):

```bash
pytest tests/
```

## Preview the docs

From the repository root, with the virtual environment active:

```bash
python -m pip install -e ".[site]"
python tools/site_prep.py
zensical serve
```

Open the local URL the server prints. In a second terminal, activate the same environment and re-run
`python tools/site_prep.py` after editing `docs/`, `README.md`, `exercises/README.md` or notebooks.
The server watches the generated `build/site-src/`, not those source files directly. Stop it with Ctrl+C.

This preview shows static figures until the widgets are built. A prose-only change does not need Node.js.
For live widgets, use a Node.js version allowed by `web/package.json`'s `engines` field and the build commands in
[web/README.md](web/README.md), copy `web/dist/` into `docs/assets/widgets/` as the Pages workflow does, then re-run preparation.
Before submitting a docs change, run the complete build:

```bash
python tools/site_prep.py && zensical build --strict && python tools/site_post.py site
```

Live preview omits the finishing step in `site_post.py`. With Node installed, that step also renders the maths
(`tools/prerender_math.mjs`), so the pages need none of KaTeX's JavaScript; without Node, the browser renders it.

## Changelog and Releases

Every pull request adds one bullet per change under `## [Unreleased]` in `CHANGELOG.md`.

A release is part of a pull request too: CI never pushes to `master`.

1. Tick exactly one box under **Release** in the PR description: `none`, `patch`, `minor` or `major`.
   New backwards-compatible CLI flags, such as demo 00's seed/planner options, are `minor` when released on
   their own. Use `none` when a maintainer is collecting changes for a later release: leave version files
   unchanged and keep your changelog entry under `[Unreleased]`.
2. For `patch`, `minor` or `major`, run this in your branch, review `git diff --name-only`, and commit all
   release metadata and notebook install pins it changes:

   ```bash
   python .github/scripts/release.py bump minor   # or patch / major
   ```

   It sets the version in `pyproject.toml` and in `CITATION.cff` (with today's date as `date-released`), and moves
   the `[Unreleased]` entries into a new `## [X.Y.Z] - date` section. It also updates every notebook's Colab
   install line to the new tag, and the release the instructor kit's examples pin a class to
   (`instructor/README.md`); those diffs are expected even when your change is only to a demo.
3. The `release-check` job fails if the box, the version and the changelog section disagree, or if `CITATION.cff`
   cites a different version than `pyproject.toml`.
4. After the merge, when CI passes on `master`, the Post-Merge workflow creates the tag `vX.Y.Z` and a GitHub Release
   (sdist, wheel, and that changelog section as notes).

If two PRs bump the version at the same time, the second gets a merge conflict on the version line. Rebase it and run
`bump` again.

CI's macOS leg runs in its own workflow, `CI (macOS)` (`.github/workflows/ci-macos.yml`). With `toppra from source`
(toppra 0.6.3 built on macOS and ARM Linux), it runs on every pull request, and on `master` every night and by hand,
not on each merge. GitHub's hosted macOS runners sometimes have no capacity: the job is then never started and GitHub
cancels it after about 15 minutes, with no step run and the note "The job was not acquired by Runner of type hosted".
That is not a test failure; re-run it when runners are free. Neither workflow is a required check, and Post-Merge
waits for `CI` only, so neither can block a merge or a release.

## What a change may touch

The course is finished, and it stays maintainable by keeping each change small. **A new concept touches only the
five places below: 2–8 files, in Python and Markdown.** Most touch 4: the code, its test, the chapter and the
changelog. An exercise adds 3 (the stub, the solution and the check), and a notebook cell 1:

| # | Place | When |
|---|---|---|
| 1 | The Python implementation (`core/`, `planners/`, `parameterization/`) **and its unit test** in `tests/` | always, unless the concept is prose only |
| 2 | **One section of its chapter**: the text, the `Run it` command, a "Check your understanding" question | always |
| 3 | **One exercise and its check** in `exercises/` | only for a skill to practise, not just to know |
| 4 | A cell in the chapter's **existing** notebook, or a flag on an existing demo | optional |
| 5 | One line in `CHANGELOG.md` | always |

**It doesn't get** a new widget or TypeScript port (the widgets are frozen), golden fixtures, a notebook or demo of
its own, a video, a site tool, a CI job or a new dependency. The browser notebooks, the instructor kit, the versioned
docs and the videos are frozen too: fix them, don't grow them.

If a concept really needs one of those, **open an issue first**. Say which learner it helps, with evidence, and what
it costs: files, CI minutes, dependencies, and the places a later change will have to touch. The default answer is no.
Replacing a tool with a simpler one is welcome when the old one goes in the same PR.

Before you open the PR:
- [ ] The change touches only the places above (or an issue agreed on more).
- [ ] Every number in the text comes from running the code.
- [ ] Nothing new to keep in step: no second list of something that already has one, no generated file without
      its check.

## How to Add an Exercise

Exercises live in `exercises/` (see its README). To add one for chapter NN:

1. Add a function stub to `exercises/chNN_<topic>.py` with a docstring that explains the task and gives a hint,
   ending in `raise NotImplementedError("TODO: implement <name>()")`. Register a new file in `CHAPTERS` in
   `exercises/__init__.py`.
2. Put the same function, solved, in `exercises/solutions/chNN_<topic>.py`.
3. Add checks to `exercises/checks/test_chNN.py`. Load the module with `ex = load("NN")`, and give every assert
   a message that tells the learner what to fix.
4. Run `python -m exercises check NN --solutions`; CI runs the same command for every chapter.

## How to add course content

Short recipes. Copy an existing chapter, widget or question rather than starting from a blank page. Every number you
write must come from running the code: run it, then paste.

### A chapter

1. **Files:** `docs/NN_<topic>.md` and, if there is hands-on code, `notebooks/NN_<topic>.ipynb`,
   `demos/NN_<topic>.py` and an exercise (see above). The chapter number is the prefix everywhere.
2. **Shape:** use this exact order, so the course reads as one book (chapter 01 is the reference):
   - H1 and a one-line hook;
   - `## At a glance`: 3 bullets that start with a verb (explain / compute / predict), plus a
     `**Time:** … **Prerequisites:** …` line;
   - numbered prose sections, `## 1. …`;
   - figures with real alt text and an italic *What to notice:* caption;
   - `## Run it`: a Colab badge for the notebook, and the exact, verified demo commands;
   - a `> [!TIP]` **Break it** box;
   - `## Check yourself` (`python -m exercises check NN`);
   - `## Check your understanding`;
   - `## Exercises`;
   - optionally `## Further reading` (the original papers, with one line on what each adds);
   - `---` and `**Previous:** … · **Next:** …`.
3. **Figures:** generate them, never draw them by hand. Add a `draw_NN_…` function to `tools/make_figures.py` and
   register it in `FIGURES`. CI runs `python tools/make_figures.py --check`.
4. **Maths:** write inline maths as `` $`...`$ `` and display maths in a ```` ```math ```` fence at the top level, not in a
   list item. GitHub's Markdown gets to plain `$...$` and `$$` first: it eats the backslash of `\,` `\|` `\{` `\\`
   and turns `_` pairs into italics. These two forms reach its renderer as written, the GitHub app shows them as code,
   and `site_prep.py` turns them into the `$` and `$$` the site renders. In a fence, start a row with `\\` rather than
   end a line with it, and use `\mathrm` instead of `\operatorname`: GitHub gets both wrong.
   `tests/test_site_build.py` checks all of this.
5. **Notebook:** start from an existing one. Keep the Colab badge and the first setup cell, and commit it executed
   with outputs (`tests/test_notebooks.py` checks that).
6. **Site:** add the page to `nav` in `mkdocs.yml`, or `zensical build --strict` fails. Anything outside the main path
   (00–10 and 12: chapter 11, the capstone, appendices) goes in the `Optional` group and the README's "Optional" table, so
   the main path stays one sequence with one time estimate. Update the Previous/Next links
   of the neighbouring chapters and the README course map. Follow [Preview the docs](#preview-the-docs) for the
   initial preparation, live editing and complete build.
7. **Check:** `python tools/site_prep.py && zensical build --strict && python tools/site_post.py site` (with the `site`
   extra), `pytest --nbmake notebooks/NN_*.ipynb`, the demo with `--headless`, and `pre-commit run --files <files>`.

### A "Break it" experiment

One change, a prediction, and a measured result, inside the chapter's tip box:

```markdown
> [!TIP]
> **Break it.** One sentence of setup.
>
> 1. **Change:** `tp.GRID_STEP = 0.1` (a coarser TOPP-RA grid). **Predict:** do the limits still hold?
>    **Then run:** the chapter's snippet. **You should see:** peak |acceleration| **7.06** against a limit of 3,
>    because TOPP-RA enforces the limits only at its gridpoints.
```

- Change exactly one thing, and say what it is.
- The command must be copy-pasteable and deterministic (seeded).
- Run it **exactly as written** and paste the real number.
- Explain *why* in one sentence: the point is the mental model, not the number.

### A "Check your understanding" question

Aim each question at one misconception, and give a short answer and the reason. Keep 3–5 per chapter, in the
`## Check your understanding` section just before `## Exercises`:

```markdown
<details>
<summary><strong>Does fitting a spline through the waypoints shorten the path?</strong></summary>

**No, it makes it a little longer.** An interpolating spline passes through every waypoint, so it can't be shorter
than the polyline (17.37 → 19.24 rad on demo 07's path).

</details>
```

- Keep the blank lines around the answer, so the Markdown renders on GitHub and on the site.
- Any number in the answer must come from code you ran.

### An interactive widget

**The widgets are frozen:** every chapter from 01 to 10 has one, and a new one needs an issue first (see [What a
change may touch](#what-a-change-may-touch)). This recipe is for fixing or reworking the ones there are.

Widgets live in `web/` (TypeScript, no framework; see [web/README.md](web/README.md)). Python stays the source of
truth.

1. **Core:** port the algorithm to `web/src/core/<name>.ts`, with no DOM access, so it can be tested in Node.
2. **Fixtures from Python:** add a `build_<name>_fixture()` to `tools/export_fixtures.py`, register it in
   `FIXTURES`, and run `python tools/export_fixtures.py` to write `web/fixtures/<name>.json`. Never hand-write golden
   numbers. Test the core against the fixture with vitest in `web/src/__tests__/`. CI runs
   `export_fixtures.py --check`, `npm --prefix web test` and `npm --prefix web run build`.
3. **Widget:** a custom element in `web/src/widgets/<tag>.ts`:
   - Shadow DOM with **no** `<slot>`, so the light-DOM fallback image disappears once the widget upgrades;
   - configured only through `data-*` attributes (`data-preset`, …);
   - cancels its `requestAnimationFrame` in `disconnectedCallback`;
   - exports a `register…()` function.

   Add one line to **`web/src/widgets.json`**, the one list of widgets: its tag and the name of that function. The
   loader (each widget is fetched when it nears the screen), the eager module the tests use, the PDF export, the site
   checks and the accessibility tests all read it; `tests/test_release_assets.py` checks it names exactly the widgets
   `web/src` defines.
4. **Accessibility checklist** (the pattern is in `web/src/widgets/page-theme.ts`, and the tests are in
   `web/src/__tests__/widget-a11y.test.ts`):
   - [ ] Every pointer action has a keyboard equivalent, with a visible "Keyboard:" hint. Interactive canvases get
     `tabindex="0"`, `role="application"`, `aria-roledescription` and an `aria-label`; read-only ones get
     `role="img"`.
   - [ ] There is a visible focus ring: `:focus-visible` on buttons, inputs **and** canvases.
   - [ ] Dark mode uses `followPageScheme(this, redraw)` with `:host([data-dark])`. Never use `:host-context`: only
     Chromium supports it, and Safari and Firefox drop any rule that mentions it.
   - [ ] Screen readers hear a result once things settle, through `Announcer`. Don't put `aria-live` on a readout that
     changes every frame.
   - [ ] Text contrast is at least 4.5:1 and strokes at least 3:1, in light and dark mode.
   - [ ] `prefers-reduced-motion` is respected: nothing loops forever.
   - [ ] On touch screens (`@media (pointer: coarse)`), canvases use `touch-action: pan-y` and sliders are at least
     32 px tall (24 px elsewhere).
   - [ ] Nothing overflows at 360 px.
   - [ ] Every slider has an `aria-valuetext` that says its value with a name and unit ("shoulder angle -0.55
     radians"), kept up to date as it moves: a screen reader reads it instead of the bare number.
5. **Embed:** wrap the chapter's existing figure, so readers without JavaScript (and readers on github.com) still see
   it:

   ```html
   <my-widget data-preset="chapterNN"><img src="figures/NN_name.png" alt="What the figure shows"></my-widget>
   ```

   Keep the contents inline: an `<img>`, `<em>` or a link, never `<p>` or `<div>`, or the fallback leaks onto the
   site. After the site builds with it, run `python tools/widget_heights.py site`: it measures the widget's height once it
   is live, and `web/src/loader.ts` reserves that height while its code loads, so the page doesn't jump. Run it again
   whenever a widget's layout changes; `tools/site_budget.py --check` fails on layout shift over 0.1.
6. **Check:**
   ```bash
   npm --prefix web test && npm --prefix web run build
   python tools/site_prep.py && zensical build --strict && python tools/site_post.py site && python tools/site_smoke.py site --expect-widgets
   ```

### A good first issue

A good first issue is one pull request's worth of work that someone new can finish without asking. Use the issues
labelled `good first issue` (#68–#77) as templates:

- **Context:** why it matters, with links to the chapter or code.
- **What to do:** numbered steps.
- **Files:** exact paths. Check them against `master` before you post.
- **Acceptance criteria:** checkboxes a reviewer can verify.
- **How to test:** copy-pasteable commands.
- **Labels:** `good first issue` plus one area (`education`, `documentation`, `tests`, `enhancement` or `web-ui`).

## Triage and replies (maintainers)

Every issue form adds `needs-triage`, so the daily queue is short:

```bash
gh issue list --label needs-triage                       # new issues nobody has looked at
gh issue list --label "good first issue" --search "comments:>0 no:assignee"   # someone may have asked to take one
                                                       # (maintainer comments count too: open each)
```

Then open Discussions → **Q&A** and **Lessons** and look for posts with no reply.

**Labels:**

| Label | Means | Next step |
|---|---|---|
| `needs-triage` | New; nobody has looked yet | Replace it with one of the three below, and add a type/area label |
| `needs-info` | Waiting on the reporter (command, output, setup) | Use the "Bug" reply below |
| `confirmed` | Reproduced or agreed; ready to work on | Fix it, or label it `good first issue` with context and a test command |
| `mentor-available` | A named maintainer has said, in a comment, that they'll guide a first-time contributor to a merged PR | Assign the contributor within a day of their asking |

**Mentored good first issues:**
- A comment claims the issue. Assign the claimer, and the mentor posts "I'll mentor this".
- Check in after 14 quiet days. Unassign, with thanks, after 21.
- Keep about 10 good first issues open: replace each merged one from the backlog.
- At most 3 claimed issues per mentor.

**Replies.** Answers to learners come from a person. Tools can draft, but a maintainer reads, edits and posts. Save
these four as GitHub saved replies (Settings → Saved replies; they're per account), then adapt each one to the post
and replace every `<...>` before posting:

- **Bug:**

  > Thanks! Can you add the exact command, its full output, and the output of
  > `python -c "import sys, numpy; print(sys.version, numpy.__version__)"` (and OMPL's version, if the problem is
  > with a planner)? I've labelled it `needs-info`; we'll pick it up when you reply.
- **Chapter question:**

  > Good question. It's chapter NN, section X. Short answer: … If that doesn't settle it, tell us which sentence lost
  > you; that tells us what to rewrite.

  Then mark the answer.
- **"This explanation is wrong":**

  > Thank you, this is the most useful kind of report a course gets. We'll check it against the code and the source.
  > If you're right, the fix credits you in the CHANGELOG.

  Then re-run the claim, as the fact-check rounds did, and reply with what you measured.
- **First PR:**

  > Welcome, and thanks! CI runs the same checks as `pre-commit run --files <your files>` and `pytest`. A draft PR
  > early is fine. @<mentor> will review.

## Challenge results (maintainers)

Learners share their own challenge results and approach in Show and tell; nobody re-scores or ranks them.
How to reply, and how to try a posted entry safely:
[MAINTAINING.md, section 2](MAINTAINING.md#2-challenge-results-in-show-and-tell).

## How to Add a Robot (UR family)

The course loads Universal Robots arms: `URDFRobotModel` reads a chain from `base_link` to `ee_link` of six revolute
joints, in the UR5's link frames and joint names, which the closed-form IK (chapter 03) relies on. Any UR arm fits,
e.g. a UR16e. The UR3e and UR10e were added this way: copy one of them.
For another serial revolute arm, see [A5: Bring your own arm](docs/A5_bring_your_own_arm.md) and `OTHER_ARMS`: the
SO-101 walkthrough uses a named tip, fitted capsules and numerical IK.

1. **The URDF:** `robots/<name>/<name>.urdf`, from a copy of `robots/ur10e/ur10e.urdf` (or `ur3e`). Change the
   `<robot name>`, the joint origins to Universal Robots' DH values for your arm (`config/<name>/default_kinematics.yaml`
   in [Universal_Robots_ROS2_Description](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description)), the
   limits to its `joint_limits.yaml`, and the meshes' `<visual><origin>` to its `visual_parameters.yaml`. Say where
   each number came from in the header comment, as the UR10e's does.
2. **The meshes:** copy UR's collision STLs to `robots/<name>/meshes/collision/`, with that repository's `LICENSE` and
   a `NOTICE` giving the release, the commit and the paths (copy `robots/ur10e/meshes/NOTICE`). Leave the visual DAE
   meshes out: about 10 MB each.
3. **The capsules:** `python tools/fit_capsules.py robots/<name>/<name>.urdf --write` fits the collision capsules
   around those meshes and writes them into the URDF.
4. **The registry:** add `"<name>": _ROBOTS_DIR / "<name>" / "<name>.urdf"` to `ROBOTS` in `core/robot_model.py`, and
   an empty `robots/<name>/__init__.py`. In `pyproject.toml`, add `"robots.<name>"` to the package data and its
   `meshes/LICENSE` to `license-files`, as for `ur10e`.
5. **Run it:** `python demos/00_start_here.py --headless --robot <name>` and `python demos/07_plan_and_time.py
   --headless --robot <name>`. Both scale their scene to the arm's reach on their own (demo 00's `fit_scale`); demo
   00 stops with a clear error if no scale near its reach keeps its task.
6. **Test it:** `pytest tests/test_more_robots.py tests/test_fit_capsules.py tests/test_ur5_meshes.py` picks the new
   entry up: every mesh point inside the capsules, the capsules as the tool fits them, demo 00's task at its scale,
   and the package data and license. To check its FK against UR's DH table too, add your arm's DH values
   to `UR_DH` (and its upstream frames to `UPSTREAM`) in `tests/test_more_robots.py`, and its name to `E_SERIES`.

## How to Add a New Planner

1. Add one entry mapping a display name to the OMPL class in `PLANNERS` in `planners/ompl.py`.
2. Optionally add tuning (`goal_bias`, `default_range`, `objective`) under the same name in `_PLANNER_TUNING`.
3. That's it: `OMPLPlanner(state_space, "BIT*")` and `demos/05_compare_planners.py` pick it up automatically.

```python
PLANNERS: Dict[str, Any] = {
    ...
    "BIT*": og.BITstar,
}
```

## How to Add a New Collision Shape

Collision checking asks one question: *is a capsule axis (segment) closer to the shape than the capsule's
radius?* (See `docs/04_collision_checking.md` §4.3.) A new **convex** shape only has to say how far points are:

1. Subclass `CollisionShape` and implement `distance_to_points(points)`: distance from each point
   (array `(..., 3)`) to the solid shape, `0` inside. That is enough. The default `segment_distances`
   searches along each link for the closest point, so a link touched in its middle is still caught.
2. Recommended: implement `bounds()` -> `(lowest corner, highest corner)` of an enclosing box, so the
   broadphase can skip the shape when it is far from the arm.
3. Optional, for speed: override the classmethod `segment_distances(shapes, p1, p2, max_distance)` with an
   exact closed form that handles all shapes of your type at once (see `Sphere` and `Box`).
4. Add a test that compares your distances with dense sampling along random segments (see
   `test_segment_distances_match_dense_sampling` in `tests/test_collision_manager.py`).

```python
class Pole(CollisionShape):
    """Vertical capsule obstacle: a segment from bottom to top, inflated by radius."""

    def __init__(self, bottom, top, radius):
        self.bottom, self.top = np.asarray(bottom, float), np.asarray(top, float)
        self.radius = float(radius)

    def distance_to_points(self, points):
        axis = self.top - self.bottom
        t = np.clip(((points - self.bottom) @ axis) / (axis @ axis), 0.0, 1.0)
        closest = self.bottom + t[..., None] * axis
        return np.maximum(np.linalg.norm(points - closest, axis=-1) - self.radius, 0.0)

    def bounds(self):
        low, high = np.minimum(self.bottom, self.top), np.maximum(self.bottom, self.top)
        return low - self.radius, high + self.radius
```

Do not test only the link end points (`check_point` at each joint): an obstacle touching the middle of a
long link is missed that way.

## Dependency versions

The lower bounds in `pyproject.toml` (mirrored in `requirements.txt`) are the oldest versions CI already installs and
tests, read from its logs; the comment above `dependencies` names the job each comes from. Don't lower one without
running the tests on that version. When a CI job's oldest install moves up (for example when a library drops Python
3.10), raise the bound to match.

**No bound above what Google Colab preinstalls.** Each notebook's first cell installs the course on Colab, and if
that upgrades or downgrades a package Colab already has, the learner must restart the runtime before anything works.
Before raising a bound, compare it with `pip-freeze.txt` in [googlecolab/backend-info](https://github.com/googlecolab/backend-info).
That is why matplotlib's bound is 3.10.0, Colab's version, below what the newer Pythons resolve.

**CI tests the bounds as written.** Its Python 3.10 entry (`test (ubuntu-latest, 3.10)`) installs each runtime
dependency at exactly its lower bound (`.github/scripts/minimums.py` turns `dependencies` into pip constraints); the
other entries install the newest versions. So a PR that lowers or raises a bound is tested at the new bound, and
every dependency needs a plain `>=` bound for the script to read.

## Code Style

- Formatter/linter: [ruff](https://docs.astral.sh/ruff/)
- Line length: 100
- Run `ruff check --fix .` before committing, or let the pre-commit hook handle it.

## Documentation

Every major new concept should have a matching doc in `docs/`. Follow the existing numbered format (e.g. `docs/12_my_concept.md`) and include an **Exercises** section at the end.

### Figures and README media

All images are generated from the code, never drawn by hand, so they stay true when the code changes:

- **Course figures** (`docs/figures/*.png`): `python tools/make_figures.py` regenerates them; CI runs
  `python tools/make_figures.py --check` and fails if a figure is stale.
- **README screenshots and hero GIF** (`docs/assets/`): `python tools/capture_readme_media.py` replays the demos in
  viser inside a headless Chromium and captures the real terminal output of the commands the README names.
  It needs the course's 3D viewer (`pip install -e ".[all]"`), `pip install playwright pyoxipng` and
  `python -m playwright install chromium`, plus ffmpeg and gifsicle for the hero.
  The hero uses the fixed goal-side camera, seed 1, the same planner labels and timing; `hero_still.png` is its
  final frame (the winner's), and `start_here_viser.png` is an unlabelled mid-motion frame. Rerun when a scene, planner or
  printed table changes; `--only hero|planners|terminal|controller` redoes one item and leaves no server or browser
  running. PNG stills use compact palettes for the page budget; `hero.mp4` is the copy the docs site plays.
  **The social preview (`docs/assets/social-preview.png`) is frozen:** no run of the script rewrites it, `--only hero`
  included. GitHub shows its own copy, uploaded by hand in the repo's Settings → Social preview (there is no API),
  so a regenerated file would only drift from it, and `tests/test_social_preview.py` fails if its sha256 changes.
  To change it on purpose: `python tools/capture_readme_media.py --social-preview` (it keeps the text panel and
  redraws the hero's winner at the goal), update the test's hash, and re-upload the file in Settings.

### Export the course as PDF

After the strict site build, install the browser once with `pip install "playwright==1.65.3" && python -m playwright install chromium`,
then run `python tools/site_pdf.py site --out build/course.pdf`. This exports one PDF with a contents page, all
chapters, appendices and notebook outputs, using the same local figures and KaTeX as the site. Widgets print as
static figures, answers expand, and page links point to the published site's `/latest/` pages. No PDF plugin or TeX install is needed.
For a versioned build, pass `site/v1` and `--site-url https://autonomics-labs.github.io/arm-planning-is-not-magic/v1/`;
`release_assets.py` does that itself: a release's PDF links to `/v<major>/`, a dev build's to `/dev/`.
Each GitHub Release carries this PDF and the lab handouts to print (`arm-planning-is-not-magic-<version>.pdf` and
`-handouts.zip`, printed by `tools/teaching_materials.py` from the same commit). Post-Merge builds them with `python tools/release_assets.py site --version <version>`, from a site
prepared with `python tools/site_prep.py --ref v<version>`, and the Pages job builds them from `site/dev` on every PR.

## License of your contribution

Code contributions are under the project's [MIT license](LICENSE). Contributions to the course text and figures
(`docs/`, the notebooks' prose, `instructor/`) are under both MIT and [CC BY 4.0](LICENSE-docs), the licenses the text is offered under.
