# Maintaining

The course is finished: chapters 00–10 and 12 are a fixed path, and the optional material sits beside it. Maintenance is
small and regular. It needs one or two people for about an hour a week. This page is the routine.
[CONTRIBUTING.md](CONTRIBUTING.md) holds the detail it links to: the saved replies, the release box and how to add
content.

| When | What | Section |
|---|---|---|
| Every week (Monday, after 06:00 UTC) | Triage; Dependabot; CodeQL; the scheduled CI runs | [1](#1-every-week) |
| When someone posts | Challenge results in Show and tell: reply, never rank | [2](#2-challenge-results-in-show-and-tell) |
| Every release | Release box, merge, the checks after the tag, and the support window | [3](#3-every-release) |
| After any task | Clean up what you made for it | [4](#4-the-cleanup-rule) |
| Before changing how things work | What not to do | [5](#5-what-not-to-do) |

## 1. Every week

### Triage

```bash
gh issue list --label needs-triage
gh issue list --label "good first issue" --search "comments:>0 no:assignee"
gh pr list --search "review:required -author:app/dependabot"
```

Then open Discussions → **Q&A** and **Lessons**, and look for posts with no reply.

- Give each `needs-triage` issue one of `needs-info`, `confirmed` or `mentor-available`, plus a type or area label
  (`bug`, `education`, `documentation`, `web-ui`, `docker`, …). The table of what each label means is in
  [CONTRIBUTING.md](CONTRIBUTING.md#triage-and-replies-maintainers).
- Reply with the four saved replies there (**Bug**, **Chapter question**, **"This explanation is wrong"**, **First
  PR**). Adapt each one to the post and fill in every `<...>`. A person reads, edits and posts every reply; a tool may
  draft one, never post it.
- A "this explanation is wrong" report gets a measurement, not an opinion: re-run the claim against the code, and reply
  with what you measured. A confirmed fix credits the reporter in the CHANGELOG.
- Good first issues: check in after 14 quiet days and unassign, with thanks, after 21. Keep about 10 open.

### Dependabot

Dependabot opens grouped PRs every Monday (`.github/dependabot.yml`). They need no release box and no changelog line:
the version doesn't change. If an update changes something a learner sees, the next release PR's changelog says so.

| Group | Ships to | Before merging |
|---|---|---|
| `actions` (GitHub Actions, pinned by commit SHA) | CI only | Green CI. Skim the release notes of a major version for changed inputs |
| `python` (`pyproject.toml`) | Learners' installs | Green CI, including `test-ompl`, `notebooks`, `demos` and the advisory `CI (macOS)`. A raised minimum version is a learner-facing change: say so in the next release's changelog |
| `ci-tools` (`.github/requirements.txt`) | CI only | Green CI |
| `pre-commit` | Contributors | `pre-commit run --all-files` passes; commit any files the new hooks reformat in the same PR |
| `web-runtime` (`three`, `urdf-loader`) | Every reader of the site | The PR's **Docs site** run: page-weight budget, smoke test and axe all green. Open one widget page from the PR's build if the update is a major version |
| `web-tooling` (vite, vitest, typescript, axe-core) | Builds and tests | Green `web` job and **Docs site** run |
| `docker` | The sandbox image and Docker learners | Rebuild locally (`cd docker && docker compose build`) and run `pytest tests/test_sandbox.py` with `SANDBOX_IMAGE` set; CI's `test-ompl` job does the same |

A red Dependabot PR is a real signal: fix the code in the same PR, or close the PR and pin the old version with a
comment that says why.

### CodeQL

CodeQL runs as GitHub's default setup (Python, JavaScript/TypeScript, Actions: weekly and on every PR).

```bash
gh api "repos/autonomics-labs/arm-planning-is-not-magic/code-scanning/alerts?state=open" \
  -q '.[] | "\(.number) \(.rule.id) \(.most_recent_instance.location.path):\(.most_recent_instance.location.start_line)"'
```

- **Fix at the source,** in a PR, as with any bug. Two past examples:
  - `actions/cache-poisoning` removed Post-Merge's manual trigger (see the comment at the top of `post-merge.yml`);
  - `py/clear-text-logging-sensitive-data` renamed values the logs printed.
- **Dismiss only after reading the code,** with the reason (false positive, or used in tests) and one sentence that a
  later reader can check. Never dismiss in bulk.

### The scheduled runs

Every night at 03:17 UTC, **CI (macOS)** and **toppra from source** run on `master`. They don't run on a push to
`master`: a macOS job that GitHub gave no runner used to put a red X on the merge commit. They still run on every
pull request. On Mondays at 06:00 UTC, **CI** re-resolves the floating dependencies, and **Traffic archive** runs at
06:30. A red scheduled run with no code change usually means a new release of a dependency broke something: open an
issue, labelled `confirmed` and `dependencies`, with the failing test.

- **The nightly macOS runs report in an issue, not on the commit.**
  - On `master`, a failing step doesn't fail the job. The run's `nightly report` job opens one issue per workflow,
    labelled `ci-nightly` ("Nightly on master: … didn't pass").
  - Each later run that doesn't pass adds a comment, and the first one that passes closes the issue.
  - The issue says whether a step failed, or a job left no result (no runner, or its time limit).
  - **One case still shows on a commit:** if GitHub gives the job no runner, that run shows as cancelled on the
    `master` commit it ran on. The issue says so.
  - **To check a fix on `master` without waiting for the night:** Actions → the workflow → **Run workflow** on
    `master`. It reports the same way.
- **CI (macOS)** is advisory: its check, `test (macos-latest, 3.12)`, isn't required, and neither are the
  `toppra-0-6-3` checks, so they can't block a merge. Post-Merge waits for `CI` only, so they can't hold up a
  release.
  - "The job was not acquired by Runner of type hosted" means GitHub had no macOS runner. That's not a test failure:
    re-run it later.
  - A real macOS failure is a bug like any other. Reproduce it on a Mac before merging anything that touches the
    failing code.
- **toppra from source** builds toppra 0.6.3 from its sdist, as learners on macOS and ARM Linux get it, because PyPI
  has toppra wheels for Linux x86_64 only. When toppra publishes macOS and ARM wheels, delete this workflow, and the
  C-compiler notes in `docs/00_setup.md` and the README's install line, in one PR.
- **Traffic archive** does nothing without the `TRAFFIC_TOKEN` secret, and its log says so.
- **CI's `videos-list` job** runs only on this schedule. It fails when the videos site's list of videos has changed
  (a new or retitled video) since the course's copy, `tools/videos.json`. Run `python tools/refresh_videos.py`, then
  commit `tools/videos.json` and the chapter pages it updates (their "Watch the N-second clip" lines).

## 2. Challenge results in Show and tell

There is no monthly challenge, no leaderboard and no ranking. Learners run `python -m exercises challenge`, then share
their results (`--json` prints them to paste) and their approach in Discussions → Show and tell. Reply as you would in
any Discussion, and point at the [challenge rules](exercises/README.md#challenges-beat-par) when a question is about
scoring.

- **Don't re-score, rank or verify posted results, and don't promise to.** A posted score is the learner's own run;
  its `entry_sha256`, `scene_seeds` and `course_version` say which file, seeds and release it came from.
- **To try a posted entry yourself,** to answer a question about it, read it first, then run it only in the sandbox
  (`tools/sandbox.py`: Docker, no network, a read-only copy of the course, limits on memory, CPUs, processes, output
  and time). Build the image from the released tag (`cd docker && docker compose build`), then run the entry from a
  clean copy of that release, in place of `exercises/my_challenges.py`:

  ```bash
  git clone --depth 1 --branch vX.Y.Z https://github.com/autonomics-labs/arm-planning-is-not-magic.git judge
  cp ENTRY/my_challenges.py judge/exercises/my_challenges.py
  python tools/sandbox.py --image arm-planning-is-not-magic:latest --ro "$PWD/judge":/course --workdir /course -- \
    python3 -m exercises challenge --json
  ```

  Never run an entry outside the sandbox: on your machine it runs as you. Then clean up (section 4): the `judge`
  copy, the entry and any containers.

## 3. Every release

The full rules are in [CONTRIBUTING.md](CONTRIBUTING.md#changelog-and-releases). In short:

1. **In the release PR:**
   - tick exactly one box (`patch`, `minor`, `major`);
   - run `python .github/scripts/release.py bump <patch|minor|major>`. It updates `pyproject.toml`, `CITATION.cff`,
     the changelog section, the notebooks' install pins and the instructor kit's release pins;
   - commit the changes. The `release-check` job fails if the box, the version, the changelog and the citation
     disagree.
2. **Merge.** Nobody pushes to `master` or makes a tag by hand.
3. **Post-Merge** waits for CI to pass on `master`, then does four things:
   - builds the sdist and wheel, the course as a PDF, and the lab handouts as a zip;
   - creates the tag `vX.Y.Z` and a GitHub Release with those four files;
   - uses the changelog section as the release notes;
   - starts the **Docs site** workflow on `master`, so the site rebuilds with the new tag.

**After the tag, check:**

```bash
V=X.Y.Z; SITE=https://autonomics-labs.github.io/arm-planning-is-not-magic
gh run list --workflow post-merge.yml --limit 1          # success
gh run list --workflow pages.yml --limit 2               # the workflow_dispatch run after it: success
gh release view "v$V" --json assets -q '.assets[].name'  # sdist, wheel, -$V.pdf, -$V-handouts.zip
curl -s "$SITE/versions.json"                            # "v2 (X.Y.Z)" (for 2.x), aliases ["latest"]
curl -s "$SITE/latest/00_setup/" | grep -c "v2/00_setup/" # not 0: /latest/<page>/ redirects to the release
```

Then, in a browser:
- `/v2/` shows `X.Y.Z` in the version selector (and `/v1/` still shows 1.5.1), and `/dev/` shows the "development version" banner;
- an old address such as `/08_toppra/#…` lands on the same section of `/v2/08_toppra/`;
- `/lite/` opens a notebook;
- one link in the PDF opens a `/v2/` page.

**After a minor or major release, update the teaching guide and the wiki.** The guide is in the private repository
`autonomics-labs/arm-planning-instructors`, out of `release.py`'s reach:
- its `teaching_guide.md` and README pin repository links to `blob/vX.Y.0` and name the support window (`vX.Y.x`):
  move both to the new release, and check its links resolve;
- the wiki's For instructors and Home pages name the release to pin and the current release.

**If something failed:**
- **Post-Merge:** use **Re-run jobs** on the failed run. It replays the same commit. There is no manual trigger, on
  purpose.
- **The site still shows the previous release:** run `gh workflow run pages.yml --ref master`.
- **A broken release:** don't delete the tag. Fix it in a `patch` release (as 1.3.1 did for 1.3.0).

### The support window

Classes plan a term around one release, so the newest minor release is supported for a term: **a class can pin
`v2.2.x` and finish the term on it.**
- **Only fixes ship as `v2.2.x`** (a `patch` release): wrong text or numbers, bugs, broken installs, security
  fixes.
- **A patch never changes what a class is graded on:** no check's inputs, no exercise's expected answer, no
  challenge's par and no chapter's order.
- **New material waits for the next minor release** (2.3.0). From 2.0 on, a minor release keeps getting fixes for six
  months after the next one is released, so a term that starts on it can end on it.
- **Batch the fixes.** Tag a patch when something is broken for learners, not after every merged PR. A class can't
  follow a release a day.

## 4. The cleanup rule

When a task is done, its PR is merged or its release is checked, delete everything you made for it:
- scratch clones and worktrees;
- virtual environments and `node_modules` copies;
- site builds and release-asset builds;
- Playwright traces and screenshots;
- challenge entries;
- containers, and images you built for that task only.

Keep only what an open task still needs. Delete with guarded paths, so an empty variable can't become `rm -rf /`:

```bash
rm -rf "${SCRATCH:?}/site-build"     # fails instead of deleting / when SCRATCH is unset
docker ps -a --filter ancestor=arm-planning-is-not-magic:latest   # containers left behind
```

## 5. What not to do

- **Don't tag a new major release until the docs keep the previous one.** Before tagging 2.0.0 (or any X.0.0), build
  the versioned site (`python tools/versioned_site.py --out site`). Check that it has `/v1/` built from the newest 1.x
  tag next to `/v2/`, and that `/latest/` points at `/v2/`. Readers of 1.x, and every 1.x PDF, link into `/v1/`.
- **Don't rename or renumber a page** of the main path (00–10, 12), the appendices or the notebooks.
  - Its address is in the wiki, the videos site, every released PDF and people's bookmarks.
  - The redirects at `/<page>/` and `/latest/<page>/` exist only for pages the latest release still has.
- **Don't put a new feature, or a change to a check, an exercise's answer or a challenge's par, in a patch release.**
  It goes in the next minor release (section 3, the support window).
- **Don't push to `master` or tag by hand,** and don't give Post-Merge a manual trigger (CodeQL's cache-poisoning
  alert). Don't put the tag trigger back in `pages.yml`: the `github-pages` environment deploys from `master` only.
- **Don't run a posted challenge entry outside the sandbox** (section 2).
- **Don't promise a monthly challenge, secret seeds or re-scored rankings.** Learners run `python -m exercises
  challenge` and share their results and approach in Show and tell.
- **Don't add requests to other sites** (fonts, analytics, embeds) **or cookies.**
  - [docs/privacy.md](docs/privacy.md) promises none beyond what it lists.
  - The page-weight budget and the axe accessibility check run on every PR. Don't turn either off to get a PR
    through.
- **Don't post replies to learners that a person hasn't read and edited.**
