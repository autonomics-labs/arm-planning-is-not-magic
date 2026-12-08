# Maintaining

The course is finished: chapters 00–10 and 12 are a fixed path, and the optional material sits beside it. Maintenance is
small and regular. It needs one or two people for about an hour a week, plus the monthly challenge. This page is the
routine. [CONTRIBUTING.md](CONTRIBUTING.md) holds the detail it links to: the saved replies, the release box and how
to add content.

| When | What | Section |
|---|---|---|
| Every week (Monday, after 06:00 UTC) | Triage; Dependabot; CodeQL; the scheduled CI runs | [1](#1-every-week) |
| Every month | The challenge: entries re-scored by hand | [2](#2-every-month-the-challenge) |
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

On Mondays at 06:00 UTC, **CI** re-resolves the floating dependencies. **CI (macOS)** and **toppra from source**
run at the same time, and **Traffic archive** at 06:30. A red scheduled run with no code change usually means a new
release of a dependency broke something: open an issue, labelled `confirmed` and `dependencies`, with the failing
test.

- **CI (macOS)** is advisory: its check, `test (macos-latest, 3.12)`, isn't required, so it can't block a merge or a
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
  commit `tools/videos.json` and the chapter pages it updates (their "Watch the video" lines).

## 2. Every month: the challenge

A month's entries are re-scored **by hand, for now**: there is no leaderboard tool. Entries are other people's code,
so read each one, then run it only in the sandbox (`tools/sandbox.py`: Docker, no network, a read-only copy of the
course, limits on memory, CPUs, processes, output and time).

1. **Build the image** once per release, from the released tag: `cd docker && docker compose build`. The scores'
   `course_version` comes from the image, so an old image reports an old version.
2. **Open the thread** in Discussions → Show and tell. Give the deadline and the course version entries must use.
   Entrants practise on the public seeds (1, 2 and 3, the default of `python -m exercises challenge`) and post that
   JSON with a link to their `my_challenges.py`. The JSON's `entry_sha256` pins the file they entered.
3. **After the deadline, pick three new scene seeds** (any integers above 3) and post them in the thread. Nobody could
   tune an entry to seeds that didn't exist when they entered.
4. **Read each entry, then re-score it in the sandbox** on those seeds, from a clean copy of the release with the
   entry in place of `exercises/my_challenges.py`:

   ```bash
   git clone --depth 1 --branch vX.Y.Z https://github.com/autonomics-labs/arm-planning-is-not-magic.git judge
   cp ENTRY/my_challenges.py judge/exercises/my_challenges.py
   python tools/sandbox.py --image arm-planning-is-not-magic:latest --ro "$PWD/judge":/course --workdir /course -- \
     python3 -m exercises challenge --scene-seed S1 S2 S3 --json > ENTRY/scores.json
   ```

   - Check that `entry_sha256` in `scores.json` is the one in the entrant's post: it's the file they entered.
   - An entry that fails a seed is disqualified from that challenge.
   - **Fewest-checks needs reading,** because its count is measured inside the entry's own process. Calling
     `robot.in_collision(q)` or `space.is_valid(q)` is fine. Anything that changes, wraps, replaces or resets the
     check counter, the collision checker or the scorer is not: that entry doesn't rank on fewest-checks (say why in
     one sentence in the thread). Its other scores still count.
   - Never run an entry outside the sandbox: on your machine it runs as you.
5. **Publish.** Rank each challenge separately: lower wins, ties go to the earlier post. Put the three tables on the
   wiki's **Challenge leaderboard** page under the month's heading: handle, score, par (par is the reference entry on
   the same seeds: `python -m exercises challenge --solutions --scene-seed S1 S2 S3`), entry sha256 (12 characters),
   the seeds and the course version. Post the same tables in the thread.
6. **Clean up** (section 4): the `judge` copy, the entries' folders and any containers. Keep the image only until the
   next release.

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
curl -s "$SITE/versions.json"                            # "v1 (X.Y.Z)" (for 1.x), aliases ["latest"]
curl -s "$SITE/latest/00_setup/" | grep -c "v1/00_setup/" # not 0: /latest/<page>/ redirects to the release
```

Then, in a browser:
- `/v1/` shows `X.Y.Z` in the version selector, and `/dev/` shows the "development version" banner;
- an old address such as `/08_toppra/#…` lands on the same section of `/v1/08_toppra/`;
- `/lite/` opens a notebook;
- one link in the PDF opens a `/v1/` page.

**If something failed:**
- **Post-Merge:** use **Re-run jobs** on the failed run. It replays the same commit. There is no manual trigger, on
  purpose.
- **The site still shows the previous release:** run `gh workflow run pages.yml --ref master`.
- **A broken release:** don't delete the tag. Fix it in a `patch` release (as 1.3.1 did for 1.3.0).

### The support window

Classes plan a term around one release, so the newest minor release is supported for a term: **a class can pin
`v1.5.x` and finish the term on it.**
- **Only fixes ship as `v1.5.x`** (a `patch` release): wrong text or numbers, bugs, broken installs, security
  fixes.
- **A patch never changes what a class is graded on:** no check's inputs, no exercise's expected answer, no
  challenge's par and no chapter's order.
- **New material waits for the next minor release** (1.6.0). 1.5.x keeps getting fixes for six months after 1.6.0 is
  released, so a term that starts on 1.5 can end on it.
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

- **Don't remove anything deprecated before 2.0.0, and don't ship 2.0's removals until the docs keep 1.x.**
  - The 1.x names keep working and warn with `FutureWarning` ([Upgrading to 2.0](docs/migration-2.0.md)).
  - Before tagging 2.0.0, build the versioned site (`python tools/versioned_site.py --out site`). Check that it has
    `/v1/` built from the newest 1.x tag next to `/v2/`, and that `/latest/` points at `/v2/`. Readers of 1.x, and
    every 1.x PDF, link into `/v1/`.
- **Don't rename or renumber a page** of the main path (00–10, 12), the appendices or the notebooks.
  - Its address is in the wiki, the videos site, every released PDF and people's bookmarks.
  - The redirects at `/<page>/` and `/latest/<page>/` exist only for pages the latest release still has.
- **Don't put a new feature, or a change to a check, an exercise's answer or a challenge's par, in a patch release.**
  It goes in the next minor release (section 3, the support window).
- **Don't push to `master` or tag by hand,** and don't give Post-Merge a manual trigger (CodeQL's cache-poisoning
  alert). Don't put the tag trigger back in `pages.yml`: the `github-pages` environment deploys from `master` only.
- **Don't run an entry outside the sandbox,** and don't rank a fewest-checks score from an entry you haven't read.
- **Don't pick a month's scoring seeds before the deadline,** and don't score a month on the practice seeds (1, 2, 3):
  an entry can be tuned to any seeds it knows.
- **Don't add requests to other sites** (fonts, analytics, embeds) **or cookies.**
  - [docs/privacy.md](docs/privacy.md) promises none beyond what it lists.
  - The page-weight budget and the axe accessibility check run on every PR. Don't turn either off to get a PR
    through.
- **Don't post replies to learners that a person hasn't read and edited.**
