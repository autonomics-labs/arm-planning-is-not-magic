# Maintaining

The course is finished: chapters 00–10 are a fixed path, and the optional material sits beside it. Maintenance is
small and regular. It needs one or two people for about an hour a week, plus the monthly challenge. This page is the
routine. [CONTRIBUTING.md](CONTRIBUTING.md) holds the detail it links to: the saved replies, the release box and how
to add content.

| When | What | Section |
|---|---|---|
| Every week (Monday, after 06:00 UTC) | Triage; Dependabot; CodeQL; the scheduled CI runs | [1](#1-every-week) |
| Every month | The challenge, open to leaderboard | [2](#2-every-month-the-challenge) |
| Every release | Release box, merge, and the checks after the tag | [3](#3-every-release) |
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
  - `py/clear-text-logging-sensitive-data` renamed values the logs printed (`tests/test_validate_challenge.py`
    pins the rule's word list).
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

Entries are other people's code. They run only in the sandbox (`tools/sandbox.py`: Docker, no network, a read-only
copy of the course, limits on memory, CPUs, processes, output and time). The commands are in
[CONTRIBUTING.md](CONTRIBUTING.md#running-the-monthly-challenge-maintainers). This is the whole month.

1. **Build the image** once per release, from the released tag: `cd docker && docker compose build`.
2. **Draw the month's scoring seeds:** `python tools/validate_challenge.py --new-seeds`. It prints three random seeds,
   a salt and their SHA-256 commitment.
   - Keep the seeds and the salt private until the close, for example in a password manager.
   - Nobody can work out the seeds from the commitment: the salt stops anyone from hashing guesses.
3. **Open the thread** in Discussions → Show and tell. Give:
   - the deadline;
   - the course version entries must use (`--course-version`);
   - the **commitment**.

   Entrants practise on the public seeds 1, 2 and 3. They post that JSON with a link to their `my_challenges.py`; the
   JSON's `entry_sha256` pins the file they entered.
4. **Collect at the deadline.** For each entry, save the post as `comment.md` and its `my_challenges.py` in a folder
   named after the handle, outside the repository.
5. **Reveal, then re-score each entry in the sandbox** on the hidden seeds. Post the seeds and the salt in the thread
   first, so anyone can check them against the commitment and re-run any entry.

   ```bash
   SANDBOX_IMAGE=arm-planning-is-not-magic:latest python tools/validate_challenge.py ENTRY/comment.md \
     --entry ENTRY/my_challenges.py --scoring-seeds S1 S2 S3 --salt SALT --commitment HEX \
     --course-version X.Y.Z --handle HANDLE --json > ENTRY/report.json
   ```

   - The validator refuses seeds that don't match the commitment.
   - It scores the entry and par on the revealed seeds; the JSON's practice scores aren't compared, because they're
     on other seeds.
   - An entry that fails a scoring seed is disqualified from that challenge.
   - Never use `--unsafe-host` for an entry: it runs the entry's code on your machine, as you.
6. **Read every HELD entry by hand.** HELD means the entry's source touches the scorer or the collision checker, so
   its fewest-checks count, which is measured inside the entry's process, can't be trusted unread. The report lists
   each flagged line. Its paths, lengths and trajectories were verified outside the entry, so only fewest-checks waits.
   Read the flagged lines and what they call:
   - **Fine:** a planner that calls `robot.in_collision(q)` or `space.is_valid(q)`, the two calls the rules name
     ([exercises/README.md](exercises/README.md)).
   - **Not fine:** anything that changes, wraps, replaces or resets the check counter, the collision checker or the
     scorer. That entry doesn't rank on fewest-checks: say why in one sentence in the thread. Its other scores still
     count.
7. **Publish.** Rank each challenge separately: lower wins, only verified scores, and ties go to the earlier post.
   Put the three tables on the wiki's **Challenge leaderboard** page under the month's heading: handle, score, par,
   entry sha256 (12 characters). Under each heading, give the revealed seeds, the salt, the commitment and the
   course version. Post the same tables in the thread.
8. **Clean up** (section 4): the entries' folders and any containers. Keep the image only until the next release.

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
   - builds the sdist and wheel, the course as a PDF and as an offline site zip, and the lab handouts as a zip;
   - creates the tag `vX.Y.Z` and a GitHub Release with those five files;
   - uses the changelog section as the release notes;
   - starts the **Docs site** workflow on `master`, so the site rebuilds with the new tag.

**After the tag, check:**

```bash
V=X.Y.Z; SITE=https://autonomics-labs.github.io/arm-planning-is-not-magic
gh run list --workflow post-merge.yml --limit 1          # success
gh run list --workflow pages.yml --limit 2               # the workflow_dispatch run after it: success
gh release view "v$V" --json assets -q '.assets[].name'  # sdist, wheel, -$V.pdf, -$V-site.zip, -$V-handouts.zip
curl -s "$SITE/versions.json"                            # "v1 (X.Y.Z)" (for 1.x), aliases ["latest"]
curl -s "$SITE/latest/00_setup/" | grep -c "v1/00_setup/" # not 0: /latest/<page>/ redirects to the release
```

Then, in a browser:
- `/v1/` shows `X.Y.Z` in the version selector, and `/dev/` shows the "development version" banner;
- an old address such as `/08_toppra/#…` lands on the same section of `/v1/08_toppra/`;
- `/lite/` opens a notebook;
- one link in the PDF opens a `/v1/` page, and the zip's `index.html` opens from disk.

**If something failed:**
- **Post-Merge:** use **Re-run jobs** on the failed run. It replays the same commit. There is no manual trigger, on
  purpose.
- **The site still shows the previous release:** run `gh workflow run pages.yml --ref master`.
- **A broken release:** don't delete the tag. Fix it in a `patch` release (as 1.3.1 did for 1.3.0).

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
- **Don't rename or renumber a page** of the 00–10 path, the appendices or the notebooks.
  - Its address is in the wiki, the videos site, every released PDF and people's bookmarks.
  - The redirects at `/<page>/` and `/latest/<page>/` exist only for pages the latest release still has.
- **Don't push to `master` or tag by hand,** and don't give Post-Merge a manual trigger (CodeQL's cache-poisoning
  alert). Don't put the tag trigger back in `pages.yml`: the `github-pages` environment deploys from `master` only.
- **Don't run an entry outside the sandbox,** and don't rank a HELD fewest-checks score you haven't read.
- **Don't publish a month's scoring seeds or salt before the close,** and don't score a month on the practice seeds
  (1, 2, 3) or on seeds you didn't commit to: an entry can be tuned to any seeds it knows.
- **Don't add requests to other sites** (fonts, analytics, embeds) **or cookies.**
  - [docs/privacy.md](docs/privacy.md) promises none beyond what it lists.
  - The page-weight budget and the axe accessibility check run on every PR. Don't turn either off to get a PR
    through.
- **Don't post replies to learners that a person hasn't read and edited.**
