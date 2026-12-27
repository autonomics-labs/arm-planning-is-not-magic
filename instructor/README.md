# Instructor kit: run this course with a class

> Everything you need to teach the course next term, as plain files and two commands: a grader, a GitHub setup,
> lecture slides, lab handouts, and an honest plan for the fact that the answers are public. The schedule and the
> assignments are in the teaching guide, which instructors can ask for ([For instructors](../docs/teaching_guide.md));
> this page is the tooling.

GitHub Classroom [closed on 2026-08-28](https://github.blog/changelog/2026-08-27-github-classroom-deprecated). Its
autograder only ran a command and gave points for exit code 0, so the course now ships that step itself: plain
GitHub repositories, `gh`, and the course's own checker. No service needs to stay alive for your class to be graded.

| You need | Use | Section |
|---|---|---|
| One private repo per student | `instructor/classroom.sh template` and `repos` | [1](#1-set-up-the-class) |
| Feedback for students on every push | `instructor/exercise-checks.yml` (installed by `template`) | [2](#2-students-get-feedback-on-every-push) |
| A gradebook at the deadline | `instructor/classroom.sh collect` → `tools/grade_class.py` → `grades.csv` | [3](#3-grade-at-the-deadline) |
| Something to project | `tools/teaching_materials.py deck` (Marp slides, live widgets) | [4](#4-slides) |
| Something to hand out in the lab | the release's `-handouts.zip`, or `tools/teaching_materials.py handout` (2-page A4 sheets) | [5](#5-lab-handouts) |
| A plan for public solutions | grade understanding, not completion | [6](#6-the-answers-are-public-what-to-grade) |

You need `git`, the [GitHub CLI](https://cli.github.com) (`gh auth login`), Python 3.10+, and the course installed
with `pip install -e ".[all]"`. Slides also need Node.js (for `npx`) and, for PDFs, Chrome, Chromium or Edge;
handout PDFs use Playwright's Chromium (`pip install playwright && python -m playwright install chromium`).

---

## 1. Set up the class

Use a GitHub organisation for the class (free), so student repos stay private and you own them.

```bash
# 1. The class template: the course at a release, without the course's own CI, plus the feedback workflow.
instructor/classroom.sh template v2.3.0 my-class-template
cd my-class-template && git init -b main && git add . && git commit -m "Class template (course v2.3.0)"
gh repo create my-class-org/class-template --private --source . --push
#    then on GitHub: Settings > General > tick "Template repository"

# 2. One private repo per student. roster.csv has one "github_username,repo_name" per line, no header.
instructor/classroom.sh repos my-class-org class-template roster.csv            # dry run: prints the commands
APPLY=1 instructor/classroom.sh repos my-class-org class-template roster.csv    # does it
```

Pin the whole term to one release (`v2.3.0` above), so the chapters, checks and par numbers can't change under your
students mid-term. Within `v2.2.x` only fixes ship, and none changes a check, an answer or a par number
([the support window](../MAINTAINING.md#the-support-window)): moving to the newest `v2.2.x` mid-term is safe.

## 2. Students get feedback on every push

The template's `.github/workflows/exercise-checks.yml` runs the course's checks on every push and puts a table in
the run's summary: chapter, points, and the checker's own hint. Set which chapters count with an organisation (or
repository) **variable** `CHAPTERS`, e.g. `05,06`, and change it per assignment.

This run is **feedback, not the grade**. Students own their repos and could edit the workflow. The grade comes from
step 3, on your machine, with your own copy of the course. The runs still matter: their start times are GitHub's
record of when work was pushed.

## 3. Grade at the deadline

```bash
COURSE_REF=v2.3.0 SANDBOX_IMAGE=arm-planning-is-not-magic:latest \
  instructor/classroom.sh collect my-class-org roster.csv 2027-02-10T23:59:00+01:00 01,02 submissions/
```

For each student this clones their repo at their **last push before the deadline** and grades the chapters. It
writes `submissions/grades.csv` (import it into your LMS) and `submissions/grades.md`:

```
| student | ch01 | ch02 | total | result / flag |
|---|---|---|---|---|
| alice | 10 | 10 | 20/20 | ch01: All 6 checks pass. Nice work!; ch02: All 3 checks pass. Nice work! |
| bob | 10 | 0 | 10/20 | ch01: All 6 checks pass. Nice work!; ch02: 3 check(s) waiting: replace the NotImplementedError lines to start. |
```

- **"Last push before the deadline" uses GitHub's clock:** the newest feedback run GitHub started before the
  deadline. Commit dates are set by the student's computer and can be backdated, so they are only used for a repo
  with no runs, and the log says so for that student.
- **Student code is untrusted code, so `collect` grades in a sandbox.** It refuses to run without `SANDBOX_IMAGE`:
  each student is graded in their own container from `tools/sandbox.py`: no network, a read-only system, course
  and submission, one writable results folder, limits on memory, CPUs, processes and time (`GRADE_TIMEOUT`, default 3600 s). Build the course's image with
  `cd docker && docker compose build`; it is tagged `arm-planning-is-not-magic:latest`.
  `collect --unsafe-host …` grades on your machine instead. Use it only for code you trust: it runs as you, with your
  files and network. Even then, each student is graded from fresh copies of the course and of their own submission,
  checked against checksums taken when they were collected. So one student's code can't change what the next one is
  graded with: a changed copy stops the run and names the student graded just before. What it can't stop on the
  host is a process a student's code leaves running.
- **The course is cloned fresh at `COURSE_REF` on every run.** A copy from an earlier run is never reused.
- **Points:** `tools/grade_class.py` gives a chapter full points (`--points`, default 10) only when the checker exits
  0 **and** prints its own "✓ All N checks pass" with the N that the reference solution gets. Anything else is 0.

### What the grader trusts, and what it doesn't

The grader builds a clean folder for each student from **your** copy of the course: the course's `exercises/` package
(checks, CLI, reference solutions) and pytest settings, plus only the student's `exercises/chNN_*.py` and
`my_challenges.py`. Nothing else from their repo is used, and a symbolic link is never followed: a "file" that
links to the reference answers is dropped. Each chapter is graded in its own fresh, read-only copy of that folder, and
`collect` makes each student's course copy and submission read-only too. Tested against these submissions:

| Submission | Points | Shown as |
|---|---|---|
| untouched stubs | 0 | "6 check(s) waiting" |
| the reference solution, copied | full | flag: same code as the reference solution |
| the reference solution with comments, docstrings and indentation changed | full | flag: same code as the reference solution |
| `from exercises.solutions… import *` | full | flag: imports the reference solution |
| checks rewritten to `assert True` and `EXERCISES_SOLUTIONS=1` set in their repo | 0 | (their checks and settings aren't used) |
| a root `conftest.py` that marks every test passed | 0 | (not used) |
| `exercises/ch01_….py` as a symbolic link to the reference solution | 0 | (links are dropped; `collect` says so) |
| code that rewrites the course copy it is graded with, to pass the next student | that student: their own score | (each student gets a fresh, read-only copy; a changed archive stops the run) |
| chapter 01's code rewriting chapter 02's checks, to pass an untouched chapter 02 | ch02: 0 | (each chapter gets its own fresh, read-only folder) |
| a syntax error | 0 | "can't import: line 15: SyntaxError" |
| prints a fake "✓ All 99 checks pass" and exits with `os._exit(0)` | 0 | "exit 0 without the checker's own pass line"; flag: reaches for the checker |

**Flags are questions, not penalties.** A copied solution gets full points and a flag. Ask the student to explain
the function (section 6). Renaming variables defeats the copy flag, and the grader doesn't pretend otherwise.

**The honest limit:** the checks call the student's functions in the same Python process, so someone who studies the
grader can forge a pass. That's why the auto-checked exercises are worth about 20 % of the grade. Treat them as proof
of practice, not of understanding.

To grade folders you already have (any LMS export works: one folder per student, each with an `exercises/` folder):

```bash
python tools/grade_class.py --course path/to/course-at-v2.3.0 --chapters 05,06 --csv grades.csv submissions/*/
```

## 4. Slides

```bash
python tools/teaching_materials.py deck docs/05_sampling_based_planning.md -o ../decks/05_sampling_based_planning.md
cd ../decks
npx @marp-team/marp-cli@4.5.1 --no-stdin --html 05_sampling_based_planning.md            # lecture: HTML, live widgets
npx @marp-team/marp-cli@4.5.1 --no-stdin --html --allow-local-files --pdf 05_sampling_based_planning.md   # handout PDF
```

Generate decks to a folder outside the course checkout (nothing generated is committed here). A deck links the
chapter's figures from the checkout, relative to wherever `-o` writes it, so keep the checkout where it was (or pass
`--assets` with the docs folder's path from the deck). A deck has:

- the chapter's goals;
- one slide per section (its opening sentence and a few points; the **whole section text in the speaker notes**);
- each "Break it" experiment as a **Predict first** slide (the outcome in the notes);
- each "Check your understanding" question on its own slide (the answer in the notes);
- the exercises and their check command.

Where a chapter has an interactive widget, the **HTML deck runs the live widget** inside the slide (loaded from the
course website's folder for this major version, `/v2/`, so the lecture room needs a network). PDF and image exports
show the widget's figure instead. [Marp](https://marp.app) decks are plain Markdown: edit them in any editor, or
preview them with the Marp extension for VS Code.

**A generated deck is a draft.** Plan on about 30 minutes per chapter to cut, reorder and add your own examples.
Write the deck into your own teaching folder and edit it there.

## 5. Lab handouts

**Ready to print:** every release has them as PDFs, nothing to install:
[the latest release](https://github.com/autonomics-labs/arm-planning-is-not-magic/releases/latest) → `arm-planning-is-not-magic-<version>-handouts.zip` (lab01.pdf … lab11.pdf, one
double-sided A4 sheet each; its `HANDOUTS.txt` lists them). Take the release your term is pinned to.

To make them yourself, e.g. after editing a chapter:

```bash
python tools/teaching_materials.py handout --all -o handouts/ --pdf     # lab01.pdf … lab11.pdf, 2 A4 pages each
```

- **Front:** the goals, a two-minute machine check (the exact commands), and every "Break it" experiment as a row:
  what to change, **my prediction (written before running)**, what I saw.
- **Back:** the "Check your understanding" questions with room to write, and the exercises.

The answers are **not** printed. They're in the chapter and in the deck's speaker notes. Print one sheet per
student per lab (double-sided) and collect it: it is the "prediction journal" of the teaching guide, on paper.
Students without an install can follow the lab from the badges under each chapter's "Run it": in the browser
(beta), with no account, for chapters 01–07, 10–11, 13 and 15; or in Colab, with a Google account, for all fourteen. To install the
course on lab machines, follow [chapter 00](../docs/00_setup.md) (pip, or Docker for locked-down lab images).

## 6. The answers are public: what to grade

The reference solutions are in [`exercises/solutions/`](../exercises/solutions), on purpose. Most learners study
alone, and the solutions are how they get unstuck. CI tests them, and the challenge par is computed from them.
They're also in every fork and in the git history, so hiding them would cost those learners a lot and stop no
determined copier. There is **no instructor-only solutions repo**: it would leak within a term, need someone to verify
who is an instructor, and be a second copy of every answer to keep correct.

So grade what a solution file can't give:

1. **Exercises (about 20 %): practice.** Full points mean "did the practice". A flag starts a conversation.
   Grade them on a **class variant** you pick at grading time: `CLASS_SEED=8231 instructor/classroom.sh collect ...`
   (or `tools/grade_class.py --class-seed 8231`). The checks that test against many random inputs (chapters 01, 02,
   04 and 05) then use inputs nobody saw, exactly as the challenges' scene seeds do. A correct answer passes every
   variant; one tuned to the public inputs doesn't (tested: an answer that memorised them gets 10 on the public
   checks and 0 on a variant). It doesn't stop copying the public reference solution, which passes any variant:
   that's what the copy flag and the oral check below are for. A student can run a variant too
   (`python -m exercises check 04 --class-seed 5`); only you know which one grades.

   **What class variants stop, and what they don't:**
   - **They stop** an answer tuned to the public inputs: a memorised table, or hard-coded cases. It passes the public
     checks and fails the variant you grade on.
   - **They don't stop** copying the reference solution, which passes every variant (the copy flag catches the
     plain copies).
   - **They don't stop a determined student either.** Their code runs in the same Python process as the checks, so it
     can try to detect the variant or switch it off. The grader reads the class seed before their file is imported,
     and flags any submission that touches it (or the checker, or the reference solutions). But code written by
     someone who studies the grader can still get past both. The flag is a question, not a proof.
   - **So grade alongside them:**
     - the flags first: each `chNN flag` column in `grades.csv`, marked in bold in `grades.md`; ask before scoring;
     - a short oral check on one function (item 3);
     - the capstone, scored on scenes you pick (`python -m exercises capstone --scene-seed 17 42 91`): it has no public
       answer to memorise, and its referee checks the motion the controller actually tracks.
2. **Predictions (about 25 %): the handouts.** Grade the reasoning in "my prediction" and "what I saw", not whether
   the prediction was right. A wrong prediction that is explained well is the best answer on the sheet.
3. **A 5-minute oral check:** pick one function from the student's own `exercises/chNN_*.py` and ask:
   - what does this line do?
   - what happens if this input doubles?
   - which check would fail if you deleted this line?
   This takes a few minutes per student and settles any copy flag.
4. **Challenges, on scenes nobody saw in advance:** `python -m exercises challenge --scene-seed 17 42 91` scores an
   entry on scene variants you pick at grading time (the goal moves, the obstacles shift). A memorised path fails
   them, and unseeded randomness is evened out by the median. Score everyone on the same Linux machine: the
   [exercises README](../exercises/README.md) explains why.
5. **The final project** (teaching guide, assignment 4), with a short written "why".

---

*Something missing or unclear for your class? Tell us in
[Discussions](https://github.com/autonomics-labs/arm-planning-is-not-magic/discussions/categories/lessons). It's the
feedback that helps the next instructor most.*
