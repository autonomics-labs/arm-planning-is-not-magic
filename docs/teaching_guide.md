# For instructors

> Teaching robot motion planning with this course? Everything your students use is public and free. The teaching
> guide is shared with instructors on request: [ask for access](https://forms.gle/sDtX2ueusU3wC8hNA).

## What's in this repository

- **The course:**
    - the chapters (00–10 and 12, plus chapter 11, the capstone and the appendices);
    - notebooks, demos and interactive widgets;
    - the auto-checked exercises (`python -m exercises check NN`), the challenges and the capstone.
    - After chapter 10, compare [fastest and gentlest trajectory timing](../exercises/README.md#challenges-beat-par)
      on the same path. How much peak acceleration can you save by using the full 3 seconds?
- **The [instructor kit](../instructor/README.md):**
    - one private repository per student, with two commands;
    - feedback on every push, and a grader that runs at the deadline in a sandbox, with copy flags and per-class
      variants of the checks;
    - lecture decks drafted from any chapter;
    - lab handouts.
- **The reference solutions,** in [`exercises/solutions/`](../exercises/solutions). The kit explains
  [what to grade when the answers are public](../instructor/README.md#6-the-answers-are-public-what-to-grade).
- **Lab handouts, ready to print:** every release has a two-page A4 sheet per chapter, with nothing to install:
  [the latest release](https://github.com/autonomics-labs/arm-planning-is-not-magic/releases/latest) → `-handouts.zip`.

## The teaching guide, on request

The guide has:
- a 4-week module and a 10-week class, week by week;
- suggested graded assignments and their weights;
- lab setup for each route (pip, Docker, the browser and Colab);
- where students get stuck;
- how to cite the course.

It lives in a private repository. Access is a read-only GitHub invitation for each instructor, usually within a week.

**[Request access](https://forms.gle/sDtX2ueusU3wC8hNA)**

We only ask that you don't republish the guide, so it stays worth sharing with the next instructor.

## Pin your term to one release

Within a minor release's patch line, only fixes ship, and none changes a check, an exercise's answer or a challenge's
par number ([the support window](../MAINTAINING.md#the-support-window)). Pin your class to the newest patch release
when the term starts.

## Learning on your own?

You don't need any of this. Start at [chapter 00](00_setup.md). The exercises tell you when you've got it right.

---

To cite the course, use [`CITATION.cff`](../CITATION.cff) (GitHub's "Cite this repository" button). Tell us how your
class went in [Discussions](https://github.com/autonomics-labs/arm-planning-is-not-magic/discussions/categories/lessons).
