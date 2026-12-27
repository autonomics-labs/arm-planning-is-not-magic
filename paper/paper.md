---
title: 'Arm Planning Is Not Magic: a hands-on course on robot arm motion planning'
tags:
  - robotics
  - motion planning
  - robot arm
  - Python
  - education
authors:
  - name: Shahwaz Khan
    orcid: 0009-0008-5353-1653
    affiliation: 1
affiliations:
  - name: Autonomics Labs
    index: 1
date: 27 December 2026
bibliography: paper.bib
---

# Summary

*Arm Planning Is Not Magic* is a free, open course on how a robot arm finds a collision-free, timed motion. Its path
runs from joint angles to configuration space, collision checking, sampling-based planning, path smoothing,
time-optimal timing and a tracking controller, on a simulated six-joint UR5. Every chapter pairs a short text with a
demo that prints the numbers the text quotes, a notebook, and an exercise with an automatic check that explains a
failure. The code is MIT-licensed; the text and figures are offered under MIT or CC BY 4.0.

# Statement of need

A learner who wants to understand arm motion planning meets three kinds of material. Textbooks, such as
@lynch2017modern, give the theory and rarely a planner to break. Library documentation, such as OMPL [@sucan2012ompl] and
MoveIt [@chitta2012moveit], teaches how to call a planner, so the planner stays a black box. Tutorials for those tools
configure a robot but do not explain why a planner returns a jagged path or why timing is a separate problem.

This course sits between them. Each algorithm is small enough to read in one sitting and is written in plain Python
with NumPy, so a learner can change a line and see the result. It then points to production tools: appendix A4 bridges to MoveIt 2 and chapter 12 maps the course onto a production robot. The only stated prerequisites are Python (3.10 to 3.13) and Git (chapter 00).

# Learning objectives

After the main path (chapters 00 to 10 and 12), a learner can:

1. explain why obstacles in joint space are not the shapes seen in the workspace, and why a six-joint arm cannot be gridded;
2. compute forward kinematics and a Jacobian, and say when inverse kinematics has several, one or no solutions;
3. check a path for collisions;
4. compare RRT [@lavalle1998rrt], RRT-Connect [@kuffner2000rrtconnect], RRT* [@karaman2011rrtstar] and PRM [@kavraki1996prm],
   and say what probabilistic completeness does and does not promise;
5. shorten and smooth a path, and say why a smooth path is not yet a trajectory;
6. time a path with TOPP-RA [@pham2018toppra] and compare it with Ruckig [@berscheid2021ruckig];
7. track the timed trajectory with a controller and read its error.

# Content

The course has chapters 00 to 15, five appendices (A1 to A5) and a capstone. Chapters 00 to 10 and 12 are the main path,
about 7 hours by the README's estimate. Chapter 11 and the capstone are optional. The advanced chapters 13 to 15 cover Informed RRT* [@gammell2014informed], optimization-based
planning (CHOMP [@ratliff2009chomp; @zucker2013chomp], STOMP [@kalakrishnan2011stomp] and a TrajOpt-style planner
[@schulman2014trajopt]) and the engineering that makes production planners fast. The appendices cover CHOMP on the UR5,
a Seidel linear-programming solver [@seidel1991lp], nearest-neighbour search, a bridge to MoveIt 2, and how to bring
another arm (the SO-101).

Besides the text, the repository holds 18 exercise modules, 15 notebooks, ten interactive widgets on the course site, and
16 short narrated video clips (20 to 45 seconds each, hosted in a separate repository). The clips are not lectures; they
show one idea each.

# Instructional design

**Code to learn.** Each chapter's demo prints the numbers its text quotes, and a documentation test pins many of them,
so a learner can check a claim by running one command.

**Exercises with checks.** The learner writes one function per chapter, for example `nearest()` and `steer()` for
sampling-based planning. The checks fail with a message that says what was expected. The solutions are public, and the
instructor kit says how to plan for that.

**Notebooks and widgets.** Notebooks walk through a demo one plot at a time and end with a cell that asks the learner
to change a setting and predict the result. Widgets on the site let a learner drag an obstacle or a joint without
installing anything.

**Three ways to run it.** The course runs in Colab, locally with `pip`, or in a Docker image for locked-down lab
machines. Eleven notebooks also run in the browser through JupyterLite and Pyodide (a beta), with no account. Notebooks 08, 09 and 14 need TOPP-RA or Ruckig, which have no browser build, so they run in Colab or locally.

**For teachers.** An instructor kit provides a grader, GitHub setup scripts, slides and
lab handouts.

# Experience of use

This section reports only what the repository shows. The code base has a test suite of 1064 tests, run in continuous
integration. The site is versioned, and the repository has
34 release tags. A documentation test pins many of the numbers quoted in the chapters to what the demos print.

I do not report learner outcomes or classroom adoption. The course has not been evaluated in a controlled study.

# The story of the project

I wrote this course to fill a gap I hit myself. Early in my career I was asked to work on robot arm planning. My
university courses had covered the basics, but not enough to read, let alone write, planner code. Courses, books and
tutorials were plentiful, yet each seemed to stop at the introduction or start at the research frontier, leaving out
the steps in between that a student, engineer or hobbyist needs to get into the field.

I used to joke with colleagues that people who understood arm planning must be wizards, because from the outside it
looked like magic. Over the years, in different roles, I found I was far from alone: many engineers felt the same way.
The title is the answer to that joke. Planning is not magic; it is a sequence of ideas that can each be run, plotted
and broken.

The first commit was made on 18 January 2026, the first release (0.1.0) followed on 30 May 2026, and version 2.3.0 was
released on 26 December 2026.

# Acknowledgements

The course builds on OMPL [@sucan2012ompl], TOPP-RA [@pham2018toppra], Ruckig [@berscheid2021ruckig], NumPy, SciPy and
Matplotlib. The 3D viewer uses viser, the site widgets use three.js and urdf-loader, and the site is built with
Zensical and KaTeX. The UR5 model comes from Universal Robots' ROS 2 description (BSD-3-Clause), and the SO-101 model from
TheRobotStudio's SO-ARM100 project (Apache-2.0). I thank the maintainers of these projects.

**Funding.** This work received no external funding.

**Archive.** Each release is archived on Zenodo. The concept DOI [10.5281/zenodo.25690391](https://doi.org/10.5281/zenodo.25690391)
resolves to the latest version, and version 2.3.1 is [10.5281/zenodo.25690392](https://doi.org/10.5281/zenodo.25690392).

# References
