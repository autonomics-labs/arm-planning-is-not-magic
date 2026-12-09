# Security policy

The course runs other people's code in a sandbox: the instructor kit grades students' exercises in it, and a
maintainer who tries a posted challenge entry runs it there. A way out of the sandbox, or a way to fake a grade, is a
security problem. Please report it privately.

## How to report

**Use GitHub's private vulnerability reporting:** the repository's **Security** tab, then **Report a vulnerability**
(`https://github.com/autonomics-labs/arm-planning-is-not-magic/security/advisories/new`). Only the maintainers see
the report, and the fix is discussed there before anything is public.

If that button isn't there, open an issue that says only that you have a security report and how to reach you, with
no details. Don't put an exploit in a public issue, a Discussion or a pull request.

A useful report says:
- what you can make the sandbox or the grader do, and what you expected it to prevent;
- the course version (`python -c "import importlib.metadata as m; print(m.version('arm-planning-is-not-magic'))"`),
  your OS and your Docker version;
- the smallest submission or entry that shows it, and the exact command you ran.

We aim to reply within a week. A fix ships as a patch release of every minor version still in its
[support window](MAINTAINING.md#the-support-window), and the release notes credit you if you want them to.

## In scope

- **The sandbox** (`tools/sandbox.py` with the course's Docker image), as the instructor kit uses it, and as
  MAINTAINING.md (section 2) says to try a posted challenge entry. It promises no network, a read-only course and
  submission, no Linux capabilities, your user and group ids, and limits on memory, CPUs, processes, output and time. Any way around one of those is in scope: reading
  or writing host files outside the mounts, reaching the network, escaping a limit, or leaving something on the host
  (a symlink, a FIFO, a process) that the host then trips over.
- **Grades that weren't earned:** student code that makes `instructor/classroom.sh collect` or
  `tools/grade_class.py` report a pass it didn't earn, or switches its own class variant off.
- **The release and CI workflows** (`.github/workflows/`): anything that lets a pull request or an outside party
  publish a release, deploy the site or read a secret.
- **The course site:** anything that makes a page run script that isn't the course's, or request another server
  (the site promises none beyond what [docs/privacy.md](docs/privacy.md) lists).

## Out of scope

- **Running submitted code outside the sandbox.** `classroom.sh collect --unsafe-host` and running an entry by hand
  are documented as unsafe: they run the code as you, with your files and network.
- **A challenge score that wasn't earned.** Challenge results are shared by learners and nobody re-scores or ranks
  them, so a way to fool the scorer is a bug: please open an issue.
- **Copying the public reference solutions.** That's a teaching problem, handled by the kit's copy flags, oral checks
  and class variants ([instructor/README.md](instructor/README.md), section 6), not a vulnerability.
- **A wrong answer from the course's own code,** such as a planner that returns a colliding path: that's a bug.
  Please open an issue.
- **Vulnerabilities in a dependency** (OMPL, toppra, Ruckig, NumPy, Docker): report them upstream. Tell us too, if
  the course should change a version bound.

## Supported versions

The newest minor release (now 2.2) gets security fixes, as patch releases. From 2.0 on, when the next minor release
ships, the previous one keeps getting them for six months ([the support window](MAINTAINING.md#the-support-window)).
Older releases don't: move to a supported one.
