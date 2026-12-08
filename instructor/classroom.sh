#!/usr/bin/env bash
# Run a class from plain GitHub repositories (GitHub Classroom closed on 2026-08-28). See instructor/README.md.
#
#   classroom.sh template <course-tag> <out-dir>
#       Make the class template from a course release (v1.3.0 or later): the course without its own CI, plus the
#       students' feedback workflow pinned to <course-tag>. Push it to a private repo, tick "Template repository".
#   classroom.sh repos <org> <template-repo> <roster.csv>
#       One private repo per student, created from the template, with the student added. A DRY RUN (prints the gh
#       commands) unless APPLY=1.
#   classroom.sh collect [--unsafe-host] <org> <roster.csv> <deadline> <chapters> [out-dir]
#       Clone every student repo at its last push before <deadline> (ISO 8601 with a time zone, e.g.
#       2027-02-10T23:59:00+01:00) and grade <chapters> (e.g. 01,02) with YOUR copy of the course at COURSE_REF.
#       "Last push" is the last feedback run GitHub started before the deadline (GitHub's clock); a repo with no runs
#       falls back to the last commit date (the student's clock), and the log says so.
#       CLASS_SEED=N grades on a class variant of the checks' random inputs (pick N at grading time; default 0, the
#       public inputs): an answer tuned to the public inputs fails it, a correct one passes.
#       Student code is untrusted code, so grading needs SANDBOX_IMAGE (the course's Docker image): each student is
#       graded in tools/sandbox.py's container (no network, read-only, resource limits, GRADE_TIMEOUT s, default 3600;
#       no folder of yours is writable from it: the grades come back on stdout).
#       --unsafe-host grades on this machine instead, only for code you trust: it runs as you, with your files, network.
#
# roster.csv: github_username,repo_name per line, no header. Needs git, gh (logged in) and a Python ($PYTHON, default
# python3) with the course's [all] extra installed (or SANDBOX_IMAGE).
set -euo pipefail
COURSE_URL=${COURSE_URL:-https://github.com/autonomics-labs/arm-planning-is-not-magic.git}
KIT=$(cd "$(dirname "$0")" && pwd)
PY=${PYTHON:-python3}

usage() { sed -n '2,23p' "$0" | sed 's/^# \{0,1\}//'; exit 2; }

# Read roster lines "user,repo" (blank lines and lines starting with # are skipped).
roster() { grep -v -e '^[[:space:]]*$' -e '^[[:space:]]*#' "$1" | tr -d '\r'; }

# Validate GitHub username and repository name before using them as path components.
valid_entry() {
  local user=${1:-} repo=${2:-}
  [[ "$user" =~ ^[A-Za-z0-9-]+$ && "$repo" =~ ^[A-Za-z0-9._-]+$ && "$repo" != *..* ]]
}

# The newest commit pushed before the deadline, by GitHub's clock: the head of the last push-triggered run of the
# feedback workflow created before the deadline. Prints nothing if the repo has no such run.
last_run_commit() {
  local repo=$1 deadline=$2
  { gh run list -R "$repo" --workflow exercise-checks.yml --event push --limit 500 --json headSha,createdAt 2>/dev/null || echo '[]'; } |
    "$PY" -c '
import datetime, json, sys
deadline = datetime.datetime.fromisoformat(sys.argv[1].replace("Z", "+00:00"))
if deadline.tzinfo is None:
    sys.exit("the deadline needs a time zone, e.g. 2027-02-10T23:59:00+01:00")
runs = [(datetime.datetime.fromisoformat(r["createdAt"].replace("Z", "+00:00")), r["headSha"]) for r in json.load(sys.stdin)]
before = [r for r in runs if r[0] <= deadline]
print(max(before)[1] if before else "")' "$deadline"
}

# The grader's stdout in "$2/stdout": its table, then, after the LAST "@@grade-class-csv@@" line, the CSV. Writes
# "$2/grades.md" and "$2/grades.csv" (files this shell makes), and fails unless the CSV is one row, for student "$1":
# code that printed its own CSV could never add or change another student's row.
split_result() {
  "$PY" - "$1" "$2" <<'PYEOF'
import csv, io, sys
from pathlib import Path
user, res = sys.argv[1], Path(sys.argv[2])
text = (res / "stdout").read_text(encoding="utf-8", errors="replace")
marker = "\n@@grade-class-csv@@\n"
if marker not in text:
    sys.exit(f"{user}: the grader printed no CSV")
table, data = text.rsplit(marker, 1)
rows = list(csv.reader(io.StringIO(data)))
if len(rows) != 2 or rows[0][:1] != ["student"] or rows[1][:1] != [user]:
    sys.exit(f"{user}: the grader's CSV is not one row for {user}")
(res / "grades.md").write_text(table.rstrip("\n") + "\n", encoding="utf-8")
(res / "grades.csv").write_text(data, encoding="utf-8", newline="")
PYEOF
}

case "${1:-}" in
template)
  [[ $# -eq 3 ]] || usage
  tag=$2 out=$3
  [[ -e "$out" ]] && { echo "$out already exists" >&2; exit 1; }
  git -c advice.detachedHead=false clone --quiet --depth 1 --branch "$tag" "$COURSE_URL" "$out"
  [[ -f "$out/tools/grade_class.py" ]] || { echo "$tag predates the instructor kit: use v1.3.0 or later" >&2; exit 1; }
  rm -rf "${out:?}/.git" "${out:?}/.github/workflows"   # the course's own CI is not the class's
  mkdir -p "$out/.github/workflows"
  sed "s/COURSE_REF: .*# the course release/COURSE_REF: $tag    # the course release/" \
    "$KIT/exercise-checks.yml" > "$out/.github/workflows/exercise-checks.yml"
  grep -q "COURSE_REF: $tag " "$out/.github/workflows/exercise-checks.yml"
  echo "Template in $out (course $tag). Next: git init, push it to a private repo in your class organisation, and"
  echo "tick Settings > General > Template repository. Set the CHAPTERS variable per assignment (e.g. 01,02)." ;;

repos)
  [[ $# -eq 4 ]] || usage
  org=$2 template=$3 list=$4
  run() { if [[ "${APPLY:-0}" == 1 ]]; then "$@"; else echo "DRY RUN: $*"; fi; }
  roster "$list" | while IFS=, read -r user repo; do
    valid_entry "$user" "$repo" || { echo "Skipping invalid roster entry: $user,$repo" >&2; continue; }
    run gh repo create "$org/$repo" --private --template "$org/$template"
    run gh api -X PUT "repos/$org/$repo/collaborators/$user" -f permission=push --silent
  done
  [[ "${APPLY:-0}" == 1 ]] || echo "Nothing was created. Run again with APPLY=1 to do it." ;;

collect)
  host=0
  if [[ "${2:-}" == --unsafe-host ]]; then host=1; set -- "$1" "${@:3}"; fi
  [[ $# -ge 5 ]] || usage
  org=$2 list=$3 deadline=$4 chapters=$5 out=${6:-submissions}
  tag=${COURSE_REF:?Set COURSE_REF to the course tag the class uses}
  seed=${CLASS_SEED:-0}   # a class variant of the checks' random inputs, picked at grading time (0: the public one)
  [[ "$seed" =~ ^[0-9]+$ ]] || { echo "CLASS_SEED must be a whole number" >&2; exit 2; }
  seed=${seed#"${seed%%[!0]*}"}; seed=${seed:-0}   # 00 is the public seed and 007 is 7, as the grader reads them
  seed_args=()            # passed only when set: COURSE_REF's grader may predate class variants (v1.3.x)
  if [[ -z "${SANDBOX_IMAGE:-}" && $host == 0 ]]; then
    echo "Refusing to grade: student code is untrusted code, and nothing would contain it. Set SANDBOX_IMAGE (see" >&2
    echo "instructor/README.md: each student is graded in Docker with no network), or pass --unsafe-host." >&2
    exit 2
  fi
  mkdir -p "$out"
  out=$(cd "$out" && pwd)
  course="$out/_course"
  rm -rf "${course:?}"   # always a fresh clone of COURSE_REF: a kept copy could be another tag, or edited
  git -c advice.detachedHead=false clone --quiet --depth 1 --branch "$tag" "${COURSE_CLONE:-$COURSE_URL}" "$course"
  if [[ $seed != 0 ]]; then   # up front, before any student is cloned
    grep -q -- "--class-seed" "$course/tools/grade_class.py" || {
      echo "CLASS_SEED needs a course with class variants (v1.4.0 or later): $tag's grader has none." >&2; exit 2; }
    seed_args=(--class-seed "$seed")
  fi
  # Each student is graded from fresh copies of the course and of their own submission, made from archives whose
  # checksums only this shell knows. One student's code can't change what the next one is graded with unnoticed:
  # a changed archive stops the run. (On the host, a process a student leaves running can still interfere while the
  # next student is graded. Only the sandbox stops that.)
  vault=$(mktemp -d)
  trap 'chmod -R u+w "$vault" 2>/dev/null; rm -rf "${vault:?}"' EXIT
  git -C "$course" archive --format=tar HEAD > "$vault/course.tar"
  sum() { "$PY" -c 'import hashlib, sys; print(hashlib.sha256(open(sys.argv[1], "rb").read()).hexdigest())' "$1"; }
  course_sum=$(sum "$vault/course.tar")
  users=()
  dirs=()
  sums=()
  while IFS=, read -r user repo; do
    if ! valid_entry "$user" "$repo"; then
      echo "Skipping invalid roster entry: $user,$repo" >&2
      continue
    fi
    dest="$out/$user"
    rm -rf "${dest:?}"
    if ! git clone --quiet "${CLONE_PREFIX:-https://github.com/$org}/$repo" "$dest"; then
      echo "$user: could not clone $org/$repo" >&2; continue
    fi
    commit=$(last_run_commit "$org/$repo" "$deadline")
    how="last push before the deadline (GitHub's clock)"
    if [[ -n "$commit" ]] && ! git -C "$dest" cat-file -e "$commit^{commit}" 2>/dev/null; then
      git -C "$dest" fetch --quiet origin "$commit" 2>/dev/null || commit=""   # e.g. force-pushed away
    fi
    if [[ -z "$commit" ]]; then
      commit=$(git -C "$dest" rev-list -1 --before="$deadline" HEAD || true)
      how="last commit dated before the deadline (the student's clock: no feedback runs found)"
    fi
    if [[ -z "$commit" ]]; then echo "$user: nothing before $deadline" >&2; rm -rf "${dest:?}"; continue; fi
    git -C "$dest" -c advice.detachedHead=false checkout --quiet "$commit"
    echo "$user: graded at $(git -C "$dest" log -1 --format='%h %cI' "$commit"), the $how" >&2
    git -C "$dest" archive --format=tar "$commit" > "$vault/$user.tar"
    users+=("$user")
    dirs+=("$dest")
    sums+=("$(sum "$vault/$user.tar")")
  done < <(roster "$list")
  if ((${#dirs[@]} == 0)); then echo "Nothing to grade." >&2; exit 1; fi
  echo "Grading with the course at $tag (your own copy: $course), class variant $seed" >&2
  rm -rf "$out/_results"
  rm -f "$out/grades.csv" "$out/grades.md"
  mkdir -p "$out/_results"
  if [[ -z "${SANDBOX_IMAGE:-}" ]]; then
    echo "WARNING (--unsafe-host): student code runs on this machine, as you, with your files and network." >&2
  fi
  previous="(none yet)"
  for i in "${!dirs[@]}"; do
    user=${users[$i]}
    if [[ "$(sum "$vault/course.tar")" != "$course_sum" || "$(sum "$vault/$user.tar")" != "${sums[$i]}" ]]; then
      echo "STOPPED before grading $user: the course or $user's submission changed after it was collected," >&2
      echo "while $previous was being graded. Grade in the sandbox (SANDBOX_IMAGE)." >&2
      rm -f "$out/grades.csv" "$out/grades.md"
      exit 1
    fi
    # A new folder for each student, never the previous student's path: the sandbox bind-mounts it, and nothing of
    # one student's container (a mount, or a cache of a path deleted and recreated a moment ago, as Docker's file
    # sharing on macOS may keep) should be able to reach the next. A suspected cause of an empty /course there.
    work=$(mktemp -d "$vault/work.XXXXXX")
    mkdir -p "$work/course" "$work/$user"   # the grader names a row after its folder
    tar -xf "$vault/course.tar" -C "$work/course"
    tar -xf "$vault/$user.tar" -C "$work/$user"
    links=$(find "$work/$user" -type l | wc -l | tr -d ' ')
    if (( links > 0 )); then
      echo "$user: removed $links symbolic link(s) from the submission (a link can point at the reference answers)" >&2
      find "$work/$user" -type l -delete
    fi
    # Read-only from here on: the code being graded can't edit, by a plain write, the course it runs with or the files
    # it is graded on. (On the host it runs as you and could undo this; the sandbox mounts them read-only as well.)
    chmod -R a-w "$work/course" "$work/$user"
    res="$out/_results/$user"
    rm -rf "${res:?}"
    mkdir -p "$res"
    rc=0
    # No folder of yours is writable from where the student's code runs. The grader prints its table, then the CSV after
    # a marker, on stdout, into a file this shell creates; split_result keeps one row, for this student. (A result file
    # in a writable mount could be swapped for a symlink, which made you read any file, or a FIFO, which hung collect:
    # the v1.2.2 review's F1, in the kit.)
    if [[ -n "${SANDBOX_IMAGE:-}" ]]; then
      # tools/sandbox.py, from YOUR checkout (next to this kit), never from the copy a student's code ran beside. Its
      # /tmp is the grader's only writable folder: in memory, size-limited, and gone with the container.
      "$PY" "$KIT/../tools/sandbox.py" --image "$SANDBOX_IMAGE" --timeout "${GRADE_TIMEOUT:-3600}" \
        --ro "$work/course:/course" --ro "$work/$user:/students/$user" --workdir /tmp -- \
        python3 /course/tools/grade_class.py --course /course --chapters "$chapters" \
        ${seed_args[@]+"${seed_args[@]}"} --csv - "/students/$user" > "$res/stdout" || rc=$?
    else
      (cd "$work" && "$PY" "$work/course/tools/grade_class.py" --course "$work/course" --chapters "$chapters" \
        ${seed_args[@]+"${seed_args[@]}"} --csv - "$work/$user" > "$res/stdout") || rc=$?
    fi
    chmod -R u+w "$work" 2>/dev/null || true
    rm -rf "${work:?}"
    previous=$user
    if (( rc > 1 )) || ! split_result "$user" "$res"; then
      echo "$user: grader failed (exit $rc)" >&2
      exit 1
    fi
    if [[ ! -f "$out/grades.csv" ]]; then
      cp "$res/grades.csv" "$out/grades.csv"
      cp "$res/grades.md" "$out/grades.md"
    else
      tail -n +2 "$res/grades.csv" >> "$out/grades.csv"
      tail -n +3 "$res/grades.md" >> "$out/grades.md"
    fi
  done
  rm -rf "$out/_results"
  if [[ ! -s "$out/grades.csv" ]] || (( $(wc -l < "$out/grades.csv") < 2 )); then
    echo "No grades written." >&2
    exit 1
  fi
  cat "$out/grades.md"
  echo "Grades: $out/grades.csv (table: $out/grades.md)" ;;

*) usage ;;
esac
