#!/usr/bin/env bash
# Keep one open issue per nightly workflow while it doesn't pass on master (labelled ci-nightly), instead of a red X
# on master's commit. Called by the `nightly report` job of ci-macos.yml and ci-toppra-source.yml:
#
#   nightly_issue.sh "<workflow name>" "<leg>=<success|failure|none> ..." "<run URL>"
#
# "none" means the leg left no result: GitHub gave it no runner, or it hit its job time limit (a hang). Every leg
# passed: close the issue. A leg failed or left no result: open the issue, or add the run to it. Needs gh with GH_TOKEN (issues: write), GH_REPO.
set -euo pipefail

workflow=$1 results=$2 run_url=$3
label=ci-nightly
export TITLE="Nightly on master: $workflow didn't pass"

case " $results " in
  *=failure*) state=failure ;;
  *=none*) state=no-runner ;;
  *) state=success ;;
esac
echo "$workflow: $results -> $state"

# shellcheck disable=SC2016  # $ENV.TITLE is jq's (gh --jq), not the shell's
number=$(gh issue list --label "$label" --state open --json number,title \
  --jq '[.[] | select(.title == $ENV.TITLE) | .number][0] // empty')

if [ "$state" = success ]; then
  if [ -n "$number" ]; then
    gh issue close "$number" --comment "Passed again: $run_url"
    echo "Closed #$number."
  fi
  exit 0
fi

legs=$(for leg in $results; do echo "- \`${leg%%=*}\`: ${leg#*=}"; done)
if [ "$state" = no-runner ]; then
  what="A job left no result. Either GitHub had no runner for it (the run says \"The job was not acquired by Runner
of type hosted\"; not a test failure, re-run it when runners are free), or it hit its time limit (the run says it
\"exceeded the maximum execution time\"): something hung, so reproduce it as for a failed step."
else
  what="A step failed. Open the run, find the failing step, and reproduce it on a Mac (or ARM Linux) before merging
anything that touches that code (MAINTAINING.md, \"The scheduled runs\")."
fi
body="**$workflow** on master: $run_url

$legs

$what

This issue closes itself when a later nightly run passes."

if [ -n "$number" ]; then
  gh issue comment "$number" --body "$body"
  echo "Updated #$number."
else
  gh label create "$label" --color D93F0B --description "A nightly CI run on master didn't pass" --force >/dev/null
  gh issue create --title "$TITLE" --label "$label" --body "$body"
fi
