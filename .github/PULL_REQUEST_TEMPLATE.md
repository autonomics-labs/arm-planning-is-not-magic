## Description

<!-- Describe what this PR does and why -->

## Release

<!-- Choose ONE. For a version bump, also run this in your branch and commit the result:
       python .github/scripts/release.py bump <patch|minor|major>
     It sets the version in pyproject.toml and CITATION.cff, and moves the [Unreleased] entries of CHANGELOG.md
     into a new version section. It also updates notebook install pins; commit those diffs too.
     Choose minor for new backwards-compatible features, or none when a maintainer is batching the release.
     The `release-check` CI job verifies that this box matches those files.
     After merge, CI tags that version and publishes a GitHub Release; it never pushes to master. -->
- [ ] `none` — no release yet (changelog entries stay under [Unreleased])
- [ ] `patch` — bug fix / internal change (0.1.0 → 0.1.1)
- [ ] `minor` — new feature, backwards-compatible (0.1.0 → 0.2.0)
- [ ] `major` — breaking change (0.1.0 → 1.0.0)

## Changelog

<!-- Add one bullet per change under `## [Unreleased]` in CHANGELOG.md, e.g.
     - Fix TOPP-RA stopping at every waypoint (#43) -->

## Scope

- [ ] A new concept touches only what [CONTRIBUTING: What a change may touch](https://github.com/autonomics-labs/arm-planning-is-not-magic/blob/master/CONTRIBUTING.md#what-a-change-may-touch) lists, or an issue agreed on more

## Testing

<!-- How was this tested? Check all that apply -->
- [ ] Relevant tests pass (list the exact command and result below)
- [ ] `pytest tests/ -m "not ompl"` passes
- [ ] Ran relevant demo(s)
- [ ] Manually verified behaviour in a visualizer (the 3D viewer or matplotlib)
- [ ] Full suite `pytest tests/` passes, including OMPL tests (`pip install -e ".[all]"`)
- [ ] N/A — docs / config only

## Notes

<!-- Anything reviewers should know: limitations, follow-ups, links -->
