# Privacy

> This site doesn't track you. Here is exactly what happens when you read it, run the code, or send feedback.

## Reading the site

- **No cookies, no analytics, no ads.** We don't count you, follow you between pages, or build a profile.
- **Your choices stay in your browser.** The light/dark switch is remembered in your browser's local storage, on your
  device only. Search runs entirely in your browser, from a file this site serves.
- **Everything comes from this site.** Pages, figures, widgets, the KaTeX maths fonts and the badges are all served
  from here: reading a page sends no request to any other server, so no other server sees your IP address. (The
  badges are copies made when the site is built; the release badge shows the version this site was built from, and
  the repository link in the header doesn't fetch star or fork counts. The README on GitHub shows the live ones.) The
  site's own check fails the build if a page ever asks another server for anything.
- **The host keeps server logs.** The site is hosted on GitHub Pages. GitHub, not us, keeps request logs (including IP
  addresses) as described in the [GitHub Privacy Statement](https://docs.github.com/site-policy/privacy-policies/github-general-privacy-statement).
  We have no access to them.
- **Links that leave the site** ("Open in Colab", GitHub) follow Google's and GitHub's own privacy policies.
- **The instructors' access form,** linked from [For instructors](teaching_guide.md), is a Google Form. You only
  reach it by following that link. What you enter goes to Google and to the course's maintainers, who use it only to
  decide on access to the teaching guide and to reach you about it. Ask us to delete it at any time.

## Running the code

`pip install`, the demos, the notebooks and `python -m exercises` send nothing anywhere: there is no telemetry in this
course. The 3D demos open a viewer on your own machine (`127.0.0.1`, port 8080). Its web page is served by that
viewer, from the copy installed with it (viser), and requests nothing from any other server: no fonts, scripts or
images from elsewhere. Its share button, which would publish the view through viser's relay server, is turned off.

**In your browser (beta, `/lite/`),** Python and every package come from this site: nothing is requested from any
other server. The notebooks run on your device, and your edits stay in your browser's storage.

## What we do look at

- **GitHub's repository traffic:** aggregate counts that GitHub shows every repository owner (views, clones, the most
  visited files, and the sites that link here), with no names or addresses. GitHub keeps them for 14 days; we archive
  the counts weekly so trends survive. The archive is public, in the repository's `traffic-data` branch.
- **What you choose to post:** questions in Discussions and issues are public. Please don't include anything
  private.

Questions about this page: ask in [Discussions](https://github.com/autonomics-labs/arm-planning-is-not-magic/discussions).
