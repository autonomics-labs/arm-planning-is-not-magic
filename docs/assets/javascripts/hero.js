// Plays the site's GIF-turned-video animations (tools/mkdocs_hooks.py `_gifs_to_videos`), unless the reader asked the
// operating system for less motion: then the poster frame stays, as the README's <picture> does on GitHub.
document$.subscribe(() => {
  if (matchMedia("(prefers-reduced-motion: reduce)").matches) return;
  for (const video of document.querySelectorAll("video.gif-video")) video.play().catch(() => {});
});
