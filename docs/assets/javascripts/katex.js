// Render the math that pymdownx.arithmatex marks up, on every (instant-loaded) page.
document$.subscribe(({ body }) => {
  // A page translator must leave formulas alone, as the build's pre-rendered ones say (#146).
  for (const el of body.querySelectorAll(".arithmatex")) el.setAttribute("translate", "no");
  renderMathInElement(body, {
    delimiters: [
      { left: "$$", right: "$$", display: true },
      { left: "$", right: "$", display: false },
      { left: "\\(", right: "\\)", display: false },
      { left: "\\[", right: "\\]", display: true },
    ],
  });
});
