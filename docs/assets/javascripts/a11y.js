// Accessibility fixes for the docs site (see .agent-coord/a11y-audit.md). Runs on every (instant-loaded) page.
function a11yFixes() {
  // Material's search overlay has role="dialog" but no name.
  document.querySelectorAll(".md-search[role=dialog]:not([aria-label])")
    .forEach((el) => el.setAttribute("aria-label", "Search"));
  // WCAG 2.1.1: regions that scroll sideways (wide math, notebook code) must be reachable by keyboard.
  document.querySelectorAll(".md-typeset .arithmatex, .md-typeset .katex-display, .highlight-ipynb, .jp-OutputArea-output pre, .md-typeset pre > code, .md-typeset .highlight > pre, .md-typeset__scrollwrap")
    .forEach((el) => {
      if (el.scrollWidth > el.clientWidth + 1 && !el.hasAttribute("tabindex")) {
        el.setAttribute("tabindex", "0");
        el.setAttribute("role", "group");  // a named group, not a landmark: many per page
        el.setAttribute("aria-label", el.closest(".arithmatex, .katex-display") ? "Equation (scrolls sideways)" : "Code (scrolls sideways)");
      }
    });
}
if (typeof document$ !== "undefined") document$.subscribe(() => setTimeout(a11yFixes, 0));
else document.addEventListener("DOMContentLoaded", a11yFixes);
window.addEventListener("resize", a11yFixes);
