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
// Material adds a <nav class="md-code__nav"> (the copy button) to every code block after the page loads. Repeated
// and unnamed, those are many unlabelled navigation landmarks (#92). They hold a button, not navigation, so take the
// landmark role away (the button stays where it is, and stays announced), whenever Material adds one.
function unlandmarkCodeButtons() {
  document.querySelectorAll(".md-code__nav:not([role])").forEach((el) => el.setAttribute("role", "none"));
}
// The version selector (versioned builds) is a button showing "dev (master)" but named "Select version". WCAG 2.5.3
// (label in name): a speech user says what they see, so the name must contain the visible text. The theme builds the
// button after loading versions.json, so it is fixed here as it appears.
function nameVersionButton() {
  document.querySelectorAll(".md-version__current").forEach((el) => {
    const name = `${el.textContent.trim()}: select version`;
    if (el.getAttribute("aria-label") !== name) el.setAttribute("aria-label", name);
  });
}
function fixThemeNodes() {
  unlandmarkCodeButtons();
  nameVersionButton();
}
new MutationObserver(fixThemeNodes).observe(document.documentElement, { childList: true, subtree: true });
fixThemeNodes();
if (typeof document$ !== "undefined") document$.subscribe(() => setTimeout(a11yFixes, 0));
else document.addEventListener("DOMContentLoaded", a11yFixes);
window.addEventListener("resize", a11yFixes);
// Math and code can become too wide after the page loads: KaTeX renders formulas, and the maths fonts arrive later
// than the first measurement. Measure again then (at most once a frame), or a formula that only overflows once its
// fonts load is never reachable by keyboard.
let a11yFrame = null;
const a11yLater = () => {
  if (a11yFrame === null) a11yFrame = requestAnimationFrame(() => { a11yFrame = null; a11yFixes(); });
};
new MutationObserver(a11yLater).observe(document.documentElement, { childList: true, subtree: true });
if (document.fonts) document.fonts.ready.then(a11yLater);
