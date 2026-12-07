// Tap a chapter figure or a notebook plot (or focus it and press Enter) to see it full size.
// The figures are drawn wide (two or three panels), so on a phone their labels shrink to a few pixels. On GitHub,
// every image already links to its file; this gives the site the same escape hatch. Esc or the ✕ button closes it.
(function () {
  const FIGURES = ".md-typeset img[src*='figures/'], .md-typeset .jp-RenderedImage img";
  const WIDGETS = "cspace-twin, planner-stepper, edge-tunnel, path-smoothing, toppra-phase-plane, ur5-viewer";
  let dialog, opener;

  function show(img) {
    if (!dialog) {
      dialog = document.createElement("dialog");
      dialog.className = "figure-zoom";
      dialog.setAttribute("aria-label", "Figure at full size");
      dialog.innerHTML =
        '<button type="button" class="figure-zoom__close" aria-label="Close the full-size figure">✕</button>' +
        '<div class="figure-zoom__scroll"><img alt=""></div>';
      dialog.querySelector("button").addEventListener("click", () => dialog.close());
      dialog.addEventListener("click", (event) => {  // a click beside the figure (not on it) closes it
        if (event.target === dialog || event.target.classList.contains("figure-zoom__scroll")) dialog.close();
      });
      dialog.addEventListener("close", () => opener && opener.focus());
      document.body.appendChild(dialog);
    }
    const big = dialog.querySelector(".figure-zoom__scroll img");
    big.src = img.currentSrc || img.src;
    big.alt = img.alt;
    opener = img;
    dialog.showModal();
  }

  function wire() {
    document.querySelectorAll(FIGURES).forEach((img) => {
      // Skip images that are already links (README gallery, badges) and widget fallbacks (hidden once live).
      if (img.dataset.zoom || img.closest("a, button") || img.closest(WIDGETS)) return;
      img.dataset.zoom = "";
      img.tabIndex = 0;
      img.setAttribute("role", "button");
      img.setAttribute("aria-label", "Open full size: " + (img.alt || "figure"));
      img.addEventListener("click", () => show(img));
      img.addEventListener("keydown", (event) => {
        if (event.key === "Enter" || event.key === " ") { event.preventDefault(); show(img); }
      });
    });
  }

  if (typeof document$ !== "undefined") document$.subscribe(() => setTimeout(wire, 0));  // Material's page loads
  else document.addEventListener("DOMContentLoaded", wire);
})();
