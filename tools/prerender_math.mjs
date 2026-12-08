// Render the site's maths at build time, with the same KaTeX the pages would load (docs/assets/katex/).
//
//     node tools/prerender_math.mjs site
//
// pymdownx.arithmatex marks each formula up as <span class="arithmatex">\(...\)</span> (inline) or
// <div class="arithmatex">\[...\]</div> (display), and docs/assets/javascripts/katex.js renders them in the reader's
// browser after the page loads. On a phone that takes seconds on a maths-heavy chapter, and the text reflows under a
// reader who has already scrolled (or followed a link) down the page: layout shift 0.8 on chapter 02. Rendered here,
// the page arrives with its maths in place and needs none of KaTeX's JavaScript. Called by tools/site_post.py; it
// exits 1 if any formula fails to render (the browser would have shown an error in red).

import { readFileSync, readdirSync, realpathSync, statSync, writeFileSync } from "node:fs";
import { createRequire } from "node:module";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

const require = createRequire(import.meta.url);
const katex = require(join(dirname(fileURLToPath(import.meta.url)), "..", "docs", "assets", "katex", "katex.min.js"));

const FORMULA = /<(span|div) class="arithmatex">([\s\S]*?)<\/\1>/g;
const ENTITIES = { "&lt;": "<", "&gt;": ">", "&amp;": "&", "&quot;": '"', "&#39;": "'", "&#x27;": "'" };
const unescape = (text) => text.replace(/&(?:lt|gt|amp|quot|#39|#x27);/g, (e) => ENTITIES[e])
  .replace(/&#(\d+);/g, (_, n) => String.fromCodePoint(Number(n)));
// The delimiters docs/assets/javascripts/katex.js renders, in its order.
const DELIMITERS = [["$$", "$$", true], ["\\[", "\\]", true], ["\\(", "\\)", false], ["$", "$", false]];

export function renderFormulas(html, errors) {
  return html.replace(FORMULA, (whole, tag, inner) => {
    const text = unescape(inner).trim();
    const delimiter = DELIMITERS.find(([left, right]) => text.startsWith(left) && text.endsWith(right)
      && text.length >= left.length + right.length);
    if (!delimiter) return whole;
    const [left, right, displayMode] = delimiter;
    const tex = text.slice(left.length, text.length - right.length);
    try {
      const rendered = katex.renderToString(tex, { displayMode, throwOnError: true, output: "htmlAndMathml" });
      // translate="no": a page translator (Google's, say) would otherwise rewrite the formula's letters (#146).
      return `<${tag} class="arithmatex" translate="no">${rendered}</${tag}>`;
    } catch (err) {
      errors.push(`${tex.slice(0, 60)}: ${err.message.split("\n")[0]}`);
      return whole;
    }
  });
}

function pages(dir) {
  return readdirSync(dir).flatMap((name) => {
    const path = join(dir, name);
    if (statSync(path).isDirectory()) return name === "lite" ? [] : pages(path);
    return name.endsWith(".html") ? [path] : [];
  });
}

// Run as a script? Node gives this module's real path, with symlinks resolved, but argv[1] keeps the path as typed:
// on macOS /tmp is a link to /private/tmp, so comparing the two as they are skipped the whole run (and exited 0).
if (process.argv[1] && realpathSync(process.argv[1]) === realpathSync(fileURLToPath(import.meta.url))) {
  const site = process.argv[2];
  if (!site) {
    console.error("usage: node tools/prerender_math.mjs SITE_DIR");
    process.exit(2);
  }
  let formulas = 0;
  const errors = [];
  for (const page of pages(site)) {
    const html = readFileSync(page, "utf8");
    const out = renderFormulas(html, errors);
    formulas += (html.match(FORMULA) || []).length;
    if (out !== html) writeFileSync(page, out);
  }
  for (const error of errors) console.error(`prerender_math: ${error}`);
  console.log(`prerender_math: ${formulas} formula(s), ${errors.length} error(s)`);
  process.exit(errors.length ? 1 : 0);
}
