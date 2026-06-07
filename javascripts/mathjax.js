// MathJax configuration for MkDocs Material + arithmatex (generic mode).
// Re-typesets on instant navigation so math renders on every page change.
window.MathJax = {
  tex: {
    inlineMath: [["\\(", "\\)"]],
    displayMath: [["\\[", "\\]"]],
    processEscapes: true,
    processEnvironments: true,
    tags: "ams",
    macros: {
      // Handy shorthands for optimal-control notation.
      RR: "\\mathbb{R}",
      ZZ: "\\mathbb{Z}",
      tr: "\\operatorname{tr}",
      argmin: "\\operatorname*{arg\\,min}",
      argmax: "\\operatorname*{arg\\,max}",
      diag: "\\operatorname{diag}",
      norm: ["\\left\\lVert #1 \\right\\rVert", 1],
      abs: ["\\left\\lvert #1 \\right\\rvert", 1],
      transpose: "^{\\mathsf{T}}"
    }
  },
  options: {
    ignoreHtmlClass: ".*|",
    processHtmlClass: "arithmatex"
  }
};

// MkDocs Material exposes `document$` (an RxJS subject) that fires on every
// (instant) navigation. Re-run typesetting each time.
if (typeof document$ !== "undefined") {
  document$.subscribe(() => {
    if (window.MathJax && window.MathJax.typesetPromise) {
      window.MathJax.typesetClear && window.MathJax.typesetClear();
      window.MathJax.typesetPromise();
    }
  });
}
