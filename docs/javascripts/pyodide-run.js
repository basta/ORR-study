// In-browser Python for runnable code blocks.
//
// Authoring: write a normal Python fence tagged with the `.pyrun` class:
//
//     ```{.python .pyrun title="Optional title"}
//     import numpy as np
//     ...
//     ```
//
// Add `.collapsed` to start with the editor folded:
//
//     ```{.python .pyrun .collapsed title="..."}
//
// Each block becomes a syntax-highlighted, editable CodeMirror editor with a
// collapsible header + Run button. Code runs client-side via Pyodide; numpy +
// matplotlib are preloaded and any other imported package is fetched
// automatically. stdout and matplotlib figures render inline. No backend.

(function () {
  "use strict";

  let pyodidePromise = null;
  const editors = []; // all CodeMirror instances, for theme switching
  let themeObserverSet = false;

  // ---- Pyodide bootstrap ------------------------------------------------
  function getPyodide(statusEl) {
    if (!pyodidePromise) {
      pyodidePromise = (async () => {
        setStatus(statusEl, "Loading Python runtime (first run only)…", "loading");
        // eslint-disable-next-line no-undef
        const py = await loadPyodide();
        setStatus(statusEl, "Loading numpy + matplotlib…", "loading");
        await py.loadPackage(["numpy", "matplotlib"]);
        py.runPython([
          "import matplotlib",
          "matplotlib.use('AGG')",
          "import matplotlib.pyplot as plt",
          "plt.rcParams['figure.figsize'] = (7, 4.2)",
          "plt.rcParams['figure.dpi'] = 120",
          "plt.rcParams['axes.grid'] = True",
          "plt.rcParams['grid.alpha'] = 0.3",
        ].join("\n"));
        return py;
      })();
    }
    return pyodidePromise;
  }

  function setStatus(el, msg, kind) {
    if (!el) return;
    el.textContent = msg || "";
    el.className = "pyodide-status" + (kind ? " pyodide-status--" + kind : "");
  }

  const RUNNER = [
    "import io, base64, contextlib, traceback",
    "import matplotlib.pyplot as plt",
    "plt.close('all')",
    "__buf__ = io.StringIO()",
    "__imgs__ = []",
    "__err__ = None",
    "__ns__ = {'__name__': '__main__'}",
    "try:",
    "    with contextlib.redirect_stdout(__buf__), contextlib.redirect_stderr(__buf__):",
    "        exec(__user_code__, __ns__)",
    "except Exception:",
    "    __err__ = traceback.format_exc()",
    "for __num__ in plt.get_fignums():",
    "    __f__ = plt.figure(__num__)",
    "    __b__ = io.BytesIO()",
    "    __f__.savefig(__b__, format='png', bbox_inches='tight')",
    "    __imgs__.append(base64.b64encode(__b__.getvalue()).decode())",
    "plt.close('all')",
    "{'out': __buf__.getvalue(), 'imgs': __imgs__, 'err': __err__}",
  ].join("\n");

  // ---- Run a block ------------------------------------------------------
  async function runBlock(block) {
    const outEl = block.querySelector(".pyodide-output");
    const statusEl = block.querySelector(".pyodide-status");
    const runBtn = block.querySelector(".pyodide-run");
    const code = getCode(block);

    runBtn.disabled = true;
    outEl.innerHTML = "";

    try {
      const py = await getPyodide(statusEl);
      setStatus(statusEl, "Installing imported packages…", "loading");
      await py.loadPackagesFromImports(code);
      setStatus(statusEl, "Running…", "loading");

      py.globals.set("__user_code__", code);
      const proxy = await py.runPythonAsync(RUNNER);
      const data = proxy.toJs({ dict_converter: Object.fromEntries });
      proxy.destroy();

      renderOutput(outEl, data);
      setStatus(statusEl, data.err ? "Finished with errors" : "Done ✓", data.err ? "error" : "ok");
    } catch (err) {
      renderError(outEl, String(err && err.message ? err.message : err));
      setStatus(statusEl, "Failed", "error");
    } finally {
      runBtn.disabled = false;
    }
  }

  function getCode(block) {
    if (block._cm) return block._cm.getValue();
    const ta = block.querySelector(".pyodide-code");
    return ta ? ta.value : "";
  }

  function renderOutput(outEl, data) {
    outEl.innerHTML = "";
    const text = data.out || "";
    if (text.trim().length) {
      const pre = document.createElement("pre");
      pre.className = "pyodide-stdout";
      pre.textContent = text;
      outEl.appendChild(pre);
    }
    (data.imgs || []).forEach((b64) => {
      const img = document.createElement("img");
      img.className = "pyodide-figure";
      img.src = "data:image/png;base64," + b64;
      img.alt = "Generated figure";
      outEl.appendChild(img);
    });
    if (data.err) renderError(outEl, data.err);
    if (!text.trim().length && !(data.imgs || []).length && !data.err) {
      const note = document.createElement("div");
      note.className = "pyodide-note";
      note.textContent = "No output. Add a plt.plot(...) call or print() to see results.";
      outEl.appendChild(note);
    }
  }

  function renderError(outEl, msg) {
    const pre = document.createElement("pre");
    pre.className = "pyodide-error";
    pre.textContent = msg;
    outEl.appendChild(pre);
  }

  // ---- Theme (follow Material's light/dark palette) ---------------------
  function currentTheme() {
    return document.body.getAttribute("data-md-color-scheme") === "slate"
      ? "material-darker"
      : "default";
  }
  function applyThemeAll() {
    const t = currentTheme();
    editors.forEach((cm) => cm.setOption("theme", t));
  }
  function ensureThemeObserver() {
    if (themeObserverSet) return;
    themeObserverSet = true;
    new MutationObserver(applyThemeAll).observe(document.body, {
      attributes: true,
      attributeFilter: ["data-md-color-scheme"],
    });
  }

  // ---- Build the interactive widget ------------------------------------
  function buildWidget(original) {
    const codeNode = original.querySelector("pre > code") || original.querySelector("code");
    const titleNode = original.querySelector(".filename");
    let source = (codeNode ? codeNode.textContent : "").replace(/\n+$/, "");
    const title = titleNode ? titleNode.textContent.trim() : "Python";
    const startCollapsed = original.classList.contains("collapsed");

    const block = document.createElement("div");
    block.className = "pyodide-block" + (startCollapsed ? " is-collapsed" : "");

    // Header (click to collapse/expand the editor).
    const header = document.createElement("button");
    header.type = "button";
    header.className = "pyodide-header";
    header.setAttribute("aria-expanded", String(!startCollapsed));
    const chevron = document.createElement("span");
    chevron.className = "pyodide-chevron";
    chevron.textContent = "▾";
    const titleEl = document.createElement("span");
    titleEl.className = "pyodide-title";
    titleEl.textContent = title;
    const hint = document.createElement("span");
    hint.className = "pyodide-hint";
    hint.textContent = "Python";
    header.appendChild(chevron);
    header.appendChild(titleEl);
    header.appendChild(hint);
    block.appendChild(header);

    // Collapsible editor area.
    const collapsible = document.createElement("div");
    collapsible.className = "pyodide-collapsible";
    const editor = document.createElement("div");
    editor.className = "pyodide-editor";
    const ta = document.createElement("textarea");
    ta.className = "pyodide-code";
    ta.value = source;
    editor.appendChild(ta);
    collapsible.appendChild(editor);
    block.appendChild(collapsible);

    // Toolbar (always visible, so you can Run even with editor folded).
    const toolbar = document.createElement("div");
    toolbar.className = "pyodide-toolbar";
    const runBtn = mkButton("Run ▶", "pyodide-run md-button md-button--primary");
    const resetBtn = mkButton("Reset", "pyodide-reset md-button");
    const status = document.createElement("span");
    status.className = "pyodide-status";
    toolbar.appendChild(runBtn);
    toolbar.appendChild(resetBtn);
    toolbar.appendChild(status);
    block.appendChild(toolbar);

    // Output.
    const output = document.createElement("div");
    output.className = "pyodide-output";
    block.appendChild(output);

    original.replaceWith(block);

    // Upgrade the textarea to a CodeMirror editor (graceful fallback if the
    // library failed to load).
    if (typeof CodeMirror !== "undefined") {
      const cm = CodeMirror.fromTextArea(ta, {
        mode: "python",
        lineNumbers: true,
        indentUnit: 4,
        tabSize: 4,
        indentWithTabs: false,
        smartIndent: true,
        lineWrapping: false,
        viewportMargin: Infinity,
        theme: currentTheme(),
        extraKeys: {
          Tab: (cm) => cm.execCommand("insertSoftTab"),
          "Ctrl-Enter": () => runBlock(block),
          "Cmd-Enter": () => runBlock(block),
        },
      });
      block._cm = cm;
      editors.push(cm);
      ensureThemeObserver();
      if (!startCollapsed) setTimeout(() => cm.refresh(), 0);
    } else {
      enhanceTextarea(ta, block);
    }

    // Wire interactions.
    header.addEventListener("click", () => {
      const collapsed = block.classList.toggle("is-collapsed");
      chevron.textContent = collapsed ? "▸" : "▾";
      header.setAttribute("aria-expanded", String(!collapsed));
      if (!collapsed && block._cm) setTimeout(() => block._cm.refresh(), 0);
    });
    if (startCollapsed) chevron.textContent = "▸";

    runBtn.addEventListener("click", () => runBlock(block));
    resetBtn.addEventListener("click", () => {
      if (block._cm) block._cm.setValue(source);
      else ta.value = source;
      output.innerHTML = "";
      setStatus(status, "", "");
    });
  }

  function mkButton(label, cls) {
    const b = document.createElement("button");
    b.type = "button";
    b.className = cls;
    b.textContent = label;
    return b;
  }

  // Fallback editor niceties when CodeMirror is unavailable.
  function enhanceTextarea(ta, block) {
    const autosize = () => {
      ta.style.height = "auto";
      ta.style.height = ta.scrollHeight + 2 + "px";
    };
    setTimeout(autosize, 0);
    ta.addEventListener("input", autosize);
    ta.addEventListener("keydown", (e) => {
      if (e.key === "Tab") {
        e.preventDefault();
        const s = ta.selectionStart, en = ta.selectionEnd;
        ta.value = ta.value.slice(0, s) + "    " + ta.value.slice(en);
        ta.selectionStart = ta.selectionEnd = s + 4;
        autosize();
      } else if ((e.ctrlKey || e.metaKey) && e.key === "Enter") {
        e.preventDefault();
        runBlock(block);
      }
    });
  }

  function initBlocks() {
    document.querySelectorAll("div.pyrun").forEach((original) => {
      if (original.dataset.pyinit === "true") return;
      original.dataset.pyinit = "true";
      buildWidget(original);
    });
  }

  if (typeof document$ !== "undefined") {
    document$.subscribe(() => initBlocks());
  } else {
    document.addEventListener("DOMContentLoaded", initBlocks);
  }
})();
