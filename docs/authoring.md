# How to add a page

This site is plain Markdown built with [MkDocs Material](https://squidfunk.github.io/mkdocs-material/).
Everything below works inside any `.md` file in `docs/`.

## Add a new chapter

1. Create `docs/chapters/my-topic.md`.
2. Register it in `mkdocs.yml` under `nav:`:

   ```yaml
   nav:
     - Chapters:
         - chapters/index.md
         - LQ Optimal Control: chapters/lq-optimal-control.md
         - My Topic: chapters/my-topic.md   # <- add this line
   ```

That's it — search and navigation update automatically.

## Math

Inline math uses `\( ... \)` and display math uses `\[ ... \]` **or** `$ ... $`
and `$$ ... $$`:

```markdown
Inline: \( \lambda_k = A\transpose \lambda_{k+1} + Q x_k \).

$$
P_k = Q + A\transpose P_{k+1} A - \dots
$$
```

Custom shorthands are defined in `docs/javascripts/mathjax.js`:
`\transpose`, `\RR`, `\ZZ`, `\norm{·}`, `\abs{·}`, `\tr`, `\diag`, `\argmin`,
`\argmax`. Add more there.

## Diagrams (Mermaid)

````markdown
```mermaid
flowchart LR
    A[Plant] --> B[Controller] --> A
```
````

Flowcharts, sequence diagrams, state diagrams, etc. are all supported.

## Runnable Python plots

Tag a Python fence with the `.pyrun` class. The block becomes an **editable,
runnable** cell — `numpy` and `matplotlib` are preloaded; any other imported
package (`scipy`, `sympy`, `pandas`, …) is fetched automatically on first run.

````markdown
```{.python .pyrun title="Optional title"}
import numpy as np
import matplotlib.pyplot as plt

t = np.linspace(0, 10, 200)
plt.plot(t, np.exp(-0.3*t) * np.cos(2*t))
plt.xlabel("t"); plt.title("Damped oscillation")
```
````

The `title=` part is optional. The editor is **syntax-highlighted** (CodeMirror)
and **collapsible** — click the header to fold/unfold the code. Add `.collapsed`
to start folded (the figure still shows after you press Run):

````markdown
```{.python .pyrun .collapsed title="Hidden by default"}
...
```
````

Without `.pyrun`, a plain ` ```python ` block is just static highlighted code
(use that for snippets you don't want to run).

- Anything you `print()` appears above the figure(s).
- Every open matplotlib figure is captured — call `plt.figure()` for multiple.
- Press <kbd>Ctrl</kbd>/<kbd>Cmd</kbd> + <kbd>Enter</kbd> inside the editor to
  run; **Reset** restores the original code.
- It runs entirely in the browser (Pyodide) — no server, works on static
  hosting.

## Callouts / admonitions

```markdown
!!! note "Title"
    Body text.

!!! warning "Necessary condition"
    ...

??? question "Collapsible"
    Hidden until clicked.
```

## Live preview while writing

```bash
.venv/bin/mkdocs serve
```

Open <http://127.0.0.1:8000>. The site rebuilds on every save.
