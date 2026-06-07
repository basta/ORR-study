# Optimal Control — Exam Study

Welcome. This site collects **learning goals**, derivations, diagrams, and
**interactive Python experiments** for the Optimal Control (ORR) exam.

It is built to make studying active rather than passive:

<div class="grid cards" markdown>

-   :material-function-variant:{ .lg .middle } &nbsp; **First-class math**

    ---

    Necessary conditions, Riccati equations, and boundary value problems
    rendered with MathJax — e.g.
    $\lambda_k = A\transpose \lambda_{k+1} + Q x_k$.

-   :material-magnify:{ .lg .middle } &nbsp; **Search & navigation**

    ---

    Full-text search (press <kbd>/</kbd>), tabbed chapters, and a per-page
    table of contents so you can jump straight to a concept.

-   :material-sitemap:{ .lg .middle } &nbsp; **Diagrams**

    ---

    Block diagrams and signal flows via Mermaid — see the
    [two-point boundary value problem](chapters/lq-optimal-control.md#the-two-point-boundary-value-problem).

-   :material-language-python:{ .lg .middle } &nbsp; **Runnable Python**

    ---

    Edit and run `numpy`/`matplotlib`/`scipy` right in the browser. Tweak
    $Q$, $R$, and the horizon $N$ and watch the optimal cost change.

</div>

## Where to start

- **[Chapters overview](chapters/index.md)** — the full list of topics.
- **[LQ Optimal Control](chapters/lq-optimal-control.md)** — a complete worked
  example page (learning goals + math + diagram + a live Riccati experiment).
- **[How to add a page](authoring.md)** — the small set of conventions used
  across the site, including how to embed math, diagrams, and runnable plots.

!!! tip "Try it now"
    Go to the [LQ chapter](chapters/lq-optimal-control.md#experiment-riccati-recursion-and-the-stationary-gain),
    scroll to the live experiment, change `N` or the cost weights, and press
    **Run ▶**. The first run downloads the Python runtime (a few seconds);
    after that it is instant.
