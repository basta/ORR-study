# μ-Synthesis & H∞ Loop-Shaping

!!! abstract "Learning goals"

    === "Knowledge (remember & understand)"

        1. Describe μ-synthesis, which achieves robust stability under STRUCTURED uncertainty. Show how robust PERFORMANCE is folded in by adding an artificial (fictitious) full-block "performance" uncertainty Δ_p.
        2. Explain the DK-iteration algorithm used to solve the μ-synthesis problem.
        3. Discuss the shortcomings of μ-synthesis (mostly stemming from DK-iteration).
        4. Explain the essence of H∞ optimization-based loop-shaping (Glover–McFarlane). State the type of uncertainty it is robust against (normalized coprime-factor uncertainty), and the advantages over other H∞ methods.

    === "Skills (apply the knowledge)"

        - Design a controller for robust performance using μ-synthesis.
        - Design a robust controller using H∞ loop-shaping.

---

## 1. Structured Singular Value μ

Classical robustness tests based on the $\mathcal{H}_\infty$ norm use the maximum singular value $\bar\sigma$ to check stability against **unstructured** full-block perturbations. When the uncertainty has known **structure** — for example block-diagonal, or a mix of real parametric and complex dynamic blocks — this test is conservative because it ignores the structure.

The **structured singular value** $\mu$ repairs this by restricting the minimisation to perturbations that respect the prescribed block structure.

**Definition.** For a complex matrix $M$ and a block structure $\boldsymbol{\Delta}$ (the set of all allowable $\Delta$),

$$\boxed{\mu_\Delta(M) = \frac{1}{\min\bigl\{\bar\sigma(\Delta) : \det(I - M\Delta) = 0,\ \Delta \in \boldsymbol{\Delta}\bigr\}}}$$

with the convention $\mu_\Delta(M) = 0$ if no $\Delta \in \boldsymbol{\Delta}$ destabilises the loop (i.e.\ the set is empty).

**Robust stability test.** For a closed-loop interconnection with transfer matrix $M(s)$ and structured uncertainty satisfying $\norm{\Delta}_\infty \le 1$,

$$\text{Robust stability} \iff \sup_\omega\, \mu_\Delta\!\bigl(M(j\omega)\bigr) < 1.$$

**Bounds.** The spectral radius $\underline\rho$ and $\bar\sigma$ provide natural bounds,

$$\underline\rho(M) \le \mu_\Delta(M) \le \bar\sigma(M),$$

so $\mu$ sits strictly between the two when structure is present.

**D-scaling upper bound.** Let $\mathcal{D}$ be the set of invertible block-diagonal matrices $D$ that commute with the uncertainty structure (i.e.\ $D\Delta = \Delta D$ for all $\Delta \in \boldsymbol{\Delta}$). Then

$$\mu_\Delta(M) \le \inf_{D \in \mathcal{D}}\, \bar\sigma\!\bigl(D M D^{-1}\bigr).$$

The D-scaling upper bound tightens $\bar\sigma$ by exploiting structure. Using $\bar\sigma$ alone is equivalent to treating $\Delta$ as one **full unstructured block**, which can be very conservative; $\mu$ exploits the actual block-diagonal structure and is therefore a tighter (less conservative) robustness certificate.

---

## 2. Robust Performance as Robust Stability

A key conceptual step in μ-synthesis is to cast the **robust performance** (RP) requirement as a **robust stability** condition, making it amenable to the μ test.

Pull the closed-loop system into the standard **M–Δ form**: $M(s)$ is the closed-loop transfer matrix seen by the uncertainty channel, and $\Delta$ lives in the prescribed block structure.

Now append the **performance channel** (weighted exogenous input $w$ to weighted error output $z$) by introducing an **artificial (fictitious) full complex uncertainty block** $\Delta_p$. Connecting $\Delta_p$ across the $w \to z$ channel in feedback means:

$$\hat\Delta = \operatorname{diag}\!\bigl(\Delta,\, \Delta_p\bigr), \qquad \Delta_p \in \mathbb{C}^{n_z \times n_w},\; \bar\sigma(\Delta_p) \le 1.$$

With the closed-loop from all uncertainty/performance inputs to all outputs collected into $N(s)$,

$$\boxed{\text{Robust performance} \iff \sup_\omega\, \mu_{\hat\Delta}\!\bigl(N(j\omega)\bigr) < 1.}$$

Robust performance is thus equivalent to robust stability of the **augmented** feedback loop against the augmented block-diagonal uncertainty $\hat\Delta$. This reduces RP to a single μ condition on $N$.

!!! note "Why a full-block $\Delta_p$?"
    The worst-case $\norm{w\to z}_\infty \le 1$ condition (performance) corresponds exactly to a full complex block $\Delta_p$ with $\bar\sigma(\Delta_p) \le 1$. No conservatism is introduced by this embedding — it is an exact equivalence.

---

## 3. DK-Iteration

Synthesising a controller $K$ that directly minimises $\sup_\omega \mu_{\hat\Delta}(N_{cl}(j\omega))$ is a **non-convex** problem and no tractable direct solution is known. The standard practical algorithm is **DK-iteration**, which alternates between two convex sub-problems.

### Algorithm

Let $N(K)$ denote the closed-loop transfer matrix as a function of the controller $K$, and let $D(j\omega)$ be a frequency-by-frequency D-scaling matrix from $\mathcal{D}$.

**K-step (fix D, optimise K).**
With the current D-scales absorbed into the plant, solve a standard $\mathcal{H}_\infty$ synthesis problem:

$$\min_K\; \bigl\|D\, N(K)\, D^{-1}\bigr\|_\infty \quad \text{(standard \texttt{hinfsyn})}.$$

Because $D$ is fixed and rational, this is an ordinary $\mathcal{H}_\infty$ problem.

**D-step (fix K, optimise D).**
At each frequency $\omega$, find the scaling matrix $D(j\omega)$ that minimises the μ upper bound:

$$D(j\omega) = \arg\min_{D \in \mathcal{D}}\, \bar\sigma\!\bigl(D\, N(j\omega)\, D^{-1}\bigr).$$

This is a convex problem at each frequency. Fit a **stable, minimum-phase rational transfer function** $\hat D(s)$ to the resulting frequency-domain data $D(j\omega)$ (e.g.\ by least-squares in log magnitude).

Iterate K-step ↔ D-step, checking the peak $\mu$ at each cycle, until it stops decreasing.

### DK-Iteration Flow

```mermaid
flowchart LR
    Start([Start:\nInitial D = I]) --> K["K-step\nSolve H∞:\nmin‖D N(K) D⁻¹‖∞"]
    K --> D["D-step\nAt each ω: minimise\nσ̄(D N D⁻¹) over D∈𝒟\nFit rational D̂(s)"]
    D --> Check{Peak μ\ndecreased?}
    Check -- Yes --> K
    Check -- No --> Done([Done:\nOutput K, D])
```

!!! tip "Initialisation"
    Start with $D = I$ (identity scaling), which makes the first K-step a standard unstructured $\mathcal{H}_\infty$ design. Subsequent D-steps progressively tighten the bound.

---

## 4. Shortcomings of μ-Synthesis / DK-Iteration

Despite being the standard practical approach, DK-iteration has several important limitations.

| Shortcoming | Details |
|---|---|
| **No global optimality guarantee** | The joint problem $\min_{K,D}\|D N(K) D^{-1}\|_\infty$ is not convex. Each sub-step is optimal given the other variable, but the alternation can stall at a local minimum or saddle. |
| **Controller order inflation** | The rational fit of $D(s)$ adds dynamics to the augmented plant. After $n$ iterations, the controller order can grow substantially; model reduction is typically needed afterward. |
| **Only the μ upper bound is minimised** | The D-scaling bound can be loose, especially for mixed real/complex structures or problems with more than three uncertainty blocks. The true μ may be much smaller than the achieved bound. |
| **Slow and unpredictable convergence** | The number of iterations needed is not known a priori; the algorithm may oscillate or plateau with little improvement. |
| **D-scale fit quality** | Fitting a rational $D(s)$ introduces approximation error; a poor fit degrades the K-step and can slow or prevent convergence. |

!!! warning "Not guaranteed to converge"
    DK-iteration is a **heuristic** alternating optimisation. There is no theorem guaranteeing convergence to the global $\mu$-optimal controller. Always verify the final closed-loop $\mu$ plot independently.

---

## 5. H∞ Loop-Shaping (Glover–McFarlane)

H∞ loop-shaping combines the **intuition of classical loop-shaping** with the **rigour of $\mathcal{H}_\infty$ optimisation**. It avoids several difficulties of general $\mathcal{H}_\infty$ design (closed-loop weight selection, pole-zero cancellation, γ-iteration).

### Two-Stage Procedure

**Stage 1 — Shape the open loop (classical design).**
Choose pre-compensator $W_1$ and post-compensator $W_2$ to give the shaped plant $P_s = W_2 P W_1$ a desired open-loop singular-value profile:

- High gain at low frequencies → good steady-state performance and disturbance rejection.
- Low gain at high frequencies → attenuation of noise and unmodelled dynamics.
- Moderate slope (≈ −20 dB/decade) near crossover → adequate phase margin.

This stage is purely classical and uses engineering intuition about the desired loop shape.

**Stage 2 — Robustly stabilise the shaped plant.**
Find a controller $K_\infty$ that maximises the stability margin against **normalised left coprime-factor (NLCF) uncertainty**. The shaped plant $P_s$ has a normalised left coprime factorisation $P_s = M_s^{-1} N_s$, and the uncertainty is

$$\tilde P_s = (M_s + \Delta_M)^{-1}(N_s + \Delta_N), \qquad \bigl\|[\Delta_N\ \Delta_M]\bigr\|_\infty \le \varepsilon.$$

The **maximum achievable stability margin** $\varepsilon_{\max}$ is given in closed form by

$$\boxed{\varepsilon_{\max} = \bigl(1 - \norm{[N_s\ M_s]}_H^2\bigr)^{1/2}}$$

where $\norm{\cdot}_H$ is the Hankel norm, computable directly from the solution of two algebraic Riccati equations (no γ-iteration is required). The final controller is

$$K = W_1\, K_\infty\, W_2.$$

### Type of Uncertainty

The NLCF uncertainty captures **simultaneous perturbations to both numerator and denominator** of the coprime factorisation. This is equivalent to allowing additive, multiplicative, and certain structural perturbations — including changes in the **number of right-half-plane poles** — within a single bounded-norm description. It is a rich and practically meaningful uncertainty class.

### Advantages over General H∞ Methods

| Feature | H∞ loop-shaping | General $\mathcal{H}_\infty$ |
|---|---|---|
| Weight selection | Open-loop singular values (intuitive) | Closed-loop sensitivity weights (non-intuitive) |
| γ-iteration | **Not required** — closed-form $\varepsilon_{\max}$ | Required in general |
| Robustness measure | $\varepsilon_{\max}$ directly interpretable | γ depends on weight choice |
| Pole-zero cancellation | Not an issue (shaped on open loop) | Can occur with improper weight choice |
| Loop shape predictability | High — designer directly specifies it | Lower — shaped by optimisation |

!!! info "No γ-iteration"
    The Glover–McFarlane result gives the exact optimal margin $\varepsilon_{\max}$ and the corresponding $K_\infty$ directly from Riccati solutions. This is a significant practical advantage over the bisection-based γ-iteration needed in general $\mathcal{H}_\infty$ synthesis.

!!! quote "Glover & McFarlane (1989)"
    "The optimisation problem has a closed-form solution in terms of the $\mathcal{H}_\infty$ norm of the normalised coprime factors, leading to a simple and reliable design procedure."

---

## 6. Running Example: D-Scaling (the DK-Iteration D-Step)

The cell below illustrates how D-scaling tightens the $\bar\sigma$ bound toward the true $\mu$ for a two-block diagonal uncertainty structure. At each frequency the best diagonal scaling $D = \operatorname{diag}(d, 1)$ is found by grid search — exactly what the D-step of DK-iteration does before fitting a rational $D(s)$.

```{.python .pyrun title="μ upper bound via D-scaling (the DK-iteration D-step)"}
import numpy as np
import matplotlib.pyplot as plt

w = np.logspace(-1, 2, 300)

def M(wi):                       # a 2-block (diagonal Delta) interconnection M(jw)
    s = 1j * wi
    return np.array([[1.0 / (s + 1), 2.0 / (s + 3)],
                     [0.5 / (s + 2), 1.0 / (s + 0.5)]])

dgrid = np.logspace(-1, 1, 41)
sigbar, mu_ub = [], []
for wi in w:
    Mi = M(wi)
    sigbar.append(np.linalg.svd(Mi, compute_uv=False)[0])
    # D-step: minimize over diagonal scaling D = diag(d, 1)
    best = min(np.linalg.svd(np.diag([d, 1]) @ Mi @ np.diag([1/d, 1]),
                             compute_uv=False)[0] for d in dgrid)
    mu_ub.append(best)
sigbar, mu_ub = np.array(sigbar), np.array(mu_ub)
print("max sigma-bar(M)   =", round(sigbar.max(), 3), " (unstructured / full-block bound)")
print("max mu upper bound =", round(mu_ub.max(), 3), " (after D-scaling)")
print("structured robust stability holds iff peak mu < 1")

plt.figure(figsize=(8, 4))
plt.semilogx(w, sigbar, label=r'$\bar\sigma(M)$  (no scaling)')
plt.semilogx(w, mu_ub, label=r'$\min_D\ \bar\sigma(DMD^{-1})$  ($\mu$ upper bound)')
plt.axhline(1, color='r', ls='--'); plt.xlabel('rad/s'); plt.legend()
plt.title('Structured singular value: D-scaling lowers the bound (DK D-step)')
plt.tight_layout()
```

!!! tip "Things to try"
    - Scan a finer `dgrid` (e.g.\ 200 points) to see the bound tighten further — the grid resolution limits how close you get to the true infimum.
    - Note that $\mu \le \bar\sigma$ always: the unscaled curve is never below the D-scaled one. When the two curves nearly coincide, $\bar\sigma$ is already a tight bound and the structure provides little benefit; a large gap indicates significant conservatism in the unstructured test.

---

## 7. Summary

| Method | Uncertainty class | Key condition | Practical algorithm | Main limitation |
|---|---|---|---|---|
| $\mathcal{H}_\infty$ (full-block) | Unstructured $\Delta$ | $\norm{M}_\infty < 1$ | `hinfsyn` + γ-iteration | Conservative for structured $\Delta$ |
| μ-synthesis | Structured $\Delta$ (block-diagonal, mixed) | $\sup_\omega \mu_{\hat\Delta}(N) < 1$ | DK-iteration | No global optimality; order inflation |
| H∞ loop-shaping | NLCF $[\Delta_N\ \Delta_M]$ | $\varepsilon_{\max} > \varepsilon_{\text{req}}$ | Riccati, no γ-iteration | Loop shape must be chosen by designer |

!!! success "Key take-aways"
    - $\mu$ exploits uncertainty **structure**: less conservative than $\bar\sigma$, always $\mu \le \bar\sigma$.
    - Robust performance is exactly equivalent to robust stability of an **augmented** system with an extra fictitious block $\Delta_p$.
    - DK-iteration is practical but **heuristic**: not globally optimal, and can inflate controller order.
    - H∞ loop-shaping (Glover–McFarlane) gives a **closed-form** maximum stability margin against NLCF uncertainty with no γ-iteration, making it predictable and intuitive.

!!! question "Self-check"
    1. Why does $\mu$ equal $\bar\sigma$ when the uncertainty is a single full complex block?
    2. In the M–Δ RP equivalence, what is the dimension of $\Delta_p$ and why must it be a full (not block-diagonal) complex block?
    3. After DK-iteration converges, why is model reduction of $K$ typically performed?
    4. What does a large $\varepsilon_{\max}$ in H∞ loop-shaping tell you about the shaped plant?
