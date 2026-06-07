# Modeling Uncertainty & Robust Stability

!!! abstract "Learning goals"

    === "Knowledge (remember & understand)"

        1. Describe uncertainty in a linear model in the frequency domain using a weighting filter $W$ and a norm-bounded $\Delta$ term. Discuss additive, input-multiplicative, and output-multiplicative uncertainty models and their inverse forms.
        2. Explain Linear Fractional Transformation (LFT) as a unifying framework for modeling uncertainty.
        3. Define the $H_\infty$ norm of a system, both SISO and MIMO. In the MIMO case relate it to the SVD; be ready to explain the SVD itself and the difference between SVD and eigendecomposition.
        4. State the conditions of robust (closed-loop) stability for additive or multiplicative uncertainty — as a frequency-wise inequality and via the $H_\infty$ norm of a closed-loop transfer function.
        5. State robust stability within the LFT framework (small-gain theorem).
        6. State robust performance under multiplicative uncertainty and how it can be approximated by a bound on the $H_\infty$ norm of a related closed-loop transfer function.

    === "Skills (apply the knowledge)"

        - Build an uncertain-system model (nominal plant + weighting filter + uncertainty structure), design a reasonable controller, and check robust stability and robust performance.

---

## 1. Uncertainty Models

Real plants differ from their nominal models. Rather than describing a single perturbed plant, we describe a **set** of possible plants by parameterising the deviation through a stable shaping filter $W(s)$ and a norm-bounded perturbation $\Delta$.

The filter $W(s)$ captures the **frequency profile** of the uncertainty: typically small at low frequencies (where the model is accurate) and growing at high frequencies (where unmodelled dynamics, resonances, and actuator roll-off dominate).

The perturbation $\Delta$ is any stable transfer function (or transfer matrix) satisfying

$$\norm{\Delta}_\infty \le 1.$$

The perturbed plant $G_p$ belongs to the uncertainty set for **every** such $\Delta$.

### 1.1 Additive uncertainty

$$\boxed{G_p = G + W\Delta}$$

The perturbation is **absolute**: $G_p - G = W\Delta$. The weight $W$ has units of the plant itself and directly bounds how far the perturbed plant can deviate from the nominal at each frequency:

$$|G_p(j\omega) - G(j\omega)| \le |W(j\omega)| \quad \forall\, \omega.$$

### 1.2 Input-multiplicative uncertainty

$$\boxed{G_p = G\,(I + W\Delta)}$$

The perturbation enters **at the plant input**. It is **relative** (fractional): the normalised deviation $G^{-1}(G_p - G) = W\Delta$. Appropriate when uncertainty grows with frequency as a fraction of the nominal gain.

### 1.3 Output-multiplicative uncertainty

$$\boxed{G_p = (I + W\Delta)\,G}$$

The perturbation enters **at the plant output**. Again relative. For SISO systems input- and output-multiplicative are equivalent; for MIMO they are not.

### 1.4 Inverse forms

The **inverse multiplicative** (input side) is

$$G_p = G\,(I + W\Delta)^{-1}$$

and the **inverse additive** is

$$G_p = (G^{-1} + W\Delta)^{-1}.$$

Inverse forms are useful when uncertainty may **move poles** — including into the right half-plane — or change the number of unstable poles. A standard (non-inverse) multiplicative weight cannot cover perturbations that alter the unstable-pole count, because such a perturbation is not norm-bounded in the standard sense; the inverse form handles this gracefully.

!!! note "Relative vs absolute"
    Multiplicative uncertainty is **relative** (percentage of nominal gain); additive is **absolute** (engineering-unit deviation). Choose the model whose weight $W$ is easiest to fit from plant data or physical reasoning.

---

## 2. Linear Fractional Transformations (LFT)

Any uncertain closed-loop interconnection can be rearranged by **"pulling out the $\Delta$'s"** into a standard two-port structure called the **$M$–$\Delta$ form**.

### 2.1 Definitions

Let $M$ be partitioned as

$$M = \begin{bmatrix} M_{11} & M_{12} \\ M_{21} & M_{22} \end{bmatrix}.$$

The **upper LFT** (perturbation closes the upper loop) is

$$F_u(M,\Delta) = M_{22} + M_{21}\Delta\,(I - M_{11}\Delta)^{-1}M_{12},$$

and the **lower LFT** (controller $K$ closes the lower loop) is

$$F_l(M,K) = M_{11} + M_{12}K\,(I - M_{22}K)^{-1}M_{21}.$$

The closed-loop formed by a controller $K$ and plant $G$ is itself a lower LFT; attaching an uncertainty $\Delta$ to that closed loop gives an upper LFT. This nesting means **every** uncertainty model — additive, multiplicative, inverse, mixed — can be embedded in a single $M$–$\Delta$ diagram.

### 2.2 The M–Δ diagram

The Mermaid diagram below shows how all signal paths are reorganised. The known part of the interconnection (nominal plant, controller, weights) is collected into $M$; the unknown part is a block-diagonal $\Delta = \operatorname{diag}(\Delta_1,\Delta_2,\ldots)$ collecting all perturbation blocks.

```mermaid
graph LR
    subgraph M ["M  (nominal interconnection)"]
        M11["M₁₁"]
        M12["M₁₂"]
        M21["M₂₁"]
        M22["M₂₂"]
    end
    Delta["Δ (uncertainty)"]

    M11 -- "q (to Δ)" --> Delta
    Delta -- "p (from Δ)" --> M11
    ext_in["w (exogenous in)"] --> M21
    M22 --> ext_out["z (performance out)"]
    M12 --> M22
    M21 --> M12
```

!!! info "Why LFT?"
    The $M$–$\Delta$ form is not merely notational. It enables a **unified** stability and performance analysis: robust stability becomes a property of $M$ alone (independent of the specific $\Delta$ structure), and the small-gain theorem (§5) can be stated once and applied everywhere.

---

## 3. The $H_\infty$ Norm

### 3.1 SISO definition

For a stable SISO transfer function $G(s)$,

$$\boxed{\norm{G}_\infty = \sup_{\omega\in\mathbb{R}} |G(j\omega)|}$$

This is the **peak of the Bode magnitude plot**. It equals the $\mathcal{L}_2$-induced norm: the worst-case ratio of output energy to input energy over all sinusoidal inputs.

### 3.2 MIMO definition and SVD

For a stable matrix-valued transfer function $G(s) \in \mathbb{C}^{p\times m}$,

$$\boxed{\norm{G}_\infty = \sup_{\omega\in\mathbb{R}} \bar{\sigma}\!\left(G(j\omega)\right)}$$

where $\bar{\sigma}(\cdot)$ denotes the **largest singular value**. This is again the worst-case energy gain, now maximised over both frequency and input direction.

**The SVD.** At any fixed frequency, the complex matrix $G(j\omega)$ has the factorisation

$$G(j\omega) = U\,\Sigma\, V^*,$$

where $U \in \mathbb{C}^{p\times p}$ and $V \in \mathbb{C}^{m\times m}$ are **unitary** and $\Sigma$ is real, non-negative, diagonal with entries $\sigma_1 \ge \sigma_2 \ge \cdots \ge 0$. The singular values satisfy

$$\sigma_i = \sqrt{\lambda_i(G^*G)} \ge 0.$$

The columns $v_i$ of $V$ are the **input principal directions** (right singular vectors); the columns $u_i$ of $U$ are the **output principal directions** (left singular vectors). For an input aligned with $v_i$, the output is $\sigma_i u_i$: gain $\sigma_i$ in direction $u_i$.

The **worst-case gain** over all unit-norm input directions is $\bar{\sigma} = \sigma_1$; the **best-case gain** is $\underline{\sigma} = \sigma_{\min}$.

### 3.3 SVD vs eigendecomposition

| Property | SVD | Eigendecomposition |
|---|---|---|
| Exists for | Any matrix (incl. non-square) | Square matrices only |
| Singular values / eigenvalues | Real, $\ge 0$ | May be complex |
| Left/right factor matrices | Unitary ($U$, $V$) | Generally not orthogonal |
| Measures gain in | **All** directions | Only eigen-directions |
| Right tool for MIMO gain? | **Yes** | No |

!!! warning "Why eigenvalues are not enough for MIMO gain"
    For a non-normal matrix $M$, eigenvalues may all equal 1 while $\bar{\sigma}(M) \gg 1$. The eigenvalue measures gain only along its own eigenvector; for a generic input direction the gain can be arbitrarily different. Singular values — by construction — cover **all** input directions and are therefore the correct tool for MIMO robustness analysis.

---

## 4. Robust Stability Conditions

Throughout this section we assume **nominal stability** (the closed loop with $\Delta = 0$ is stable). The standard closed-loop signals are the sensitivity $S = (I + GK)^{-1}$ and complementary sensitivity $T = I - S = GK(I + GK)^{-1}$.

### 4.1 Output-multiplicative uncertainty

With $G_p = (I + W\Delta)G$ the perturbed loop closes around $T$. By the Nyquist argument (or small-gain, see §5), nominal stability plus

$$\norm{W(j\omega)\,T(j\omega)}_\infty < 1$$

is **necessary and sufficient** for robust stability over all $\norm{\Delta}_\infty \le 1$:

$$\boxed{\norm{WT}_\infty < 1 \quad\Longleftrightarrow\quad \text{RS (output multiplicative)}}$$

Frequency-wise: $|W(j\omega)|\,|T(j\omega)| < 1$ for all $\omega$.

### 4.2 Additive uncertainty

With $G_p = G + W\Delta$ the relevant closed-loop transfer function is $KS$:

$$\boxed{\norm{W K S}_\infty < 1 \quad\Longleftrightarrow\quad \text{RS (additive)}}$$

### 4.3 Input-multiplicative uncertainty

With $G_p = G(I + W\Delta)$ the relevant transfer function is the **input complementary sensitivity**

$$T_I = KG\,(I + KG)^{-1}.$$

(For SISO systems $T_I = T$.)

$$\boxed{\norm{W T_I}_\infty < 1 \quad\Longleftrightarrow\quad \text{RS (input multiplicative)}}$$

!!! tip "Design interpretation"
    - RS under output-multiplicative uncertainty requires $|T|$ to roll off before $|W|$ grows large — a **bandwidth constraint**.
    - RS under additive uncertainty requires $|KS|$ to be small where $|W|$ is large — an **actuator effort constraint** at high frequency.

---

## 5. Robust Stability via the Small-Gain Theorem

### 5.1 Statement

!!! success "Small-Gain Theorem"
    Consider the $M$–$\Delta$ feedback interconnection with $M$ stable. If
    $$\norm{M}_\infty < 1 \quad \text{and} \quad \norm{\Delta}_\infty \le 1,$$
    then the closed-loop $F_u(M,\Delta)$ is **internally stable** for every admissible $\Delta$.

Equivalently: if $\norm{M}_\infty \cdot \norm{\Delta}_\infty < 1$, stability is guaranteed. (The condition $\norm{\Delta}_\infty \le 1$ is part of our uncertainty normalisation; absorbing the gain into $W$ leaves $M = WT$, $WKS$, etc.)

### 5.2 Connection to §4

Each RS condition in §4 is a direct application of the small-gain theorem with $M$ equal to the relevant closed-loop transfer function ($WT$, $WKS$, $WT_I$). The theorem states that **if the loop gain $\norm{M}_\infty < 1$, no admissible perturbation can destabilise the loop** — regardless of the phase of $\Delta$.

!!! note "Conservatism"
    The small-gain theorem is **sufficient but not necessary** when $\Delta$ has known structure (e.g. block-diagonal). The exact condition for structured $\Delta$ requires the **structured singular value** $\mu$ (see the chapter on $\mu$-synthesis).

---

## 6. Robust Performance

### 6.1 Nominal performance

With performance weight $W_p(s)$ on the sensitivity, nominal performance is

$$\norm{W_p S}_\infty < 1.$$

This requires $|S(j\omega)| < 1/|W_p(j\omega)|$ at every frequency — $W_p$ encodes the desired sensitivity shape.

### 6.2 Robust performance under output-multiplicative uncertainty

**Robust performance (RP)** means: nominal stability + nominal performance hold for **every** $\Delta$ with $\norm{\Delta}_\infty \le 1$.

For output-multiplicative uncertainty combined with sensitivity performance, the SISO RP condition is

$$\boxed{\big\|\,|W_p(j\omega)\,S(j\omega)| + |W(j\omega)\,T(j\omega)|\,\big\|_\infty < 1.}$$

The two terms compete: making $|S|$ small (good performance) requires $|T|$ large near the bandwidth, which conflicts with $|W||T| < 1$ (robust stability). RP simultaneously imposes both.

### 6.3 Conservative $H_\infty$ bound

The pointwise sum $|W_pS| + |WT|$ is harder to optimise directly. A conservative but tractable upper bound uses the stacked $H_\infty$ norm

$$\left\|\begin{pmatrix} W_p S \\ W T \end{pmatrix}\right\|_\infty < 1,$$

which overestimates the left-hand side because $\norm{\cdot}_\infty$ for the stacked system equals $\sup_\omega \sqrt{|W_pS|^2 + |WT|^2}$, and $\sqrt{a^2+b^2} \le a + b$ is not always true — but the stacked norm provides a single $H_\infty$ objective amenable to standard synthesis.

!!! info "MIMO RP and μ"
    For MIMO systems the exact RP test requires the **structured singular value** $\mu$ with a $2\times 2$ block-diagonal structure (one performance block $\Delta_p$, one uncertainty block $\Delta$):
    $$\text{RP} \iff \sup_\omega \mu_\Delta\!\left(M(j\omega)\right) < 1.$$
    This will be the subject of the chapter on $\mu$-analysis and $\mu$-synthesis.

---

## Summary Table

| Uncertainty type | Perturbed plant | RS condition | Closed-loop TF |
|---|---|---|---|
| Additive | $G + W\Delta$ | $\norm{WKS}_\infty < 1$ | $KS$ |
| Input multiplicative | $G(I+W\Delta)$ | $\norm{WT_I}_\infty < 1$ | $T_I = KG(I+KG)^{-1}$ |
| Output multiplicative | $(I+W\Delta)G$ | $\norm{WT}_\infty < 1$ | $T = GK(I+GK)^{-1}$ |
| General $M$–$\Delta$ | LFT | $\norm{M}_\infty < 1$ (small-gain) | $M$ (from pull-out) |
| Robust performance (SISO) | Output mult. | $\big\||W_pS|+|WT|\big\|_\infty < 1$ | $S$, $T$ |

---

## Worked example: Multiplicative uncertainty and the robust-stability test

The cell below constructs a nominal plant, a lead controller, and an output-multiplicative weight, then evaluates $\norm{WT}_\infty$ numerically.

```{.python .pyrun title="Multiplicative uncertainty and the robust-stability test ‖WT‖∞ < 1"}
import numpy as np
import matplotlib.pyplot as plt

w = np.logspace(-2, 2, 600); s = 1j * w

# Nominal plant and a stabilizing controller (loop evaluated in frequency)
G  = 1.0 / (s**2 + 0.4 * s + 1.0)          # lightly damped 2nd-order
Kc = 3.0 * (s + 0.6) / (s + 6.0)           # lead controller
L  = Kc * G
S  = 1.0 / (1.0 + L)
T  = L / (1.0 + L)

# Multiplicative uncertainty weight W:  perturbed set  Gp = G (1 + W Delta), |Delta|<=1
W = (0.5 * s + 0.1) / (s / 20.0 + 1.0)

RS = np.abs(W * T)                          # robust-stability test ||W T||inf < 1
print("robust-stability peak  ||W T||inf =", round(RS.max(), 3),
      "->", "ROBUSTLY STABLE" if RS.max() < 1 else "NOT robustly stable")

fig, (a1, a2) = plt.subplots(1, 2, figsize=(10, 3.8))
a1.loglog(w, np.abs(W), label='|W| (rel. uncertainty)')
a1.loglog(w, np.abs(T), label='|T| (compl. sensitivity)')
a1.set_xlabel('rad/s'); a1.legend(); a1.set_title('Weight and T')
a2.semilogx(w, RS); a2.axhline(1, color='r', ls='--')
a2.set_xlabel('rad/s'); a2.set_title(r'$|W(j\omega)T(j\omega)|$  (RS iff $<1$)')
plt.tight_layout()
```

!!! tip "Things to try"
    - Raise the gain of $W$ (e.g. change `0.5` to `1.5`) until the RS test fails — the peak of $|WT|$ will exceed 1.
    - Increase the controller gain `3.0` and observe how $T$ grows near the bandwidth, pulling $\norm{WT}_\infty$ upward.
    - Change the weight to have a lower crossover frequency to see how early uncertainty growth constrains achievable bandwidth.

---

## Appendix: SVD vs eigendecomposition

```{.python .pyrun .collapsed title="SVD vs eigendecomposition, and MIMO directionality"}
import numpy as np

# --- SVD vs eigendecomposition on a NON-normal matrix -----------------
M = np.array([[2.0, 3.0], [0.0, 2.0]])
U, sv, Vt = np.linalg.svd(M)
eigvals = np.linalg.eigvals(M)
print("singular values :", np.round(sv, 3))          # gains: 4.0, 1.0
print("eigenvalues     :", np.round(eigvals, 3))      # 2.0, 2.0  (differ from sv!)
print("condition number:", round(sv[0] / sv[-1], 3))

# --- Directionality of a 2x2 MIMO transfer matrix at one frequency ----
s = 1j * 1.0
Gmimo = np.array([[1.0 / (s + 1), 5.0 / (s + 2)],
                  [0.2 / (s + 1), 1.0 / (s + 3)]])
U, sv, Vh = np.linalg.svd(Gmimo)
print("\nMIMO gains at w=1:  max sigma =", round(sv[0], 3), " min sigma =", round(sv[-1], 3))
print("high-gain input direction :", np.round(np.abs(Vh[0]), 3))
print("low-gain  input direction :", np.round(np.abs(Vh[-1]), 3))
```
