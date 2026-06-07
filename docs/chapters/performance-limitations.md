# Fundamental Limitations on Achievable Performance

!!! abstract "Learning goals"

    === "Knowledge (remember & understand)"

        1. How the peak in the sensitivity $S$ and complementary sensitivity $T$ relate to gain and phase margins.
        2. The concept of bandwidth — and whether to define it via $S$ or $T$.
        3. The two "waterbed effect" integral formulas (essence, not exact memorization).
        4. SISO interpolation conditions for internal stability: for a RHP plant zero $z$, $S(z)=1$ (and $T(z)=0$); for a RHP plant pole $p$, $T(p)=1$ (and $S(p)=0$).
        5. Lower bound on the peak of the weighted sensitivity in the presence of RHP poles/zeros.
        6. How a time delay limits the achievable bandwidth.
        7. How disturbances affect the achievable bandwidth.
        8. What conditions actuator saturation imposes on the transfer functions — i.e. under which conditions actuators are guaranteed not to saturate.
        9. The concept of directionality in MIMO systems.
        10. The condition number of a transfer-function matrix — how to compute it (perhaps approximately).
        11. How input multiplicative uncertainty affects achievable closed-loop behavior.

    === "Skills (apply the knowledge)"

        - Analyze a provided linear model to learn limitations on achievable performance (bandwidth, resonant peak, steady-state regulation error, etc.).

---

## 1. The Standard Feedback Loop

The starting point for all performance-limitation results is the standard one-degree-of-freedom feedback loop.

```mermaid
flowchart LR
    r(["r"]) --> e_sum(["&Sigma;"])
    e_sum -->|"e"| K["K(s)"]
    K -->|"u"| G["G(s)"]
    G -->|"y"| fb(["&Sigma;"])
    fb --> e_sum
    fb --> y_out(["y"])
    G -->|"S,T"| label[""]
    style label fill:none,stroke:none
```

More precisely, with the standard loop $r \to e \to u \to y$, the two fundamental closed-loop transfer functions are

$$
S(s) = \frac{1}{1 + L(s)}, \qquad T(s) = \frac{L(s)}{1 + L(s)}, \qquad L = GK,
$$

where $S$ is the **sensitivity function** (maps $r \to e$ and disturbances to outputs) and $T$ is the **complementary sensitivity function** (maps $r \to y$). They satisfy $S + T = 1$ at every frequency, which is the root of every trade-off studied in this chapter.

---

## 2. Sensitivity Peaks and Stability Margins

### 2.1 Peak values

Define the $H_\infty$ norms of the two closed-loop functions:

$$
M_S = \norm{S}_\infty = \max_\omega |S(j\omega)|, \qquad M_T = \norm{T}_\infty = \max_\omega |T(j\omega)|.
$$

These peaks are direct, quantitative indicators of robustness.

### 2.2 Margins implied by peaks

$$\boxed{
\text{GM} \;\ge\; \frac{M_S}{M_S - 1}, \qquad
\text{PM} \;\ge\; 2\arcsin\!\frac{1}{2M_S} \;\ge\; \frac{1}{M_S} \;\text{(rad)}
}$$

Analogously, $M_T$ implies $\text{PM} \ge 2\arcsin\!\dfrac{1}{2M_T}$.

!!! note "Interpretation"
    Large peaks $\Rightarrow$ small margins $\Rightarrow$ fragile loop. The bound is tight: a system touching the disk of radius $1/M_S$ centred at $-1$ in the Nyquist plane achieves equality.

### 2.3 Typical design targets

| Quantity | Recommended upper bound | Rough dB equivalent |
|---|---|---|
| $M_S$ | $\lesssim 2$ | $\approx 6$ dB |
| $M_T$ | $\lesssim 1.25$ | $\approx 2$ dB |

Keeping $M_S \lesssim 2$ ensures GM $\ge 2$ and PM $\ge 29°$; this is a widely used rule of thumb.

---

## 3. Bandwidth

### 3.1 Definition via $S$ (preferred)

The **closed-loop bandwidth** $\omega_B$ is the lowest frequency at which $|S(j\omega)|$ first crosses $1/\sqrt{2}$ ($-3$ dB) from below:

$$\boxed{\omega_B = \min\bigl\{\omega : |S(j\omega)| \ge 1/\sqrt{2}\bigr\}.}$$

This definition is preferred because $S$ governs tracking and disturbance rejection — the primary performance objectives.

### 3.2 Definition via $T$

An alternative is $\omega_{BT}$, the highest frequency at which $|T(j\omega)|$ first drops to $1/\sqrt{2}$ from above. This can be misleading for non-minimum-phase or poorly damped systems.

### 3.3 Ordering with crossover frequency

The three characteristic frequencies satisfy

$$
\omega_B \;\le\; \omega_c \;\le\; \omega_{BT},
$$

where $\omega_c$ is the gain-crossover frequency of $L$. The inequalities become equalities only for a flat loop-gain profile.

!!! tip "Rule of thumb"
    If $M_S \approx 1.6$–$2$, then $\omega_B \approx 0.5\,\omega_c$ to $0.8\,\omega_c$ is typical. Designing for a target bandwidth is equivalent to specifying where the loop gain crosses unity — subject to all the constraints below.

---

## 4. The Waterbed Effect — Bode's Integral Formulas

The identity $S + T = 1$ and the analytic constraints of causality/stability force a conservation law on $|S(j\omega)|$: you cannot push it down everywhere simultaneously.

### 4.1 Bode sensitivity integral (stable open-loop)

For a loop with open-loop-stable $L$ and relative degree $\ge 2$:

$$\boxed{\int_0^\infty \ln|S(j\omega)|\,d\omega \;=\; \pi \sum_k \operatorname{Re}(p_k),}$$

where $\{p_k\}$ are any **unstable open-loop poles** (RHP poles of $L$). For a stable loop the right-hand side is zero; for an unstable loop it is strictly positive.

**Essence:** the "area" of $\ln|S|$ across frequency is fixed. Pushing $|S|$ below 1 (dB $< 0$) in a band of high-performance frequencies forces $|S| > 1$ (a peak) at other frequencies. Unstable poles make the forced peak even larger.

### 4.2 Freudenberg–Looze formula (RHP zeros)

For a RHP zero $z > 0$ of the plant, any stabilizing controller must satisfy

$$\boxed{\int_0^\infty \ln|S(j\omega)|\,\frac{2z}{z^2+\omega^2}\,d\omega \;=\; \pi \ln\!\left|B_p^{-1}(z)\right|,}$$

where $B_p$ is the Blaschke product formed from the unstable plant poles $\{p_k\}$.

**Essence:** the Poisson weight $2z/(z^2+\omega^2)$ concentrates near $\omega \approx z$, so a RHP zero forces a sensitivity peak in the vicinity of $z$. A nearby RHP pole amplifies the obligatory peak further via the Blaschke factor.

!!! warning "Waterbed is unavoidable"
    No clever controller can escape the waterbed: it is a consequence of analyticity (the Poisson integral formula), not a limitation of any particular design method.

---

## 5. Interpolation Conditions for Internal Stability

Any internally stabilizing controller must respect the following pointwise constraints on $S$ and $T$:

| Plant feature | Constraint on $S$ | Constraint on $T$ |
|---|---|---|
| RHP zero $z$ of $G$ | $S(z) = 1$ | $T(z) = 0$ |
| RHP pole $p$ of $G$ | $S(p) = 0$ | $T(p) = 1$ |

$$\boxed{S(z) = 1 \text{ (RHP zero)}, \qquad T(p) = 1 \text{ (RHP pole)}.}$$

!!! note "Why these conditions hold"
    For internal stability the controller must cancel any unstable pole of $G$ in the closed loop, but it must **not** cancel $G$'s RHP zeros or poles by pole-zero cancellation in $L$ (hidden instabilities). The interpolation conditions are the precise algebraic consequence of this requirement.

These constraints, combined with the waterbed integrals, are the mathematical source of all subsequent lower bounds.

---

## 6. Lower Bounds on Sensitivity Peaks

### 6.1 Simultaneous RHP pole and zero

If the plant has a RHP zero $z$ and a RHP pole $p$ (with $z \ne p$), then **every** stabilizing controller satisfies

$$\boxed{\norm{S}_\infty \;\ge\; \frac{|z+\bar{p}|}{|z-p|}, \qquad \norm{T}_\infty \;\ge\; \frac{|z+\bar{p}|}{|z-p|}.}$$

When $z$ and $p$ are both real and positive this simplifies to $(z+p)/|z-p|$.

!!! warning "Close RHP pole–zero pairs are catastrophic"
    As $z \to p$ the bound $\to \infty$: a plant with nearly coincident RHP pole and zero cannot be controlled without a very large unavoidable closed-loop peak, regardless of controller sophistication.

### 6.2 Weighted sensitivity

With a performance weight $W_p(s)$, the constraint $S(z) = 1$ at a RHP zero immediately gives

$$
\norm{W_p S}_\infty \;\ge\; |W_p(z)|.
$$

If $W_p$ is large at the RHP zero frequency, the weighted performance objective is fundamentally limited. The Blaschke factor for RHP poles makes the bound tighter still.

---

## 7. Time Delay and Bandwidth

A pure time delay $e^{-\theta s}$ in the loop acts like an **all-pass** with phase $-\theta\omega$. At crossover $\omega_c$ it contributes phase $-\theta\omega_c$ radians of additional lag, so:

- Phase margin consumed by delay: $\theta\omega_c$ (rad).
- To maintain adequate PM the crossover must satisfy $\omega_c \lesssim \text{PM}_{\text{budget}}/\theta$.
- A pure delay is also equivalent (for small $\theta$) to a cluster of RHP zeros near $1/\theta$; the Freudenberg–Looze formula then implies a forced sensitivity peak near $1/\theta$.

$$\boxed{\omega_B \;\lesssim\; \frac{1}{\theta}.}$$

!!! info "Practical impact"
    A 100 ms time delay (e.g. a network or sensor delay) hard-limits the achievable bandwidth to roughly 10 rad/s — independent of how powerful the controller is.

---

## 8. Disturbances and Bandwidth

Disturbance rejection at frequency $\omega_d$ requires $|S(j\omega_d)|$ to be small, which (since $S = 1/(1+L)$) demands $|L(j\omega_d)| \gg 1$.

$$\boxed{\text{Reject disturbances up to } \omega_d \;\Longrightarrow\; \omega_B \;\gtrsim\; \omega_d.}$$

Disturbances set a **lower bound** on bandwidth, just as stability margins, RHP zeros, and delays set upper bounds. When both constraints are active simultaneously, the feasible bandwidth window can be narrow or even empty.

!!! note "Combined constraint"
    If disturbances require $\omega_B > \omega_d$ and a RHP zero requires $\omega_B < z$, feasibility demands $\omega_d < z$. A plant whose dominant disturbance frequency exceeds its first RHP zero frequency is fundamentally difficult to control.

---

## 9. Actuator Saturation

Saturation is a nonlinear constraint, but its linear-regime implication is straightforward. The input to the plant is

$$
u = K S\, r - K S G_d\, d \quad \text{(schematically)},
$$

where $G_d$ is the disturbance-to-output path. To guarantee $|u(t)| \le u_{\max}$ for expected reference and disturbance signals:

$$\boxed{\norm{KS}_\infty \cdot \norm{r}_\infty \;\le\; u_{\max}, \qquad \norm{KSG_d}_\infty \cdot \norm{d}_\infty \;\le\; u_{\max}.}$$

!!! info "Plant gain and saturation"
    If $|G(j\omega)|$ is small at a frequency where performance demands large $|L(j\omega)| = |G(j\omega)K(j\omega)|$, then $|K(j\omega)|$ — and hence $|u|$ — must be large, risking saturation. In other words, a plant with low gain at the required control bandwidth forces high controller gain, which saturates the actuator. This caps the achievable bandwidth to the region where $|G|$ is not too small.

!!! warning "Saturation invalidates linear analysis"
    Once saturation occurs the loop is nonlinear; the linear bounds above are necessary conditions only. Anti-windup and input-constrained optimization (e.g. MPC) are needed for a rigorous treatment.

---

## 10. MIMO Directionality

### 10.1 Singular value decomposition and gain directions

For a MIMO plant $G(j\omega) \in \mathbb{C}^{p \times m}$ the gain depends on the direction of the input vector. The SVD

$$
G = U \Sigma V^*
$$

reveals two extreme gains at each frequency:

- $\bar\sigma(G)$: **maximum singular value** — gain in the "easy" (high-gain) input direction.
- $\underline\sigma(G)$: **minimum singular value** — gain in the "hard" (low-gain) input direction.

Unlike SISO, a single scalar gain is insufficient to characterize a MIMO loop.

### 10.2 Condition number

$$\boxed{\gamma(G) = \frac{\bar\sigma(G)}{\underline\sigma(G)} \;\ge\; 1.}$$

- $\gamma = 1$: perfectly isotropic plant, equally easy to control in all directions.
- $\gamma \gg 1$: **ill-conditioned** plant; strongly directional; some input directions are very ineffective.

**Computing $\gamma$:** evaluate the SVD of $G(j\omega)$ numerically at each frequency. A cheaper approximation uses the **Relative Gain Array** (RGA):

$$
\Lambda(G) = G \odot (G^{-1})^\transpose,
$$

whose element magnitudes correlate with ill-conditioning. The **minimized condition number** $\gamma^*$, optimized over diagonal input/output scalings, is a more robust-to-scaling indicator and should be used when input/output units differ.

### 10.3 Design implications of directionality

- The closed-loop bandwidth may differ substantially between input/output directions.
- High-gain directions may be well controlled while low-gain directions are sluggish or unstable.
- MIMO RHP zeros and poles carry a **direction** in addition to a location, further constraining achievable performance.

---

## 11. Input Multiplicative Uncertainty and Condition Number

Model uncertainty at the plant input takes the form $G_\Delta = G(I + \Delta_I)$, $\norm{\Delta_I}_\infty \le \bar\delta_I(\omega)$. Robust stability requires

$$\boxed{\norm{W_I T_I}_\infty \;\le\; 1,}$$

where $T_I = G K (I + GK)^{-1}$ is the input complementary sensitivity and $W_I$ weights the uncertainty level.

!!! warning "Ill-conditioned plants amplify input uncertainty"
    For a plant with large condition number $\gamma$, an input perturbation $\Delta_I$ of size $\epsilon$ can rotate the effective loop gain by an amount proportional to $\gamma \epsilon$. This forces $\norm{W_I T_I}_\infty$ to be large even for modest uncertainty levels, severely restricting the achievable bandwidth and robust performance. The combination of **high condition number + input uncertainty** is one of the most challenging MIMO control scenarios.

!!! tip "Design remedy"
    Pre-conditioning (input/output decoupling, singular-value-based loop shaping, or LQG/LTR with appropriate noise models) can reduce the effective condition number seen by the controller, relaxing the robust-performance constraint.

---

## 12. Summary Table

| Limitation source | Effect on achievable performance | Key formula / indicator |
|---|---|---|
| Peak $M_S = \norm{S}_\infty$ | Limits minimum gain/phase margins | GM $\ge M_S/(M_S{-}1)$, PM $\ge 2\arcsin(1/2M_S)$ |
| Peak $M_T = \norm{T}_\infty$ | Limits phase margin via $T$ | PM $\ge 2\arcsin(1/2M_T)$ |
| Bandwidth definition | $\omega_B \le \omega_c \le \omega_{BT}$ | Prefer $S$-based $\omega_B$ |
| Waterbed (stable loop) | Area of $\ln|S|$ conserved | $\int_0^\infty \ln|S|\,d\omega = \pi\sum\operatorname{Re}(p_k)$ |
| RHP zero $z$ | $S(z)=1$, caps bandwidth, forces peak near $z$ | FL integral; $\omega_B \lesssim z$ |
| RHP pole $p$ | $T(p)=1$, forces high gain at $p$, raises peak | Bode integral $\propto \operatorname{Re}(p)$ |
| RHP pole + zero | Unavoidable peak $\ge (z+p)/|z-p|$ | $\norm{S}_\infty \ge (z+p)/|z-p|$ |
| Time delay $\theta$ | Hard upper bound on bandwidth | $\omega_B \lesssim 1/\theta$ |
| Disturbances at $\omega_d$ | Lower bound on bandwidth | $\omega_B \gtrsim \omega_d$ |
| Actuator saturation | Caps controller gain, hence bandwidth | $\norm{KS}_\infty \cdot \norm{r}_\infty \le u_{\max}$ |
| MIMO directionality | Direction-dependent bandwidth/performance | $\gamma(G) = \bar\sigma/\underline\sigma$ |
| Input multiplicative uncertainty | Restricts robust performance for large $\gamma$ | $\norm{W_I T_I}_\infty < 1$ |

---

## 13. Worked Computations

The cell below computes the sensitivity and complementary sensitivity for a non-minimum-phase plant, verifies the interpolation condition $S(z)=1$, prints the peaks, and identifies the bandwidth capped below the RHP zero.

```{.python .pyrun title="Limits from a RHP zero: S(z)=1, sensitivity peak, capped bandwidth"}
import numpy as np
import matplotlib.pyplot as plt

w = np.logspace(-2, 2, 4000); s = 1j * w

# Plant with a RHP zero z=2 (non-minimum phase), stabilized by a gain
z = 2.0
G  = (-s + z) / ((s + 1) * (s + 0.5))
Kc = 0.6
L  = Kc * G
S  = 1.0 / (1.0 + L)
T  = L / (1.0 + L)

# Interpolation condition: S(z) = 1 at the RHP zero
Sz = 1.0 / (1.0 + Kc * ((-z + z) / ((z + 1) * (z + 0.5))))
print("interpolation:  S(z) =", round(abs(Sz), 3), " (must equal 1 at a RHP zero)")
print("peaks:  ||S||inf =", round(np.abs(S).max(), 3), "  ||T||inf =", round(np.abs(T).max(), 3))

# bandwidth: first frequency where |S| crosses 1/sqrt(2) from below
idx = np.where(np.abs(S) >= 1/np.sqrt(2))[0][0]
print("bandwidth omega_B (|S|=0.707) ~", round(w[idx], 3), "rad/s  (capped below the RHP zero z=2)")

fig, (a1, a2) = plt.subplots(1, 2, figsize=(10, 3.8))
a1.loglog(w, np.abs(S), label='|S|'); a1.loglog(w, np.abs(T), label='|T|')
a1.axhline(1/np.sqrt(2), color='gray', ls=':'); a1.set_xlabel('rad/s'); a1.legend(); a1.set_title('Sensitivity peaks')
a2.semilogx(w, np.abs(S)); a2.axvline(z, color='r', ls='--', label=f'RHP zero z={z}')
a2.set_xlabel('rad/s'); a2.set_title('|S|: bandwidth capped below z'); a2.legend()
plt.tight_layout()
```

!!! tip "Things to try"
    Move the RHP zero `z` closer to the desired bandwidth (e.g. set `z = 0.5`) and observe how the sensitivity peak $\norm{S}_\infty$ grows and the achievable $\omega_B$ is forced even lower — a direct demonstration of the Freudenberg–Looze bound.

---

The collapsed cell below numerically verifies Bode's sensitivity integral for both a stable and an unstable open-loop system.

```{.python .pyrun .collapsed title="Waterbed effect: the area of ln|S| is conserved"}
import numpy as np
import matplotlib.pyplot as plt

# Dense linear grid for the Bode sensitivity integral
w = np.linspace(1e-4, 2000, 200000); s = 1j * w
def bode_integral(S):
    y = np.log(np.abs(S)); return float(np.sum(0.5 * (y[1:] + y[:-1]) * np.diff(w)))

# (1) open-loop STABLE, minimum-phase, roll-off -> integral ~ 0
S1 = 1 / (1 + 8 * (s + 1) / (s / 200 + 1)**2 / ((s + 1) * (s + 3)))
# (2) one unstable pole p = 1, stabilized -> integral = pi * Re(p)
p = 1.0
S2 = 1 / (1 + 12 * (s + 2) / (s / 300 + 1)**2 / ((s - p) * (s + 3)))
print("stable   loop : integral ln|S| dw =", round(bode_integral(S1), 3), " (Bode formula: 0)")
print("unstable pole : integral ln|S| dw =", round(bode_integral(S2), 3),
      " (Bode formula: pi*Re(p) =", round(np.pi * p, 3), ")")

wl = np.logspace(-2, 2, 800); sl = 1j * wl
S1p = 1 / (1 + 8 * (sl + 1) / (sl / 200 + 1)**2 / ((sl + 1) * (sl + 3)))
S2p = 1 / (1 + 12 * (sl + 2) / (sl / 300 + 1)**2 / ((sl - p) * (sl + 3)))
plt.figure(figsize=(8, 4))
plt.semilogx(wl, 20 * np.log10(np.abs(S1p)), label='stable loop')
plt.semilogx(wl, 20 * np.log10(np.abs(S2p)), label=f'unstable pole p={p:g}')
plt.axhline(0, color='gray', ls=':'); plt.xlabel('rad/s'); plt.ylabel('|S| [dB]')
plt.title('Waterbed: positive log-sensitivity area must be balanced')
plt.legend(); plt.tight_layout()
```
