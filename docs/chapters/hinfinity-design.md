# H∞ Control Design (Mixed Sensitivity)

!!! abstract "Learning goals"

    === "Knowledge (remember & understand)"

        1. Write down the cost function for control design based on minimizing the H∞ norm of the mixed-sensitivity function.
        2. Explain the control-design procedure based on minimizing the H∞ norm of the linear fractional transformation (LFT) of a generalized plant and a stabilizing controller.

    === "Skills (apply the knowledge)"

        - Design a robust controller for a (possibly MIMO) LTI system by minimizing the H∞ norm of a mixed-sensitivity function.
        - Design a robust controller by minimizing the H∞ norm of an appropriate closed-loop system: (i) formulate the design as an optimization problem from given control requirements, and (ii) note that the numerical solution is handled by a software tool — show awareness of at least one (python-control `hinfsyn`/`mixsyn`, MATLAB `hinfsyn`/`mixsyn`, Julia RobustAndOptimalControl).

---

## 1. Sensitivity Functions Recap

Consider a standard feedback loop with plant $G$ and controller $K$, giving loop transfer matrix $L = KG$. Three fundamental closed-loop transfer functions govern the behaviour of the system:

**Sensitivity function**

$$S = (I + L)^{-1}$$

$S$ maps reference and disturbance signals to the tracking error. A small $\norm{S}_\infty$ at low frequencies means good tracking and disturbance rejection. The peak $M_S = \norm{S}_\infty$ is a classical stability-robustness indicator.

**Complementary sensitivity function**

$$T = L(I + L)^{-1}$$

$T$ maps the reference to the plant output. It determines how measurement noise is transmitted to the output and characterises robustness to multiplicative plant uncertainty. A small $\norm{T}_\infty$ at high frequencies suppresses noise amplification and guards against unmodelled dynamics.

**Control sensitivity**

$$KS = K(I + GK)^{-1}$$

$KS$ maps disturbances and references to the actuator signal. Bounding $\norm{KS}_\infty$ prevents actuator saturation and limits the controller gain at frequencies where the plant model is unreliable.

These three functions satisfy the algebraic identity

$$S + T = I,$$

which means that $S$ and $T$ cannot both be made small at the same frequencies — there is an inherent trade-off between performance and robustness.

!!! note "Bode's integral constraint"
    For open-loop stable plants, $\int_0^\infty \ln|S(j\omega)|\,d\omega = 0$ (Bode's waterbed). Pushing $|S|$ below 1 in one frequency band necessarily causes it to exceed 1 elsewhere, emphasising the need for a systematic weight-based formulation.

---

## 2. Mixed-Sensitivity Cost Function

The mixed-sensitivity $H_\infty$ problem encodes the conflicting requirements on $S$, $KS$, and $T$ into a single norm minimisation. Given stable frequency-weighting filters $W_1$, $W_2$, $W_3$, the design objective is

$$\boxed{\min_{K\ \text{stab.}}\ \left\Vert \begin{matrix} W_1 S \\ W_2 KS \\ W_3 T \end{matrix} \right\Vert_\infty}$$

where the norm is the $H_\infty$ norm $\norm{\cdot}_\infty$, i.e. the peak over frequency of the largest singular value.

### Role of each weight

| Weight | Shaped function | Design intent |
|--------|----------------|---------------|
| $W_1(s)$ | $W_1 S$ | **Performance.** Choose $\lvert W_1(j\omega)\rvert$ large at low frequencies; the optimisation is then forced to make $\lvert S(j\omega)\rvert$ small there, ensuring tracking bandwidth and disturbance rejection. |
| $W_2(s)$ | $W_2 KS$ | **Actuator effort.** Penalises large control signals; prevents saturation and limits high-frequency gain of the controller. |
| $W_3(s)$ | $W_3 T$ | **Robustness / noise.** Choose $\lvert W_3(j\omega)\rvert$ large at high frequencies; this forces $\lvert T(j\omega)\rvert$ small there, providing robustness to multiplicative uncertainty and sensor-noise rejection. |

**Interpretation of the achieved cost.** If the minimiser attains $\gamma^\star < 1$, then simultaneously:

$$|W_1(j\omega)| \cdot \bar{\sigma}(S(j\omega)) < 1, \quad |W_2(j\omega)| \cdot \bar{\sigma}(KS(j\omega)) < 1, \quad |W_3(j\omega)| \cdot \bar{\sigma}(T(j\omega)) < 1, \quad \forall\omega,$$

meaning all weighted frequency-domain specifications are met at once. Weights are typically inverse-shaped: $1/|W_i|$ forms the performance/robustness *bound* in the Bode plot that $|S|$, $|KS|$, $|T|$ must not exceed.

!!! info "Common reduced variants"
    - **S/KS problem** (set $W_3 = 0$): useful when robustness to multiplicative uncertainty is enforced indirectly via $W_2$.
    - **S/T problem** (set $W_2 = 0$): favoured when actuator constraints are mild; directly shapes both ends of the singular-value curve.
    - The full **S/KS/T** formulation is the most general and widely recommended starting point.

!!! tip "Weight selection heuristic"
    A common choice is $W_1(s) = \frac{s/M + \omega_B}{s + \omega_B \varepsilon}$ (rolls off above the desired bandwidth $\omega_B$, enforces steady-state error via small $\varepsilon$, and limits peak via $M$) and $W_3(s) = \frac{s + \omega_{BT}/M_T}{\varepsilon_T s + \omega_{BT}}$ (rolls up above the robustness crossover $\omega_{BT}$).

---

## 3. Generalized-Plant / LFT Formulation

The mixed-sensitivity problem — and all standard $H_\infty$ synthesis problems — can be cast in a unified framework using the **generalized plant** $P$ and a **lower linear fractional transformation (LFT)**.

### Signal partitioning

Collect all external signals into two vectors:

- **Exogenous inputs** $w$: references, disturbances, measurement noise.
- **Performance outputs** $z$: weighted error signals ($W_1 e$, $W_2 u$, $W_3 y$, etc.).
- **Control input** $u$: the signal generated by $K$.
- **Measurement** $y$: the signal available to $K$.

### Generalized plant diagram

```mermaid
flowchart LR
    w(["w\n(exogenous)"])
    z(["z\n(performance)"])
    u(["u\n(control)"])
    y(["y\n(measurement)"])

    P["Generalized plant P\n(includes G and weights W₁ W₂ W₃)"]
    K["Controller K"]

    w --> P
    u --> P
    P --> z
    P --> y
    y --> K
    K --> u
```

### Lower LFT

Partition $P$ conformably with $(w, u)$ and $(z, y)$:

$$P = \begin{pmatrix} P_{11} & P_{12} \\ P_{21} & P_{22} \end{pmatrix}$$

Closing the loop with $u = Ky$ gives the **lower LFT**:

$$F_l(P, K) = P_{11} + P_{12}\,K\,(I - P_{22}\,K)^{-1}\,P_{21}.$$

For the mixed-sensitivity problem this equals the weighted sensitivity stack $\bigl[W_1 S;\, W_2 KS;\, W_3 T\bigr]$. The $H_\infty$ synthesis problem is therefore:

$$\min_{K\ \text{stab.}} \norm{F_l(P, K)}_\infty.$$

### The $\gamma$-iteration (sub-optimal $H_\infty$)

Rather than solving the exact minimisation directly, practical algorithms solve the **sub-optimal problem**: given $\gamma > 0$, find a stabilising $K$ such that

$$\norm{F_l(P, K)}_\infty < \gamma,$$

and bisect on $\gamma$ until $\gamma \to \gamma^\star + \varepsilon$. Each feasibility check reduces (under standard assumptions A1–A4: $(A, B_2)$ stabilisable, $(C_2, A)$ detectable, rank conditions on $D_{12}$, $D_{21}$) to solving **two coupled algebraic Riccati equations** (AREs) and checking that their solutions $X_\infty \geq 0$, $Y_\infty \geq 0$ satisfy the spectral radius condition $\rho(X_\infty Y_\infty) < \gamma^2$. Equivalent **LMI** formulations exist and are preferred for numerical reliability.

!!! note "Software implementations"
    | Tool | Function |
    |------|----------|
    | Python `control` | `control.hinfsyn(P, nmeas, ncon)`, `control.mixsyn(G, W1, W2, W3)` |
    | MATLAB Robust Control Toolbox | `hinfsyn(P, nmeas, ncon)`, `mixsyn(G, W1, W2, W3)` |
    | Julia RobustAndOptimalControl.jl | `hinfsynthesize(P)`, `mixsyn(G, W1, W2, W3)` |

    All return the optimal controller $K$ and the achieved $\gamma^\star$.

!!! warning "Standard assumptions"
    The ARE-based solution requires that $D_{12}$ has full column rank and $D_{21}$ has full row rank (no direct feed-through from $u$ to $z$ or from $w$ to $y$ without penalty). In practice a small regularisation $D_{12} = \varepsilon I$ is added when needed.

---

## 4. Design Recipe

Translating engineering requirements into a working $H_\infty$ controller follows a structured procedure:

**Step 1 — Translate requirements into weights.**

| Requirement | Weight affected | Typical shape |
|-------------|----------------|---------------|
| Steady-state tracking error $< \delta$ | $W_1$ | Integrator or large DC gain |
| Closed-loop bandwidth $\omega_B$ | $W_1$ | Roll-off above $\omega_B$ |
| Gain/phase margin / robustness | $W_3$ | High-pass, rolls up above $\omega_B$ |
| Actuator saturation limit | $W_2$ | Flat or high-pass |

**Step 2 — Assemble the generalized plant.**  
Form $P$ by augmenting $G$ with the weight filters $W_1$, $W_2$, $W_3$ according to the LFT block diagram. Most toolboxes provide a helper (e.g. `augw` in MATLAB or `control.augw` in python-control) that assembles $P$ automatically from $G$ and the three weights.

**Step 3 — Call the H∞ solver.**  
```python
# python-control example (illustrative)
import control
K, CL, gamma, rcond = control.hinfsyn(P, nmeas=1, ncon=1)
print(f"Achieved gamma = {gamma:.4f}")
```

**Step 4 — Verify the design.**  
Plot $|S|$, $|T|$, $|KS|$ alongside $1/|W_1|$, $1/|W_3|$, $1/|W_2|$. The curves must lie below their respective bounds at all frequencies. Also check:

- Closed-loop poles are in the left half-plane.
- Time-domain step response meets rise-time and overshoot specs.
- Robustness margins ($M_S = \norm{S}_\infty$, $M_T = \norm{T}_\infty$) are acceptable.

**Step 5 — Iterate.**  
If specs are not met or $\gamma \gg 1$, relax conflicting weights or revise the plant model. If $\gamma \ll 1$, tighten weights to extract more performance.

!!! question "How do I choose $\gamma$?"
    Start with $\gamma = 1$ as the target. If infeasible, the weights are too tight — relax them. If $\gamma^\star \ll 1$, there is performance headroom; tighten $W_1$ or $W_3$ to exploit it.

---

## 5. Example: Evaluating a Mixed-Sensitivity Design

The cell below *evaluates* a hand-designed loop $L = K_c G$ against the weight bounds — the actual norm minimisation over all stabilising controllers is what `hinfsyn`/`mixsyn` does in a real tool.

```{.python .pyrun title="Evaluating a mixed-sensitivity design against its weight bounds"}
import numpy as np
import matplotlib.pyplot as plt

w = np.logspace(-2, 3, 800); s = 1j * w

G  = 1.0 / ((s + 1) * (s + 3))                 # plant
Kc = 20.0 * (s + 1) / (s * (s / 50 + 1))       # PI + roll-off controller
L  = Kc * G
S  = 1.0 / (1.0 + L)
T  = L / (1.0 + L)
KS = Kc * S

# Mixed-sensitivity weights
W1 = (s / 100 + 1) / (s + 0.01)                # performance: penalize S at low freq
W3 = (s + 0.1) / (100 * (s / 100 + 1))         # robustness: penalize T at high freq

stack = np.sqrt(np.abs(W1 * S)**2 + np.abs(W3 * T)**2)   # ||[W1 S; W3 T]||inf (SISO)
print("mixed-sensitivity cost  ||N||inf =", round(stack.max(), 3),
      "->", "specs met" if stack.max() < 1 else "specs NOT met (peak > 1)")

fig, (a1, a2) = plt.subplots(1, 2, figsize=(10, 3.8))
a1.loglog(w, np.abs(S), label='|S|'); a1.loglog(w, np.abs(T), label='|T|')
a1.loglog(w, 1 / np.abs(W1), 'k--', lw=0.8, label=r'$1/|W_1|$ (S bound)')
a1.loglog(w, 1 / np.abs(W3), 'r--', lw=0.8, label=r'$1/|W_3|$ (T bound)')
a1.set_ylim(1e-3, 1e1); a1.set_xlabel('rad/s'); a1.legend(fontsize=7); a1.set_title('Shaped S and T vs weight bounds')
a2.semilogx(w, stack); a2.axhline(1, color='gray', ls=':')
a2.set_xlabel('rad/s'); a2.set_title(r'$\sqrt{|W_1S|^2+|W_3T|^2}$')
plt.tight_layout()
```

!!! tip "Things to try"
    Tighten $W_1$ by increasing its DC gain (e.g. change `s + 0.01` to `s + 0.001` in the denominator, demanding tighter low-frequency tracking) and watch the peak of $\sqrt{|W_1 S|^2 + |W_3 T|^2}$ rise — eventually exceeding 1 and signalling that the hand-tuned controller can no longer satisfy the specs, which is precisely when `hinfsyn` / `mixsyn` must be called to find the optimal $K$.

---

## 6. Summary

| Concept | Key formula / fact |
|---------|-------------------|
| Sensitivity | $S = (I+L)^{-1}$; small at low $\omega$ → good tracking |
| Complementary sensitivity | $T = L(I+L)^{-1}$; $S+T=I$; small at high $\omega$ → robust |
| Mixed-sensitivity cost | $\min_K \norm{[W_1 S;\ W_2 KS;\ W_3 T]}_\infty$ |
| Generalized plant | Absorbs $G$ and weights; closed-loop = $F_l(P,K)$ |
| $\gamma$-iteration | Bisect on $\gamma$; each step solves two AREs or one LMI |
| Achieved $\gamma^\star < 1$ | All weighted specs met simultaneously at all frequencies |
| Software | `control.hinfsyn` / `control.mixsyn` (Python), `hinfsyn` / `mixsyn` (MATLAB), `hinfsynthesize` (Julia) |

!!! success "Key takeaway"
    The H∞ mixed-sensitivity framework converts a set of frequency-domain engineering requirements into a single convex (or quasi-convex after $\gamma$-fixing) optimisation problem solved by reliable numerical software. The designer's task is to choose weights that accurately encode the specifications; the solver guarantees the optimal controller.

!!! quote "Zames (1981)"
    *"The design of a feedback system amounts to finding a stable closed-loop map in a specified set — the H∞ framework makes this precise."*
