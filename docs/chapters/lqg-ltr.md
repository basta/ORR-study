# Stochastic LQR, LQG & Loop Transfer Recovery

!!! abstract "Learning goals"

    === "Knowledge (remember & understand)"

        1. Explain the changes to the LQR framework when the system has random
           disturbances and a random initial state (stochastic LQR). **Headline
           answer: none** — the same optimal state-feedback gain formulas as the
           deterministic case apply (certainty equivalence).
        2. State the guaranteed stability margins (gain margin and phase margin)
           for the LQR state-feedback regulator.
        3. Discuss extending LQR when not all states are measured — the **LQG
           controller** = LQR state feedback + Kalman filter.
        4. Discuss the guaranteed stability margins for an LQG controller.
           (John Doyle's famously short 1978 abstract gives the answer.)
        5. Explain **Loop Transfer Recovery (LTR)** as a heuristic to restore
           the robustness of an LQG controller.
        6. Reformulate LQR and LQG within the **generalized-plant +
           feedback-controller** configuration.
        7. Define the **H2 system norm** and explain how its minimization
           relates to LQR/LQG-optimal control.

    === "Skills (apply the knowledge)"

        - Design an **LQG/LTR** regulator/controller: choose the cost weights
          $Q$, $R$; solve the regulator and estimator Riccati equations
          independently; combine into the LQG compensator; and, when robustness
          must be recovered, tune the LTR recovery parameter $q$.

---

## 1. Stochastic LQR and certainty equivalence

### 1.1 Problem formulation

Consider the **continuous-time** linear system with **process noise**:

$$
\dot{x} = Ax + Bu + w, \qquad x(0) = x_0,
$$

where $w(t)$ is zero-mean white Gaussian noise with covariance
$\mathbb{E}[w(t)w(\tau)\transpose] = W\,\delta(t-\tau)$, $W \succeq 0$,
and the initial state $x_0 \sim \mathcal{N}(\bar{x}_0, \Sigma_0)$ is random.
The infinite-horizon cost is the **expected** quadratic cost

$$
J = \mathbb{E}\!\left[\int_0^\infty \bigl(x\transpose Q x + u\transpose R u\bigr)\,dt\right],
\qquad Q \succeq 0,\; R \succ 0.
$$

### 1.2 Certainty-equivalence result

The stochastic problem admits a clean closed-form solution by the following
separation argument.  Substituting $u(t) = -Kx(t)$ and using Itô calculus, the
expected cost decomposes as

$$
J^* = \underbrace{\bar{x}_0\transpose P \bar{x}_0
      + \tr(P\,\Sigma_0)}_{\text{initial-state term}}
    + \underbrace{\tr\!\left(\int_0^\infty e^{(A-BK)t}W e^{(A-BK)\transpose t}\,dt\cdot P\right)}_{\text{noise term}},
$$

where $P \succ 0$ is the **unique stabilizing solution** of the
**continuous algebraic Riccati equation (CARE)**

$$
\boxed{A\transpose P + PA - PBR^{-1}B\transpose P + Q = 0,}
$$

and the optimal gain is **exactly** the deterministic LQR gain:

$$
\boxed{K = R^{-1}B\transpose P.}
$$

!!! note "Certainty equivalence / separation"
    The optimal state-feedback law $u = -Kx$ is **identical** to the
    deterministic LQR solution.  The process noise $w$ and the random initial
    condition $x_0$ only add **constants** to the optimal cost; they do **not**
    alter the gain formula $K = R^{-1}B\transpose P$.

    This is the continuous-time manifestation of **certainty equivalence**
    (also called the *stochastic separation principle* for full-state feedback).

---

## 2. Guaranteed stability margins of LQR

### 2.1 The Kalman return-difference inequality

Break the LQR loop at the plant input.  The loop transfer function is

$$
L(s) = K(sI - A)^{-1}B.
$$

A fundamental identity that follows directly from the CARE is the
**Kalman return-difference inequality**:

$$
\boxed{|1 + L(j\omega)| \geq 1 \qquad \forall\,\omega \in \mathbb{R}.}
$$

Geometrically, the Nyquist curve of $L(j\omega)$ never enters the **open
unit disk** centred at $-1$.

### 2.2 Consequences for robustness

| Margin | LQR guarantee |
|---|---|
| Gain margin (downward) | $\geq \tfrac{1}{2}$ (factor $0.5$ tolerated) |
| Gain margin (upward) | $\infty$ |
| Phase margin | $\geq 60°$ |
| Modulus margin | $\geq 1$ |

!!! success "Excellent robustness — but only for state feedback"
    These margins are **guaranteed for any** stabilizable/detectable $(A,B,Q,R)$
    pair and **any** number of inputs.  The only caveat: they hold **at the plant
    input** and require that all states be available for feedback.

---

## 3. LQG: LQR + Kalman filter

### 3.1 The measurement model and Kalman filter

When only the output

$$
y = Cx + v, \qquad \mathbb{E}[v(t)v(\tau)\transpose] = V\delta(t-\tau),\; V \succ 0,
$$

is measured, we replace the true state $x$ by the **minimum-variance estimate**
$\hat{x}$ from the **Kalman filter** (continuous-time):

$$
\dot{\hat{x}} = A\hat{x} + Bu + L(y - C\hat{x}),
$$

where the **Kalman gain** $L$ is obtained from the **dual CARE**

$$
A\Sigma + \Sigma A\transpose - \Sigma C\transpose V^{-1} C \Sigma + W = 0,
\qquad L = \Sigma C\transpose V^{-1}.
$$

Here $\Sigma \succ 0$ is the steady-state error covariance.

### 3.2 The LQG controller

Combining the LQR gain with the Kalman filter gives the **LQG controller**:

$$
\boxed{u = -K\hat{x}, \qquad \dot{\hat{x}} = (A - BK - LC)\hat{x} + Ly.}
$$

This is a proper, dynamic output-feedback compensator of order $n$.

### 3.3 Separation principle

!!! info "Separation principle for LQG"
    The closed-loop eigenvalues are the **union** of the regulator poles and
    the estimator poles:

    $$
    \lambda\bigl(A_{\mathrm{cl}}\bigr)
    = \lambda(A - BK) \;\cup\; \lambda(A - LC).
    $$

    Consequently, $K$ and $L$ may be designed **independently**: choose $K$ to
    place the regulator poles (solve the CARE with $Q$, $R$), then choose $L$ to
    place the estimator poles (solve the dual CARE with $W$, $V$).  The combined
    controller stabilizes the plant if and only if both $A-BK$ and $A-LC$ are
    Hurwitz.

### 3.4 LQG block-diagram structure

```mermaid
graph LR
    r["reference / disturbance w"] --> P["Plant\n ẋ = Ax + Bu + w\n y = Cx + v"]
    P -->|"y (measured)"| KF["Kalman Filter\n Gain L"]
    KF -->|"x̂ (estimate)"| LQR["LQR Gain K"]
    LQR -->|"u = −Kx̂"| P
    P -->|"z (performance)"| out["output z"]
    style KF fill:#d0e8ff,stroke:#336
    style LQR fill:#d0ffd8,stroke:#363
```

The **Kalman filter** (blue) solves the estimation problem; the **LQR gain**
(green) solves the regulation problem.  The separation principle guarantees that
combining them gives the globally optimal output-feedback controller.

---

## 4. LQG stability margins: there are none

!!! warning "Doyle (1978) — famously short abstract"
    John Doyle's 1978 IEEE CDC paper *"Guaranteed Margins for LQG Regulators"*
    contains an abstract that is essentially a single sentence:

    > **"There are none."**

    This is not a joke.  Even for a **scalar** plant, one can construct an LQG
    design that has **arbitrarily small gain margin** and **arbitrarily small
    phase margin**.

The reason is that the Kalman filter introduces dynamics into the loop; the
beautiful return-difference inequality of the LQR loop

$$
|1 + K(j\omega I - A)^{-1}B| \geq 1
$$

does **not** carry over to the LQG loop

$$
L_{\mathrm{LQG}}(j\omega) = K(j\omega I - A + BK + LC)^{-1}L \cdot C(j\omega I - A)^{-1}B,
$$

which can violate the unit-disk condition at any frequency.

!!! question "Why does the observer destroy the margins?"
    The observer adds phase lag (and gain variation) that can push the Nyquist
    curve inside the forbidden disk.  Tightly placed estimator poles (aggressive
    $L$) generally worsen the margins, because the compensator resonates near the
    plant bandwidth.

---

## 5. Loop Transfer Recovery (LTR)

### 5.1 Motivation

LTR is a **design heuristic** (Doyle & Stein, 1979) that recovers the excellent
LQR margins by tuning the Kalman filter design until the LQG loop transfer
function converges to the LQR target loop.

### 5.2 Recovery procedure (input LTR)

Replace the true process-noise covariance $W$ with a **fictitious** one

$$
W_q = W_0 + q\, BB\transpose, \qquad q \geq 0,
$$

and solve the dual CARE for increasing values of the **recovery parameter**
$q \to \infty$.

!!! info "Recovery result"
    As $q \to \infty$, the LQG loop transfer function satisfies

    $$
    \boxed{L_{\mathrm{LQG}}(j\omega) \;\xrightarrow{q\to\infty}\; L_{\mathrm{LQR}}(j\omega) = K(j\omega I-A)^{-1}B,}
    $$

    so the gain margin $(\tfrac{1}{2}, \infty)$ and phase margin $\geq 60°$ are
    asymptotically recovered at the **plant input**.

### 5.3 Caveats

!!! warning "LTR is not a free lunch"
    1. **Minimum-phase requirement**: exact recovery requires the plant to be
       **minimum-phase** (no right-half-plane transmission zeros).  For
       non-minimum-phase plants, only partial recovery is possible.
    2. **Sensor noise amplification**: large $q$ drives the estimator poles far
       into the left half-plane (fast observer), which amplifies **high-frequency
       measurement noise** and increases the control effort.
    3. **Input vs. output recovery**: the procedure above recovers the LQR loop
       **at the plant input**.  An analogous dual procedure (letting $R \to 0$ in
       the regulator CARE) recovers the Kalman loop **at the plant output**.

---

## 6. Generalized plant and lower LFT formulation

### 6.1 Standard form

Cast the LQG problem in the **generalized-plant** framework.  Partition the
signals as

| Symbol | Meaning |
|---|---|
| $w$ | exogenous inputs: disturbances, sensor noise, reference |
| $u$ | control input |
| $z$ | performance output (what we want small) |
| $y$ | measured output (available to the controller $K$) |

The generalized plant $P$ has the state-space partitioning

$$
\begin{pmatrix} \dot{x} \\ z \\ y \end{pmatrix}
=
\underbrace{\begin{pmatrix} A & B_1 & B_2 \\ C_1 & D_{11} & D_{12} \\
C_2 & D_{21} & D_{22} \end{pmatrix}}_{P}
\begin{pmatrix} x \\ w \\ u \end{pmatrix}.
$$

The **lower linear fractional transformation (LFT)** closes the loop with
controller $K$ (mapping $y \mapsto u$):

$$
T_{zw} = \mathcal{F}_l(P, K) = P_{11} + P_{12}K(I - P_{22}K)^{-1}P_{21}.
$$

### 6.2 LQG as a lower LFT

For the LQG problem, set $C_1 = Q^{1/2}$, $D_{12} = R^{1/2}$ (so
$z\transpose z = x\transpose Qx + u\transpose Ru$), $B_1 = W^{1/2}$,
$D_{21} = V^{1/2}$ (so $w$ enters as process and measurement noise).
The **LQG-optimal controller** $K$ is then the dynamic compensator that

$$
\text{minimises} \quad \|T_{zw}\|_2^2 = \|\mathcal{F}_l(P,K)\|_2^2.
$$

This restatement connects LQG to the broader **$\mathcal{H}_2$-optimal
control** framework treated in the next section.

---

## 7. The H2 norm and its relation to LQG

### 7.1 Definition

For a stable, strictly proper LTI system $G(s)$ with $m$ inputs, the
**$\mathcal{H}_2$ norm** is

$$
\|G\|_2^2
= \frac{1}{2\pi}\int_{-\infty}^{\infty} \tr\!\bigl[G(j\omega)^* G(j\omega)\bigr]\,d\omega
= \tr(C\,\mathcal{P}\, C\transpose),
$$

where $\mathcal{P}$ is the **controllability Gramian** — the unique positive
semidefinite solution of the **Lyapunov equation**

$$
\boxed{A\mathcal{P} + \mathcal{P}A\transpose + BB\transpose = 0.}
$$

Equivalently, $\|G\|_2^2 = \tr(B\transpose \mathcal{Q} B)$ where $\mathcal{Q}$
is the **observability Gramian** satisfying $A\transpose\mathcal{Q} +
\mathcal{Q}A + C\transpose C = 0$.

### 7.2 Interpretation

$\|G\|_2$ is the **RMS output energy** when the input is a unit-intensity white
noise, or equivalently the **$\ell^2$-norm of the impulse response**.  It
quantifies how much disturbance energy is amplified into performance-output
energy.

### 7.3 LQG ≡ H2-optimal control

!!! success "Key equivalence"
    The **LQG-optimal controller** (the output-feedback controller that
    minimises the expected quadratic cost) is **identical** to the
    **$\mathcal{H}_2$-optimal controller** (the one that minimises
    $\|\mathcal{F}_l(P,K)\|_2$) for the appropriately defined generalized
    plant.

    Specifically:
    $$
    \min_K \mathbb{E}\!\left[\int_0^\infty (x\transpose Qx + u\transpose Ru)\,dt\right]
    \;\equiv\;
    \min_K \|\mathcal{F}_l(P,K)\|_2^2.
    $$

    The LQR problem (full-state feedback) is the special case where the
    measurement is $y = x$ exactly (no sensor noise), and the
    $\mathcal{H}_2$-optimal controller reduces to static state feedback with
    gain $K = R^{-1}B\transpose P$.

---

## 8. LQG design: worked simulation

The code below demonstrates **certainty equivalence in action**: the LQR gain
$K$ is computed from the deterministic CARE and is used unchanged inside the
LQG loop; the Kalman gain $L$ is computed independently from the dual CARE.

```{.python .pyrun title="LQG by certainty equivalence: LQR gain + Kalman filter (separation)"}
import numpy as np
import scipy.linalg as la
import matplotlib.pyplot as plt

# Plant: x' = A x + B u + w (process noise),  y = C x + v (measurement noise)
A = np.array([[0.0, 1.0], [-1.0, -0.2]])   # lightly damped oscillator
B = np.array([[0.0], [1.0]])
C = np.array([[1.0, 0.0]])

# --- LQR state-feedback gain (deterministic formulas are still optimal) ---
Q = np.diag([5.0, 1.0]); R = np.array([[1.0]])
P = la.solve_continuous_are(A, B, Q, R)
K = np.linalg.solve(R, B.T @ P)

# --- Kalman filter gain via the DUAL Riccati equation -----------------
W = B @ B.T * 1.0          # process-noise covariance
V = np.array([[0.1]])      # measurement-noise covariance
Pf = la.solve_continuous_are(A.T, C.T, W, V)
L = Pf @ C.T @ np.linalg.inv(V)

print("LQR gain K       :", np.round(K, 3))
print("Kalman gain L    :", np.round(L.ravel(), 3))
print("regulator poles  :", np.round(np.linalg.eigvals(A - B @ K), 3))
print("estimator poles  :", np.round(np.linalg.eigvals(A - L @ C), 3))
Acl = np.block([[A, -B @ K], [L @ C, A - B @ K - L @ C]])
print("LQG closed-loop  :", np.round(np.linalg.eigvals(Acl), 3), "(= union, by separation)")

# --- Simulate the LQG loop (true state vs Kalman estimate) ------------
rng = np.random.default_rng(0); dt = 0.01; n = 1500
x = np.array([1.0, 0.0]); xh = np.zeros(2)
X, Xh = [], []
for k in range(n):
    u = -K @ xh
    y = C @ x + rng.normal(0, 0.05, 1)
    x  = x  + dt * (A @ x  + (B @ u).ravel() + rng.normal(0, 0.02, 2))
    xh = xh + dt * (A @ xh + (B @ u).ravel() + (L @ (y - C @ xh)))
    X.append(x[0]); Xh.append(xh[0])
t = np.arange(n) * dt
plt.figure(figsize=(8, 3.6))
plt.plot(t, X, label='true $x_1$')
plt.plot(t, Xh, '--', label=r'estimate $\hat{x}_1$')
plt.xlabel('time $t$'); plt.legend(); plt.title('LQG: regulation using the Kalman-estimated state')
plt.tight_layout()
```

!!! tip "Things to try"
    - **Increase measurement noise** `V` (e.g. `V = np.array([[10.0]])`) and
      observe how the Kalman estimate lags the true state — the estimator
      becomes more cautious, trusting the model over the noisy sensor.
    - **Note that the LQR gain `K` is completely unchanged** by the noise
      level: only the Kalman gain `L` adapts, confirming certainty equivalence.
    - Set `W` very small to see the estimate converge tightly to the true state
      (model trusted more than sensors).

---

## 9. Loop Transfer Recovery: simulation

The following collapsed cell shows how the LQG loop transfer function converges
to the LQR target loop as the recovery parameter $q \to \infty$, demonstrating
the LTR mechanism numerically.

```{.python .pyrun .collapsed title="Loop Transfer Recovery: LQG loop → LQR loop as q → ∞"}
import numpy as np
import scipy.linalg as la
import matplotlib.pyplot as plt

A = np.array([[0.0, 1.0], [-1.0, -0.2]]); B = np.array([[0.0], [1.0]]); C = np.array([[1.0, 0.0]])
Q = np.diag([5.0, 1.0]); R = np.array([[1.0]])
P = la.solve_continuous_are(A, B, Q, R); K = np.linalg.solve(R, B.T @ P)

w = np.logspace(-2, 2, 300); I = np.eye(2)
# Target LQR loop gain  K (jwI - A)^{-1} B
Llqr = np.array([(K @ np.linalg.inv(1j * wi * I - A) @ B).item() for wi in w])

plt.figure(figsize=(8, 4))
plt.loglog(w, np.abs(Llqr), 'k', lw=2.5, label='LQR target loop')
for q in [1.0, 1e2, 1e4]:                       # recovery parameter q -> infinity
    V = np.array([[1.0]]); Wn = q * B @ B.T
    Pf = la.solve_continuous_are(A.T, C.T, Wn, V); L = Pf @ C.T / V[0, 0]
    Acl = A - B @ K - L @ C
    Llqg = np.array([(K @ np.linalg.inv(1j * wi * I - Acl) @ L *
                      (C @ np.linalg.inv(1j * wi * I - A) @ B)).item() for wi in w])
    plt.loglog(w, np.abs(Llqg), label=f'LQG loop, q = {q:g}')
plt.xlabel('frequency [rad/s]'); plt.ylabel('|loop gain|')
plt.title('Loop Transfer Recovery as q increases'); plt.legend(); plt.tight_layout()
```

---

## 10. Summary table

| Topic | Key result |
|---|---|
| Stochastic LQR | $u = -Kx$, same $K = R^{-1}B\transpose P$ as deterministic case; noise only adds a constant to $J^*$ |
| LQR margins | Gain margin $[\tfrac{1}{2}, \infty)$; phase margin $\geq 60°$; guaranteed by $\|1+L\| \geq 1$ |
| Kalman filter | Dual CARE: $A\Sigma + \Sigma A\transpose - \Sigma C\transpose V^{-1}C\Sigma + W = 0$; gain $L = \Sigma C\transpose V^{-1}$ |
| LQG | $u = -K\hat{x}$; separation: poles $= \lambda(A-BK) \cup \lambda(A-LC)$ |
| LQG margins | **None** guaranteed (Doyle 1978) |
| LTR | Set $W_q = W_0 + qBB\transpose$, $q\to\infty$; LQG loop $\to$ LQR loop; needs minimum-phase plant |
| Generalized plant | $T_{zw} = \mathcal{F}_l(P,K)$; LQG minimises $\|T_{zw}\|_2^2$ |
| $\mathcal{H}_2$ norm | $\|G\|_2^2 = \tr(C\mathcal{P}C\transpose)$ from Lyapunov $A\mathcal{P}+\mathcal{P}A\transpose+BB\transpose=0$ |
| LQG $\equiv$ H2 | LQG-optimal $K$ = $\mathcal{H}_2$-optimal $K$ for the generalized plant |

---

!!! quote "Further reading"
    - B. D. O. Anderson & J. B. Moore, *Optimal Control: Linear Quadratic Methods*, Prentice-Hall, 1990.
    - J. C. Doyle, "Guaranteed Margins for LQG Regulators," *IEEE CDC*, 1978.
    - J. C. Doyle & G. Stein, "Robustness with Observers," *IEEE TAC*, 1979.
    - S. Skogestad & I. Postlethwaite, *Multivariable Feedback Design*, Wiley, 2005 — Ch. 9 (H2 and LQG).
