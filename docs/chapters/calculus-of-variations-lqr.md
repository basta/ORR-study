# Calculus of Variations & Continuous-Time Optimal Control (LQR)

!!! abstract "Learning goals"

    === "Knowledge (remember & understand)"

        1. Formulate the **general problem of calculus of variations**; explain
           the difference between the **variation** and the **differential**.
        2. Write down the **Euler–Lagrange equation** and explain its role — it
           is the **first-order necessary condition** of the calculus of
           variations.
        3. Give the first-order necessary conditions for a general (possibly
           nonlinear) **continuous-time** optimal control problem on a fixed,
           finite interval — a **DAE** (differential + algebraic equations) plus
           **boundary conditions**.
        4. Give the necessary conditions for the continuous-time **LTI +
           quadratic cost** problem — the **LQR** — and discuss **fixed vs free**
           final-state boundary conditions.
        5. Characterize the **fixed final state** LQ solution: it is
           **open-loop**.
        6. Characterize the **free final state** LQ solution: **proportional
           time-varying state feedback**, gains from the **differential Riccati
           equation**.
        7. Explain **infinite-horizon** LQ: a **constant** state feedback whose
           gain comes from the limiting Riccati solution or — preferably — the
           **algebraic Riccati equation (ARE)**; discuss existence/uniqueness of
           a stabilizing controller.

    === "Skills (apply the knowledge)"

        - **Solve the continuous-time LQR problem** using the Riccati solvers in
          your software of choice (here: Python / SciPy).

---

## 1. The general problem of calculus of variations

Find a function $x(t)$, $t \in [t_0, t_f]$, that extremizes the **functional**

$$
J[x] = \int_{t_0}^{t_f} L\big(x(t), \dot{x}(t), t\big)\,\mathrm{d}t,
$$

possibly subject to boundary conditions $x(t_0) = x_0$ and/or $x(t_f) = x_f$.
A *functional* maps a whole **function** to a number, so we need a notion of
"derivative with respect to a function".

### Variation vs. differential

Embed the candidate $x^\star(t)$ in a one-parameter family of admissible curves

$$
x(t, \varepsilon) = x^\star(t) + \varepsilon\,\eta(t),
$$

where $\eta$ is an arbitrary (smooth, boundary-compatible) perturbation.

| | Differential $\mathrm{d}x$ | Variation $\delta x$ |
| --- | --- | --- |
| **What changes** | the *independent variable* $t$ | the *function itself* (we switch to a neighbouring curve) |
| **Definition** | $\mathrm{d}x = \dot{x}(t)\,\mathrm{d}t$ | $\delta x = \varepsilon\,\eta(t)$ — change at **fixed $t$** |
| **Picture** | move *along* one curve | jump *between* curves |

The total change of $x$ between a point on one curve and a *nearby* point on a
*neighbouring* curve combines both: $\;\mathrm{d}x_{\text{tot}} = \dot{x}\,\mathrm{d}t + \delta x$.

The **first variation** of $J$ is the linear-in-$\varepsilon$ part of the
increment, equivalently
$\displaystyle \delta J = \left.\frac{\mathrm{d}}{\mathrm{d}\varepsilon} J[x^\star + \varepsilon\eta]\right|_{\varepsilon=0}$.
A necessary condition for an extremum is $\delta J = 0$ for **all** admissible
$\eta$ — the exact analogue of "set the differential to zero" in ordinary
calculus.

```{.python .pyrun .collapsed title="Variation δx vs differential dx — a picture"}
import numpy as np
import matplotlib.pyplot as plt

t = np.linspace(0, 1, 400)
xstar = np.sin(np.pi * t)                 # candidate optimal curve x*(t)
eta   = 0.25 * np.sin(2 * np.pi * t)      # an admissible perturbation η(t)
eps   = 1.0
xnbr  = xstar + eps * eta                 # neighbouring curve x* + ε η

plt.figure(figsize=(7, 4))
plt.plot(t, xstar, lw=2, label=r'$x^\star(t)$')
plt.plot(t, xnbr, lw=2, ls='--', label=r'$x^\star(t)+\varepsilon\,\eta(t)$')

t0 = 0.35
i0 = np.argmin(np.abs(t - t0))
# variation δx: vertical gap between curves at the SAME t
plt.annotate('', xy=(t0, xnbr[i0]), xytext=(t0, xstar[i0]),
             arrowprops=dict(arrowstyle='<->', color='crimson'))
plt.text(t0 + 0.01, (xstar[i0] + xnbr[i0]) / 2, r'$\delta x$', color='crimson')
# differential dx: change ALONG x* due to dt
dt = 0.12
i1 = np.argmin(np.abs(t - (t0 + dt)))
plt.annotate('', xy=(t[i1], xstar[i0]), xytext=(t0, xstar[i0]),
             arrowprops=dict(arrowstyle='->', color='green'))
plt.annotate('', xy=(t[i1], xstar[i1]), xytext=(t[i1], xstar[i0]),
             arrowprops=dict(arrowstyle='->', color='green'))
plt.text(t0 + dt/2, xstar[i0] - 0.06, r'$dt$', color='green')
plt.text(t[i1] + 0.005, (xstar[i0]+xstar[i1])/2, r'$dx=\dot x\,dt$', color='green')
plt.xlabel('t'); plt.legend(); plt.title('Variation (between curves) vs differential (along a curve)')
plt.tight_layout()
```

---

## 2. The Euler–Lagrange equation

Expanding $\delta J = 0$ and integrating the $\dot{x}$-term by parts gives

$$
\delta J = \int_{t_0}^{t_f}
  \Big[\frac{\partial L}{\partial x} - \frac{\mathrm{d}}{\mathrm{d}t}\frac{\partial L}{\partial \dot{x}}\Big]
  \delta x \,\mathrm{d}t
  + \Big[\frac{\partial L}{\partial \dot{x}}\,\delta x\Big]_{t_0}^{t_f} = 0 .
$$

Because $\delta x$ is arbitrary in the interior, the bracket must vanish
pointwise — the **Euler–Lagrange equation**:

$$
\boxed{\;
\frac{\partial L}{\partial x} - \frac{\mathrm{d}}{\mathrm{d}t}\!\left(\frac{\partial L}{\partial \dot{x}}\right) = 0 .
\;}
$$

The boundary term gives the **transversality conditions**: at an endpoint where
$x$ is fixed, $\delta x = 0$; where $x$ is free, the *natural* boundary
condition $\partial L/\partial \dot{x} = 0$ must hold instead.

!!! info "Role in optimal control"
    The Euler–Lagrange equation is the **first-order necessary condition** of
    the basic variational problem. Optimal control *generalizes* it: the system
    dynamics $\dot{x} = f(x,u,t)$ are adjoined as constraints via Lagrange
    multipliers (the **costate** $\lambda$), which leads — through exactly the
    same "set the first variation to zero" argument — to the Hamiltonian
    necessary conditions below (and, in the limit, to Pontryagin's principle).

---

## 3. General nonlinear problem: the necessary conditions as a DAE

Minimize, over the fixed interval $[t_0, t_f]$,

$$
J = \phi\big(x(t_f)\big) + \int_{t_0}^{t_f} L(x, u, t)\,\mathrm{d}t
\qquad\text{s.t.}\qquad \dot{x} = f(x, u, t),\;\; x(t_0)=x_0 .
$$

Adjoin the dynamics with a costate $\lambda(t) \in \RR^n$ and form the
**Hamiltonian**

$$
H(x, u, \lambda, t) = L(x, u, t) + \lambda\transpose f(x, u, t).
$$

Setting the first variation to zero yields the first-order necessary conditions,
a **differential–algebraic system (DAE)**:

$$
\boxed{
\begin{aligned}
\text{State (ODE):} \quad & \dot{x} = \phantom{-}\frac{\partial H}{\partial \lambda} = f(x, u, t), \\[4pt]
\text{Costate (ODE):} \quad & \dot{\lambda} = -\frac{\partial H}{\partial x}
  = -\frac{\partial L}{\partial x} - \Big(\frac{\partial f}{\partial x}\Big)\transpose \lambda, \\[4pt]
\text{Stationarity (algebraic):} \quad & 0 = \frac{\partial H}{\partial u}
  = \frac{\partial L}{\partial u} + \Big(\frac{\partial f}{\partial u}\Big)\transpose \lambda .
\end{aligned}}
$$

Two ODEs (for $x$ and $\lambda$) plus one **algebraic** stationarity equation
(for $u$) — hence a DAE. Solving stationarity for $u = u(x,\lambda,t)$ reduces it
to a **two-point boundary value problem** in $(x, \lambda)$.

**Boundary conditions** reflect the problem type. Always $x(t_0)=x_0$; at $t_f$
the general transversality condition is
$\big(\partial \phi/\partial x - \lambda\big)\transpose \delta x \big|_{t_f} = 0$, i.e.

- **free final state:** $\lambda(t_f) = \dfrac{\partial \phi}{\partial x}(x(t_f))$;
- **fixed final state:** $x(t_f) = x_f$ given, $\lambda(t_f)$ free.

```mermaid
flowchart LR
    subgraph FWD["State (forward ODE)"]
        x0(["x(t₀) = x₀"]) --> xd["ẋ = f(x,u,t)"]
    end
    subgraph BWD["Costate (backward ODE)"]
        lf(["λ(t_f) = ∂φ/∂x  or  x(t_f)=x_f"]) --> ld["λ̇ = −∂H/∂x"]
    end
    stat{{"Stationarity (algebraic): 0 = ∂H/∂u  ⇒  u(t)"}}
    xd --> stat
    ld --> stat
    stat -->|u| xd
    stat -->|u| ld
```

---

## 4. The LQR necessary conditions

Specialize to a continuous-time **LTI** system and a **quadratic** cost:

$$
\dot{x} = A x + B u, \qquad
J = \tfrac12 x(t_f)\transpose S\, x(t_f)
  + \tfrac12\int_{t_0}^{t_f}\big(x\transpose Q\, x + u\transpose R\, u\big)\,\mathrm{d}t,
$$

with $Q = Q\transpose \succeq 0$, $R = R\transpose \succ 0$, $S \succeq 0$. The
Hamiltonian is $H = \tfrac12(x\transpose Q x + u\transpose R u) + \lambda\transpose(Ax + Bu)$,
and the conditions become **linear**:

$$
\begin{aligned}
\text{State:} \quad & \dot{x} = A x + B u, \\
\text{Costate:} \quad & \dot{\lambda} = -Q x - A\transpose \lambda, \\
\text{Stationarity:} \quad & 0 = R u + B\transpose \lambda
  \;\Longrightarrow\; u = -R^{-1} B\transpose \lambda .
\end{aligned}
$$

Eliminating $u$ gives the **Hamiltonian system**

$$
\begin{bmatrix} \dot{x} \\ \dot{\lambda} \end{bmatrix}
= \underbrace{\begin{bmatrix} A & -BR^{-1}B\transpose \\ -Q & -A\transpose \end{bmatrix}}_{\text{Hamiltonian matrix } \mathcal{H}}
  \begin{bmatrix} x \\ \lambda \end{bmatrix}.
$$

**Two types of boundary conditions:**

| | Boundary condition | Resulting control |
| --- | --- | --- |
| **Free final state** | $\lambda(t_f) = S\, x(t_f)$ | closed-loop (Section 6) |
| **Fixed final state** | $x(t_f) = x_f$, $\lambda(t_f)$ free | open-loop (Section 5) |

---

## 5. Fixed final state — open-loop control

With $x(t_f) = x_f$ prescribed, solve the **two-point boundary value problem**
for the Hamiltonian system with $x(t_0)=x_0$ and $x(t_f)=x_f$. The optimal input
$u(t) = -R^{-1} B\transpose \lambda(t)$ is then a **precomputed function of
time** — an **open-loop** control. It uses no state measurement during
execution, and existence requires the system to be **controllable** so that
$x_f$ is reachable from $x_0$ on $[t_0, t_f]$.

---

## 6. Free final state — time-varying state feedback & the differential Riccati equation

With the free-final-state condition $\lambda(t_f) = S x(t_f)$, posit the linear
**sweep** $\lambda(t) = P(t)\,x(t)$. Substituting into the costate equation and
matching terms gives the **differential Riccati equation (DRE)**, integrated
**backward** from $t_f$:

$$
\boxed{\;
-\dot{P} = A\transpose P + P A - P B R^{-1} B\transpose P + Q,
\qquad P(t_f) = S .
\;}
$$

The optimal control is a **proportional, time-varying state feedback**:

$$
u(t) = -K(t)\,x(t), \qquad K(t) = R^{-1} B\transpose P(t).
$$

!!! success "Qualitative characterization"
    **Closed-loop**: $u$ depends on the measured state $x(t)$ through the gain
    $K(t)$. The gains are **time-varying** (the remaining horizon shrinks as
    $t \to t_f$) and are obtained by solving the **differential Riccati
    equation** backward in time, independently of the actual trajectory.

---

## 7. Infinite horizon — constant feedback & the algebraic Riccati equation

Let $t_f \to \infty$ (and drop the terminal cost). The DRE solution settles to a
**constant** matrix $P$ with $\dot{P} \to 0$, giving the **continuous-time
algebraic Riccati equation (ARE)**:

$$
\boxed{\;
A\transpose P + P A - P B R^{-1} B\transpose P + Q = 0,
\;}
\qquad
u = -K x, \quad K = R^{-1} B\transpose P,
$$

and the closed loop $\dot{x} = (A - BK)x$ is **asymptotically stable** ($A-BK$
Hurwitz).

!!! note "Why the ARE is preferred"
    One *could* integrate the DRE backward until $P(t)$ stops changing and read
    off the limiting value — but it is far better to solve the **algebraic**
    equation directly (e.g. via the stable eigenspace of the Hamiltonian matrix
    $\mathcal{H}$, the method behind `solve_continuous_are`). It avoids
    integrating a matrix ODE and returns the stabilizing $P$ in one shot.

!!! question "Existence and uniqueness of a stabilizing controller"
    Write $Q = C\transpose C$.

    - **Existence of a stabilizing solution:** $(A, B)$ is **stabilizable**
      (every unstable mode is controllable).
    - **Uniqueness of the stabilizing, positive-semidefinite solution:**
      additionally $(A, C)$ is **detectable** (no undetectable modes on the
      imaginary axis). Stabilizability **and** detectability together guarantee a
      **unique** $P \succeq 0$ solving the ARE for which $A - BK$ is Hurwitz.

---

## 8. Skills: solving the continuous-time LQR with SciPy

The cell below solves the **ARE** with `scipy.linalg.solve_continuous_are` for an
**open-loop unstable** plant, forms $K = R^{-1}B\transpose P$, checks that the
closed loop is stabilized, and simulates the response. Change `A`, `B`, `Q`, `R`
and re-run. *(The first run also downloads SciPy.)*

```{.python .pyrun title="Continuous-time LQR via the algebraic Riccati equation"}
import numpy as np
import scipy.linalg as la
import matplotlib.pyplot as plt

# --- Plant: open-loop UNSTABLE (eigenvalues +1, -1) -------------------
A = np.array([[0.0, 1.0],
              [1.0, 0.0]])
B = np.array([[0.0],
              [1.0]])
Q = np.diag([1.0, 1.0])     # state weights -- try changing these!
R = np.array([[0.2]])       # control weight

# --- Solve the continuous-time ARE and form the LQR gain --------------
P = la.solve_continuous_are(A, B, Q, R)
K = np.linalg.solve(R, B.T @ P)            # u = -K x,  K = R^{-1} B^T P

print("open-loop   eigenvalues:", np.round(np.linalg.eigvals(A), 3))
print("LQR gain K             :", np.round(K, 3))
print("closed-loop eigenvalues:", np.round(np.linalg.eigvals(A - B @ K), 3))

# --- Simulate the closed loop  x(t) = exp((A-BK) t) x0 ----------------
Acl = A - B @ K
t = np.linspace(0, 8, 400)
x0 = np.array([1.0, 0.0])
X = np.array([la.expm(Acl * ti) @ x0 for ti in t])
U = -(K @ X.T).ravel()

fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(9, 3.6))
ax1.plot(t, X[:, 0], label=r'$x_1$')
ax1.plot(t, X[:, 1], label=r'$x_2$')
ax1.set_xlabel('time $t$'); ax1.set_title('Closed-loop state'); ax1.legend()
ax2.plot(t, U, color='crimson')
ax2.set_xlabel('time $t$'); ax2.set_title(r'Optimal control $u=-Kx$')
plt.tight_layout()
```

The next cell shows that **integrating the differential Riccati equation backward
converges to the ARE solution** — the two routes to the infinite-horizon gain.

```{.python .pyrun .collapsed title="Differential Riccati → algebraic Riccati (the limiting solution)"}
import numpy as np
import scipy.linalg as la
import matplotlib.pyplot as plt

A = np.array([[0.0, 1.0], [1.0, 0.0]]); B = np.array([[0.0], [1.0]])
Q = np.eye(2); R = np.array([[0.2]]); S = np.zeros((2, 2))
Rinv = np.linalg.inv(R)

# Backward Euler integration of  -Pdot = A^T P + P A - P B R^-1 B^T P + Q
T, n = 8.0, 4000
dt = T / n
P = S.copy()
ts = [T]; norms = [np.linalg.norm(P)]
for i in range(n):
    M = A.T @ P + P @ A - P @ B @ Rinv @ B.T @ P + Q   # = -Pdot
    P = P + dt * M                                      # step from t to t-dt
    ts.append(T - (i + 1) * dt)
    norms.append(np.linalg.norm(P))

P_are = la.solve_continuous_are(A, B, Q, R)
print("||P(0)|| from DRE :", round(norms[-1], 4))
print("||P_ARE||         :", round(float(np.linalg.norm(P_are)), 4))

plt.figure(figsize=(7, 4))
plt.plot(ts, norms, label=r'$\|P(t)\|$  (differential Riccati, backward)')
plt.axhline(float(np.linalg.norm(P_are)), color='crimson', ls='--',
            label=r'$\|P_{\mathrm{ARE}}\|$  (algebraic Riccati)')
plt.xlabel('time $t$'); plt.ylabel(r'$\|P(t)\|$')
plt.title('DRE settles to the ARE solution as the horizon grows')
plt.gca().invert_xaxis()   # integration proceeds from t_f down to 0
plt.legend()
```

---

## Summary

| | Fixed final state | Free final state (finite $t_f$) | Infinite horizon |
| --- | --- | --- | --- |
| Control | open-loop $u(t)$ | feedback $u=-K(t)x$ | feedback $u=-Kx$ |
| Computed from | two-point BVP | differential Riccati, $P(t_f)=S$ | algebraic Riccati (ARE) |
| Needs | controllability | — | stabilizability (+ detectability for uniqueness) |
