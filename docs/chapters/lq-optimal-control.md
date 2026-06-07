# LQ Optimal Control

!!! abstract "Learning goals"

    === "Knowledge (remember & understand)"

        1. Give the **first-order necessary conditions of optimality** for a
           general optimal control problem for a nonlinear discrete-time system
           over a finite horizon — i.e. the **two-point boundary value problem**
           (state equation, co-state equation, stationarity equation), including
           **general boundary conditions**.
        2. Give the necessary conditions for an **LTI system with a quadratic
           cost** over a finite horizon (state / co-state / stationarity form),
           and discuss **two types of boundary conditions**.
        3. Give a **qualitative characterization** of the **fixed final state**
           LQ problem: the control is **open-loop** and **reachability** is a
           necessary condition.
        4. Give a qualitative characterization of the **free final state** LQ
           problem: the control is **closed-loop**, a **time-varying linear
           state feedback**, whose gains come from a **difference Riccati
           equation**.
        5. Discuss the **infinite-horizon** limit: a **constant** linear state
           feedback whose gains solve the **discrete-time algebraic Riccati
           equation (DARE)**. State the conditions for **existence** and
           **uniqueness** of a stabilizing solution.

    === "Skills (apply the knowledge)"

        - **Design an LQ-optimal state feedback controller** for a discrete-time
          linear system — for a **finite** and an **infinite** horizon, both for
          **regulation** and for **tracking**.

---

## 1. General nonlinear problem and the necessary conditions

Consider a nonlinear discrete-time system over the finite horizon
$k = 0, 1, \dots, N-1$,

$$
x_{k+1} = f(x_k, u_k, k), \qquad x_0 \text{ given},
$$

with $x_k \in \RR^n$, $u_k \in \RR^m$, and the cost

$$
J = \phi(x_N) + \sum_{k=0}^{N-1} L(x_k, u_k, k).
$$

Introduce co-states (Lagrange multipliers) $\lambda_{k+1} \in \RR^n$ and the
**discrete Hamiltonian**

$$
H_k = L(x_k, u_k, k) + \lambda_{k+1}\transpose f(x_k, u_k, k).
$$

Setting the first variation of the augmented cost to zero gives the
**first-order necessary conditions** — a **two-point boundary value problem**:

$$
\boxed{
\begin{aligned}
\text{State equation:} \quad
&x_{k+1} = \frac{\partial H_k}{\partial \lambda_{k+1}} = f(x_k, u_k, k), \\[4pt]
\text{Co-state equation:} \quad
&\lambda_k = \frac{\partial H_k}{\partial x_k}
   = \frac{\partial L}{\partial x_k}
   + \Big(\frac{\partial f}{\partial x_k}\Big)\transpose \lambda_{k+1}, \\[4pt]
\text{Stationarity:} \quad
&0 = \frac{\partial H_k}{\partial u_k}
   = \frac{\partial L}{\partial u_k}
   + \Big(\frac{\partial f}{\partial u_k}\Big)\transpose \lambda_{k+1}.
\end{aligned}}
$$

**General boundary conditions.** The state is anchored at the start and a
**transversality** condition closes the problem at the end:

$$
x_0 \ \text{given}, \qquad
\Big(\frac{\partial \phi}{\partial x_N} - \lambda_N\Big)\transpose \mathrm{d}x_N = 0 .
$$

The term *two-point* refers to the split: $x$ is specified at $k=0$ while the
co-state condition lives at $k=N$, so the state recursion runs **forward** and
the co-state recursion runs **backward**, coupled by stationarity.

### The two-point boundary value problem

```mermaid
flowchart LR
    subgraph FWD["State recursion (forward)"]
        direction LR
        x0(["x₀ given"]) --> xk["xₖ₊₁ = f(xₖ, uₖ)"]
    end
    subgraph BWD["Co-state recursion (backward)"]
        direction RL
        lN(["λ_N = ∂φ/∂x_N"]) --> lk["λₖ = ∂L/∂x + (∂f/∂x)ᵀ λₖ₊₁"]
    end
    stat{{"Stationarity: 0 = ∂L/∂u + (∂f/∂u)ᵀ λₖ₊₁  ⇒  uₖ"}}
    xk --> stat
    lk --> stat
    stat -->|uₖ| xk
    stat -->|uₖ| lk
```

---

## 2. LTI system with a quadratic cost

Specialize to a **linear time-invariant** system and a **quadratic** cost:

$$
x_{k+1} = A x_k + B u_k, \qquad
J = \tfrac12 x_N\transpose S\, x_N
  + \tfrac12 \sum_{k=0}^{N-1}\big(x_k\transpose Q\, x_k + u_k\transpose R\, u_k\big),
$$

with $Q = Q\transpose \succeq 0$, $R = R\transpose \succ 0$, $S = S\transpose \succeq 0$.
The Hamiltonian is
$H_k = \tfrac12(x_k\transpose Q x_k + u_k\transpose R u_k) + \lambda_{k+1}\transpose(Ax_k + Bu_k)$,
and the conditions become **linear**:

$$
\begin{aligned}
\text{State:} \quad & x_{k+1} = A x_k + B u_k, \\
\text{Co-state:} \quad & \lambda_k = Q x_k + A\transpose \lambda_{k+1}, \\
\text{Stationarity:} \quad & 0 = R u_k + B\transpose \lambda_{k+1}
  \;\Longrightarrow\; u_k = -R^{-1} B\transpose \lambda_{k+1}.
\end{aligned}
$$

**Two types of boundary conditions.**

| | Boundary condition | Consequence |
| --- | --- | --- |
| **Free final state** | $\lambda_N = S\, x_N$ | terminal cost penalizes, $x_N$ is optimized |
| **Fixed final state** | $x_N = x_f$ given, $\lambda_N$ **free** | hard terminal constraint |

---

## 3. Fixed final state — open-loop

When $x_N = x_f$ is **prescribed**, the optimal control is an **open-loop**
sequence $u_0, \dots, u_{N-1}$ computed in advance from the boundary value
problem (no measurement of the state is used during execution).

!!! warning "Necessary condition: reachability"
    A solution exists only if $x_f$ can actually be reached from $x_0$ in $N$
    steps — i.e. the system must be **reachable (controllable)**. With the
    reachability matrix $\mathcal{R}_N = [\,B \;\; AB \;\; \cdots \;\; A^{N-1}B\,]$,
    feasibility requires $x_f - A^N x_0 \in \operatorname{range}(\mathcal{R}_N)$.
    If the system is not reachable, the fixed-final-state problem may be
    **infeasible**.

---

## 4. Free final state — closed-loop and the difference Riccati equation

With the **free final state** boundary condition $\lambda_N = S x_N$, guess the
linear relation $\lambda_k = P_k x_k$. Substituting into the necessary
conditions yields the **difference Riccati equation (DRE)**, solved
**backward** from $P_N = S$:

$$
\boxed{\;
P_k = Q + A\transpose P_{k+1} A
  - A\transpose P_{k+1} B\,(R + B\transpose P_{k+1} B)^{-1} B\transpose P_{k+1} A,
  \qquad P_N = S.
\;}
$$

The optimal control is a **time-varying linear state feedback**:

$$
u_k = -K_k\, x_k, \qquad
K_k = (R + B\transpose P_{k+1} B)^{-1} B\transpose P_{k+1} A .
$$

!!! success "Qualitative characterization"
    The control is **closed-loop**: it depends on the **measured state** $x_k$
    through a feedback gain $K_k$. The gains are **precomputed** by solving the
    difference Riccati equation backward in time; they are **time-varying**
    because the remaining horizon shrinks as $k \to N$.

---

## 5. Infinite horizon — constant gain and the DARE

As $N \to \infty$ the backward Riccati recursion converges to a **constant**
matrix $P$, and the time-varying gain becomes a **constant** gain. $P$ solves
the **discrete-time algebraic Riccati equation (DARE)**:

$$
\boxed{\;
P = Q + A\transpose P A
  - A\transpose P B\,(R + B\transpose P B)^{-1} B\transpose P A,
\;}
\qquad
u_k = -K x_k, \quad K = (R + B\transpose P B)^{-1} B\transpose P A,
$$

and the closed loop $x_{k+1} = (A - BK)x_k$ is **asymptotically stable**.

!!! question "Existence and uniqueness conditions"
    Write $Q = C\transpose C$.

    - **Existence of a stabilizing solution:** $(A, B)$ is **stabilizable**.
      (Reachability is sufficient but not necessary — unstable modes just need
      to be controllable.)
    - **Uniqueness of the stabilizing, positive-semidefinite solution:**
      additionally $(A, C)$ is **detectable** (no unobservable modes on the
      unit circle). Stabilizability **and** detectability together guarantee a
      **unique** PSD solution of the DARE for which $A - BK$ is stable.

---

## Experiment: Riccati recursion and the stationary gain

Run the cell below. It solves the **difference Riccati equation** backward for a
finite horizon $N$, overlays the **DARE** (infinite-horizon) value, and
simulates the resulting **closed-loop** response of a discrete double
integrator. Change `N`, `q1`, `q2`, or `r` and press **Run ▶** again.

```{.python .pyrun title="Difference Riccati → DARE, with closed-loop response"}
import numpy as np
import matplotlib.pyplot as plt

# --- Plant: discrete double integrator (position, velocity) -----------
dt = 0.1
A = np.array([[1.0, dt],
              [0.0, 1.0]])
B = np.array([[0.5*dt**2],
              [dt]])

# --- Cost weights -- try changing these! ------------------------------
q1, q2, r = 1.0, 0.0, 0.10     # state (pos, vel) and control penalties
N = 60                          # horizon length
Q = np.diag([q1, q2])
R = np.array([[r]])
S = Q.copy()                    # terminal weight

def riccati_step(P):
    """One backward step of the difference Riccati equation."""
    K = np.linalg.solve(B.T @ P @ B + R, B.T @ P @ A)   # gain at this step
    Pn = Q + A.T @ P @ A - A.T @ P @ B @ K
    return Pn, K

# --- Backward recursion over the finite horizon -----------------------
P = S.copy()
P_norms, gains = [np.linalg.norm(P)], []
for _ in range(N):
    P, K = riccati_step(P)
    P_norms.append(np.linalg.norm(P))
    gains.append(K)
gains   = gains[::-1]            # forward time order: K_0 .. K_{N-1}
P_norms = P_norms[::-1]          # forward time order: k = 0 .. N

# --- Infinite-horizon (DARE) value by iterating to steady state -------
Pinf = Q.copy()
for _ in range(5000):
    Pinf, Kinf = riccati_step(Pinf)
print("Stationary gain  K_inf =", np.round(Kinf, 4))
print("||P_inf|| (DARE)        =", round(float(np.linalg.norm(Pinf)), 4))

# --- Closed-loop simulation with finite-horizon (time-varying) gains --
x = np.array([[1.0], [0.0]])    # start: position 1, velocity 0
xs, us = [x.flatten()], []
for k in range(N):
    u = -gains[k] @ x
    us.append(float(u))
    x = A @ x + B @ u
    xs.append(x.flatten())
xs = np.array(xs)

# --- Plots ------------------------------------------------------------
fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(9, 3.6))

ax1.plot(range(N + 1), P_norms, 'o-', ms=3, label=r'$\|P_k\|$  (finite horizon)')
ax1.axhline(float(np.linalg.norm(Pinf)), color='crimson', ls='--',
            label=r'$\|P_\infty\|$  (DARE)')
ax1.set_xlabel('time step $k$'); ax1.set_ylabel(r'$\|P_k\|$')
ax1.set_title('Riccati: finite horizon $\\to$ DARE')
ax1.legend(fontsize=8)

ax2.plot(xs[:, 0], label='position $x_1$')
ax2.plot(xs[:, 1], label='velocity $x_2$')
ax2.plot(range(N), us, label='control $u$', alpha=0.7)
ax2.set_xlabel('time step $k$'); ax2.set_title('Closed-loop response')
ax2.legend(fontsize=8)

plt.tight_layout()
```

!!! tip "Things to try"
    - **Cheap control** ($r \to 0$): the gain grows and the state is driven to
      zero faster — but watch the control magnitude.
    - **Short horizon** (small $N$): $\|P_k\|$ no longer has time to settle onto
      the DARE value before $k = 0$.
    - **Heavy velocity penalty** ($q2 = 1$): the velocity is damped more
      aggressively.

---

## 6. Skills: designing the controller (regulation & tracking)

**Regulation** (drive the state to the origin) uses exactly the gains above:

- *Finite horizon:* solve the DRE backward from $P_N = S$, apply $u_k = -K_k x_k$.
- *Infinite horizon:* solve the DARE once, apply the constant $u_k = -K x_k$.

**Tracking** (follow a reference $r_k$, or regulate to a non-zero set-point
$x^\star, u^\star$) penalizes $x_k - x^\star$. The Riccati recursion for the
**gain is unchanged**; an additional **feed-forward** term $v_k$ (driven
backward alongside $P_k$) shifts the control:

$$
u_k = -K_k\,(x_k - x^\star) + u^\star
\qquad\text{(set-point form)},
$$

and for a general trajectory reference the affine co-state recursion produces a
time-varying feed-forward $u_k = -K_k x_k + K^{\mathrm{ff}}_k\, r_{\bullet}$.

> Want a worked numerical tracking example as a runnable cell? Ask and I'll add
> one to this page.
