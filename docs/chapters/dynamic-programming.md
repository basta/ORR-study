# Dynamic Programming & the Principle of Optimality

!!! abstract "Learning goals"

    === "Knowledge (remember & understand)"

        1. Understand and explain **Bellman's principle of optimality**.
        2. Show how **dynamic programming** and the principle of optimality give
           an **analytical solution** to the discrete-time **LQ-optimal control**
           problem on a finite interval.
        3. Give the **Hamilton–Jacobi–Bellman (HJB)** equation and explain it as
           a continuous-time reformulation of the principle of optimality.
           Give also its form using the **Hamiltonian**. *(Covered later, with
           continuous-time systems.)*

    === "Skills (apply the knowledge)"

        - Use dynamic programming to design an **optimal feedback controller as
          a lookup table** for a general (possibly **nonlinear**) discrete-time
          system.

---

## 1. Bellman's principle of optimality

!!! quote "Principle of optimality (Bellman, 1957)"
    *An optimal policy has the property that, whatever the initial state and
    initial decision are, the remaining decisions must constitute an optimal
    policy with regard to the state resulting from the first decision.*

In words: **tails of optimal trajectories are themselves optimal.** If the
optimal path from $x_0$ to the horizon passes through a state $x_k$ at time $k$,
then the portion of that path from $x_k$ onward is an optimal path for the
sub-problem that *starts* at $x_k$. This is what makes a **backward recursion**
possible — we can solve the problem from the end without enumerating every full
trajectory.

### Value function and the Bellman equation

Consider the discrete-time system $x_{k+1} = f(x_k, u_k, k)$ with cost

$$
J = \phi(x_N) + \sum_{k=0}^{N-1} L(x_k, u_k, k).
$$

Define the **optimal cost-to-go** (the *value function*) from state $x$ at time
$k$:

$$
V_k(x) = \min_{u_k,\dots,u_{N-1}}
  \Big[\, \phi(x_N) + \sum_{j=k}^{N-1} L(x_j, u_j, j) \,\Big]
  \quad \text{s.t. } x_k = x.
$$

The principle of optimality turns this into a one-step **recursion** — the
**Bellman equation** — solved **backward** from $k=N$ to $k=0$:

$$
\boxed{
\begin{aligned}
V_N(x) &= \phi(x), \\[4pt]
V_k(x) &= \min_{u}\;\big[\, L(x, u, k) + V_{k+1}\big(f(x, u, k)\big) \,\big], \\[4pt]
\mu_k(x) &= \argmin_{u}\;\big[\, L(x, u, k) + V_{k+1}\big(f(x, u, k)\big) \,\big].
\end{aligned}}
$$

The minimizers $\mu_k(\cdot)$ are the **optimal feedback policy**: a map from
the *current measured state* to the *optimal control*. The optimal cost for the
original problem is $V_0(x_0)$.

```mermaid
flowchart RL
    VN["V_N(x) = φ(x)<br/>(terminal cost)"]
    Vk1["V_{k+1}(x)<br/>(known)"]
    Vk["V_k(x) = min_u [ L(x,u) + V_{k+1}(f(x,u)) ]<br/>store μ_k(x) = argmin"]
    V0["V_0(x₀)<br/>(optimal cost)"]
    VN --> Vk1 --> Vk --> V0
```

!!! note "Why this beats brute force"
    With $N$ stages and $M$ admissible controls per stage, enumerating all
    trajectories costs $\mathcal{O}(M^N)$. Dynamic programming reuses the
    sub-problem values $V_{k+1}$, costing only $\mathcal{O}(N \cdot |\mathcal{X}|
    \cdot M)$ where $|\mathcal{X}|$ is the number of (discretized) states — it
    trades the *curse of enumeration* for the (milder, but real) **curse of
    dimensionality** in the state.

---

## 2. Dynamic programming solution of the discrete-time LQ problem

DP gives the **analytical** LQ solution directly. Take the LTI system and
quadratic cost (see the [LQ chapter](lq-optimal-control.md)):

$$
x_{k+1} = A x_k + B u_k, \qquad
J = x_N\transpose S x_N + \sum_{k=0}^{N-1} \big(x_k\transpose Q x_k + u_k\transpose R u_k\big).
$$

**Guess** a quadratic value function $V_k(x) = x\transpose P_k x$ with
$P_k = P_k\transpose \succeq 0$. The terminal condition fixes $P_N = S$. Insert
the guess into the Bellman equation:

$$
x\transpose P_k x
= \min_{u}\Big[\, x\transpose Q x + u\transpose R u
   + (Ax + Bu)\transpose P_{k+1} (Ax + Bu) \,\Big].
$$

The bracket is quadratic and convex in $u$ (since $R \succ 0$). Setting its
gradient to zero,

$$
2Ru + 2B\transpose P_{k+1}(Ax + Bu) = 0
\;\Longrightarrow\;
u^\star = -\underbrace{(R + B\transpose P_{k+1} B)^{-1} B\transpose P_{k+1} A}_{K_k}\, x .
$$

Substituting $u^\star = -K_k x$ back and collecting terms in $x\transpose(\cdot)x$
gives the **difference Riccati equation** — the same one derived from the
necessary conditions, now obtained *constructively*:

$$
\boxed{\;
P_k = Q + A\transpose P_{k+1} A
  - A\transpose P_{k+1} B\,(R + B\transpose P_{k+1} B)^{-1} B\transpose P_{k+1} A,
  \qquad P_N = S.
\;}
$$

So **DP and the Pontryagin necessary conditions agree**: the optimal control is
the time-varying linear feedback $u_k = -K_k x_k$, and $V_0(x_0) = x_0\transpose P_0 x_0$
is the optimal cost. DP additionally certifies that this stationary point is the
**global** minimum (the value function is convex quadratic).

The cell below verifies numerically that **grid-based DP reproduces the Riccati
$P_k$** for a scalar LTI system.

```{.python .pyrun .collapsed title="DP on a grid reproduces the Riccati recursion"}
import numpy as np
import matplotlib.pyplot as plt

# Scalar LTI system and quadratic cost
a, b = 1.05, 0.5          # x_{k+1} = a x + b u
q, r, s = 1.0, 0.3, 2.0   # stage state / control weights, terminal weight
N = 20

# --- Analytic scalar Riccati (backward) -------------------------------
p = np.zeros(N + 1)
p[N] = s
for k in range(N - 1, -1, -1):
    p[k] = q + a*a*p[k+1] - (a*b*p[k+1])**2 / (r + b*b*p[k+1])

# --- Grid-based dynamic programming -----------------------------------
xs = np.linspace(-3, 3, 601)          # state grid
us = np.linspace(-6, 6, 241)          # control grid
V = np.zeros((N + 1, xs.size))
V[N] = s * xs**2
for k in range(N - 1, -1, -1):
    Xn = a * xs[:, None] + b * us[None, :]                 # next state
    Vn = np.interp(Xn.ravel(), xs, V[k + 1]).reshape(Xn.shape)
    J = q * xs[:, None]**2 + r * us[None, :]**2 + Vn
    V[k] = J.min(axis=1)

# Recover P_k from DP by fitting V_k(x) ≈ P_k x^2 (least squares, |x|<2)
mask = np.abs(xs) < 2
p_dp = np.array([np.sum(V[k][mask] * xs[mask]**2) / np.sum(xs[mask]**4)
                 for k in range(N + 1)])

print("max |P_dp - P_riccati| =", round(float(np.max(np.abs(p_dp - p))), 4))

plt.figure(figsize=(7, 4))
plt.plot(range(N + 1), p, 'o-', label='analytic Riccati $P_k$')
plt.plot(range(N + 1), p_dp, 'x--', label='grid DP fit $\\hat P_k$')
plt.xlabel('time step $k$'); plt.ylabel('$P_k$')
plt.title('Dynamic programming recovers the Riccati solution')
plt.legend()
```

---

## 3. The Hamilton–Jacobi–Bellman (HJB) equation

For a **continuous-time** system the principle of optimality becomes a partial
differential equation. Take

$$
\dot{x} = f(x, u, t), \qquad
J = \phi\big(x(T)\big) + \int_{t}^{T} L(x, u, \tau)\,\mathrm{d}\tau,
$$

and define the value function $V(x, t)$ as the optimal cost-to-go from state $x$
at time $t$. Applying the Bellman recursion over an infinitesimal interval
$[t, t+\mathrm{d}t]$ and taking $\mathrm{d}t \to 0$ yields the **HJB equation**:

$$
\boxed{\;
-\frac{\partial V}{\partial t}(x, t)
= \min_{u}\;\Big[\, L(x, u, t)
   + \Big(\frac{\partial V}{\partial x}\Big)\transpose f(x, u, t) \,\Big],
\qquad V(x, T) = \phi(x).
\;}
$$

It is a **reformulation of the principle of optimality**: the left side is the
rate at which the optimal cost-to-go decreases, and the right side says each
instant the control is chosen to minimize *running cost plus the rate of change
of the cost-to-go along the dynamics*. Solving it gives **both** the optimal
cost $V(x,t)$ **and** the optimal feedback $u^\star = \mu(x,t)$ as the minimizer.

### Hamiltonian form

Introduce the **costate** $p = \dfrac{\partial V}{\partial x}$ and the
**Hamiltonian**

$$
H(x, u, p, t) = L(x, u, t) + p\transpose f(x, u, t).
$$

Then the HJB equation reads compactly

$$
-\frac{\partial V}{\partial t} = \min_{u} H\!\left(x, u, \frac{\partial V}{\partial x}, t\right)
= H^\star\!\left(x, \frac{\partial V}{\partial x}, t\right),
\qquad
u^\star = \argmin_{u} H(x, u, p, t).
$$

This is the bridge to **Pontryagin's minimum principle**: differentiating the
HJB equation recovers the costate dynamics $\dot{p} = -\partial H/\partial x$,
and $p = \partial V/\partial x$ identifies the multiplier with the gradient of
the value function.

!!! info "Scope"
    The HJB equation belongs to the **continuous-time** part of the course and
    is listed here only to connect it to the discrete-time principle of
    optimality. It will be developed in full when continuous-time problems are
    introduced.

---

## 4. Skills: an optimal feedback controller as a lookup table

For a **general (nonlinear)** discrete-time system there is usually no
closed-form value function, but the Bellman recursion still applies if we
**discretize** the state and control. The result is the optimal policy stored as
a **lookup table** $\mu_k(x)$ — exactly the feedback law DP produces.

**Recipe.**

1. Choose grids $\mathcal{X} = \{x^{(1)}, \dots\}$ and
   $\mathcal{U} = \{u^{(1)}, \dots\}$.
2. Initialize $V_N(x) = \phi(x)$ on the state grid.
3. For $k = N-1, \dots, 0$ and each grid state $x$: evaluate
   $L(x,u) + V_{k+1}(f(x,u))$ for every $u \in \mathcal{U}$ (interpolating
   $V_{k+1}$ at the off-grid next state $f(x,u)$), then store the minimizing
   control as $\mu_k(x)$ and its value as $V_k(x)$.
4. **Deploy**: at run time, measure $x_k$, look up $\mu_k(x_k)$ — no online
   optimization needed.

The example below regulates a **nonlinear bistable system**
$x_{k+1} = x_k + \Delta t\,(x_k - x_k^3 + u_k)$ — whose open-loop drift pushes the
state *away* from the origin toward $\pm 1$ — back to the origin. Try changing
the dynamics `f`, the costs, or the horizon `N`.

```{.python .pyrun title="DP feedback lookup table for a nonlinear system"}
import numpy as np
import matplotlib.pyplot as plt

# --- Nonlinear, bistable scalar plant ---------------------------------
dt = 0.2
def f(x, u):                       # x_{k+1} = x + dt*(x - x^3 + u)
    return x + dt * (x - x**3 + u)

# --- Costs (penalize distance to origin and control effort) -----------
def L(x, u):  return x**2 + 0.1 * u**2     # running cost
def phi(x):   return 10.0 * x**2           # terminal cost

# --- Grids and horizon ------------------------------------------------
xs = np.linspace(-2.5, 2.5, 251)    # state grid
us = np.linspace(-3.0, 3.0, 61)     # control grid
N  = 30                              # horizon
dx = xs[1] - xs[0]

# --- Backward dynamic programming -------------------------------------
V   = np.zeros((N + 1, xs.size))     # cost-to-go on the grid
IDX = np.zeros((N, xs.size), int)    # index of optimal control per state
V[N] = phi(xs)
for k in range(N - 1, -1, -1):
    Xn = f(xs[:, None], us[None, :])                       # next state (states x controls)
    Vn = np.interp(Xn.ravel(), xs, V[k + 1]).reshape(Xn.shape)
    J  = L(xs[:, None], us[None, :]) + Vn
    IDX[k] = np.argmin(J, axis=1)
    V[k]   = J[np.arange(xs.size), IDX[k]]

policy = us[IDX]                     # lookup table mu_k(x), shape (N, len(xs))

# --- Close the loop using the table (nearest-grid lookup) -------------
def simulate(x0):
    x, xtraj, utraj = x0, [x0], []
    for k in range(N):
        i = int(np.clip(round((x - xs[0]) / dx), 0, xs.size - 1))
        u = policy[k, i]
        utraj.append(u)
        x = f(x, u)
        xtraj.append(x)
    return np.array(xtraj), np.array(utraj)

# --- Plots ------------------------------------------------------------
fig, (ax1, ax2, ax3) = plt.subplots(1, 3, figsize=(11, 3.5))

ax1.plot(xs, V[0])
ax1.set_xlabel('state $x$'); ax1.set_title('Optimal cost-to-go $V_0(x)$')

im = ax2.imshow(policy, aspect='auto', origin='lower',
                extent=[xs[0], xs[-1], 0, N], cmap='coolwarm')
ax2.set_xlabel('state $x$'); ax2.set_ylabel('time step $k$')
ax2.set_title('Policy lookup table $\\mu_k(x)$')
fig.colorbar(im, ax=ax2, label='control $u$')

for x0 in [-2.0, -1.0, 0.7, 1.8]:
    xt, _ = simulate(x0)
    ax3.plot(xt, label=f'$x_0={x0}$')
ax3.axhline(0, color='k', lw=0.6)
ax3.set_xlabel('time step $k$'); ax3.set_title('Closed-loop trajectories')
ax3.legend(fontsize=8)

plt.tight_layout()
```

!!! tip "Things to try"
    - **Stronger control penalty** (raise `0.1*u**2`): the controller fights the
      drift more gently and the state settles more slowly.
    - **Finer grids**: increase the sizes of `xs`/`us` — the policy heatmap
      sharpens but DP gets slower (curse of dimensionality, even in 1-D).
    - **Different dynamics**: replace `f` with any nonlinear map — DP needs no
      linearity or convexity of the *dynamics*, only the ability to evaluate
      $f$ and the costs.

---

## Summary

| Concept | Discrete time | Continuous time |
| --- | --- | --- |
| Optimality principle | Bellman recursion $V_k = \min_u[L + V_{k+1}\!\circ f]$ | HJB PDE $-V_t = \min_u[L + V_x\transpose f]$ |
| LQ case | quadratic $V_k = x\transpose P_k x$ → difference Riccati | quadratic $V = x\transpose P(t) x$ → differential Riccati |
| General case | grid DP → **lookup-table** feedback $\mu_k(x)$ | solve HJB for $V(x,t)$, $u^\star=\argmin_u H$ |
| Link to PMP | costate $\lambda_k$ ↔ $\partial V_k/\partial x$ | costate $p = \partial V/\partial x$ |
