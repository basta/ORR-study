# Numerical Methods for Continuous-Time Optimal Control

!!! abstract "Learning goals"

    === "Knowledge (remember & understand)"

        1. Enumerate the numerical methods for the **indirect** approach
           (gradient method, single shooting, multiple shooting, collocation) and
           explain the essence of each.
        2. Enumerate the numerical methods for the **direct** approach (direct
           single shooting, direct multiple shooting, direct collocation) and
           explain the essence of each.

    === "Skills (apply the knowledge)"

        - Solve a continuous-time optimal control problem for a **nonlinear**
          system using a **direct** method — at least **direct collocation**.

---

## Indirect vs. direct: the two philosophies

Almost every method is one of two kinds, distinguished by the **order** of two
operations — forming the optimality conditions and discretizing:

- **Indirect — "optimize, then discretize".** First derive the first-order
  necessary conditions (Pontryagin / Euler–Lagrange): the Hamiltonian, the
  costate ODE, and the minimum condition. This yields a **two-point boundary
  value problem (BVP)** in $(x, \lambda)$. *Then* solve that BVP numerically.
- **Direct — "discretize, then optimize".** First replace the continuous control
  (and possibly state) trajectories by **finitely many parameters**, turning the
  OCP into a finite-dimensional **nonlinear program (NLP)**. *Then* hand the NLP
  to a numerical optimizer (SQP, interior point).

```mermaid
flowchart TB
    OCP["Continuous-time OCP"]
    OCP --> IND["INDIRECT: apply PMP → costate ODE + minimum condition → two-point BVP"]
    OCP --> DIR["DIRECT: parametrize u(·) (and x(·)) → finite-dim NLP"]
    IND --> INDM["solve BVP:<br/>gradient · single shooting · multiple shooting · collocation"]
    DIR --> DIRM["solve NLP:<br/>direct single shooting · direct multiple shooting · direct collocation"]
```

| | Indirect | Direct |
| --- | --- | --- |
| Unknowns | states **and costates** $\lambda$ | states/controls (no explicit costate) |
| Optimality | satisfied *exactly* (it's what you solve) | satisfied *approximately* via the NLP KKT conditions |
| Accuracy | high (once it converges) | depends on the mesh |
| Robustness / ease | needs a good costate guess; harder | more robust, easier to set up; handles inequality constraints naturally |
| Constraints $u\in U$ | awkward (switching structure) | trivial (NLP bounds) |

---

## 1. Indirect methods

All of them attack the BVP coming from the necessary conditions
$\dot{x} = \partial H/\partial \lambda$, $\dot{\lambda} = -\partial H/\partial x$,
$u^\star = \argmin_u H$, with split boundary conditions ($x(t_0)$ given,
transversality at $t_f$).

### 1.1 Gradient method (in function space)

Treat the control **trajectory** $u(\cdot)$ as the decision variable and do
**steepest descent** on it:

1. Guess a control $u(t)$ on $[t_0, t_f]$.
2. **Forward** integrate the state $\dot{x} = f(x,u)$ from $x(t_0)$.
3. **Backward** integrate the costate $\dot{\lambda} = -\partial H/\partial x$
   from the transversality condition $\lambda(t_f)$.
4. The cost gradient w.r.t. the control is $\nabla_u J(t) = \partial H/\partial u$.
   Update $u \leftarrow u - \alpha\,\partial H/\partial u$.
5. Repeat until $\partial H/\partial u \approx 0$ (stationarity).

**Essence:** iterate forward/backward sweeps; the stationarity equation is
*driven to zero*, not solved exactly. Simple and globally-minded but only
first-order (slow) convergence.

### 1.2 Single shooting

The BVP is missing the initial costate $\lambda(t_0)$. Make it a **root-finding**
problem in that unknown:

1. Guess $\lambda(t_0)$.
2. Integrate the *coupled* Hamiltonian ODEs $(x, \lambda)$ forward to $t_f$
   (using $u^\star = \argmin_u H$ pointwise).
3. Evaluate the **residual** of the terminal/transversality conditions.
4. Adjust $\lambda(t_0)$ (Newton) to drive the residual to zero.

**Essence:** convert the BVP to root-finding on the *missing initial
conditions*. **Drawback:** extreme sensitivity — the Hamiltonian dynamics are
typically unstable in one direction, so tiny changes in $\lambda(t_0)$ blow up by
$t_f$ (ill-conditioned for long horizons).

### 1.3 Multiple shooting

Cure the sensitivity by **shortening** the integration intervals. Split
$[t_0,t_f]$ into $M$ subintervals with node values $s_j \approx (x,\lambda)(t_j)$
as **extra unknowns**:

1. Integrate independently on each subinterval starting from $s_j$.
2. Impose **continuity (matching) conditions** $s_{j+1} = \text{(end of interval } j)$
   plus the boundary conditions.
3. Solve the larger — but far better conditioned and **sparse / parallelizable**
   — root-finding system.

**Essence:** trade more variables for much better conditioning by never
integrating over the whole horizon at once.

### 1.4 Collocation (indirect)

Avoid forward integration altogether. Approximate $x(t)$ and $\lambda(t)$ by
**piecewise polynomials** on a mesh, and require the ODEs (state **and** costate)
to hold exactly at chosen **collocation points**:

1. Parametrize $x,\lambda$ by their values at mesh nodes.
2. Write **collocation/defect equations** forcing the polynomial derivatives to
   match $f$ and $-\partial H/\partial x$ at the collocation points.
3. Add the boundary conditions and solve the resulting **large sparse algebraic
   system** (Newton).

**Essence:** discretize the BVP into algebraic equations via polynomial
approximation — no time-stepping, excellent for stiff/sensitive problems.

---

## 2. Direct methods

These transcribe the OCP into an NLP

$$
\min_{w}\; \Phi(w) \quad \text{s.t.}\quad g(w) = 0,\; h(w) \le 0,
$$

where $w$ collects the discretized variables, $g$ the dynamics (defect)
constraints, $h$ the path/bound constraints. They differ in **what** is a
decision variable and **how** the dynamics enter.

### 2.1 Direct single shooting

Parametrize **only the control** (e.g. piecewise-constant $u_k$ on a grid). The
states are obtained by **forward simulation** as functions of the controls, so
the cost is a function of $w = (u_0, \dots, u_{N-1})$ alone:

$$
\min_{u_0,\dots,u_{N-1}}\; \Phi\big(x[u], u\big).
$$

**Essence:** "simulate inside the optimizer". Few variables, but **dense** and
**sensitive** (same blow-up as indirect shooting) for unstable/long-horizon
systems.

### 2.2 Direct multiple shooting (Bock)

Also introduce the **state values at interval boundaries** $s_k$ as decision
variables. Simulate each interval *independently* from $s_k$, then enforce
**continuity / defect constraints**

$$
s_{k+1} = \varphi(s_k, u_k) \quad\Longleftrightarrow\quad s_{k+1} - \varphi(s_k, u_k) = 0 .
$$

**Essence:** like indirect multiple shooting but on the NLP side — more
variables, **sparse & structured**, **parallel** interval simulations, robust to
instability. Bound and path constraints drop in naturally.

### 2.3 Direct collocation

Discretize **both states and controls** at the mesh, approximate the state by
polynomials, and replace the ODE by **collocation (defect) constraints** that
make the polynomial satisfy the dynamics at the collocation points — e.g.
**trapezoidal**

$$
x_{k+1} - x_k = \tfrac{h}{2}\big(f(x_k,u_k) + f(x_{k+1},u_{k+1})\big),
$$

or Hermite–Simpson / Gauss–Radau (pseudospectral). The integral cost becomes a
**quadrature**.

**Essence:** **no ODE integration at all** — the dynamics are algebraic
constraints. Produces a **large but very sparse** NLP that solvers (IPOPT, SNOPT)
handle efficiently; the most robust and popular general-purpose method.

!!! info "In practice"
    Real toolchains use **CasADi** (automatic differentiation + sparsity) with
    **IPOPT**, or dedicated packages (`acados`, GPOPS-II, Dymos). Below we build
    a direct-collocation NLP by hand and solve it with SciPy's SQP so it runs
    entirely in the browser.

---

## 3. Skills: direct collocation for a nonlinear system

We move a **Duffing oscillator** $\dot{x}_1 = x_2$,
$\dot{x}_2 = -x_1 - \tfrac12 x_1^3 + u$ from $x_0$ to the origin over a fixed
horizon, with a bounded input $|u| \le u_{\max}$, minimizing the control energy
$\int_0^T u^2\,\mathrm{d}t$. We use **trapezoidal direct collocation**: the
decision variables are the node states **and** controls; the dynamics are
imposed as trapezoidal **defect constraints**, solved with SQP (SLSQP). Change
`x0`, `umax`, `T`, or `N` and re-run.

```{.python .pyrun title="Direct (trapezoidal) collocation for the Duffing oscillator"}
import numpy as np
from scipy.optimize import minimize
import matplotlib.pyplot as plt

# --- Nonlinear plant: Duffing oscillator ------------------------------
def f(x, u):
    x1, x2 = x[0], x[1]
    return np.array([x2, -x1 - 0.5 * x1**3 + u])

# --- Problem set-up ---------------------------------------------------
N    = 30                 # collocation intervals  (N+1 nodes)
T    = 6.0                # fixed horizon
h    = T / N
x0   = np.array([1.5, 0.0])     # start state -- try changing!
xf   = np.array([0.0, 0.0])     # target state
umax = 1.2                      # control bound

nx = N + 1
def unpack(z):
    X = np.vstack([z[0:nx], z[nx:2*nx]])   # 2 x (N+1) states
    U = z[2*nx:3*nx]                        # N+1 controls
    return X, U

# Objective: control energy via the trapezoidal rule
def cost(z):
    _, U = unpack(z)
    return 0.5 * h * np.sum(U[:-1]**2 + U[1:]**2)

# Equality constraints: trapezoidal defects + boundary conditions
def equalities(z):
    X, U = unpack(z)
    d = []
    for k in range(N):
        fk  = f(X[:, k],   U[k])
        fk1 = f(X[:, k+1], U[k+1])
        d.append(X[:, k+1] - X[:, k] - 0.5 * h * (fk + fk1))   # = 0
    d = np.concatenate(d)
    bc = np.concatenate([X[:, 0] - x0, X[:, -1] - xf])         # boundary
    return np.concatenate([d, bc])

# Initial guess: straight line in state, zero control
z0 = np.zeros(3 * nx)
z0[0:nx]    = np.linspace(x0[0], xf[0], nx)
z0[nx:2*nx] = np.linspace(x0[1], xf[1], nx)

bounds = [(None, None)] * (2 * nx) + [(-umax, umax)] * nx
res = minimize(cost, z0, method='SLSQP', bounds=bounds,
               constraints=[{'type': 'eq', 'fun': equalities}],
               options={'maxiter': 400, 'ftol': 1e-9})

X, U = unpack(res.x)
t = np.linspace(0, T, nx)
print("converged      :", res.success)
print("cost  ∫u² dt   :", round(float(cost(res.x)), 4))
print("max |defect|   :", round(float(np.max(np.abs(equalities(res.x)))), 8))

# --- Plots ------------------------------------------------------------
fig, (a1, a2) = plt.subplots(1, 2, figsize=(10, 3.8))
a1.plot(t, X[0], 'o-', ms=3, label=r'$x_1$ (position)')
a1.plot(t, X[1], 's-', ms=3, label=r'$x_2$ (velocity)')
a1.set_xlabel('time $t$'); a1.set_title('Optimal trajectory'); a1.legend()

a2.step(t, U, where='mid', color='crimson', label=r'$u^\star(t)$')
a2.axhline(umax, ls='--', lw=0.8, color='gray')
a2.axhline(-umax, ls='--', lw=0.8, color='gray')
a2.set_xlabel('time $t$'); a2.set_title('Optimal control (bounded)'); a2.legend()
plt.tight_layout()
```

!!! tip "Things to try"
    - **Tighten the bound** (`umax = 0.6`): the control saturates for longer and
      the cost rises — and for too small a bound the problem becomes infeasible.
    - **Shorten the horizon** (`T = 3`): more aggressive control is needed.
    - **Refine the mesh** (`N = 60`): the defect constraints are satisfied on a
      finer grid; the trajectory barely changes — a sign the discretization has
      converged.
    - Swap `f` for any other nonlinear dynamics — direct collocation needs only
      to *evaluate* $f$, never to integrate it.

---

## Summary

| Method | Decision variables | Dynamics enforced by | Note |
| --- | --- | --- | --- |
| Gradient (indirect) | control trajectory | fwd/bwd sweeps | first-order, slow |
| Single shooting | $\lambda(t_0)$ | forward integration | sensitive |
| Multiple shooting | node $(x,\lambda)$ | per-interval integration + matching | better conditioned |
| Collocation (indirect) | node $(x,\lambda)$ | polynomial defect eqs | no integration |
| Direct single shooting | controls | forward simulation | few vars, sensitive |
| Direct multiple shooting | controls + node states | defect constraints | sparse, robust, parallel |
| **Direct collocation** | states **+** controls | collocation/defect constraints | large sparse NLP, most popular |
