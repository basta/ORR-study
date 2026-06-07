# Free Final Time, Pontryagin's Maximum Principle & Time-Optimal Control

!!! abstract "Learning goals"

    === "Knowledge (remember & understand)"

        1. Discuss how the Euler–Lagrange necessary conditions change when the
           **final time is free**, in two cases: (a) the **final state is free**,
           and (b) the final state must lie on a **(hyper)surface**.
        2. Explain the essence of **Pontryagin's maximum principle**; give the
           full first-order necessary conditions using it **in place of the
           stationarity equation**.
        3. Sketch the derivation of **time-optimal control of the double
           integrator** with a bounded input — **bang-bang control**. Discuss the
           controller's key properties, the **practical implementation issues**,
           and **heuristics** to compensate them.

    === "Skills (apply the knowledge)"

        - Design a **constrained optimal (possibly minimum-time)** controller for
          a continuous-time system by invoking **Pontryagin's maximum principle**.

---

## 1. Relaxing the final time — extra transversality conditions

So far $t_f$ was fixed. If $t_f$ is **free**, the first variation acquires an
extra term proportional to $\delta t_f$. For a cost
$J = h\big(x(t_f), t_f\big) + \int_{t_0}^{t_f} L\,\mathrm{d}t$, the boundary term
that must vanish is

$$
\Big[\frac{\partial h}{\partial x} - \lambda\Big]_{t_f}^{\!\transpose}\!\delta x_f
\;+\;
\Big[\,H + \frac{\partial h}{\partial t}\,\Big]_{t_f}\delta t_f \;=\; 0 .
$$

The interior conditions (state ODE, costate ODE $\dot\lambda = -\partial H/\partial x$,
and the stationarity/PMP condition) are **unchanged** — only the **endpoint
conditions** change, according to which variations $\delta x_f, \delta t_f$ are
free.

### Case (a) — final state free, final time free

$\delta x_f$ and $\delta t_f$ are independent and arbitrary, so **both** brackets
vanish:

$$
\lambda(t_f) = \frac{\partial h}{\partial x}\big(x(t_f), t_f\big),
\qquad
H(t_f) + \frac{\partial h}{\partial t}(t_f) = 0 .
$$

If $h$ has no explicit time dependence (e.g. $h = h(x)$ or $h \equiv 0$), the
second condition reduces to the **"Hamiltonian vanishes at the end"** condition
$H(t_f) = 0$.

### Case (b) — final state on a (hyper)surface, final time free

Let the target be the manifold $\mathcal{S} = \{x : m(x) = 0\}$ with
$m : \RR^n \to \RR^p$. Now $\delta x_f$ is **not** arbitrary: it must be
**tangent** to $\mathcal{S}$, i.e. $\dfrac{\partial m}{\partial x}\,\delta x_f = 0$.
The transversality conditions become

$$
\boxed{\;
\lambda(t_f) = \frac{\partial h}{\partial x} + \Big(\frac{\partial m}{\partial x}\Big)^{\!\transpose}\!\nu,
\qquad
m\big(x(t_f)\big) = 0,
\qquad
H(t_f) + \frac{\partial h}{\partial t} = 0 ,
\;}
$$

for some multiplier $\nu \in \RR^p$. **Geometrically:** $\lambda(t_f) - \partial h/\partial x$
is **orthogonal** to the target surface (it lies in the normal space). With
$h \equiv 0$ this is the classic *transversality* statement: the costate is
**normal** to $\mathcal{S}$ at the terminal point.

!!! note "Summary of the endpoint zoo"
    | $t_f$ | terminal state | conditions added at $t_f$ |
    | --- | --- | --- |
    | fixed | fixed | $x(t_f)=x_f$ |
    | fixed | free | $\lambda(t_f)=\partial h/\partial x$ |
    | free | free | $\lambda(t_f)=\partial h/\partial x$ **and** $H(t_f)+\partial h/\partial t=0$ |
    | free | on $\mathcal{S}$ | $\lambda(t_f)-\partial h/\partial x \perp \mathcal{S}$, $m(x(t_f))=0$, $H(t_f)+\partial h/\partial t=0$ |

---

## 2. Pontryagin's maximum principle

The stationarity condition $\partial H/\partial u = 0$ assumes the optimal $u$ is
**interior** to the admissible set. When the control is **constrained**,
$u(t) \in U$ (e.g. $|u| \le u_{\max}$), the optimum often lies on the
**boundary** of $U$, where the gradient need not vanish. Pontryagin's principle
replaces stationarity by a **pointwise global optimization** of the Hamiltonian.

!!! quote "Essence of the principle"
    Along an optimal trajectory, the optimal control at each instant
    **minimizes the Hamiltonian** over the entire admissible set:
    $$
    u^\star(t) = \argmin_{u \in U}\; H\big(x^\star(t), u, \lambda^\star(t), t\big).
    $$
    It is a *necessary* condition, valid for **bounded / constrained** controls,
    where the classical $\partial H/\partial u = 0$ fails.

!!! info "A note on the name (sign convention)"
    Pontryagin originally defined $\mathcal{H} = -L + \lambda\transpose f$ and
    **maximized** it — hence *maximum* principle. With the minimization
    convention $H = L + \lambda\transpose f$ used here, maximizing $\mathcal{H}$
    is the same as **minimizing $H$**. The two are equivalent; only the sign of
    $\lambda$/$H$ differs.

### Full necessary conditions via PMP

$$
\boxed{
\begin{aligned}
\text{State:} \quad & \dot{x} = \frac{\partial H}{\partial \lambda} = f(x, u, t), && x(t_0)=x_0, \\[4pt]
\text{Costate:} \quad & \dot{\lambda} = -\frac{\partial H}{\partial x}, && \text{+ transversality at } t_f, \\[4pt]
\text{Minimum principle:} \quad & H(x^\star, u^\star, \lambda^\star, t) \le H(x^\star, u, \lambda^\star, t)\;\; \forall u \in U, \\[4pt]
\text{(free } t_f \text{):} \quad & H(t_f) = 0, \quad\text{and } H \equiv \text{const along optimal trajectory if autonomous.}
\end{aligned}}
$$

The minimum-principle line **replaces** the stationarity equation; everything
else (the two ODEs and the boundary conditions of Section 1) carries over.

---

## 3. Time-optimal control of the double integrator — bang-bang

**Problem.** Bring the double integrator to the origin in **minimum time** with a
bounded input:

$$
\dot{x}_1 = x_2, \quad \dot{x}_2 = u, \quad |u| \le 1,
\qquad J = \int_0^{t_f} 1\,\mathrm{d}t = t_f \;\to\; \min,
\quad x(t_f) = 0 .
$$

**Hamiltonian** (here $L = 1$, $f = (x_2, u)$):

$$
H = 1 + \lambda_1 x_2 + \lambda_2 u .
$$

**Costate equations:**

$$
\dot{\lambda}_1 = -\frac{\partial H}{\partial x_1} = 0, \qquad
\dot{\lambda}_2 = -\frac{\partial H}{\partial x_2} = -\lambda_1
\;\Longrightarrow\;
\lambda_1 = \text{const}, \quad \lambda_2(t) = \lambda_2(0) - \lambda_1 t .
$$

**Minimum principle.** $H$ is *linear* in $u$ with coefficient $\lambda_2$, so

$$
u^\star(t) = -\operatorname{sign}\big(\lambda_2(t)\big) \in \{-1, +1\}.
$$

Since $\lambda_2(t)$ is **affine in $t$**, it changes sign **at most once** —
the control is **bang-bang with at most one switch**.

### The switching curve (feedback form)

Each extremal is an arc of a parabola ($x_1 = \pm \tfrac12 x_2^2 + c$). The arcs
that hit the origin form the **switching curve**

$$
\gamma:\quad x_1 + \tfrac12\, x_2\, |x_2| = 0 .
$$

Define the **switching function** $s(x) = x_1 + \tfrac12 x_2 |x_2|$. The
time-optimal control in **state-feedback** form is

$$
\boxed{\;
u^\star =
\begin{cases}
-1, & s(x) > 0,\\[2pt]
+1, & s(x) < 0,\\[2pt]
-\operatorname{sign}(x_2), & s(x) = 0 \ \text{(slide along } \gamma \text{ to the origin)}.
\end{cases}
\;}
$$

```mermaid
flowchart TD
    M["measure state (x₁, x₂)"] --> S["compute s = x₁ + ½·x₂·|x₂|"]
    S -->|"s > 0"| A["u = −1"]
    S -->|"s < 0"| B["u = +1"]
    S -->|"s = 0"| C["on γ: u = −sign(x₂) → slide to origin"]
```

### Key properties

- **Bang-bang**: the control only ever takes its extreme values $\pm u_{\max}$.
- **At most one switch** for the double integrator (because $\lambda_2$ is
  affine); more generally, an $n$-th order chain gives at most $n-1$ switches.
- **State feedback**: although derived from open-loop costates, it collapses to a
  *feedback law* via the switching curve — a genuine controller, not a schedule.
- **Minimum time**: no admissible control reaches the origin faster.

### Practical issues & heuristics

!!! warning "Implementation problems"
    - **Chattering**: near $\gamma$, measurement noise, sampling, and actuator
      delay flip $\operatorname{sign}(s)$ rapidly, causing high-frequency
      switching and actuator wear.
    - **Model sensitivity**: the exact curve $\gamma$ depends on the model; under
      mismatch the trajectory overshoots and re-switches, never settling exactly.
    - **Infinite-gain ideal**: the law demands instantaneous, exact switching.

!!! tip "Heuristics to compensate"
    - **Boundary layer / dead-zone** around $\gamma$: stop switching inside a thin
      band to kill chatter.
    - **Bang-bang far, linear near**: switch to an **LQR / PD** controller once
      the state is close to the origin (a *proximate time-optimal* controller,
      **PTOS**) — fast far away, smooth and chatter-free near the target.
    - **Hysteresis** on the switching decision to enforce a minimum dwell time.

---

## 4. Skills: a minimum-time controller via Pontryagin

The cell implements the **bang-bang state-feedback** law above and simulates it
from several initial conditions, drawing the phase plane with the switching curve
$\gamma$. Each trajectory makes (at most) one switch onto $\gamma$ and slides to
the origin. Change the initial conditions or `umax`.

```{.python .pyrun title="Time-optimal bang-bang control of the double integrator"}
import numpy as np
import matplotlib.pyplot as plt

umax = 1.0

def switch_function(x1, x2):
    return x1 + 0.5 * x2 * abs(x2)        # s(x);  curve gamma is s = 0

def control(x1, x2):
    s = switch_function(x1, x2)
    if abs(s) < 1e-6:                      # on the switching curve: slide in
        return -umax * np.sign(x2) if x2 != 0 else 0.0
    return -umax * np.sign(s)

def simulate(x0, dt=0.002, Tmax=15.0):
    x1, x2 = x0
    xs, us, ts = [(x1, x2)], [], [0.0]
    for k in range(int(Tmax / dt)):
        u = control(x1, x2)
        x1 += dt * x2
        x2 += dt * u
        us.append(u); xs.append((x1, x2)); ts.append((k + 1) * dt)
        if abs(x1) < 1e-2 and abs(x2) < 1e-2:   # reached origin
            break
    return np.array(xs), np.array(us), np.array(ts)

fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10, 4))

# --- Phase plane with switching curve and trajectories ----------------
v = np.linspace(-3, 3, 400)
ax1.plot(-0.5 * v * np.abs(v), v, 'k--', lw=1.5, label=r'switching curve $\gamma$')
inits = [(2.0, 0.0), (-2.5, 1.0), (1.5, 2.0), (-1.0, -2.0)]
for x0 in inits:
    xs, us, ts = simulate(x0)
    ax1.plot(xs[:, 0], xs[:, 1], label=f'$x_0=${x0},  $t_f$≈{ts[-1]:.2f}')
ax1.plot(0, 0, 'ko', ms=5)
ax1.set_xlabel(r'$x_1$ (position)'); ax1.set_ylabel(r'$x_2$ (velocity)')
ax1.set_title('Phase plane: bang-bang to the origin'); ax1.legend(fontsize=7)

# --- Time histories for one initial condition -------------------------
xs, us, ts = simulate((2.0, 0.0))
ax2.plot(ts, xs[:, 0], label=r'$x_1$')
ax2.plot(ts, xs[:, 1], label=r'$x_2$')
ax2.step(ts[:-1], us, where='post', color='crimson', label=r'$u$ (bang-bang)')
ax2.set_xlabel('time $t$'); ax2.set_title('One switch, then to rest'); ax2.legend(fontsize=8)

plt.tight_layout()
```

The cell below shows the **chattering** problem under measurement noise and the
**boundary-layer + linear-near-origin** heuristic that fixes it.

```{.python .pyrun .collapsed title="Chattering and the boundary-layer / PTOS heuristic"}
import numpy as np
import matplotlib.pyplot as plt

umax, dt, T = 1.0, 0.01, 12.0
rng_phase = 0.0   # deterministic-ish noise via a fixed sinusoid (no RNG needed)

def s_of(x1, x2):
    return x1 + 0.5 * x2 * abs(x2)

def pure_bangbang(x1, x2):
    return -umax * np.sign(s_of(x1, x2))

def ptos(x1, x2, band=0.15):
    """Bang-bang far from gamma; blend to a PD law inside a boundary layer."""
    s = s_of(x1, x2)
    if abs(s) > band:
        return -umax * np.sign(s)
    u = -(2.0 * x1 + 2.6 * x2)                 # PD / LQR-like near origin
    return float(np.clip(u, -umax, umax))

def run(law, noise=0.08):
    x1, x2 = 2.0, 0.0
    xs, us, ts = [(x1, x2)], [], [0.0]
    for k in range(int(T / dt)):
        n = noise * np.sin(57.0 * k * dt)      # reproducible "measurement noise"
        u = law(x1 + n, x2 + n)
        x1 += dt * x2; x2 += dt * u
        xs.append((x1, x2)); us.append(u); ts.append((k + 1) * dt)
    return np.array(xs), np.array(us), np.array(ts)

fig, (a1, a2) = plt.subplots(1, 2, figsize=(10, 3.8), sharey=False)
for law, name, ax in [(pure_bangbang, 'pure bang-bang', a1),
                      (ptos, 'boundary-layer + PD (PTOS)', a2)]:
    xs, us, ts = run(law)
    ax.step(ts[:-1], us, where='post', color='crimson', lw=0.8)
    ax.set_title(name); ax.set_xlabel('time $t$'); ax.set_ylabel('control $u$')
    ax.set_ylim(-1.4, 1.4)
plt.suptitle('Noise near the switching curve: chattering vs the heuristic fix')
plt.tight_layout()
```

---

## Summary

| | Stationarity (interior) | Pontryagin (constrained) |
| --- | --- | --- |
| Optimal-$u$ condition | $\partial H/\partial u = 0$ | $u^\star = \argmin_{u\in U} H$ |
| Handles bounds $u\in U$? | no | **yes** |
| Free $t_f$ adds | $H(t_f)=0$ (+ $\partial h/\partial t$) | same |
| Double integrator, min-time | — | **bang-bang**, $\le 1$ switch, switching curve $\gamma$ |
