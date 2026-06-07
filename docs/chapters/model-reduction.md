# Model Order Reduction

!!! abstract "Learning goals"

    === "Knowledge (remember & understand)"

        1. Explain truncation of a state-space model.
        2. Explain residualization of a state-space model.
        3. Explain balanced realization and balanced reduction (truncation or residualization).

    === "Skills (apply the knowledge)"

        - Reduce the order of a provided high-order LTI system using a suitable software package/library.

---

## 1. Truncation

Given a full-order state-space model with the state partitioned as $x = (x_1, x_2)$:

$$
\dot{x} = \begin{bmatrix} A_{11} & A_{12} \\ A_{21} & A_{22} \end{bmatrix} x + \begin{bmatrix} B_1 \\ B_2 \end{bmatrix} u, \qquad y = \begin{bmatrix} C_1 & C_2 \end{bmatrix} x + Du,
$$

**truncation** simply deletes the sub-state $x_2$, retaining the reduced realization $(A_{11},\, B_1,\, C_1,\, D)$.

The key frequency-domain property is that the truncated model matches the original at **high frequency** ($\omega \to \infty$), and therefore faithfully reproduces the **initial transient** response. However, truncation generally does **not** match the DC gain. This makes truncation the preferred choice when the discarded states are fast or high-frequency, so that their steady-state contribution is negligible.

!!! note "Stability is not automatic"
    Truncation of an arbitrary stable realization need not yield a stable reduced model. Balanced truncation (§4) guarantees preservation of stability.

---

## 2. Residualization (Singular Perturbation)

**Residualization** takes a different approach: instead of deleting $x_2$, its derivative is set to zero, $\dot{x}_2 = 0$, modelling $x_2$ as a quasi-static (infinitely fast) state. Solving the algebraic equation

$$
0 = A_{21} x_1 + A_{22} x_2 + B_2 u \quad \Rightarrow \quad x_2 = -A_{22}^{-1}(A_{21} x_1 + B_2 u),
$$

and substituting back yields the reduced-order matrices:

$$\boxed{
\begin{aligned}
A_r &= A_{11} - A_{12} A_{22}^{-1} A_{21}, \\
B_r &= B_1  - A_{12} A_{22}^{-1} B_2, \\
C_r &= C_1  - C_2  A_{22}^{-1} A_{21}, \\
D_r &= D    - C_2  A_{22}^{-1} B_2.
\end{aligned}
}$$

Residualization matches the original system **exactly at DC / steady state** ($\omega = 0$) because the fast dynamics are effectively in equilibrium at low frequencies. At high frequencies the approximation deteriorates. This makes residualization the preferred choice when the discarded states are fast and steady-state accuracy is important.

!!! info "Name origins"
    The term *residualization* comes from retaining the residues of the slow modes while algebraically eliminating the fast ones. In control engineering it is also called the *singular perturbation approximation* (SPA).

---

## 3. Balanced Realization

The choice of which states to discard should reflect how **controllable** and **observable** each state is — a state that is hard to excite from the input *and* hard to observe at the output contributes little to the input–output map and is a good candidate for removal.

**Gramians.** The controllability Gramian $W_c \succ 0$ and observability Gramian $W_o \succ 0$ are the unique solutions to the Lyapunov equations

$$
A W_c + W_c A^{\transpose} + B B^{\transpose} = 0, \qquad A^{\transpose} W_o + W_o A + C^{\transpose} C = 0.
$$

**Balanced realization.** A coordinate transformation $x = T \tilde{x}$ is called a *balancing transformation* if in the new coordinates both Gramians are equal and diagonal:

$$
\tilde{W}_c = \tilde{W}_o = \Sigma = \diag(\sigma_1 \ge \sigma_2 \ge \cdots \ge \sigma_n > 0).
$$

The diagonal entries $\sigma_i$ are the **Hankel singular values** (HSVs). Each $\sigma_i$ measures the joint input–output "energy" associated with the $i$-th balanced state: it is the geometric mean of how controllable and how observable that state is. States with small $\sigma_i$ are weakly controllable *and* weakly observable — they contribute little to the transfer function and are safe to eliminate.

!!! tip "Computing HSVs"
    The Hankel singular values equal $\sigma_i = \sqrt{\lambda_i(W_c W_o)}$, the square roots of the eigenvalues of the product of the two Gramians. Most software computes them via a Cholesky–SVD procedure for numerical stability.

---

## 4. Balanced Reduction

The workflow is: **balance first, then truncate or residualize** the states corresponding to the $n - r$ smallest Hankel singular values, retaining the $r$ states with the largest $\sigma_i$.

```mermaid
flowchart LR
    full["Full system\n(A, B, C, D)\norder n"]
    balance["Balance\n(find T)\nW_c = W_o = Σ"]
    partition["Partition balanced state\nx = [x₁ ; x₂]\nkeep r, discard n−r"]
    trunc["Balanced Truncation\ndrop x₂\n(A₁₁, B₁, C₁, D)"]
    resid["Balanced Residualization\nset ẋ₂ = 0\n(Aᵣ, Bᵣ, Cᵣ, Dᵣ)"]
    hf["Matches high freq.\n/ initial transient"]
    dc["Matches DC gain\n/ steady state"]

    full --> balance --> partition
    partition --> trunc --> hf
    partition --> resid --> dc
```

Both balanced truncation and balanced residualization **preserve stability** (provided the original system is stable) and both satisfy the a priori $\norm{\cdot}_\infty$ error bound:

$$\boxed{\ \norm{G - \hat{G}}_\infty \le 2 \sum_{i=r+1}^{n} \sigma_i \ }$$

The bound is twice the sum of the discarded Hankel singular values. This gives a certificate on the worst-case frequency-domain error *before* computing the reduced model.

!!! success "Software"
    - **MATLAB**: `balreal` (compute balanced realization), `balred` (automated balanced reduction).
    - **Python**: `control.balred`, `control.balanced_reduction` (from the `python-control` package).
    - **Julia**: `ControlSystems.baltrunc`.

---

## 5. Comparison: Truncation vs. Residualization

| Property | Balanced Truncation | Balanced Residualization |
|---|---|---|
| DC gain ($\omega = 0$) | Generally does **not** match | Matches **exactly** |
| High-frequency ($\omega \to \infty$) | Matches (same $D$ matrix) | Generally does **not** match |
| Initial transient | Reproduced well | May differ |
| Stability preserved | Yes (balanced) | Yes (balanced) |
| $\norm{G-\hat G}_\infty$ bound | $2\sum_{i>r}\sigma_i$ | $2\sum_{i>r}\sigma_i$ |
| Best suited for | Fast discarded states, transient-dominated problems | Fast discarded states, steady-state-dominated problems |

---

## 6. Example: Balanced Truncation vs. Residualization

The cell below constructs an 8th-order system built from four lightly-damped oscillatory modes, computes the Hankel singular values by hand, and compares the frequency responses of the balanced-truncated and balanced-residualized 4th-order models.

```{.python .pyrun title="Balanced truncation vs residualization of an 8th-order system"}
import numpy as np
import scipy.linalg as la
import matplotlib.pyplot as plt

# --- High-order stable system: 4 lightly-damped modes (order n = 8) ----
freqs = [1.0, 3.0, 7.0, 15.0]; zetas = [0.05, 0.04, 0.03, 0.02]
A = np.zeros((8, 8)); B = np.zeros((8, 1)); C = np.zeros((1, 8))
for i, (wn, ze) in enumerate(zip(freqs, zetas)):
    A[2*i:2*i+2, 2*i:2*i+2] = [[0.0, 1.0], [-wn**2, -2*ze*wn]]
    B[2*i+1, 0] = 1.0; C[0, 2*i] = 1.0 / (i + 1)

# --- Controllability / observability Gramians and balancing -----------
Wc = la.solve_continuous_lyapunov(A, -B @ B.T)
Wo = la.solve_continuous_lyapunov(A.T, -C.T @ C)
Lc = np.linalg.cholesky(Wc + 1e-12 * np.eye(8))
U, sv, _ = np.linalg.svd(Lc.T @ Wo @ Lc)
hsv = np.sqrt(sv)                                  # Hankel singular values
Tb  = Lc @ U @ np.diag(hsv**-0.5)                  # balancing transform
Tbi = np.diag(hsv**-0.5) @ U.T @ Lc.T
Ab, Bb, Cb = Tbi @ A @ Tb, Tbi @ B, C @ Tb
print("Hankel singular values:", np.round(hsv, 3))
print("balanced-reduction error bound  2*sum(sigma_i, i>r) =", round(2 * hsv[4:].sum(), 4))

r = 4                                               # keep r states
# Balanced TRUNCATION: keep the r most controllable/observable states
At, Bt, Ct = Ab[:r, :r], Bb[:r], Cb[:, :r]
# Balanced RESIDUALIZATION (singular perturbation): set d/dt(x2)=0
A11, A12, A21, A22 = Ab[:r, :r], Ab[:r, r:], Ab[r:, :r], Ab[r:, r:]
B1, B2, C1, C2     = Bb[:r], Bb[r:], Cb[:, :r], Cb[:, r:]
A22i = np.linalg.inv(A22)
Ar = A11 - A12 @ A22i @ A21; Br = B1 - A12 @ A22i @ B2
Cr = C1 - C2 @ A22i @ A21;   Dr = -float((C2 @ A22i @ B2).item())

w = np.logspace(-1, 2, 500)
def frf(A, B, C, D=0.0):
    I = np.eye(A.shape[0])
    return np.array([(C @ np.linalg.inv(1j*wi*I - A) @ B + D).item() for wi in w])
Gf, Gt, Gr = frf(A, B, C), frf(At, Bt, Ct), frf(Ar, Br, Cr, Dr)
print("DC gain  full=%.3f  trunc=%.3f  resid=%.3f  (residualization matches DC)"
      % (abs(Gf[0]), abs(Gt[0]), abs(Gr[0])))

fig, (a1, a2) = plt.subplots(1, 2, figsize=(10, 3.8))
a1.semilogx(w, 20*np.log10(np.abs(Gf)), 'k', lw=2, label='full (n=8)')
a1.semilogx(w, 20*np.log10(np.abs(Gt)), '--', label=f'truncation (r={r})')
a1.semilogx(w, 20*np.log10(np.abs(Gr)), ':', lw=2, label=f'residualization (r={r})')
a1.set_xlabel('rad/s'); a1.set_ylabel('|G| [dB]'); a1.legend(fontsize=8); a1.set_title('Frequency response')
a2.semilogy(range(1, 9), hsv, 'o-'); a2.set_xlabel('state index'); a2.set_title('Hankel singular values')
plt.tight_layout()
```

!!! tip "Things to try"
    - Change `r` (e.g. try `r = 2` or `r = 6`) and observe how the error bound `2*sum(sigma_i, i>r)` changes.
    - Notice that **residualization always matches the DC gain** of the full model exactly, while **truncation matches the high-frequency peaks** — the two methods complement each other depending on your bandwidth of interest.
