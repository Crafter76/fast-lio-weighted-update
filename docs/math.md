# Weighted iterated update: derivation

## Model

Let `x ∈ R^n` (`n = 23` for FAST-LIO's `state_ikfom`), `x0` the propagated
state and `P` its covariance. The measurement callback returns `m` residuals
`h ∈ R^m` and the Jacobian `H ∈ R^{m×12}` of the point-to-plane model. The
update embeds `H` into the full state as `H̄ = [H 0]` (`m × n`), because the
point-to-plane residual does not depend on velocity, biases or gravity.

Upstream FAST-LIO solves the linearized MAP problem

```
x* = argmin (x - x0)ᵀ P⁻¹ (x - x0) + hᵀ R⁻¹ h,     R = LASER_POINT_COV · I
```

with the iterated error-state form `δ = x ⊟ x0` (`boxminus` on the manifold).

## Weights

Give every measurement an inverse-variance weight `w_i ∈ [0, 1]`:

```
R_eff = R · diag(1 / w_i) = R W⁻¹,     W = diag(w_i)
```

so `w_i = 1` is the nominal measurement, `w_i = 0.25` doubles its standard
deviation, `w_i = 0` removes it. The posterior information matrix is

```
Λ = P⁻¹ + H̄ᵀ W H̄ / R.
```

## Gain form (`n > m`, FAST-LIO's default branch)

```
K = P H̄ᵀ (H̄ P H̄ᵀ + R W⁻¹)⁻¹
```

This is the Woodbury identity applied to `Λ`:

```
Λ⁻¹ H̄ᵀ W / R = P H̄ᵀ (R I + W H̄ P H̄ᵀ)⁻¹ W
             = P H̄ᵀ (H̄ P H̄ᵀ + R W⁻¹)⁻¹.
```

### Square-root evaluation

`W⁻¹` is singular as soon as a weight is zero, so the patch evaluates the gain
with `W^{1/2}`:

```
H̃ = W^{1/2} H̄
S = H̃ P H̃ᵀ + R I                        (m × m, SPD)
K = P H̃ᵀ S⁻¹ W^{1/2}
```

`S` is SPD for any `w_i ≥ 0` (the diagonal `R I` keeps it regular), and the
`w_i = 0` rows contribute nothing. Cost is the same as upstream, which also
inverts an `m × m` matrix.

With `W = I` the two expressions coincide with the original code:

```
P H̄ᵀ (H̄ P H̄ᵀ/R + I)⁻¹ / R = P H̄ᵀ (H̄ P H̄ᵀ + R I)⁻¹,
```

which is why an empty weight vector keeps the upstream numerics.

## Information form (`n ≤ m`)

The patch's second branch uses `R P⁻¹ + H̄ᵀ W H̄`:

```
Λ_R = R P⁻¹ + H̄ᵀ W H̄ = R Λ
K_h = Λ_R⁻¹ H̄ᵀ W h
K_x = Λ_R⁻¹ H̄ᵀ W H̄
```

so `δ = K_h + (K_x - I) δ_new`, identical to the MAP solution scaled by `R`.
The weighted variant is dense by design: `H̄ᵀ W H̄` has no sparse shortcut, and
FAST-LIO's default configuration (`n = 23 > m`) never enters this branch.

## Robust kernels (IRLS)

For a residual `h_i` the standardized residual is

```
z_i = |h_i| / σ_i,     σ_i = σ / sqrt(w_i),   σ = sqrt(R),
```

and the kernel multiplies the prior weight:

| Kernel | Weight factor |
|---|---|
| Huber, threshold `k` | `min(1, k / z_i)` |
| Cauchy, parameter `k` | `1 / (1 + (z_i / k)²)` |

IRLS replaces `w_i` by `w_i · kernel(z_i)` and re-solves. Because the residual
changes with the state, the weights are recomputed inside every iteration of
`update_iterated_dyn_share_modified`, after `h_dyn_share` refreshes `h` and `H`.

The factor never exceeds 1, so the robust pass can only down-weight relative to
the caller's policy. Huber keeps the cost convex; Cauchy is redescending and
therefore, as usual for IRLS, may have local minima.

## Weight versus sigma scaling

When a policy is expressed as "the lidar sigma is multiplied by `s`", the
corresponding weight is

```
w = 1 / s²,
```

because the patch divides the covariance: `R / w = R s²`.
For the chapter 4 experiments (`SIG · s`), `s = 10` is `w = 0.01`.

## Numerical notes

* Weights are clamped to `[0, 1]`; NaN and negative values become 0.
* A weight vector whose size differs from the number of residuals is ignored,
  so an upstream-style callback keeps working unchanged.
* The default (empty weights, no kernel) path is bit-identical to upstream: the
  original expression is executed verbatim.
* The weighted path is dense. `H̄ᵀ W H̄` has no sparse shortcut, and
  `USE_sparse` is not a working configuration of this function in upstream
  `esekfom.hpp`: its sparse branch references undeclared `K_`, `P_inv` and
  `HTH`, so a `-DUSE_sparse` build fails before reaching the weighted code.
  FAST-LIO never defines the macro.
