# Control design

How the visual error reacts to robot motion, which three controllers are built on
that model, what can be proved, and what cannot. Code:
[`controllers.py`](../src/turtlebot3_color_follower/turtlebot3_color_follower/controllers.py).

## 1. Quantities

| Symbol | Meaning | Source in this project |
|---|---|---|
| `v`, `ω` | robot forward speed, yaw rate; `ω > 0` turns left | command |
| `X`, `Y` | target position in the camera frame: forward, left | not measured by the robot |
| `T` | tan(half the horizontal field of view) = tan(0.5428) = 0.603 | camera model |
| `e` | `(u - w/2) / (w/2)`, normalized horizontal image error; `e > 0` is right of centre | measured |
| `l` | camera distance ahead of the wheel axis, 0.076 m | robot model |
| `A` | contour area / image area | measured |

Things that are easily confused:

- **Target bearing** `β = atan(Y/X)` is an angle; **image error** `e = -tan(β)/T` is its projection.
- **Apparent area** is not depth. For a sphere of known radius `A ∝ 1/X²`, but it is used only
  as an image-based "close enough" signal. No metric distance is claimed.
- **Odometry** here is what Gazebo's drive plugin publishes on `/odom`, not an encoder measurement.
  **Ground truth** is Gazebo's `/gazebo/model_states`.
  Evaluation uses ground truth for motion; the controller never sees it.

## 2. Error dynamics

Pinhole projection, target on the camera's horizontal axis plane: `e = -Y / (X T)`.

A robot with a camera at distance `l` ahead of its axis sees a static target move as

    Ẋ = -v + ω Y
    Ẏ = -ω X - ω l

Let `q = Y/X = -e T`. Then

    q̇ = (Ẏ X - Y Ẋ) / X² = -ω (1 + q² + l/X) + v q / X

and because `e = -q/T`:

    ė = b(e, X) ω + (v/X) e           b(e, X) = (1 + (eT)² + l/X) / T

**Sign check.** `b > 0`: turning left (`ω > 0`) moves the target right in the image
(`ė > 0`). So the stabilising feedback is *negative*: `ω ≈ -K e`. Unit tests check the sign
of each controller, and the latency experiment checks it in Gazebo on every run.

**Size of the terms.** At `e = 0`, `b ≈ 1/T = 1.66`. At the image edge it is 36 % larger.
The lever term `l/X` is 3 % at 2.5 m and 5 % at 1.5 m. The approach term `(v/X) e` is
*destabilising* (an uncorrected error grows as the robot gets closer), but small:
at 0.12 m/s and 1.5 m it is 0.08·e, against a feedback of about 3.6·e.

**What matters most:** `ω` appears in `ė` directly. The plant has **relative degree one**.

Assumptions: static target, flat floor, no roll/pitch, no lens distortion, centroid of the
visible blob equals the projected centre, and `ω` follows its command. Section 6 lists what
happens when they fail.

## 3. The original law, and why it was replaced

    s = ė + λ e
    ω = -k_s tanh(s/φ) - k_eq e        λ = 1.5, k_s = 0.5, φ = 0.1, k_eq = 0.3

- `s = ė + λe` is the usual surface for a *relative-degree-two* plant, such as a
  position error driven by a force. Here `ω` already determines `ė`, so `s` contains the effect
  of the control itself instead of being steered by it.
- In discrete time `ė` was a finite difference over the last sample, so it mostly
  reflected the *previous* command: `ė_k ≈ b ω_{k-1}`. Inside the boundary layer this gives
  `ω_k ≈ -(k_s/φ) b ω_{k-1} + … = -8.3 ω_{k-1} + …`. A factor of magnitude above 1 with
  a negative sign means growing, alternating commands, until `tanh` limits them.
- That is what the simulation shows: run in the current environment, the original node
  alternates between about ±0.5 rad/s, 5 to 6 sign changes per second
  ([figure](figures/before_after.png)).
- `k_eq e` is a proportional term. It was not derived from `ṡ = 0`, so it is not an
  equivalent control.

## 4. The three controllers

All take `(e, image timestamp)` and return `ω` limited to ±0.6 rad/s. `dt` is always the time
between two images. A repeated image changes nothing. A gap over 0.5 s restarts the controller.

### P

    ω = -Kp e

Closed loop near zero: `ė = -b Kp e`, a first-order decay with time constant `1/(b Kp)` = 0.27 s.
With a constant disturbance `d` on `ω`, equilibrium needs `Kp e = d`, so an offset
**`e = d/Kp`** remains. For d = 0.15 and Kp = 2.2 that predicts 0.068.

### PD

    ω = -Kp e - Kd D,     D = de/dt through a 0.1 s low-pass filter

On a first-order plant the derivative does not add damping that was missing; there is no
second state to damp. It acts like extra "inertia": the closed loop becomes `(1 + b Kd) ė = -b Kp e`
at low frequency, hence *slower*. It leaves the same offset `d/Kp`. It is included because it is the
standard baseline, and because it shows what the derivative does and does not do here.

### SMC with integral surface

For a relative-degree-one plant the simplest surface is `s = e`, but then
`ω = -k tanh(e/φ)` is nothing more than a saturated P controller. The integral surface adds
something useful:

    s(t) = e(t) - e(0) + λ ∫ e dτ

**Meaning.** `ṡ = ė + λe`. So `s = const` is exactly the wanted behaviour `ė = -λe`, and `s`
accumulates every deviation from it. `s(0) = 0`: the system starts on the surface.

**Equivalent control.** Setting `ṡ = 0` in the model of section 2 gives the full equivalent control

    ω_eq = -(λ + v/X) e / b(e, X)

It needs the depth `X`, which is not measured. The implementation uses the **reduced-model approximation**
`ω̂_eq = -λ e / b̂(e)`, with `b̂(e) = (1 + (eT)²)/T`, the part of `b` that is known without depth. What it
neglects, `(v/X) e` and `l/X`, is treated as disturbance in section 5.

**Switching control.** Adding a term that pushes `s` back to zero:

    ω = -(1/b̂(e)) [ λ e + k tanh(s/φ) ]

`tanh` replaces `sign` to give a boundary layer of width φ.

**Anti-windup.** When `|ω|` reaches its limit, the robot cannot follow `ė = -λe` whatever `s`
says. `s` is then frozen unless the new increment would reduce the saturation.

### What this SMC is equivalent to

For `|s| << φ`, `tanh(s/φ) ≈ s/φ`, and

    ω ≈ -(1/b̂) [ (λ + k/φ) e + (λk/φ) ∫e - (k/φ) e(0) ]

**This is a PI controller** (Kp = 2.19, Ki = 1.96 here) with a state-dependent gain, a preset
integrator, and an integral contribution bounded by `k`. Its advantage over P and PD under a
constant disturbance comes from integral action. A well-tuned PI controller with anti-windup
should be expected to do much the same. What the sliding mode derivation adds is a
systematic choice of the structure and an explicit bound on the disturbance it can reject.

## 5. Stability argument

Let `d_ω` be a disturbance added to `ω`, and `ρ = b/b̂`, so `1 ≤ ρ ≤ 1 + l/X`. Substituting the law:

    ṡ = -ρ k tanh(s/φ) + δ,      δ = (1 - ρ) λ e + b d_ω + (v/X) e

Take `V = s²/2`. Then

    V̇ = s ṡ ≤ -|s| ( k tanh(|s|/φ) - |δ| )

so `V` decreases whenever `tanh(|s|/φ) > |δ|/k`. **If `|δ| ≤ D < k`, `s` converges to the band
`|s| ≤ φ atanh(D/k)` and stays there.** This is the reaching condition. With a discontinuous
`sign(s)` the band would shrink to zero.

With the tuned values (λ = 2.0, k = 0.6, φ = 0.37) and the experiment's `d_ω` = 0.15 rad/s:
`D ≈ 1.71 · 0.15 ≈ 0.26 < 0.6`, giving `|s| ≤ 0.17`. This `D` is an estimate near the image centre for the
tested alignment condition (`v = 0`, 2.5 m). It is not a uniform bound over the field of view: `b` grows
to about 2.3 at the image edge, and the neglected terms grow with `e`, with `v` and at short range. For a constant disturbance the equilibrium
has constant `s`, therefore `ṡ = 0` and `ė = 0`, which is possible only with **e = 0**. Around
0.35 rad/s the near-centre bound `D < k` is lost and the argument no longer holds.

**Scope of the argument.** Continuous time, no delay, no saturation, model of section 2. It does
*not* prove that the implemented loop is stable. That the sampled, delayed, saturated loop settled in all
30 trials without overshoot is an observation under the tested conditions, not a consequence of the argument.

- **Sampling and delay.** At small signals a loop with delay can be checked by its phase margin.
  This is a calculation on the linearised model, not a measurement:

  | | Crossover [rad/s] | Phase margin without delay | Delay that removes it |
  |---|---|---|---|
  | P (2.2) | 3.65 | 90° | 0.43 s |
  | PD (2.2, 0.2) | 4.35 | 106° | 0.43 s |
  | SMC (2.0, 0.6, 0.37) | 3.72 | 76° | 0.36 s |

  The measured delay is about 0.04 s, so all three have ample margin. SMC has the
  smallest: integral action costs phase. A delay of 1.1 s *in simulation time* would
  destabilise every one of them at these gains. The old log suggests 1.1 s on the *wall clock*, which
  is [not the same](experiments.md#what-the-historical-log-can-and-cannot-show).
- **Saturation.** The P command saturates above `|e|` = 0.6/2.2 = 0.27, and the robot simply turns at
  0.6 rad/s. For PD there is no fixed threshold: it also depends on the filtered derivative, that is, on
  the recent history of the error. Limiting never reverses the sign of the command.
- **Chattering.** Inside the boundary layer the law is smooth, so a fast-switching command
  would indicate a fault. The experiments report command variation and sign changes.

## 6. Where the model is wrong

| Violation | Effect |
|---|---|
| Target partly outside the image | centroid biased towards the centre; the error is underestimated, its sign stays right |
| Target moves sideways at speed `u` | extra disturbance `≈ u/(X T)`; P and PD lag behind |
| Robot touches furniture | `ω` no longer follows its command; see [experiments](experiments.md#contact-with-furniture) |
| Long observation gaps | handled by the supervisor (stop), not by the controller |

## 7. Gains

Four candidates per controller, all with the same limit on the *proportional coefficient*
(2.2 rad/s per unit error; for SMC the coefficient of `e` in its local PI form), tuned on a heading offset that the evaluation does not use.
Rule fixed beforehand: lowest nominal RMS + disturbed RMS error among candidates that
settle with ≤ 10 % overshoot.

| | Selected | Comment |
|---|---|---|
| P | Kp = 2.2 | the limit itself; a higher gain would shrink the offset and the delay margin |
| PD | Kp = 2.2, Kd = 0.2, filter 0.1 s | all three candidates with Kp = 2.2 were within 0.006 of each other |
| SMC | λ = 2.0, k = 0.6, φ = 0.37 | (λ + k/φ)/b(0) = 2.18 |

The common limit matters for reading the results: the comparison is about controller
*structure* under a shared proportional limit, not about the best achievable performance of each. It does not
make the loops equal in overall gain: the derivative raises PD's gain at high frequency, and the
integral raises SMC's at low frequency.

## 8. Interview questions worth rehearsing

1. *Why not `s = ė + λe`?* Relative degree one: the input already appears in `ė`.
2. *Is your SMC just PI?* Inside the boundary layer, yes. See section 4 for what is different.
3. *Why does P leave an offset?* Constant `ω` disturbance needs constant opposing feedback, which needs `e ≠ 0`.
4. *Why does PD not help?* There is no second-order mode to damp.
5. *Does your Lyapunov argument prove the robot is stable?* No: continuous time, no delay, no saturation.
6. *Why time derivatives by image stamps?* The control loop runs at a different rate from the camera;
   differentiating the same image twice gives zero, then a spike.
7. *Why is depth not estimated?* It enters only through `l/X` (≤ 5 %) and `v/X`, both inside the disturbance term.
