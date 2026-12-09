---
layout: page
title: Chance-Constrained NMPC with Signed-Distance Tightening
description: Obstacle avoidance for a quadrotor under Gaussian process noise using signed distance fields.
permalink: /projects/sdt_ccmpc/
importance: 2
featured: true
img: assets/img/project_preview/sdt_ccmpc/hero.png
preview_video: assets/video/sdt_ccmpc/hero.mp4
---

{% assign repo = 'https://github.com/kris-popov/sdt_ccmpc' %}
{% assign paper = repo | append: '/blob/main/AE_740_MPC_Final_Project.pdf' %}
{% assign media = 'assets/video/sdt_ccmpc' | relative_url %}

[GitHub repository]({{ repo }}) · [AEROSP 740 report (PDF)]({{ paper }})

<figure class="text-center">
  <picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="{{ page.img | relative_url }}" />
    <img
      src="{{ media }}/hero.gif"
      width="640"
      height="380"
      class="img-fluid mx-auto rounded"
      alt="Case 1, view 1. A blue quadrotor trajectory curves around three red obstacles from the green start to the magenta goal."
    />
  </picture>
</figure>

## Abstract

This project develops a chance-constrained nonlinear model predictive control (NMPC) framework for obstacle avoidance under uncertain dynamics. Obstacles are represented using signed distance fields (SDFs), and state uncertainty is propagated along nominal trajectories using locally linearized closed-loop dynamics. Projecting the predicted position covariance onto local obstacle normals yields a deterministic approximation of probabilistic collision avoidance constraints, which enables their incorporation into NMPC without sampling predicted state distributions. Experiments in simulation with a nonlinear quadrotor in 3D subject to Gaussian process noise demonstrate collision-free navigation through three cluttered environments while respecting actuator constraints.

## Problem Setting

The quadrotor state contains position, velocity, Euler angles and angular rates. The controller commands total thrust and three body-frame torques. Zero-mean Gaussian disturbances enter the translational velocity channels. The full dynamics and discretization are given in [Section 2.1 of the report in the GitHub repository]({{ paper }}).

### Signed-distance tightening

Let $$d_i(p)$$ be the signed distance from position $$p$$ to obstacle $$i$$, positive outside the obstacle. With a safety radius $$r_{\mathrm{robot}}$$, the desired per-obstacle, per-step chance constraint is $$\Pr[d_i(p_k)\ge r_{\mathrm{robot}}]\ge 1-\alpha$$. Linearize the SDF about the reference position $$\bar p_k$$, and write $$n_{i,k}=\nabla d_i(\bar p_k)$$ for the local outward normal. If position error is approximately Gaussian with covariance $$\Sigma_{p,k}$$, its standard deviation along that normal is

$$
\sigma_{i,k}=\sqrt{n_{i,k}^{\top}\Sigma_{p,k}n_{i,k}}.
$$

With $$\beta=\Phi^{-1}(1-\alpha)$$, the one-sided standard normal quantile, the optimizer imposes

<div class="overflow-auto" markdown="1">

$$
\underbrace{d_i(\bar p_k)+n_{i,k}^{\top}(p_k-\bar p_k)}_{\ell_{i,k}(p_k)}
\;\ge\; r_{\mathrm{robot}}+\beta\sigma_{i,k}.
$$

</div>

The margin grows with uncertainty along the obstacle normal. Uncertainty parallel to a locally flat obstacle surface contributes zero to this first-order margin.

### Covariance propagation

At each horizon step, $$A_k$$ and $$B_k$$ are the Jacobians of the discretized dynamics evaluated along the reference trajectory. The feedback gain $$K$$ comes from a discrete-time LQR design about hover. With $$F_k=A_k+B_kK$$, process-noise covariance $$W$$ and disturbance injection matrix $$D$$, the linearized closed-loop covariance evolves as

$$
\Sigma_0=0,\qquad
\Sigma_{k+1}=F_k\Sigma_k F_k^{\top}+DWD^{\top}.
$$

The prediction starts at the measured state. The position block of $$\Sigma_k$$ gives $$\Sigma_{p,k}$$ for the obstacle constraints. The chance constraint applies locally under the Gaussian and linearization assumptions.

## MPC Problem

Over a horizon of $$N$$ steps, the controller chooses a nominal state trajectory and input sequence. The cost penalizes state error relative to the goal $$x_G$$ and input deviation from hover $$u_{\mathrm{hover}}$$, with a terminal weight $$Q_f$$. Using $$\|z\|_M^2=z^{\top}Mz$$, the report's optimization is

<div class="overflow-auto" markdown="1">

$$
\begin{aligned}
\min_{x_{0:N},\,u_{0:N-1}}\quad
  &\sum_{k=0}^{N-1}\Big(\|x_k-x_G\|_Q^2
   +\|u_k-u_{\mathrm{hover}}\|_R^2\Big)\\
  &\quad+\|x_N-x_G\|_{Q_f}^2 \\[4pt]
\text{subject to}\quad
  &x_0=x_{\mathrm{current}},\\
  &x_{k+1}=f_d(x_k,u_k),\\
  &p_{\min}\le p_k\le p_{\max},\\
  &-\theta_{\max}\mathbf{1}\le \eta_k\le\theta_{\max}\mathbf{1},\\
  &T_{\min}\le T_k\le T_{\max},\\
  &-\tau_{\max}\le\tau_k\le\tau_{\max},\\
  &\ell_{i,k}(p_k)\ge r_{\mathrm{robot}}+\beta\sigma_{i,k}.
\end{aligned}
$$

</div>

Here $$f_d$$ is the nominal discrete-time model and $$\eta_k$$ is the vector of Euler angles. The dynamics and input bounds apply for $$k=0,\ldots,N-1$$. The report states the obstacle constraints for each obstacle across $$k=0,\ldots,N$$.

Every control step uses the shifted previous solution when available. Two refinement passes update the SDF linearizations and covariance along the reference and solve the resulting nonlinear program with those quantities held fixed. The controller applies the first input and replans from the next measured state. [Section 3 of the report in the GitHub repository]({{ paper }}) gives the full formulation and multiple-shooting implementation.

## Experiments

The animations replay the repository's Python implementation with the default noise seed (2), a 20-step horizon, a 0.10 s sampling period and a 0.25 m safety radius. The per-obstacle, per-step risk parameter is $$\alpha=0.05$$. Each animation shows three synchronized trajectory views and the applied thrust and body-frame torques. Green marks the start, magenta marks the goal, and the blue trail shows the executed path. Dotted lines on the input plots mark the actuator bounds.

All three runs reached the goal region (within 0.25 m of the goal at a speed below 0.25 m/s). Minimum clearance is the smallest signed distance to any obstacle, minus the safety radius, over the sampled trajectory.

| Case   | Time to goal | Minimum clearance |
| ------ | -----------: | ----------------: |
| Case 1 |        3.1 s |          0.0892 m |
| Case 2 |        2.8 s |          0.0206 m |
| Case 3 |        2.1 s |          0.0699 m |

### Case 1

The quadrotor travels diagonally across a workspace with three box obstacles.

<video class="w-100 h-auto rounded" controls playsinline preload="none" width="1080" height="840" poster="{{ media }}/case1.png" aria-label="Case 1 trajectory and applied inputs">
  <source src="{{ media }}/case1.mp4" type="video/mp4" />
</video>

### Case 2

The quadrotor climbs over a floor-mounted barrier, descends under a ceiling-mounted barrier, and returns to its starting altitude at the goal.

<video class="w-100 h-auto rounded" controls playsinline preload="none" width="1080" height="840" poster="{{ media }}/case2.png" aria-label="Case 2 trajectory and applied inputs">
  <source src="{{ media }}/case2.mp4" type="video/mp4" />
</video>

### Case 3

Four box obstacles form a 1 m × 1 m opening. The quadrotor climbs through the opening and continues up to the goal.

<video class="w-100 h-auto rounded" controls playsinline preload="none" width="1080" height="840" poster="{{ media }}/case3.png" aria-label="Case 3 trajectory and applied inputs">
  <source src="{{ media }}/case3.mp4" type="video/mp4" />
</video>
