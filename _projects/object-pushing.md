---
layout: page
title: Geometry-Aware Object Pushing
description: Learning planar pushing dynamics for L-shaped, U-shaped, and Michigan block M-shaped objects.
permalink: /projects/object-pushing/
importance: 3
img: assets/video/object-pushing/m-block.jpg
preview_video: assets/video/object-pushing/m-block.mp4
---

{% assign media = 'assets/video/object-pushing' | relative_url %}

<figure id="m-block-demo" class="col-md-10 mx-auto px-0">
  <video class="w-100 h-auto rounded" controls playsinline preload="none" width="800" height="800" poster="{{ page.img | relative_url }}" aria-label="Obstacle-free pushing with the Michigan block M">
    <source src="{{ page.preview_video | relative_url }}" type="video/mp4" />
  </video>
  <figcaption class="caption">The simulated Panda pushes the Michigan block M toward its target pose, shown in green.</figcaption>
</figure>

## Abstract

This project extends learned planar pushing dynamics from a square block to rigid objects with known, non-convex geometry. A dynamics model learns from simulated pushes using a loss that compares corresponding boundary points at the predicted and observed poses. The loss uses each object's outline directly, removing the need for a radius-of-gyration parameter. We evaluate the approach with a simulated Franka Emika Panda pushing L-shaped, U-shaped, and Michigan block M-shaped objects toward target poses.

<!-- ## Method and implementation

In PyBullet, random pushes produce training trajectories of planar position and orientation. A two-hidden-layer MLP takes the current pose and push action and predicts either the next pose directly or an update to the current pose. The geometry-aware loss transforms the same sampled perimeter points by the predicted and observed SE(2) poses, then averages the Euclidean distance between corresponding points. Multi-step training sums this loss along model rollouts with a discount for later steps.

At each control step, Model Predictive Path Integral (MPPI) control samples push sequences, scores their predicted trajectories, executes the first action of the weighted sequence, and replans. Each push specifies a contact location, angle, and length. Adding a face selector lets the controller choose contact points on multiple sides, including inside the U-shaped object. -->

## Experiments

<!-- The [M-block video above](#m-block-demo) shows the obstacle-free trial with the absolute dynamics model. The L-block and U-block demos below use residual models. The two U-block trials compare pushing around an obstacle with a fixed contact face and with a choice of contact faces. Green marks the target pose in all four videos. -->

<div class="row justify-content-center">
  <figure class="col-md-6 mb-4">
    <h3>L block on an open table</h3>
    <video class="w-100 h-auto rounded" controls playsinline preload="none" width="800" height="800" poster="{{ media }}/l-block.jpg" aria-label="Obstacle-free pushing with the L block">
      <source src="{{ media }}/l-block.mp4" type="video/mp4" />
    </video>
    <figcaption>The arm pushes from one face to move the L block toward its target pose.</figcaption>
  </figure>
  <figure class="col-md-6 mb-4">
    <h3>U block with a fixed contact face</h3>
    <video class="w-100 h-auto rounded" controls playsinline preload="none" width="800" height="800" poster="{{ media }}/u-block-fixed-face.jpg" aria-label="U-block obstacle trial with a fixed pushing face">
      <source src="{{ media }}/u-block-fixed-face.mp4" type="video/mp4" />
    </video>
    <figcaption>Pushing from one side limits how the arm can turn the U block toward the goal.</figcaption>
  </figure>
  <figure class="col-md-6 mb-4">
    <h3>U block with selectable contact faces</h3>
    <video class="w-100 h-auto rounded" controls playsinline preload="none" width="800" height="800" poster="{{ media }}/u-block-multiple-faces.jpg" aria-label="U-block obstacle trial with multiple available pushing faces">
      <source src="{{ media }}/u-block-multiple-faces.mp4" type="video/mp4" />
    </video>
    <figcaption>Choosing a face for each push gives the controller access to the inside of the U and more room to steer.</figcaption>
  </figure>
</div>
