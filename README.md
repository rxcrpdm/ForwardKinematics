# Incremental Lie-Group Forward Kinematics

An algorithm for real-time forward kinematics (FK) and sensitivity propagation in articulated robots, based on the paper *"An Incremental Lie-Group Algorithm for Real-Time Forward Kinematics and Sensitivity Propagation in Articulated Robots"* by Riddhiman Acharya (University of Missouri, Columbia).

## Overview

Conventional FK recursively recomputes every link transformation, even when only a few joints change. This method uses SE(3) to cache kinematic state and recompute only what a joint change affects. It targets workloads with repeated queries and localized configuration changes, and is not meant to replace recursive FK universally.

## Key Ideas

- **Product-of-exponentials model:** `T_i = T_p(i) · exp(ξ̂_i q_i) · M_i`.
- **Cached state:** link poses, world-frame screw axes, spatial Jacobians, and optional directional derivatives, each version-tagged.
- **Subtree invalidation:** only the union of descendant subtrees of modified joints is recomputed, in topological order.
- **Shared computation:** ancestral screw axes and Jacobian segments are reused across end-effectors.
- **Directional sensitivities:** `D_u S_j = ad_{V_p(j)} S_j` avoids building a full Hessian tensor and is evaluated lazily.
- **Spatial trivialization:** keeps pose and derivative updates mathematically consistent.

## Algorithm Summary

1. **Initialize:** build an ordered tree, precompute fixed transforms and screw axes, run one full FK pass.
2. **On update:** find modified joints, compute the deduplicated affected set, and sort topologically.
3. **Per affected link:** recompute pose and world-frame screw axis, and invalidate dependent Jacobians.
4. **Reassemble Jacobians** from reused and refreshed ancestor axes.
5. **Optionally** propagate spatial velocities and compute directional Jacobian derivatives.

## Complexity

| Operation | Full | Incremental |
|---|---|---|
| Pose update | O(N) | O(\|A\|) |
| Jacobian work | O(Σ mᵢ over all links) | O(Σ mᵢ over affected links) |

`N` is the link count, `A` the affected set, and `mᵢ` the number of movable joints on link `i`'s ancestral path. Dense Jacobians need O(Nm) memory; path-local storage reduces this. An adaptive policy can fall back to full recomputation when incremental cost exceeds full cost.

## Results (Synthetic Structural Simulation)

Random rooted trees (32 to 2,048 links, 500 replicates, seed `20261103`) measured the fraction of links affected. For 2,048 links:

- **1% joint updates:** about 7.9% of links affected (about 8.7% of path-based Jacobian work).
- **5% updates:** about 34.7%.
- **20% updates:** about 81.4%.
- **100% updates:** all links, so full recomputation is preferable.

At 1% updates the 5th to 95th percentile range was roughly 2.2% to 20.8%, because updates near the root affect far more links than updates near leaves.

> **Note:** These are structural work ratios, not measured runtimes. No wall-clock speedup or real-time guarantee is claimed.

## Limitations

- Fixed-base trees only (no floating bases or closed loops).
- Primarily spatial-frame Jacobians.
- Bookkeeping overhead may make full recursion faster for small serial arms.
- Directional, not full second-order, derivatives.
- Random trees do not represent real robot morphologies.
- Multithreaded use needs snapshot or transactional consistency.

## Planned Validation

The paper proposes a C++20 implementation (Eigen, CMake, GoogleTest) benchmarked against Pinocchio and RBDL. Checks include comparing incremental poses and Jacobians with full evaluation, SE(3) membership tests, and central finite-difference validation of directional derivatives.

## Reproducing the Simulation

Python 3 with NumPy (`default_rng(20261103)`) is sufficient. Generate random recursive trees, sample `K = max(1, ⌈ρN⌉)` joints uniformly without replacement for `ρ ∈ {0.01, 0.05, 0.20, 1.00}`, and compute `R_pose = |A|/N`.

## Future Work

Adaptive incremental/full switching, parallel subtree propagation, Hessian-vector products, GPU batching, differentiable kinematics, and floating-base or closed-chain support.
