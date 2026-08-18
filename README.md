# Odin Inverse Kinematics (IK) Library

A lightweight, high-performance, and modular **Inverse Kinematics (IK)** library written in **Odin**. Designed with a cache-friendly **Data-Oriented Design (DOD)** flat-buffer architecture, it provides procedural animation, character rigging, and skeletal manipulation for games and simulations. It supports multi-branch hierarchies, multiple solving algorithms, joint constraints, procedural bone stretching, and root offsets.

---

## Features

* **Data-Oriented Flat Skeletons:** Contiguous buffer storage for bones (`parent_indices`, local/global positions, rotations, and segment lengths) maximizing cache locality and performance.
* **Multiple Solving Algorithms:**
  * **Two-Bone Analytic Solver:** Ultra-fast, deterministic closed-form solver for limbs (arms/legs).
  * **FABRIK (Forward And Backward Reaching Inverse Kinematics):** Iterative multi-joint chain solver.
  * **MSS (Multi-Effector Tree Solver):** Tree-wide iterative solver handling complex branching skeletons with multiple end effectors simultaneously.

* **Advanced Procedural Features:**
  * **Procedural Bone Stretching:** Automatically stretches bone segments when targets exceed maximum reach.
  * **Root Offset Displacement:** Displaces the root node toward unreachable targets while respecting constraints.
  * **Pole Targets:** Directs joint bend planes (e.g., knee/elbow pointing directions).

* **Robust Joint Constraints:**
  * **Hinge Constraints:** Single-axis rotational limits with quaternion canonicalization to prevent $360^\circ$ flipping/discontinuities.
  * **Cone Constraints:** Angular bounds restricting spherical joint movement.

---

## Core Architecture

The library is organized around flat-buffer components rather than pointer-heavy tree nodes:

1. **`Skeleton` (`skeleton.odin`):** Manages parallel flat arrays representing bone hierarchy via parent indices and transform buffers.
2. **`Solver` (`solver.odin`):** Manages target algorithms (`.Fabrik`, `.Two_Bone`, `.Mss`, `.Look_At`), iteration limits, tolerances, and global behavior flags (stretching, root offsets).
3. **`Effector`:** Targets specific bone indices (`bone_index`), storing target positions, weights, and pole constraints.
4. **`Constraint` (`constraint.odin`):** Value-based union types (Hinge or Cone) limiting rotational degrees of freedom.

---

## Usage Guide

### 1. Initializing a Skeleton Hierarchy

```odin
package main

import "core:math/linalg"
import "ik"

// Create a skeleton with preallocated capacity
skel := ik.skeleton_create(16)

// Add bones sequentially, tracking parent indices (-1 designates the root)
root  := ik.skeleton_add_bone(skel, parent_index = -1, local_position = {0, 0, 0})
elbow := ik.skeleton_add_bone(skel, parent_index = root, local_position = {0, 2.0, 0})
hand  := ik.skeleton_add_bone(skel, parent_index = elbow, local_position = {0, 2.0, 0})

// Build child lookup indices for fast traversal
ik.skeleton_build_children(skel)