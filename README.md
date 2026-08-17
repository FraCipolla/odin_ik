# Odin Inverse Kinematics (IK) Library

A lightweight, high-performance, and modular **Inverse Kinematics (IK)** library written in **Odin**. Designed for procedural animation, character rigging, and skeletal manipulation in games or simulations, this library supports hierarchical node structures, multiple solving algorithms, joint constraints, procedural bone stretching, and root offsets.

---

## Features

* **Hierarchical Node Trees:** Parent-child skeletal relationships with automatic local-to-global and global-to-local transform synchronization.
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

The library is organized around a few core components:

1. **`Node` (`node.odin`):** Represents a bone or joint in the hierarchy. Tracks local/global positions and rotations, segment length, constraints, and an attached effector.
2. **`Solver` (`solver.odin`):** Manages the root node, target algorithms (`.Fabrik`, `.Two_Bone`, `.Mss`), iteration limits, tolerances, and global behavior flags (stretching, root offsets).
3. **`Effector`:** Attached to a node to define target positions, target rotations, pole targets, and blending weights.
4. **`Constraint` (`constraint.odin`):** Limits rotational degrees of freedom (Hinge or Cone) to ensure anatomically plausible poses.

---

## Usage Guide

### 1. Initializing a Hierarchy

```odin
package main

import "core:math/linalg"
import "ik"

// Create a root node
root := ik.node_create(guid = 1)
root.local_position = [3]ik.ikreal{0, 0, 0}

// Create an intermediate bone (e.g., Elbow/Mid)
elbow := ik.node_create(guid = 2)
elbow.local_position = [3]ik.ikreal{0, 2.0, 0}
ik.node_add_child(root, elbow)

// Create an end-effector node (e.g., Hand)
hand := ik.node_create(guid = 3)
hand.local_position = [3]ik.ikreal{0, 2.0, 0}
ik.node_add_child(elbow, hand)

```

### 2. Setting Up an Effector & Target

```odin
target_position := [3]ik.ikreal{1.5, 3.0, 0.0}
hand.effector = ik.effector_create(target_position)

```

### 3. Creating and Configuring a Solver

```odin
// Initialize global transforms
ik.node_calculate_global(root)

// Create a Two-Bone solver
solver := ik.solver_create(.Two_Bone)
ik.solver_set_tree(solver, root)

// Enable optional features
solver.enable_stretching = true
solver.max_stretch_ratio = 1.5

```

### 4. Solving in the Main Loop

```odin
// Update target position dynamically if needed
hand.effector.target_position = current_mouse_or_target_pos

// Solve IK hierarchy
status := ik.solver_solve(solver)
if status == .Success {
    // Transforms are automatically synced and ready for rendering
}

```

---

## Algorithm Details

* **`Algorithm.Two_Bone` (`algo_2bone.odin`):**
Uses the **Law of Cosines** to analytically compute interior triangle angles for a 3-node chain (`Root -> Mid -> Effector`). Guarantees zero jitter, zero iteration lag, and supports procedural stretching and pole-target planes.
* **`Algorithm.Fabrik` (`algo_fabrik.odin`):**
Performs forward and backward reaching passes iteratively. Ideal for longer limb chains or tentacles. Includes built-in support for pole target corrections and joint constraint filtering at the end of each iteration pass.
* **`Algorithm.Mss` (`algo_mss.odin`):**
Designed for complex body graphs with multiple branches and effectors. Runs parallel forward passes per branch, averages branch intersections at fork nodes, and resolves backward tree passes with hierarchical constraints.

---

## File Structure

* `node.odin` — Node structure definition, creation/destruction, and global/local transform calculations.
* `algo_2bone.odin` — Analytic two-bone limb solver and procedural stretch calculators.
* `algo_fabrik.odin` — Iterative FABRIK solver and pole-target plane projection routines.
* `algo_mss.odin` — Multi-branch tree solver and branch intersection averaging logic.
* `algo_root_offset.odin` — Root displacement logic for handling targets beyond maximum reach.
* `constraint.odin` — Hinge and cone constraint definitions with quaternion anti-spin processing.