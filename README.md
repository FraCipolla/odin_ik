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

```

### 2. Adding Joint Constraints (Optional)

```odin
import "core:math"

// Create a value-based hinge constraint (no heap pointers needed)
hinge := ik.constraint_create_hinge(
    axis      = [3]ik.ikreal{1, 0, 0},
    min_angle = -math.RAD_PER_DEG * 45,
    max_angle =  math.RAD_PER_DEG * 45,
)

// Add bone with the constraint inline
constrained_bone := ik.skeleton_add_bone(skel, parent_index = root, local_position = {0, 2.0, 0}, constraint = hinge, has_constraint = true)

```

### 3. Setting Up and Configuring a Solver

```odin
// Create a Two-Bone solver tied to the skeleton
solver := ik.solver_create(.Two_Bone, skel)

// Register an effector on the target bone index
target := [3]ik.ikreal{1.2, 2.5, 0.5}
append(&solver.effectors, ik.Effector{
    bone_index      = hand,
    target_position = target,
    weight_position = 1.0,
})

// Enable optional procedural features
solver.enable_stretching = true
solver.max_stretch_ratio = 1.5

// Initialize global transforms before solving
ik.skeleton_calculate_global(skel)

```

### 4. Solving in the Main Loop

```odin
// Update target position dynamically
for &eff in solver.effectors {
    if eff.bone_index == hand {
        eff.target_position = current_mouse_or_target_pos
    }
}

// Solve IK hierarchy (automatically calculates globals and syncs local transforms on success)
status := ik.solver_solve(solver)
if status == .Success {
    // Skeleton transforms are updated and ready for rendering
}

```

---

## Algorithm Details

* **`Algorithm.Two_Bone` (`algo_2bone.odin`):**
Uses the **Law of Cosines** to analytically compute interior triangle angles for a 3-node chain (`Root -> Mid -> Effector`). Guarantees zero jitter, zero iteration lag, and supports procedural stretching and pole-target planes.
* **`Algorithm.Fabrik` (`algo_fabrik.odin`):**
Performs forward and backward reaching passes iteratively over flat slices. Ideal for longer limb chains or tentacles. Includes built-in support for pole target corrections and joint constraint filtering at the end of each iteration pass.
* **`Algorithm.Mss` (`algo_mss.odin`):**
Designed for complex body graphs with multiple branches and effectors. Runs parallel forward passes per branch, averages branch intersections at fork nodes, and resolves backward tree passes with hierarchical constraints.

---

## File Structure

* `skeleton.odin` — Skeleton structure definition, flat array allocations, and global/local transform synchronization loops.
* `solver.odin` — Solver state management, dispatcher, and DOD chain extraction utilities.
* `algo_2bone.odin` — Analytic two-bone limb solver and procedural stretch calculators.
* `algo_fabrik.odin` — Iterative FABRIK solver and pole-target plane projection routines.
* `algo_mss.odin` — Multi-branch tree solver and branch intersection averaging logic.
* `algo_root_offset.odin` — Root displacement logic for handling targets beyond maximum reach.
* `constraint.odin` — Value-based Hinge and cone constraint definitions with quaternion anti-spin processing.

```
