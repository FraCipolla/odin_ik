package ik

import "core:math/linalg"

// Calculates required displacement vector for the root when target exceeds max chain length.
calc_root_offset :: proc(
    root_pos:       [3]ikreal,
    target_pos:     [3]ikreal,
    total_reach:    ikreal,
    weight:         ikreal,
    max_offset:     ikreal,
    lock_vertical:  bool = true,
) -> [3]ikreal {
    if weight <= 0.0 do return root_pos

    // 1. Compute target vector and distance from root
    delta := target_pos - root_pos
    if lock_vertical {
        delta.y = 0.0 // Keep movement constrained to horizontal ground plane
    }

    dist := linalg.length(delta)
    if dist <= total_reach do return root_pos

    // 2. Compute necessary displacement to bring target back to outer edge of reach sphere
    overshoot := dist - total_reach
    
    // Apply weight and optional max clamp
    offset_dist := overshoot * clamp(weight, 0.0, 1.0)
    if max_offset > 0.0 {
        offset_dist = min(offset_dist, max_offset)
    }

    dir := delta / dist
    return root_pos + (dir * offset_dist)
}