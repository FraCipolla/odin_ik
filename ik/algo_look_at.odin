package ik

import "core:math/linalg"

@(private)
_solve_look_at :: proc(s: ^Solver) -> Status {
    skel := s.skeleton
    if len(s.effectors) == 0 do return .No_Effectors

    effector := s.effectors[0]
    eff_idx := effector.bone_index

    curr_idx := skel.parent_indices[eff_idx]
    if curr_idx < 0 do return .Invalid_Parameter

    target_pos := effector.target_position
    if effector.weight_position > 0 && effector.weight_position < 1.0 {
        target_pos = linalg.lerp(skel.global_positions[eff_idx], effector.target_position, effector.weight_position)
    }

    // 1. Ensure global transforms are up to date
    skeleton_calculate_global(skel)

    // 2. Vector from joint to target in world space
    to_target := target_pos - skel.global_positions[curr_idx]
    if linalg.length2(to_target) < 0.0001 do return .Success
    v_norm := linalg.normalize(to_target)

    // 3. Local rest direction of the child bone
    u_norm := linalg.normalize(skel.local_positions[eff_idx])

    // 4. Compute desired global rotation to point toward target
    desired_global_rot := linalg.quaternion_between_two_vector3(u_norm, v_norm)

    // 5. Apply constraints if any
    if skel.has_constraint[curr_idx] {
        desired_global_rot = apply_constraint(skel.constraints[curr_idx], desired_global_rot)
    }

    // 6. Convert desired global rotation back to local rotation so FK respects it
    p_idx := skel.parent_indices[curr_idx]
    if p_idx >= 0 {
        parent_rot_inv := conj(skel.global_rotations[p_idx])
        skel.local_rotations[curr_idx] = linalg.mul(parent_rot_inv, desired_global_rot)
    } else {
        skel.local_rotations[curr_idx] = desired_global_rot
    }

    // 7. Recalculate global positions and rotations across the entire tree via FK
    skeleton_calculate_global(skel)

    // 8. Apply optional effector rotation weight
    if effector.weight_rotation > 0 {
        skel.global_rotations[eff_idx] = linalg.quaternion_slerp(
            skel.global_rotations[eff_idx],
            effector.target_rotation,
            effector.weight_rotation,
        )
    }

    return .Success
}