// algo_look_at.odin
package ik

import "core:math/linalg"

@(private)
_solve_look_at :: proc(s: ^Solver) -> Status {
    if len(s.effector_nodes) == 0 do return .No_Effectors

    effector_node := s.effector_nodes[0]
    effector := effector_node.effector
    if effector == nil do return .Invalid_Parameter

    // The joint that rotates to look at the target (e.g., Neck, parent of Head)
    curr := effector_node.parent
    if curr == nil do return .Invalid_Parameter

    target_pos := effector.target_position
    if effector.weight_position > 0 && effector.weight_position < 1.0 {
        target_pos = linalg.lerp(effector_node.global_position, effector.target_position, effector.weight_position)
    }

    // 1. Ensure global transforms are up to date
    node_calculate_global(s.root)

    // 2. Vector from joint to target in world space
    to_target := target_pos - curr.global_position
    if linalg.length2(to_target) < 0.0001 do return .Success
    v_norm := linalg.normalize(to_target)

    // 3. Local rest direction of the child bone
    u_norm := linalg.normalize(effector_node.local_position)

    // 4. Compute desired global rotation to point toward target
    desired_global_rot := linalg.quaternion_between_two_vector3(u_norm, v_norm)

    // 5. Apply constraints (e.g., Hinge yaw limits)
    if curr.constraint != nil {
        desired_global_rot = apply_constraint(curr.constraint^, desired_global_rot)
    }

    // 6. Convert desired global rotation back to local rotation so FK respects it
    if curr.parent != nil {
        parent_rot_inv := conj(curr.parent.global_rotation)
        curr.local_rotation = linalg.mul(parent_rot_inv, desired_global_rot)
    } else {
        curr.local_rotation = desired_global_rot
    }

    // 7. Recalculate global positions and rotations across the entire tree via FK
    node_calculate_global(s.root)

    // 8. Apply optional effector rotation weight
    if effector.weight_rotation > 0 {
        effector_node.global_rotation = linalg.quaternion_slerp(
            effector_node.global_rotation,
            effector.target_rotation,
            effector.weight_rotation,
        )
    }

    return .Success
}