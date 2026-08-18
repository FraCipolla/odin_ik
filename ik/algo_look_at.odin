// algo_look_at.odin
package ik

import "core:math/linalg"

@(private)
_solve_look_at :: proc(s: ^Solver) -> Status {
    if len(s.effector_nodes) == 0 do return .No_Effectors

    effector_node := s.effector_nodes[0]
    effector := effector_node.effector
    if effector == nil do return .Invalid_Parameter

    target_pos := effector.target_position
    if effector.weight_position > 0 && effector.weight_position < 1.0 {
        target_pos = linalg.lerp(effector_node.global_position, effector.target_position, effector.weight_position)
    }

    // 1. Ensure global transforms are up to date
    node_calculate_global(s.root)

    // 2. Vector from head position to target (the "raycast" vector)
    to_target := target_pos - effector_node.global_position
    if linalg.length2(to_target) < 0.0001 do return .Success
    v_norm := linalg.normalize(to_target)

    // 3. Define the local forward axis of your head/cube mesh 
    // (Change to {0, 1, 0} or {1, 0, 0} if your mesh is modeled facing a different axis)
    local_forward := [3]ikreal{0, 0, 1}
    current_world_forward := linalg.mul(effector_node.global_rotation, local_forward)

    // 4. Compute delta rotation from current forward to target direction
    delta_rot := linalg.quaternion_between_two_vector3(current_world_forward, v_norm)
    desired_global_rot := linalg.mul(delta_rot, effector_node.global_rotation)

    // 5. Apply joint constraints if any are attached to the head node
    if effector_node.constraint != nil {
        desired_global_rot = apply_constraint(effector_node.constraint^, desired_global_rot)
    }

    // 6. CRITICAL: Convert desired global rotation back to local rotation so FK respects it
    if effector_node.parent != nil {
        parent_rot_inv := conj(effector_node.parent.global_rotation)
        effector_node.local_rotation = linalg.mul(parent_rot_inv, desired_global_rot)
    } else {
        effector_node.local_rotation = desired_global_rot
    }

    // 7. Recalculate global transforms across the entire tree via FK
    node_calculate_global(s.root)

    // 8. Apply optional effector rotation weight
    if effector.weight_rotation > 0 {
        effector_node.global_rotation = linalg.quaternion_slerp(
            effector_node.global_rotation,
            effector.target_rotation,
            effector.weight_rotation,
        )
        // Re-sync local rotation for weighted rotation
        if effector_node.parent != nil {
            parent_rot_inv := conj(effector_node.parent.global_rotation)
            effector_node.local_rotation = linalg.mul(parent_rot_inv, effector_node.global_rotation)
        } else {
            effector_node.local_rotation = effector_node.global_rotation
        }
        node_calculate_global(s.root)
    }

    return .Success
}