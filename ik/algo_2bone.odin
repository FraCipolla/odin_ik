package ik

import "core:math"
import "core:math/linalg"

@(private)
_solve_two_bone :: proc(s: ^Solver) -> Status {
    // -------------------------------------------------------------------------
    // STEP 1: VALIDATE HIERARCHY
    // A 2-bone solver requires a 3-node hierarchy: Root -> Mid (Elbow/Knee) -> Effector (Hand/Foot).
    // -------------------------------------------------------------------------
    if len(s.effector_nodes) == 0 do return .No_Effectors

    effector_node := s.effector_nodes[0]
    effector := effector_node.effector
    if effector == nil do return .Invalid_Parameter

    mid_node := effector_node.parent
    if mid_node == nil do return .Invalid_Parameter

    root_node := mid_node.parent
    if root_node == nil do return .Invalid_Parameter

    // -------------------------------------------------------------------------
    // STEP 2: EXTRACT BONE REST LENGTHS
    // -------------------------------------------------------------------------
    u1 := mid_node.local_position
    rest_a := linalg.length(u1)
    if rest_a < 0.0001 do return .Invalid_Parameter
    u1_norm := u1 / rest_a // Local bone direction vector (upper segment)

    u2 := effector_node.local_position
    rest_b := linalg.length(u2)
    if rest_b < 0.0001 do return .Invalid_Parameter
    u2_norm := u2 / rest_b // Local bone direction vector (lower segment)

    // -------------------------------------------------------------------------
    // STEP 3: BLEND TARGET POSITION & CALCULATE REACH DISTANCE
    // -------------------------------------------------------------------------
    w_pos := effector.weight_position > 0 ? effector.weight_position : 1.0
    target_pos := linalg.lerp(effector_node.global_position, effector.target_position, w_pos)
    root_pos := root_node.global_position

    dir := target_pos - root_pos
    d := linalg.length(dir)
    if d < 0.0001 do return .Success // Target is sitting on top of root

    // --- STEP 3b: APPLY ROOT OFFSET IF UNREACHABLE ---
    if s.enable_root_offset && d > (rest_a + rest_b) {
        total_reach := rest_a + rest_b
        
        // Displace root position towards target
        root_pos = calc_root_offset(
            root_pos       = root_node.global_position,
            target_pos     = target_pos,
            total_reach    = total_reach,
            weight         = s.root_offset_weight,
            max_offset     = s.root_offset_max,
            lock_vertical  = true,
        )
        
        // Update root node's position and recalculate target vector
        root_node.global_position = root_pos
        dir = target_pos - root_pos
        d = linalg.length(dir)
    }

    // -------------------------------------------------------------------------
    // STEP 4: OPTIONAL PROCEDURAL BONE STRETCHING
    // -------------------------------------------------------------------------
    a, b := rest_a, rest_b
    if s.enable_stretching && d > (rest_a + rest_b) {
        stretch_ratio := d / (rest_a + rest_b)
        if s.max_stretch_ratio > 1.0 {
            stretch_ratio = min(stretch_ratio, s.max_stretch_ratio)
        }
        a = rest_a * stretch_ratio
        b = rest_b * stretch_ratio
    }

    // Ensure direction vector is a true normalized unit vector
    dir_norm := linalg.normalize(dir)

    // Clamp effective reach distance to form a valid geometric triangle
    solve_d := clamp(d, abs(a - b) + 0.0001, a + b - 0.0001)

    // -------------------------------------------------------------------------
    // STEP 5: COMPUTE BEND PLANE AXIS (POLE TARGET OR FALLBACK)
    // -------------------------------------------------------------------------
    bend_axis: [3]ikreal

    if effector.use_pole_target && effector.pole_weight > 0 {
        pole_dir := effector.pole_target - root_pos
        bend_axis = linalg.cross(dir_norm, pole_dir)
    } else {
        mid_vec := mid_node.global_position - root_pos
        bend_axis = linalg.cross(dir_norm, mid_vec)
    }

    // Fallback if bend axis is degenerate (collinear)
    if linalg.length2(bend_axis) < 0.0001 {
        // If dir_norm is pointing straight up/down, use X-axis instead of Y-axis fallback
        fallback_vec := abs(dir_norm.y) > 0.9 ? [3]ikreal{1, 0, 0} : [3]ikreal{0, 1, 0}
        bend_axis = linalg.cross(dir_norm, fallback_vec)
    }
    bend_axis = linalg.normalize(bend_axis)

    // -------------------------------------------------------------------------
    // STEP 6: LAW OF COSINES (TRIANGLE INTERIOR ANGLES)
    // -------------------------------------------------------------------------
    cos_root := (a * a + solve_d * solve_d - b * b) / (2.0 * a * solve_d)
    angle_root := math.acos(clamp(cos_root, -1.0, 1.0))

    cos_mid := (a * a + b * b - solve_d * solve_d) / (2.0 * a * b)
    angle_mid := math.acos(clamp(cos_mid, -1.0, 1.0))
    // -------------------------------------------------------------------------
    // STEP 7: TRANSFORM & ROTATE BONE VECTORS IN 3D SPACE
    // -------------------------------------------------------------------------
    rot_root := linalg.quaternion_angle_axis(angle_root, bend_axis)
    v1_norm := linalg.normalize(linalg.mul(rot_root, dir_norm))

    rot_mid := linalg.quaternion_angle_axis(angle_mid - math.PI, bend_axis)
    v2_norm := linalg.normalize(linalg.mul(rot_mid, v1_norm))

    // -------------------------------------------------------------------------
    // STEP 8: UPDATE GLOBAL POSITIONS AND ROTATIONS
    // -------------------------------------------------------------------------
    mid_node.global_position = root_pos + v1_norm * a
    effector_node.global_position = mid_node.global_position + v2_norm * b

    // Align local bone direction vectors with calculated global vectors
    root_node.global_rotation = linalg.quaternion_between_two_vector3(u1_norm, v1_norm)
    mid_node.global_rotation = linalg.quaternion_between_two_vector3(u2_norm, v2_norm)

    return .Success
}

calc_stretched_lengths :: proc(
    rest_a, rest_b: ikreal, 
    target_dist: ikreal, 
    max_ratio: ikreal
) -> (a: ikreal, b: ikreal) {
    total_rest := rest_a + rest_b
    
    if target_dist <= total_rest {
        return rest_a, rest_b
    }

    stretch_ratio := target_dist / total_rest
    if max_ratio > 1.0 {
        stretch_ratio = min(stretch_ratio, max_ratio)
    }

    return rest_a * stretch_ratio, rest_b * stretch_ratio
}