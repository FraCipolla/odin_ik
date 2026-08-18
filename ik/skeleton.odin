package ik

import "core:math"
import "core:math/linalg"

ikreal :: f32
quat   :: quaternion128

Status :: enum {
    Success,
    Invalid_Parameter,
    Out_Of_Memory,
    Not_Converged,
    No_Effectors,
}

Algorithm :: enum {
    Fabrik,
    Two_Bone,
    Mss,
    Look_At,
}

Skeleton :: struct {
    local_positions:  [dynamic][3]ikreal,
    local_rotations:  [dynamic]quat,
    global_positions: [dynamic][3]ikreal,
    global_rotations: [dynamic]quat,
    parent_indices:   [dynamic]int,
    segment_lengths:  [dynamic]ikreal,
    constraints:      [dynamic]Constraint,
    has_constraint:   [dynamic]bool,
    children:         [dynamic][dynamic]int, // Added for MSS tree traversal
}

skeleton_build_children :: proc(s: ^Skeleton) {
    for &c in s.children { delete(c) }
    clear(&s.children)
    
    for i in 0..<len(s.parent_indices) {
        append(&s.children, make([dynamic]int, context.allocator))
    }
    for i in 0..<len(s.parent_indices) {
        p := s.parent_indices[i]
        if p >= 0 && p < len(s.children) {
            append(&s.children[p], i)
        }
    }
}

skeleton_create :: proc(capacity: int) -> ^Skeleton {
    s := new(Skeleton)
    s.local_positions  = make([dynamic][3]ikreal, 0, capacity)
    s.local_rotations  = make([dynamic]quat, 0, capacity)
    s.global_positions = make([dynamic][3]ikreal, 0, capacity)
    s.global_rotations = make([dynamic]quat, 0, capacity)
    s.parent_indices   = make([dynamic]int, 0, capacity)
    s.segment_lengths  = make([dynamic]ikreal, 0, capacity)
    s.constraints      = make([dynamic]Constraint, 0, capacity)
    s.has_constraint   = make([dynamic]bool, 0, capacity)
    return s
}

skeleton_destroy :: proc(s: ^Skeleton) {
    if s == nil do return
    delete(s.local_positions)
    delete(s.local_rotations)
    delete(s.global_positions)
    delete(s.global_rotations)
    delete(s.parent_indices)
    delete(s.segment_lengths)
    delete(s.constraints)
    delete(s.has_constraint)
    free(s)
}

skeleton_calculate_global :: proc(s: ^Skeleton) {
    for i in 0..<len(s.local_positions) {
        p_idx := s.parent_indices[i]
        
        if p_idx < 0 {
            s.global_positions[i] = s.local_positions[i]
            s.global_rotations[i] = s.local_rotations[i]
            s.segment_lengths[i]  = 0.0
        } else {
            p_rot := s.global_rotations[p_idx]
            p_pos := s.global_positions[p_idx]
            
            s.global_rotations[i] = linalg.mul(p_rot, s.local_rotations[i])
            rotated_pos := linalg.mul(p_rot, s.local_positions[i])
            s.global_positions[i] = p_pos + rotated_pos
            s.segment_lengths[i]  = linalg.length(s.global_positions[i] - p_pos)
        }
    }
}

// Replaces recursive node_sync_local_from_global
skeleton_sync_local_from_global :: proc(s: ^Skeleton) {
    for i in 0..<len(s.global_positions) {
        p_idx := s.parent_indices[i]
        
        if p_idx < 0 {
            s.local_positions[i] = s.global_positions[i]
            s.local_rotations[i] = s.global_rotations[i]
        } else {
            parent_rot_inv := conj(s.global_rotations[p_idx])
            s.local_rotations[i] = linalg.mul(parent_rot_inv, s.global_rotations[i])
            
            delta_pos := s.global_positions[i] - s.global_positions[p_idx]
            s.local_positions[i] = linalg.mul(parent_rot_inv, delta_pos)
        }
    }
}

add_bone :: proc(skel: ^Skeleton, parent_idx: int, local_pos: [3]ikreal, constraint: Constraint = {}, has_constraint: bool = false) -> int {
    idx := len(skel.parent_indices)
    append(&skel.local_positions, local_pos)
    append(&skel.local_rotations, quaternion(w = 1, x = 0, y = 0, z = 0))
    append(&skel.global_positions, [3]ikreal{0, 0, 0})
    append(&skel.global_rotations, quaternion(w = 1, x = 0, y = 0, z = 0))
    append(&skel.parent_indices, parent_idx)
    append(&skel.segment_lengths, linalg.length(local_pos))
    append(&skel.constraints, constraint)
    append(&skel.has_constraint, has_constraint)
    return idx
}