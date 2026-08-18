package ik

import "core:math/linalg"

@(private)
_solve_fabrik_dod :: proc(s: ^Solver) -> Status {
    skel := s.skeleton

    for effector in s.effectors {
        chain_indices := build_dod_chain(skel, effector.bone_index, context.temp_allocator)
        num_nodes := len(chain_indices)
        if num_nodes < 2 do continue

        num_bones := num_nodes - 1
        positions := make([][3]ikreal, num_nodes, context.temp_allocator)
        rest_lengths := make([]ikreal, num_bones, context.temp_allocator)

        total_rest_length: ikreal = 0.0
        for i in 0..<num_nodes {
            b_idx := chain_indices[i]
            positions[i] = skel.global_positions[b_idx]
            if i < num_bones {
                next_b_idx := chain_indices[i + 1]
                dist := linalg.length(skel.global_positions[next_b_idx] - skel.global_positions[b_idx])
                rest_lengths[i] = dist
                total_rest_length += dist
            }
        }

        w_pos := effector.weight_position > 0 ? effector.weight_position : 1.0
        target_pos := linalg.lerp(skel.global_positions[effector.bone_index], effector.target_position, w_pos)
        root_pos := positions[0]

        dist_to_target := linalg.length(target_pos - root_pos)

        // --- ROOT OFFSET HANDLING ---
        if s.enable_root_offset && dist_to_target > total_rest_length {
            excess := dist_to_target - total_rest_length
            dir_to_target := linalg.normalize(target_pos - root_pos)
            
            offset := dir_to_target * (excess * s.root_offset_weight)
            if linalg.length(offset) > s.root_offset_max {
                offset = linalg.normalize(offset) * s.root_offset_max
            }
            
            root_pos += offset
            positions[0] = root_pos
            
            // Immediately apply root shift back to the global skeleton root
            root_idx := chain_indices[0]
            skel.global_positions[root_idx] = root_pos
        }
        // ----------------------------

        // Iterative solver passes operate strictly on the local slice buffers
        for iter in 0..<s.max_iterations {
            if linalg.length(positions[num_nodes - 1] - target_pos) < s.tolerance {
                break
            }

            // Forward Pass
            positions[num_nodes - 1] = target_pos
            for i := num_nodes - 2; i >= 0; i -= 1 {
                dir := positions[i] - positions[i + 1]
                if linalg.length(dir) > 0.0001 {
                    dir = linalg.normalize(dir)
                    positions[i] = positions[i + 1] + dir * rest_lengths[i]
                }
            }

            // Backward Pass
            positions[0] = root_pos
            for i in 0..<num_bones {
                dir := positions[i + 1] - positions[i]
                if linalg.length(dir) > 0.0001 {
                    dir = linalg.normalize(dir)
                    positions[i + 1] = positions[i] + dir * rest_lengths[i]
                }
            }
        }

        // Write solved world positions back to main flat skeleton buffers
        for i in 0..<num_nodes {
            b_idx := chain_indices[i]
            skel.global_positions[b_idx] = positions[i]
        }
    }

    return .Success
}