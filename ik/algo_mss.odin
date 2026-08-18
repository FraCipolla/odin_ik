package ik

import "core:math/linalg"

@(private)
_solve_mss :: proc(s: ^Solver) -> Status {
    skel := s.skeleton
    if len(s.effectors) == 0 do return .No_Effectors

    chains := make([][]int, len(s.effectors), context.temp_allocator)
    for effector, i in s.effectors {
        chains[i] = build_dod_chain(skel, effector.bone_index, context.temp_allocator)
    }

    root_idx := 0
    for i in 0..<len(skel.parent_indices) {
        if skel.parent_indices[i] == -1 {
            root_idx = i
            break
        }
    }

    for iter in 0..<s.max_iterations {
        // FORWARD PASS
        for chain, idx in chains {
            num_nodes := len(chain)
            if num_nodes < 2 do continue

            effector := s.effectors[idx]
            eff_idx := effector.bone_index

            w_pos := effector.weight_position > 0 ? effector.weight_position : 1.0
            target_pos := linalg.lerp(skel.global_positions[eff_idx], effector.target_position, w_pos)
            skel.global_positions[eff_idx] = target_pos

            for i := num_nodes - 2; i >= 0; i -= 1 {
                curr_idx := chain[i]
                next_idx := chain[i + 1]

                dir := skel.global_positions[curr_idx] - skel.global_positions[next_idx]
                if linalg.length(dir) > 0.0001 {
                    dir = linalg.normalize(dir)
                    skel.global_positions[curr_idx] = skel.global_positions[next_idx] + dir * skel.segment_lengths[next_idx]
                }
            }
        }

        // AVERAGE BRANCH INTERSECTIONS
        _average_branch_intersections_dod(skel, root_idx)

        // BACKWARD PASS
        skel.global_positions[root_idx] = skel.local_positions[root_idx]
        _backward_pass_tree_dod(skel, root_idx)
    }

    for effector in s.effectors {
        if effector.weight_rotation > 0 {
            eff_idx := effector.bone_index
            skel.global_rotations[eff_idx] = linalg.quaternion_slerp(
                skel.global_rotations[eff_idx],
                effector.target_rotation,
                effector.weight_rotation,
            )
        }
    }

    return .Success
}

@(private="file")
_average_branch_intersections_dod :: proc(skel: ^Skeleton, n_idx: int) {
    children := skel.children[n_idx]
    if len(children) > 1 {
        avg_pos := [3]ikreal{0, 0, 0}
        count: ikreal = 0

        for child_idx in children {
            avg_pos += skel.global_positions[child_idx]
            count += 1.0
        }

        if count > 0 {
            skel.global_positions[n_idx] = avg_pos / count
        }
    }

    for child_idx in children {
        _average_branch_intersections_dod(skel, child_idx)
    }
}

@(private="file")
_backward_pass_tree_dod :: proc(skel: ^Skeleton, n_idx: int) {
    for child_idx in skel.children[n_idx] {
        u_norm := linalg.normalize(skel.local_positions[child_idx])
        v_norm := skel.global_positions[child_idx] - skel.global_positions[n_idx]

        if linalg.length(v_norm) > 0.0001 {
            v_norm = linalg.normalize(v_norm)
            skel.global_rotations[n_idx] = linalg.quaternion_between_two_vector3(u_norm, v_norm)
        }

        if skel.has_constraint[n_idx] {
            skel.global_rotations[n_idx] = apply_constraint(skel.constraints[n_idx], skel.global_rotations[n_idx])
        }

        skel.global_positions[child_idx] = skel.global_positions[n_idx] + v_norm * skel.segment_lengths[child_idx]
        _backward_pass_tree_dod(skel, child_idx)
    }
}