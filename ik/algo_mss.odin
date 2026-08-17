package ik

import "core:math/linalg"

@(private)
_solve_mss :: proc(s: ^Solver) -> Status {
    if len(s.effector_nodes) == 0 do return .No_Effectors

    chains := make([]^Chain, len(s.effector_nodes), context.temp_allocator)
    for effector_node, i in s.effector_nodes {
        chains[i] = build_chain_backwards(effector_node, s.root, context.temp_allocator)
    }

    for iter in 0..<s.max_iterations {
        // FORWARD PASS
        for chain in chains {
            num_nodes := len(chain.nodes)
            if num_nodes < 2 do continue

            effector_node := chain.nodes[num_nodes - 1]
            effector := effector_node.effector
            if effector == nil do continue

            w_pos := effector.weight_position > 0 ? effector.weight_position : 1.0
            target_pos := linalg.lerp(effector_node.global_position, effector.target_position, w_pos)
            chain.nodes[num_nodes - 1].global_position = target_pos

            for i := num_nodes - 2; i >= 0; i -= 1 {
                curr := chain.nodes[i]
                next := chain.nodes[i + 1]

                dir := curr.global_position - next.global_position
                if linalg.length(dir) > 0.0001 {
                    dir = linalg.normalize(dir)
                    curr.global_position = next.global_position + dir * next.segment_length
                }
            }
        }

        // AVERAGE BRANCH INTERSECTIONS
        _average_branch_intersections(s.root)

        // BACKWARD PASS
        s.root.global_position = s.root.local_position
        _backward_pass_tree(s.root)
    }

    for effector_node in s.effector_nodes {
        if effector_node.effector != nil && effector_node.effector.weight_rotation > 0 {
            effector_node.global_rotation = linalg.quaternion_slerp(
                effector_node.global_rotation,
                effector_node.effector.target_rotation,
                effector_node.effector.weight_rotation,
            )
        }
    }

    return .Success
}

@(private="file")
_average_branch_intersections :: proc(n: ^Node) {
    if len(n.children) > 1 {
        avg_pos := [3]ikreal{0, 0, 0}
        count: ikreal = 0

        for _, child in n.children {
            avg_pos += child.global_position
            count += 1.0
        }

        if count > 0 {
            n.global_position = avg_pos / count
        }
    }

    for _, child in n.children {
        _average_branch_intersections(child)
    }
}

@(private="file")
_backward_pass_tree :: proc(n: ^Node) {
    for _, child in n.children {
        u_norm := linalg.normalize(child.local_position)
        v_norm := child.global_position - n.global_position

        if linalg.length(v_norm) > 0.0001 {
            v_norm = linalg.normalize(v_norm)
            n.global_rotation = linalg.quaternion_between_two_vector3(u_norm, v_norm)
        }

        if n.constraint != nil {
            n.global_rotation = apply_constraint(n.constraint^, n.global_rotation)
        }

        child.global_position = n.global_position + v_norm * child.segment_length
        _backward_pass_tree(child)
    }
}