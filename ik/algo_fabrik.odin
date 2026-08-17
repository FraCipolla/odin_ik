package ik

import "core:math/linalg"

@(private)
_solve_fabrik :: proc(s: ^Solver) -> Status {
    if len(s.effector_nodes) == 0 do return .No_Effectors

    for effector_node in s.effector_nodes {
        effector := effector_node.effector
        if effector == nil do continue

        // ---------------------------------------------------------------------
        // STEP 1: CONSTRUCT CHAIN & ALLOCATE WORKING MEMORY
        // ---------------------------------------------------------------------
        chain := build_chain_backwards(effector_node, s.root, context.temp_allocator)
        num_nodes := len(chain.nodes)
        if num_nodes < 2 do continue

        num_bones := num_nodes - 1
        positions := make([][3]ikreal, num_nodes, context.temp_allocator)
        rest_lengths := make([]ikreal, num_bones, context.temp_allocator)

        total_rest_length: ikreal = 0.0
        for i in 0..<num_nodes {
            positions[i] = chain.nodes[i].global_position
            if i < num_bones {
                dist := linalg.length(chain.nodes[i + 1].global_position - chain.nodes[i].global_position)
                rest_lengths[i] = dist
                total_rest_length += dist
            }
        }

        // ---------------------------------------------------------------------
        // STEP 2: BLEND TARGET POSITION & INITIAL DISTANCE
        // ---------------------------------------------------------------------
        w_pos := effector.weight_position > 0 ? effector.weight_position : 1.0
        target_pos := linalg.lerp(effector_node.global_position, effector.target_position, w_pos)
        root_pos := positions[0]

        dist_to_target := linalg.length(target_pos - root_pos)

        // ---------------------------------------------------------------------
        // STEP 2b: APPLY ROOT OFFSET FIRST (Priority 1)
        // ---------------------------------------------------------------------
        if s.enable_root_offset && dist_to_target > total_rest_length {
            new_root_pos := calc_root_offset(
                root_pos      = positions[0],
                target_pos    = target_pos,
                total_reach   = total_rest_length,
                weight        = s.root_offset_weight,
                max_offset    = s.root_offset_max,
                lock_vertical = true,
            )
            
            // Shift entire initial positions array by root displacement delta
            root_delta := new_root_pos - positions[0]
            for i in 0..<num_nodes {
                positions[i] += root_delta
            }
        
            root_pos = positions[0]
            chain.nodes[0].global_position = root_pos
            
            // Recompute distance to target *after* root displacement
            dist_to_target = linalg.length(target_pos - root_pos)
        }

        // ---------------------------------------------------------------------
        // STEP 2c: APPLY PROCEDURAL STRETCHING TO REMAINDER (Priority 2)
        // ---------------------------------------------------------------------
        active_lengths := make([]ikreal, num_bones, context.temp_allocator)
        copy(active_lengths, rest_lengths)

        if s.enable_stretching && dist_to_target > total_rest_length {
            stretch_ratio := dist_to_target / total_rest_length
            if s.max_stretch_ratio > 1.0 {
                stretch_ratio = min(stretch_ratio, s.max_stretch_ratio)
            }
            for i in 0..<num_bones {
                active_lengths[i] = rest_lengths[i] * stretch_ratio
            }
        }

        // ---------------------------------------------------------------------
        // STEP 3: SOLVE JOINT POSITIONS (UNREACHABLE VS ITERATIVE PASSES)
        // ---------------------------------------------------------------------
        if !s.enable_stretching && dist_to_target > total_rest_length {
            // UNREACHABLE TARGET: Straighten chain along vector toward target
            for i in 0..<num_bones {
                r := linalg.length(target_pos - positions[i])
                if r > 0.0001 {
                    lambda := active_lengths[i] / r
                    positions[i + 1] = linalg.lerp(positions[i], target_pos, lambda)
                }
            }
        } else {
            // REACHABLE TARGET: Run Forward & Backward FABRIK Iterations
            for iter in 0..<s.max_iterations {
                // Convergence check: End effector is close enough to target
                if linalg.length(positions[num_nodes - 1] - target_pos) < s.tolerance {
                    break
                }

                // --- PASS 1: FORWARD (Target -> Root) ---
                positions[num_nodes - 1] = target_pos
                for i := num_nodes - 2; i >= 0; i -= 1 {
                    dir := positions[i] - positions[i + 1]
                    if linalg.length(dir) > 0.0001 {
                        dir = linalg.normalize(dir)
                        positions[i] = positions[i + 1] + dir * active_lengths[i]
                    }
                }

                // --- PASS 2: BACKWARD (Root -> Target) ---
                positions[0] = root_pos
                for i in 0..<num_bones {
                    dir := positions[i + 1] - positions[i]
                    if linalg.length(dir) > 0.0001 {
                        dir = linalg.normalize(dir)
                        positions[i + 1] = positions[i] + dir * active_lengths[i]
                    }
                }

                // --- PASS 3: APPLY POLE TARGET PLANE CORRECTION ---
                if effector.use_pole_target && effector.pole_weight > 0 {
                    apply_fabrik_pole_target(positions, effector.pole_target, effector.pole_weight)
                }
            }
        }

        // ---------------------------------------------------------------------
        // STEP 4: WRITE BACK SOLVED POSITIONS TO NODES
        // ---------------------------------------------------------------------
        for i in 0..<num_nodes {
            chain.nodes[i].global_position = positions[i]
        }

        // ---------------------------------------------------------------------
        // STEP 5: ORIENT JOINT ROTATIONS & APPLY CONSTRAINTS
        // ---------------------------------------------------------------------
        for i in 0..<num_bones {
            curr := chain.nodes[i]
            next := chain.nodes[i + 1]

            u_norm := linalg.normalize(next.local_position)
            v_norm := linalg.normalize(next.global_position - curr.global_position)

            if linalg.length(v_norm) > 0.0001 {
                curr.global_rotation = linalg.quaternion_between_two_vector3(u_norm, v_norm)
            }

            // Clamp joint rotation if a constraint (Hinge or Cone) is attached
            if curr.constraint != nil {
                old_next_pos := next.global_position
                curr.global_rotation = apply_constraint(curr.constraint^, curr.global_rotation)
                
                // CRITICAL: Re-derive the child's global position based on the constrained rotation
                bone_len := rest_lengths[i]
                constrained_dir := linalg.mul(curr.global_rotation, u_norm)
                next.global_position = curr.global_position + constrained_dir * bone_len
                
                // Propagate any resulting position shift down the rest of the chain
                pos_delta := next.global_position - old_next_pos
                for j in (i + 2)..<num_nodes {
                    chain.nodes[j].global_position += pos_delta
                }
            }
        }

        // ---------------------------------------------------------------------
        // STEP 6: APPLY EFFECTOR ROTATION WEIGHT
        // ---------------------------------------------------------------------
        if effector.weight_rotation > 0 {
            effector_node.global_rotation = linalg.quaternion_slerp(
                effector_node.global_rotation,
                effector.target_rotation,
                effector.weight_rotation,
            )
        }
    }

    return .Success
}

@(private)
apply_fabrik_pole_target :: proc(positions: [][3]ikreal, pole_target: [3]ikreal, weight: ikreal) {
    n := len(positions)
    if n < 3 do return

    root_pos := positions[0]
    target_pos := positions[n - 1]

    line_dir := target_pos - root_pos
    line_len := linalg.length(line_dir)
    if line_len < 0.0001 do return
    line_norm := line_dir / line_len

    // Loop through intermediate joints (excluding root and effector)
    for i in 1..<n - 1 {
        // Project current node position onto root-to-target line
        proj_length := linalg.dot(positions[i] - root_pos, line_norm)
        proj_point := root_pos + line_norm * proj_length

        // Vector from projected baseline to actual pole target
        pole_dir := pole_target - proj_point
        pole_dist := linalg.length(pole_dir)
        if pole_dist < 0.0001 do continue
        pole_dir_norm := pole_dir / pole_dist

        // Current distance of bone joint from baseline
        current_dir := positions[i] - proj_point
        current_dist := linalg.length(current_dir)

        // Rotate/Pull joint toward pole direction
        ideal_pos := proj_point + pole_dir_norm * current_dist
        positions[i] = linalg.lerp(positions[i], ideal_pos, weight)
    }
}