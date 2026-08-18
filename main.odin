package main

import "core:fmt"
import "core:math"
import "core:math/linalg"
import "vendor:raylib"
import "ik"

Scenario :: struct {
    name:           string,
    algo_name:      string,
    skeleton:       ^ik.Skeleton,
    solver:         ^ik.Solver,
    effectors:      [dynamic]int,
    active_eff_idx: int,
    target_pos:     [3]ik.ikreal,
    
    has_pole:       bool,
    pole_pos:       [3]ik.ikreal,
}

add_bone :: proc(skel: ^ik.Skeleton, parent_idx: int, local_pos: [3]ik.ikreal, constraint: ik.Constraint = {}, has_constraint: bool = false) -> int {
    idx := len(skel.parent_indices)
    append(&skel.local_positions, local_pos)
    append(&skel.local_rotations, quaternion(w = 1, x = 0, y = 0, z = 0))
    append(&skel.global_positions, [3]ik.ikreal{0, 0, 0})
    append(&skel.global_rotations, quaternion(w = 1, x = 0, y = 0, z = 0))
    append(&skel.parent_indices, parent_idx)
    append(&skel.segment_lengths, linalg.length(local_pos))
    append(&skel.constraints, constraint)
    append(&skel.has_constraint, has_constraint)
    return idx
}

is_effector_bone :: proc(solver: ^ik.Solver, bone_idx: int) -> bool {
    if solver == nil do return false
    for eff in solver.effectors {
        if eff.bone_index == bone_idx do return true
    }
    return false
}

draw_bone_recursive :: proc(skel: ^ik.Skeleton, solver: ^ik.Solver, bone_idx: int) {
    pos := raylib.Vector3{
        f32(skel.global_positions[bone_idx].x), 
        f32(skel.global_positions[bone_idx].y), 
        f32(skel.global_positions[bone_idx].z),
    }

    is_eff := is_effector_bone(solver, bone_idx)
    color := is_eff ? raylib.GREEN : raylib.RED

    if is_eff {
        raylib.DrawCube(pos, 0.22, 0.22, 0.22, color)
        raylib.DrawCubeWires(pos, 0.25, 0.25, 0.25, raylib.BLACK)
    } else {
        raylib.DrawSphere(pos, 0.12, color)
    }

    if bone_idx < len(skel.children) {
        for child_idx in skel.children[bone_idx] {
            child_pos := raylib.Vector3{
                f32(skel.global_positions[child_idx].x), 
                f32(skel.global_positions[child_idx].y), 
                f32(skel.global_positions[child_idx].z),
            }
            raylib.DrawLine3D(pos, child_pos, raylib.WHITE)
            draw_bone_recursive(skel, solver, child_idx)
        }
    }
}

draw_armature :: proc(sc: Scenario) {
    if sc.skeleton == nil || len(sc.skeleton.parent_indices) == 0 do return
    for i in 0..<len(sc.skeleton.parent_indices) {
        if sc.skeleton.parent_indices[i] == -1 {
            draw_bone_recursive(sc.skeleton, sc.solver, i)
            break
        }
    }
}

destroy_scenario :: proc(sc: Scenario) {
    if sc.solver != nil {
        ik.solver_destroy(sc.solver)
    }
    if sc.skeleton != nil {
        ik.skeleton_destroy(sc.skeleton)
    }
    delete(sc.effectors)
}

// --- 1. Two-Bone Analytic Arm ---
setup_two_bone :: proc() -> Scenario {
    skel := ik.skeleton_create(16)
    root := add_bone(skel, -1, {0, 0, 0})
    elbow := add_bone(skel, root, {0, 2.0, 0})
    hand := add_bone(skel, elbow, {0, 2.0, 0})
    ik.skeleton_build_children(skel)

    target := [3]ik.ikreal{1.2, 2.5, 0.5}
    solver := ik.solver_create(.Two_Bone, skel)
    
    append(&solver.effectors, ik.Effector{
        bone_index      = hand,
        target_position = target,
        weight_position = 1.0,
    })

    ik.skeleton_calculate_global(skel)

    effs := make([dynamic]int)
    append(&effs, hand)

    return Scenario{
        name           = "1. Two-Bone Analytic Arm",
        algo_name      = "Algorithm: .Two_Bone",
        skeleton       = skel,
        solver         = solver,
        effectors      = effs,
        active_eff_idx = 0,
        target_pos     = target,
    }
}

// --- 2. FABRIK Long Tentacle (10 Joints) ---
setup_fabrik_tentacle :: proc() -> Scenario {
    skel := ik.skeleton_create(16)
    root := add_bone(skel, -1, {0, 0, 0})
    
    curr := root
    for i in 2..=11 {
        curr = add_bone(skel, curr, {0, 0.6, 0})
    }
    last_bone := curr
    ik.skeleton_build_children(skel)

    target := [3]ik.ikreal{2.5, 4.0, 1.0}
    solver := ik.solver_create(.Fabrik, skel)
    
    append(&solver.effectors, ik.Effector{
        bone_index      = last_bone,
        target_position = target,
        weight_position = 1.0,
    })

    ik.skeleton_calculate_global(skel)

    effs := make([dynamic]int)
    append(&effs, last_bone)

    return Scenario{
        name           = "2. FABRIK Tentacle (10 Segments)",
        algo_name      = "Algorithm: .Fabrik",
        skeleton       = skel,
        solver         = solver,
        effectors      = effs,
        active_eff_idx = 0,
        target_pos     = target,
    }
}

// --- 3. Multi-Stem Upper Body ---
setup_biped_body :: proc() -> Scenario {
    skel := ik.skeleton_create(16)
    root := add_bone(skel, -1, {0, 0, 0})
    spine := add_bone(skel, root, {0, 2.0, 0})
    l_shoulder := add_bone(skel, spine, {-1.5, 0.5, 0})
    l_hand := add_bone(skel, l_shoulder, {-1.5, 0, 0})
    r_shoulder := add_bone(skel, spine, {1.5, 0.5, 0})
    r_hand := add_bone(skel, r_shoulder, {1.5, 0, 0})
    ik.skeleton_build_children(skel)

    target_l := [3]ik.ikreal{-2.5, 2.0, 0.5}
    target_r := [3]ik.ikreal{2.5, 2.0, 0.5}

    solver := ik.solver_create(.Mss, skel)
    append(&solver.effectors, ik.Effector{
        bone_index      = l_hand,
        target_position = target_l,
        weight_position = 1.0,
    })
    append(&solver.effectors, ik.Effector{
        bone_index      = r_hand,
        target_position = target_r,
        weight_position = 1.0,
    })

    ik.skeleton_calculate_global(skel)

    effs := make([dynamic]int)
    append(&effs, l_hand)
    append(&effs, r_hand)

    return Scenario{
        name           = "3. Multi-Stem Upper Body (Dual Arms)",
        algo_name      = "Algorithm: .Mss",
        skeleton       = skel,
        solver         = solver,
        effectors      = effs,
        active_eff_idx = 0,
        target_pos     = target_l,
    }
}

// --- 4. Quadruped Spider ---
setup_quadruped_spider :: proc() -> Scenario {
    skel := ik.skeleton_create(16)
    root := add_bone(skel, -1, {0, 2.0, 0})

    effs := make([dynamic]int)
    leg_offsets := [4][3]ik.ikreal{
        {-1.5, -1.5,  1.5},
        { 1.5, -1.5,  1.5},
        {-1.5, -1.5, -1.5},
        { 1.5, -1.5, -1.5},
    }

    solver := ik.solver_create(.Mss, skel)

    for i in 0..<4 {
        hip := add_bone(skel, root, leg_offsets[i] * 0.5)
        foot := add_bone(skel, hip, leg_offsets[i] * 0.5)

        target := leg_offsets[i]
        append(&solver.effectors, ik.Effector{
            bone_index      = foot,
            target_position = target,
            weight_position = 1.0,
        })
        append(&effs, foot)
    }
    ik.skeleton_build_children(skel)
    ik.skeleton_calculate_global(skel)

    return Scenario{
        name           = "4. Quadruped / Spider (4 Branching Legs)",
        algo_name      = "Algorithm: .Mss",
        skeleton       = skel,
        solver         = solver,
        effectors      = effs,
        active_eff_idx = 0,
        target_pos     = leg_offsets[0],
    }
}

// --- 5. Interactive Pole Target Test ---
setup_pole_target_test :: proc() -> Scenario {
    skel := ik.skeleton_create(16)
    root := add_bone(skel, -1, {0, 0, 0})
    elbow := add_bone(skel, root, {0, 2.0, 0})
    hand := add_bone(skel, elbow, {0, 2.0, 0})
    ik.skeleton_build_children(skel)

    target := [3]ik.ikreal{0.0, 2.5, 1.0}
    pole_pos := [3]ik.ikreal{-2.0, 2.0, 0.0}

    solver := ik.solver_create(.Two_Bone, skel)
    append(&solver.effectors, ik.Effector{
        bone_index      = hand,
        target_position = target,
        weight_position = 1.0,
        use_pole_target = true,
        pole_target     = pole_pos,
        pole_weight     = 1.0,
    })

    ik.skeleton_calculate_global(skel)

    effs := make([dynamic]int)
    append(&effs, hand)

    return Scenario{
        name           = "5. Pole Target Joint Direction (Elbow Control)",
        algo_name      = "Algorithm: .Two_Bone (with Pole Target)",
        skeleton       = skel,
        solver         = solver,
        effectors      = effs,
        active_eff_idx = 0,
        target_pos     = target,
        has_pole       = true,
        pole_pos       = pole_pos,
    }
}

// --- 6. Weighted Position & Orientation Blending ---
setup_weighted_blending :: proc() -> Scenario {
    skel := ik.skeleton_create(16)
    root := add_bone(skel, -1, {0, 0, 0})
    mid := add_bone(skel, root, {0, 2.0, 0})
    tip := add_bone(skel, mid, {0, 2.0, 0})
    ik.skeleton_build_children(skel)

    target := [3]ik.ikreal{2.0, 2.0, 0.0}
    solver := ik.solver_create(.Fabrik, skel)
    
    append(&solver.effectors, ik.Effector{
        bone_index      = tip,
        target_position = target,
        weight_position = 0.5,
        weight_rotation = 0.5,
    })

    ik.skeleton_calculate_global(skel)

    effs := make([dynamic]int)
    append(&effs, tip)

    return Scenario{
        name           = "6. Effector Weight Blending (50% Influence)",
        algo_name      = "Algorithm: .Fabrik (weight_position = 0.5)",
        skeleton       = skel,
        solver         = solver,
        effectors      = effs,
        active_eff_idx = 0,
        target_pos     = target,
    }
}

// --- 7. Procedural Bone Stretching Test ---
setup_bone_stretching :: proc() -> Scenario {
    skel := ik.skeleton_create(16)
    root := add_bone(skel, -1, {0, 0, 0})
    elbow := add_bone(skel, root, {0, 2.0, 0})
    hand := add_bone(skel, elbow, {0, 2.0, 0})
    ik.skeleton_build_children(skel)

    target := [3]ik.ikreal{0.0, 6.5, 0.0}
    solver := ik.solver_create(.Two_Bone, skel)
    
    append(&solver.effectors, ik.Effector{
        bone_index      = hand,
        target_position = target,
        weight_position = 1.0,
    })
    
    solver.enable_stretching = true
    solver.max_stretch_ratio = 2.0

    ik.skeleton_calculate_global(skel)

    effs := make([dynamic]int)
    append(&effs, hand)

    return Scenario{
        name           = "7. Procedural Bone Stretching Test",
        algo_name      = "Algorithm: .Two_Bone (Stretching Enabled)",
        skeleton       = skel,
        solver         = solver,
        effectors      = effs,
        active_eff_idx = 0,
        target_pos     = target,
    }
}

// --- 8. Root Offset Motion Test ---
setup_root_offset :: proc() -> Scenario {
    skel := ik.skeleton_create(16)
    root := add_bone(skel, -1, {0, 0, 0})
    elbow := add_bone(skel, root, {0, 2.0, 0})
    hand := add_bone(skel, elbow, {0, 2.0, 0})
    ik.skeleton_build_children(skel)

    target := [3]ik.ikreal{0.0, 7.0, 0.0}
    solver := ik.solver_create(.Fabrik, skel)
    
    append(&solver.effectors, ik.Effector{
        bone_index      = hand,
        target_position = target,
        weight_position = 1.0,
    })

    solver.enable_root_offset = true
    solver.root_offset_weight = 0.9
    solver.root_offset_max    = 5.0

    ik.skeleton_calculate_global(skel)

    effs := make([dynamic]int)
    append(&effs, hand)

    return Scenario{
        name           = "8. Root Offset Motion Test",
        algo_name      = "Algorithm: .Fabrik (Root Displacement Enabled)",
        skeleton       = skel,
        solver         = solver,
        effectors      = effs,
        active_eff_idx = 0,
        target_pos     = target,
    }
}

// --- 9. Joint Hinge Constraint Test ---
setup_hinge_constraint :: proc() -> Scenario {
    skel := ik.skeleton_create(16)
    root := add_bone(skel, -1, {0, 0, 0})

    hinge := ik.constraint_create_hinge(
        axis      = [3]ik.ikreal{1, 0, 0},
        min_angle = -math.RAD_PER_DEG * 5,
        max_angle =  math.RAD_PER_DEG * 5,
    )
    elbow := add_bone(skel, root, {0, 2.0, 0}, hinge, true)
    hand := add_bone(skel, elbow, {0, 2.0, 0})
    ik.skeleton_build_children(skel)

    target := [3]ik.ikreal{0.0, 3.0, 1.5}
    solver := ik.solver_create(.Fabrik, skel)
    
    append(&solver.effectors, ik.Effector{
        bone_index      = hand,
        target_position = target,
        weight_position = 1.0,
    })

    ik.skeleton_calculate_global(skel)

    effs := make([dynamic]int)
    append(&effs, hand)

    return Scenario{
        name           = "9. Joint Hinge Constraint Test",
        algo_name      = "Algorithm: .Fabrik (Rigidly Clamped Hinge)",
        skeleton       = skel,
        solver         = solver,
        effectors      = effs,
        active_eff_idx = 0,
        target_pos     = target,
    }
}

// --- 10. Terrain Adaptation (Foot-IK) ---
setup_terrain_foot_ik :: proc() -> Scenario {
    skel := ik.skeleton_create(16)
    root := add_bone(skel, -1, {0, 2.5, 0})

    l_hip := add_bone(skel, root, {-0.6, 0, 0})
    l_knee := add_bone(skel, l_hip, {0, -1.0, 0})
    l_foot := add_bone(skel, l_knee, {0, -1.0, 0})

    r_hip := add_bone(skel, root, {0.6, 0, 0})
    r_knee := add_bone(skel, r_hip, {0, -1.0, 0})
    r_foot := add_bone(skel, r_knee, {0, -1.0, 0})
    ik.skeleton_build_children(skel)

    target_l := [3]ik.ikreal{-0.6, 0.0, 0.5}
    target_r := [3]ik.ikreal{0.6, 0.0, -0.5}

    solver := ik.solver_create(.Mss, skel)
    append(&solver.effectors, ik.Effector{
        bone_index      = l_foot,
        target_position = target_l,
        weight_position = 1.0,
    })
    append(&solver.effectors, ik.Effector{
        bone_index      = r_foot,
        target_position = target_r,
        weight_position = 1.0,
    })

    ik.skeleton_calculate_global(skel)

    effs := make([dynamic]int)
    append(&effs, l_foot)
    append(&effs, r_foot)

    return Scenario{
        name           = "10. Terrain Adaptation (Foot-IK)",
        algo_name      = "Algorithm: .Mss (Ground Snap Simulation)",
        skeleton       = skel,
        solver         = solver,
        effectors      = effs,
        active_eff_idx = 0,
        target_pos     = target_l,
    }
}

// --- 11. Head & Neck Look-At Target ---
setup_head_look_at :: proc() -> Scenario {
    skel := ik.skeleton_create(16)
    root := add_bone(skel, -1, {0, 0, 0})
    spine := add_bone(skel, root, {0, 1.5, 0})

    neck_constraint := ik.constraint_create_hinge(
        axis      = [3]ik.ikreal{0, 1, 0}, 
        min_angle = -math.RAD_PER_DEG * 75,
        max_angle =  math.RAD_PER_DEG * 75,
    )
    neck := add_bone(skel, spine, {0, 0.8, 0}, neck_constraint, true) // Passed directly as value
    head := add_bone(skel, neck, {0, 0.5, 0})
    ik.skeleton_build_children(skel)

    target := [3]ik.ikreal{1.5, 3.0, 1.0}
    solver := ik.solver_create(.Look_At, skel)
    
    append(&solver.effectors, ik.Effector{
        bone_index      = head,
        target_position = target,
        weight_position = 1.0,
    })

    ik.skeleton_calculate_global(skel)

    effs := make([dynamic]int)
    append(&effs, head)

    return Scenario{
        name           = "11. Head & Neck Look-At Target",
        algo_name      = "Algorithm: .Look_At (Hinge Yaw Constraint)",
        skeleton       = skel,
        solver         = solver,
        effectors      = effs,
        active_eff_idx = 0,
        target_pos     = target,
    }
}

main :: proc() {
    raylib.InitWindow(1280, 720, "Odin IK - Full Scenario Suite (DOD)")
    defer raylib.CloseWindow()
    raylib.SetTargetFPS(60)

    camera := raylib.Camera3D{
        position   = {0, 4, 11},
        target     = {0, 2, 0},
        up         = {0, 1, 0},
        fovy       = 45,
        projection = .PERSPECTIVE,
    }

    current_idx := 0
    total_scenarios := 11

    load_current :: proc(idx: int) -> Scenario {
        switch idx {
        case 0:  return setup_two_bone()
        case 1:  return setup_fabrik_tentacle()
        case 2:  return setup_biped_body()
        case 3:  return setup_quadruped_spider()
        case 4:  return setup_pole_target_test()
        case 5:  return setup_weighted_blending()
        case 6:  return setup_bone_stretching()
        case 7:  return setup_root_offset()
        case 8:  return setup_hinge_constraint()
        case 9:  return setup_terrain_foot_ik()
        case 10: return setup_head_look_at()
        }
        return setup_two_bone()
    }

    sc := load_current(current_idx)

    for !raylib.WindowShouldClose() {
        // --- Scenario Navigation ---
        if raylib.IsKeyPressed(.RIGHT) {
            destroy_scenario(sc)
            current_idx = (current_idx + 1) % total_scenarios
            sc = load_current(current_idx)
        }
        if raylib.IsKeyPressed(.LEFT) {
            destroy_scenario(sc)
            current_idx = (current_idx - 1 + total_scenarios) % total_scenarios
            sc = load_current(current_idx)
        }

        // --- Cycle Active Effector ---
        if raylib.IsKeyPressed(.TAB) && len(sc.effectors) > 1 {
            sc.active_eff_idx = (sc.active_eff_idx + 1) % len(sc.effectors)
            active_bone_idx := sc.effectors[sc.active_eff_idx]
            for eff in sc.solver.effectors {
                if eff.bone_index == active_bone_idx {
                    sc.target_pos = eff.target_position
                    break
                }
            }
        }

        // --- Effector Target Movement ---
        speed: ik.ikreal = 0.06
        if raylib.IsKeyDown(.D) do sc.target_pos.x += speed
        if raylib.IsKeyDown(.A) do sc.target_pos.x -= speed
        if raylib.IsKeyDown(.W) do sc.target_pos.y += speed
        if raylib.IsKeyDown(.S) do sc.target_pos.y -= speed
        if raylib.IsKeyDown(.Q) do sc.target_pos.z += speed
        if raylib.IsKeyDown(.E) do sc.target_pos.z -= speed

        if len(sc.effectors) > 0 {
            active_bone_idx := sc.effectors[sc.active_eff_idx]
            for &eff in sc.solver.effectors {
                if eff.bone_index == active_bone_idx {
                    eff.target_position = sc.target_pos
                    break
                }
            }
        }

        // --- Special Terrain Adaptation Logic for Scenario 10 ---
        if current_idx == 9 {
            time_f32 := f32(raylib.GetTime())
            for bone_idx, i in sc.effectors {
                for &eff in sc.solver.effectors {
                    if eff.bone_index == bone_idx {
                        t := eff.target_position
                        t.y = math.sin(t.x + time_f32 * 2.0 + f32(i) * 3.14) * 0.4
                        eff.target_position = t
                        break
                    }
                }
            }
        }

        // --- Pole Target Controls (I/K/J/L keys) ---
        if sc.has_pole {
            if raylib.IsKeyDown(.L) do sc.pole_pos.x += speed
            if raylib.IsKeyDown(.J) do sc.pole_pos.x -= speed
            if raylib.IsKeyDown(.I) do sc.pole_pos.y += speed
            if raylib.IsKeyDown(.K) do sc.pole_pos.y -= speed

            active_bone_idx := sc.effectors[sc.active_eff_idx]
            for &eff in sc.solver.effectors {
                if eff.bone_index == active_bone_idx {
                    eff.pole_target = sc.pole_pos
                    break
                }
            }
        }

        ik.solver_solve(sc.solver)

        // --- Render Pass ---
        raylib.BeginDrawing()
        raylib.ClearBackground(raylib.DARKGRAY)

        raylib.BeginMode3D(camera)
        raylib.DrawGrid(10, 1.0)

        // Draw Effector Targets
        for bone_idx, i in sc.effectors {
            target_pos: [3]ik.ikreal
            found := false
            for eff in sc.solver.effectors {
                if eff.bone_index == bone_idx {
                    target_pos = eff.target_position
                    found = true
                    break
                }
            }
            if !found do continue

            t_vec := raylib.Vector3{f32(target_pos.x), f32(target_pos.y), f32(target_pos.z)}

            if i == sc.active_eff_idx {
                raylib.DrawSphere(t_vec, 0.14, raylib.YELLOW)
                raylib.DrawSphereWires(t_vec, 0.18, 8, 8, raylib.GOLD)
            } else {
                raylib.DrawSphere(t_vec, 0.08, raylib.ORANGE)
            }
        }

        // Draw Pole Target Marker (Cyan Sphere)
        if sc.has_pole {
            p_vec := raylib.Vector3{f32(sc.pole_pos.x), f32(sc.pole_pos.y), f32(sc.pole_pos.z)}
            raylib.DrawSphere(p_vec, 0.14, raylib.SKYBLUE)
            raylib.DrawSphereWires(p_vec, 0.18, 8, 8, raylib.BLUE)

            root_idx := 0
            for i in 0..<len(sc.skeleton.parent_indices) {
                if sc.skeleton.parent_indices[i] == -1 {
                    root_idx = i
                    break
                }
            }
            root_pos := sc.skeleton.global_positions[root_idx]
            root_vec := raylib.Vector3{f32(root_pos.x), f32(root_pos.y), f32(root_pos.z)}
            raylib.DrawLine3D(root_vec, p_vec, raylib.SKYBLUE)
        }

        draw_armature(sc)
        raylib.EndMode3D()

        // UI Overlay
        raylib.DrawRectangle(10, 10, 520, 160, raylib.ColorAlpha(raylib.BLACK, 0.7))
        raylib.DrawText(fmt.ctprintf("%s", sc.name), 20, 20, 20, raylib.WHITE)
        raylib.DrawText(fmt.ctprintf("%s", sc.algo_name), 20, 45, 18, raylib.GREEN)
        raylib.DrawText("Target: W/A/S/D (X/Y) | Q/E (Z)", 20, 72, 15, raylib.LIGHTGRAY)
        if sc.has_pole {
            raylib.DrawText("Pole Target (Cyan): I/K/J/L (Move Pole X/Y)", 20, 92, 15, raylib.SKYBLUE)
        }
        raylib.DrawText("Switch Scenario: LEFT / RIGHT Arrows", 20, 115, 15, raylib.YELLOW)
        if len(sc.effectors) > 1 {
            raylib.DrawText(fmt.ctprintf("Active Effector: %d / %d (Press TAB)", sc.active_eff_idx + 1, len(sc.effectors)), 20, 138, 15, raylib.ORANGE)
        }

        raylib.EndDrawing()
        free_all(context.temp_allocator)
    }

    destroy_scenario(sc)
}