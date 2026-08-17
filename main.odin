package main

import "core:fmt"
import "core:math"
import "vendor:raylib"
import "ik"

Scenario :: struct {
    name:              string,
    algo_name:         string,
    root:              ^ik.Node,
    solver:            ^ik.Solver,
    effectors:         [dynamic]^ik.Node,
    active_eff_idx:    int,
    target_pos:        [3]ik.ikreal,
    
    // Pole Target Controls
    has_pole:          bool,
    pole_pos:          [3]ik.ikreal,
}

draw_armature :: proc(n: ^ik.Node) {
    if n == nil do return

    pos := raylib.Vector3{f32(n.global_position.x), f32(n.global_position.y), f32(n.global_position.z)}

    color := raylib.RED
    if n.effector != nil do color = raylib.GREEN

    // Draw effector nodes (like the head or hands) as cubes, regular joints as spheres
    if n.effector != nil {
        raylib.DrawCube(pos, 0.22, 0.22, 0.22, color)
        raylib.DrawCubeWires(pos, 0.25, 0.25, 0.25, raylib.BLACK)
    } else {
        raylib.DrawSphere(pos, 0.12, color)
    }

    for _, child in n.children {
        child_pos := raylib.Vector3{f32(child.global_position.x), f32(child.global_position.y), f32(child.global_position.z)}
        raylib.DrawLine3D(pos, child_pos, raylib.WHITE)
        draw_armature(child)
    }
}

destroy_scenario :: proc(sc: ^Scenario) {
    if sc.solver != nil {
        sc.solver.root = nil
        ik.solver_destroy(sc.solver)
        sc.solver = nil
    }
    if sc.root != nil {
        ik.node_destroy(sc.root)
        sc.root = nil
    }
    delete(sc.effectors)
}

// --- 1. Two-Bone Analytic Arm ---
setup_two_bone :: proc() -> Scenario {
    root := ik.node_create(guid = 1)
    root.local_position = [3]ik.ikreal{0, 0, 0}

    elbow := ik.node_create(guid = 2)
    elbow.local_position = [3]ik.ikreal{0, 2.0, 0}
    ik.node_add_child(root, elbow)

    hand := ik.node_create(guid = 3)
    hand.local_position = [3]ik.ikreal{0, 2.0, 0}
    ik.node_add_child(elbow, hand)

    target := [3]ik.ikreal{1.2, 2.5, 0.5}
    hand.effector = ik.effector_create(target)

    ik.node_calculate_global(root)
    solver := ik.solver_create(.Two_Bone)
    ik.solver_set_tree(solver, root)

    effs := make([dynamic]^ik.Node)
    append(&effs, hand)

    return Scenario{
        name          = "1. Two-Bone Analytic Arm",
        algo_name     = "Algorithm: .Two_Bone",
        root          = root,
        solver        = solver,
        effectors     = effs,
        active_eff_idx = 0,
        target_pos    = target,
    }
}

// --- 2. FABRIK Long Tentacle (10 Joints) ---
setup_fabrik_tentacle :: proc() -> Scenario {
    root := ik.node_create(guid = 1)
    root.local_position = [3]ik.ikreal{0, 0, 0}

    parent := root
    last_node: ^ik.Node = nil

    for i in 2..=11 {
        child := ik.node_create(guid = u32(i))
        child.local_position = [3]ik.ikreal{0, 0.6, 0}
        ik.node_add_child(parent, child)
        parent = child
        last_node = child
    }

    target := [3]ik.ikreal{2.5, 4.0, 1.0}
    last_node.effector = ik.effector_create(target)

    ik.node_calculate_global(root)
    solver := ik.solver_create(.Fabrik)
    ik.solver_set_tree(solver, root)

    effs := make([dynamic]^ik.Node)
    append(&effs, last_node)

    return Scenario{
        name          = "2. FABRIK Tentacle (10 Segments)",
        algo_name     = "Algorithm: .Fabrik",
        root          = root,
        solver        = solver,
        effectors     = effs,
        active_eff_idx = 0,
        target_pos    = target,
    }
}

// --- 3. Multi-Stem Upper Body ---
setup_biped_body :: proc() -> Scenario {
    root := ik.node_create(guid = 1)
    root.local_position = [3]ik.ikreal{0, 0, 0}

    spine := ik.node_create(guid = 2)
    spine.local_position = [3]ik.ikreal{0, 2.0, 0}
    ik.node_add_child(root, spine)

    l_shoulder := ik.node_create(guid = 3)
    l_shoulder.local_position = [3]ik.ikreal{-1.5, 0.5, 0}
    ik.node_add_child(spine, l_shoulder)

    l_hand := ik.node_create(guid = 4)
    l_hand.local_position = [3]ik.ikreal{-1.5, 0, 0}
    ik.node_add_child(l_shoulder, l_hand)

    r_shoulder := ik.node_create(guid = 5)
    r_shoulder.local_position = [3]ik.ikreal{1.5, 0.5, 0}
    ik.node_add_child(spine, r_shoulder)

    r_hand := ik.node_create(guid = 6)
    r_hand.local_position = [3]ik.ikreal{1.5, 0, 0}
    ik.node_add_child(r_shoulder, r_hand)

    target_l := [3]ik.ikreal{-2.5, 2.0, 0.5}
    target_r := [3]ik.ikreal{2.5, 2.0, 0.5}

    l_hand.effector = ik.effector_create(target_l)
    r_hand.effector = ik.effector_create(target_r)

    ik.node_calculate_global(root)
    solver := ik.solver_create(.Mss)
    ik.solver_set_tree(solver, root)

    effs := make([dynamic]^ik.Node)
    append(&effs, l_hand)
    append(&effs, r_hand)

    return Scenario{
        name          = "3. Multi-Stem Upper Body (Dual Arms)",
        algo_name     = "Algorithm: .Mss",
        root          = root,
        solver        = solver,
        effectors     = effs,
        active_eff_idx = 0,
        target_pos    = target_l,
    }
}

// --- 4. Quadruped Spider ---
setup_quadruped_spider :: proc() -> Scenario {
    root := ik.node_create(guid = 1)
    root.local_position = [3]ik.ikreal{0, 2.0, 0}

    effs := make([dynamic]^ik.Node)
    leg_offsets := [4][3]ik.ikreal{
        {-1.5, -1.5,  1.5},
        { 1.5, -1.5,  1.5},
        {-1.5, -1.5, -1.5},
        { 1.5, -1.5, -1.5},
    }

    for i in 0..<4 {
        hip := ik.node_create(guid = u32(2 + i * 2))
        hip.local_position = leg_offsets[i] * 0.5
        ik.node_add_child(root, hip)

        foot := ik.node_create(guid = u32(3 + i * 2))
        foot.local_position = leg_offsets[i] * 0.5
        ik.node_add_child(hip, foot)

        target := leg_offsets[i]
        foot.effector = ik.effector_create(target)
        append(&effs, foot)
    }

    ik.node_calculate_global(root)
    solver := ik.solver_create(.Mss)
    ik.solver_set_tree(solver, root)

    return Scenario{
        name          = "4. Quadruped / Spider (4 Branching Legs)",
        algo_name     = "Algorithm: .Mss",
        root          = root,
        solver        = solver,
        effectors     = effs,
        active_eff_idx = 0,
        target_pos    = leg_offsets[0],
    }
}

// --- 5. Interactive Pole Target Test ---
setup_pole_target_test :: proc() -> Scenario {
    root := ik.node_create(guid = 1)
    root.local_position = [3]ik.ikreal{0, 0, 0}

    elbow := ik.node_create(guid = 2)
    elbow.local_position = [3]ik.ikreal{0, 2.0, 0}
    ik.node_add_child(root, elbow)

    hand := ik.node_create(guid = 3)
    hand.local_position = [3]ik.ikreal{0, 2.0, 0}
    ik.node_add_child(elbow, hand)

    target := [3]ik.ikreal{0.0, 2.5, 1.0}
    pole_pos := [3]ik.ikreal{-2.0, 2.0, 0.0}

    hand.effector = ik.effector_create(target)
    hand.effector.use_pole_target = true
    hand.effector.pole_target = pole_pos
    hand.effector.pole_weight = 1.0

    ik.node_calculate_global(root)
    solver := ik.solver_create(.Two_Bone)
    ik.solver_set_tree(solver, root)

    effs := make([dynamic]^ik.Node)
    append(&effs, hand)

    return Scenario{
        name          = "5. Pole Target Joint Direction (Elbow Control)",
        algo_name     = "Algorithm: .Two_Bone (with Pole Target)",
        root          = root,
        solver        = solver,
        effectors     = effs,
        active_eff_idx = 0,
        target_pos    = target,
        has_pole      = true,
        pole_pos      = pole_pos,
    }
}

// --- 6. Weighted Position & Orientation Blending ---
setup_weighted_blending :: proc() -> Scenario {
    root := ik.node_create(guid = 1)
    root.local_position = [3]ik.ikreal{0, 0, 0}

    mid := ik.node_create(guid = 2)
    mid.local_position = [3]ik.ikreal{0, 2.0, 0}
    ik.node_add_child(root, mid)

    tip := ik.node_create(guid = 3)
    tip.local_position = [3]ik.ikreal{0, 2.0, 0}
    ik.node_add_child(mid, tip)

    target := [3]ik.ikreal{2.0, 2.0, 0.0}
    tip.effector = ik.effector_create(target)
    
    tip.effector.weight_position = 0.5
    tip.effector.weight_rotation = 0.5

    ik.node_calculate_global(root)
    solver := ik.solver_create(.Fabrik)
    ik.solver_set_tree(solver, root)

    effs := make([dynamic]^ik.Node)
    append(&effs, tip)

    return Scenario{
        name          = "6. Effector Weight Blending (50% Influence)",
        algo_name     = "Algorithm: .Fabrik (weight_position = 0.5)",
        root          = root,
        solver        = solver,
        effectors     = effs,
        active_eff_idx = 0,
        target_pos    = target,
    }
}

// --- 7. Procedural Bone Stretching Test ---
setup_bone_stretching :: proc() -> Scenario {
    root := ik.node_create(guid = 1)
    root.local_position = [3]ik.ikreal{0, 0, 0}

    elbow := ik.node_create(guid = 2)
    elbow.local_position = [3]ik.ikreal{0, 2.0, 0}
    ik.node_add_child(root, elbow)

    hand := ik.node_create(guid = 3)
    hand.local_position = [3]ik.ikreal{0, 2.0, 0}
    ik.node_add_child(elbow, hand)

    target := [3]ik.ikreal{0.0, 6.5, 0.0}
    hand.effector = ik.effector_create(target)

    ik.node_calculate_global(root)
    solver := ik.solver_create(.Two_Bone)
    ik.solver_set_tree(solver, root)
    
    solver.enable_stretching = true
    solver.max_stretch_ratio = 2.0

    effs := make([dynamic]^ik.Node)
    append(&effs, hand)

    return Scenario{
        name          = "7. Procedural Bone Stretching Test",
        algo_name     = "Algorithm: .Two_Bone (Stretching Enabled)",
        root          = root,
        solver        = solver,
        effectors     = effs,
        active_eff_idx = 0,
        target_pos    = target,
    }
}

// --- 8. Root Offset Motion Test ---
setup_root_offset :: proc() -> Scenario {
    root := ik.node_create(guid = 1)
    root.local_position = [3]ik.ikreal{0, 0, 0}

    elbow := ik.node_create(guid = 2)
    elbow.local_position = [3]ik.ikreal{0, 2.0, 0}
    ik.node_add_child(root, elbow)

    hand := ik.node_create(guid = 3)
    hand.local_position = [3]ik.ikreal{0, 2.0, 0}
    ik.node_add_child(elbow, hand)

    target := [3]ik.ikreal{0.0, 7.0, 0.0}
    hand.effector = ik.effector_create(target)

    ik.node_calculate_global(root)
    solver := ik.solver_create(.Fabrik)
    ik.solver_set_tree(solver, root)

    solver.enable_root_offset = true
    solver.root_offset_weight = 0.9
    solver.root_offset_max    = 5.0

    effs := make([dynamic]^ik.Node)
    append(&effs, hand)

    return Scenario{
        name          = "8. Root Offset Motion Test",
        algo_name     = "Algorithm: .Fabrik (Root Displacement Enabled)",
        root          = root,
        solver        = solver,
        effectors     = effs,
        active_eff_idx = 0,
        target_pos    = target,
    }
}

// --- 9. Joint Hinge Constraint Test ---
setup_hinge_constraint :: proc() -> Scenario {
    root := ik.node_create(guid = 1)
    root.local_position = [3]ik.ikreal{0, 0, 0}

    elbow := ik.node_create(guid = 2)
    elbow.local_position = [3]ik.ikreal{0, 2.0, 0}
    ik.node_add_child(root, elbow)

    hand := ik.node_create(guid = 3)
    hand.local_position = [3]ik.ikreal{0, 2.0, 0}
    ik.node_add_child(elbow, hand)

    elbow.constraint = ik.constraint_create_hinge(
        axis      = [3]ik.ikreal{1, 0, 0},
        min_angle = -math.RAD_PER_DEG * 5,
        max_angle =  math.RAD_PER_DEG * 5,
    )

    target := [3]ik.ikreal{0.0, 3.0, 1.5}
    hand.effector = ik.effector_create(target)

    ik.node_calculate_global(root)
    solver := ik.solver_create(.Fabrik)
    ik.solver_set_tree(solver, root)

    effs := make([dynamic]^ik.Node)
    append(&effs, hand)

    return Scenario{
        name          = "9. Joint Hinge Constraint Test",
        algo_name     = "Algorithm: .Fabrik (Rigidly Clamped Hinge)",
        root          = root,
        solver        = solver,
        effectors     = effs,
        active_eff_idx = 0,
        target_pos    = target,
    }
}

// --- 10. Terrain Adaptation (Foot-IK) ---
setup_terrain_foot_ik :: proc() -> Scenario {
    root := ik.node_create(guid = 1)
    root.local_position = [3]ik.ikreal{0, 2.5, 0}

    l_hip := ik.node_create(guid = 2)
    l_hip.local_position = [3]ik.ikreal{-0.6, 0, 0}
    ik.node_add_child(root, l_hip)

    l_knee := ik.node_create(guid = 3)
    l_knee.local_position = [3]ik.ikreal{0, -1.0, 0}
    ik.node_add_child(l_hip, l_knee)

    l_foot := ik.node_create(guid = 4)
    l_foot.local_position = [3]ik.ikreal{0, -1.0, 0}
    ik.node_add_child(l_knee, l_foot)

    r_hip := ik.node_create(guid = 5)
    r_hip.local_position = [3]ik.ikreal{0.6, 0, 0}
    ik.node_add_child(root, r_hip)

    r_knee := ik.node_create(guid = 6)
    r_knee.local_position = [3]ik.ikreal{0, -1.0, 0}
    ik.node_add_child(r_hip, r_knee)

    r_foot := ik.node_create(guid = 7)
    r_foot.local_position = [3]ik.ikreal{0, -1.0, 0}
    ik.node_add_child(r_knee, r_foot)

    target_l := [3]ik.ikreal{-0.6, 0.0, 0.5}
    target_r := [3]ik.ikreal{0.6, 0.0, -0.5}

    l_foot.effector = ik.effector_create(target_l)
    r_foot.effector = ik.effector_create(target_r)

    ik.node_calculate_global(root)
    solver := ik.solver_create(.Mss)
    ik.solver_set_tree(solver, root)

    effs := make([dynamic]^ik.Node)
    append(&effs, l_foot)
    append(&effs, r_foot)

    return Scenario{
        name          = "10. Terrain Adaptation (Foot-IK)",
        algo_name     = "Algorithm: .Mss (Ground Snap Simulation)",
        root          = root,
        solver        = solver,
        effectors     = effs,
        active_eff_idx = 0,
        target_pos    = target_l,
    }
}

// --- 11. Head & Neck Look-At Target ---
setup_head_look_at :: proc() -> Scenario {
    root := ik.node_create(guid = 1)
    root.local_position = [3]ik.ikreal{0, 0, 0}

    spine := ik.node_create(guid = 2)
    spine.local_position = [3]ik.ikreal{0, 1.5, 0}
    ik.node_add_child(root, spine)

    neck := ik.node_create(guid = 3)
    neck.local_position = [3]ik.ikreal{0, 0.8, 0}
    ik.node_add_child(spine, neck)

    neck.constraint = ik.constraint_create_hinge(
        axis      = [3]ik.ikreal{0, 1, 0}, 
        min_angle = -math.RAD_PER_DEG * 75,
        max_angle =  math.RAD_PER_DEG * 75,
    )

    head := ik.node_create(guid = 4)
    head.local_position = [3]ik.ikreal{0, 0.5, 0}
    ik.node_add_child(neck, head)

    target := [3]ik.ikreal{1.5, 3.0, 1.0}
    head.effector = ik.effector_create(target)

    ik.node_calculate_global(root)
    
    solver := ik.solver_create(.Look_At)
    ik.solver_set_tree(solver, root)

    effs := make([dynamic]^ik.Node)
    append(&effs, head)

    return Scenario{
        name           = "11. Head & Neck Look-At Target",
        algo_name      = "Algorithm: .Look_At (Hinge Yaw Constraint)",
        root           = root,
        solver         = solver,
        effectors      = effs,
        active_eff_idx = 0,
        target_pos     = target,
    }
}

main :: proc() {
    raylib.InitWindow(1280, 720, "Odin IK - Full Scenario Suite")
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
        case 0: return setup_two_bone()
        case 1: return setup_fabrik_tentacle()
        case 2: return setup_biped_body()
        case 3: return setup_quadruped_spider()
        case 4: return setup_pole_target_test()
        case 5: return setup_weighted_blending()
        case 6: return setup_bone_stretching()
        case 7: return setup_root_offset()
        case 8: return setup_hinge_constraint()
        case 9: return setup_terrain_foot_ik()
        case 10: return setup_head_look_at()
        }
        return setup_two_bone()
    }

    sc := load_current(current_idx)

    for !raylib.WindowShouldClose() {
        // --- Scenario Navigation ---
        if raylib.IsKeyPressed(.RIGHT) {
            destroy_scenario(&sc)
            current_idx = (current_idx + 1) % total_scenarios
            sc = load_current(current_idx)
        }
        if raylib.IsKeyPressed(.LEFT) {
            destroy_scenario(&sc)
            current_idx = (current_idx - 1 + total_scenarios) % total_scenarios
            sc = load_current(current_idx)
        }

        // --- Cycle Active Effector ---
        if raylib.IsKeyPressed(.TAB) && len(sc.effectors) > 1 {
            sc.active_eff_idx = (sc.active_eff_idx + 1) % len(sc.effectors)
            active_node := sc.effectors[sc.active_eff_idx]
            if active_node.effector != nil {
                sc.target_pos = active_node.effector.target_position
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
            active_node := sc.effectors[sc.active_eff_idx]
            if active_node != nil && active_node.effector != nil {
                active_node.effector.target_position = sc.target_pos
            }
        }

        // --- Special Terrain Adaptation Logic for Scenario 10 ---
        if current_idx == 9 {
            time_f32 := f32(raylib.GetTime())
            for eff_node, i in sc.effectors {
                if eff_node.effector == nil do continue
                t := eff_node.effector.target_position
                // Procedurally modulate Y using f32 consistently
                t.y = math.sin(t.x + time_f32 * 2.0 + f32(i) * 3.14) * 0.4
                eff_node.effector.target_position = t
            }
        }

        // --- Pole Target Controls (I/K/J/L keys) ---
        if sc.has_pole {
            if raylib.IsKeyDown(.L) do sc.pole_pos.x += speed
            if raylib.IsKeyDown(.J) do sc.pole_pos.x -= speed
            if raylib.IsKeyDown(.I) do sc.pole_pos.y += speed
            if raylib.IsKeyDown(.K) do sc.pole_pos.y -= speed

            active_node := sc.effectors[sc.active_eff_idx]
            if active_node != nil && active_node.effector != nil {
                active_node.effector.pole_target = sc.pole_pos
            }
        }

        ik.solver_solve(sc.solver)

        // --- Render Pass ---
        raylib.BeginDrawing()
        raylib.ClearBackground(raylib.DARKGRAY)

        raylib.BeginMode3D(camera)
        raylib.DrawGrid(10, 1.0)

        // Draw Effector Targets
        for eff_node, i in sc.effectors {
            if eff_node.effector == nil do continue
            t := eff_node.effector.target_position
            t_vec := raylib.Vector3{f32(t.x), f32(t.y), f32(t.z)}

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

            root_vec := raylib.Vector3{f32(sc.root.global_position.x), f32(sc.root.global_position.y), f32(sc.root.global_position.z)}
            raylib.DrawLine3D(root_vec, p_vec, raylib.SKYBLUE)
        }

        draw_armature(sc.root)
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

    destroy_scenario(&sc)
}