package ik

Solver :: struct {
    root:           ^Node,
    algorithm:      Algorithm,
    
    // Nodes that currently have an active effector attached
    effector_nodes: [dynamic]^Node,
    
    // Solver tuning parameters
    max_iterations: int,
    tolerance:      ikreal,

    // Stretching parameters
    enable_stretching: bool,   // Toggles elastic stretching behavior
    max_stretch_ratio: ikreal, // Cap ratio (e.g., 1.5 = max 50% elongation, 0.0 = unlimited)

    // Root Offset Parameters
    enable_root_offset: bool,    // Toggles pulling root when target is out of reach
    root_offset_weight: ikreal,  // Blend factor (0.0 = fixed root, 1.0 = fully pulled root)
    root_offset_max:    ikreal,  // Hard limit on maximum distance root can travel (0.0 = unbounded)
    ground_plane_y:     ikreal,  // Restricts root displacement to XZ plane (height of ground)
}

solver_create :: proc(algorithm: Algorithm) -> ^Solver {
    s := new(Solver)
    s.algorithm = algorithm
    s.effector_nodes = make([dynamic]^Node)
    s.max_iterations = 15
    s.tolerance = 0.001
    return s
}

solver_destroy :: proc(s: ^Solver) {
    if s == nil do return
    
    // Optional: Destroy the node tree if the solver owns it
    if s.root != nil {
        node_destroy(s.root)
    }
    
    delete(s.effector_nodes)
    free(s)
}

// Assigns the root node of the armature to the solver
solver_set_tree :: proc(s: ^Solver, root: ^Node) {
    s.root = root
}

// Recursively walks the tree to find all nodes with an effector attached
solver_update_effector_list :: proc(s: ^Solver) {
    clear(&s.effector_nodes)
    if s.root == nil do return
    
    _find_effectors(s.root, &s.effector_nodes)
}

@(private="file")
_find_effectors :: proc(n: ^Node, list: ^[dynamic]^Node) {
    if n.effector != nil {
        append(list, n)
    }
    for _, child in n.children {
        _find_effectors(child, list)
    }
}

solver_solve :: proc(s: ^Solver) -> Status {
    if s.root == nil do return .Invalid_Parameter
    
    solver_update_effector_list(s)
    if len(s.effector_nodes) == 0 do return .No_Effectors
    
    node_calculate_global(s.root)
    
    status: Status
    switch s.algorithm {
    case .Fabrik:   status = _solve_fabrik(s)
    case .Two_Bone: status = _solve_two_bone(s)
    case .Mss:      status = _solve_mss(s)
    case .Look_At:  status = _solve_look_at(s) // <-- Added here
    }

    if status == .Success {
        node_sync_local_from_global(s.root)
    }
    
    return status
}