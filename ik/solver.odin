package ik

Solver :: struct {
    skeleton:           ^Skeleton,
    algorithm:          Algorithm,
    effectors:          [dynamic]Effector,

    max_iterations:     int,
    tolerance:          ikreal,

    enable_stretching:  bool,
    max_stretch_ratio:  ikreal,

    enable_root_offset: bool,
    root_offset_weight: ikreal,
    root_offset_max:    ikreal,
}

solver_create :: proc(algorithm: Algorithm, skeleton: ^Skeleton = nil) -> ^Solver {
    s := new(Solver)
    s.algorithm      = algorithm
    s.skeleton       = skeleton != nil ? skeleton : skeleton_create(16)
    s.effectors      = make([dynamic]Effector)
    s.max_iterations = 15
    s.tolerance      = 0.001
    return s
}

solver_destroy :: proc(s: ^Solver) {
    if s == nil do return
    delete(s.effectors)
    free(s)
}

// Traces parent indices linearly from effector to root to build a fast index chain slice
build_dod_chain :: proc(s: ^Skeleton, effector_bone_index: int, allocator := context.temp_allocator) -> []int {
    chain := make([dynamic]int, 0, 8, allocator)
    curr := effector_bone_index
    for curr != -1 {
        append(&chain, curr)
        curr = s.parent_indices[curr]
    }
    
    // Reverse so it runs from root -> effector tip
    n := len(chain)
    for i in 0..<n/2 {
        chain[i], chain[n - 1 - i] = chain[n - 1 - i], chain[i]
    }
    return chain[:]
}

solver_solve :: proc(s: ^Solver) -> Status {
    if s.skeleton == nil || len(s.effectors) == 0 do return .No_Effectors
    
    skeleton_calculate_global(s.skeleton)
    
    status: Status
    switch s.algorithm {
    case .Fabrik:   status = _solve_fabrik_dod(s)
    case .Two_Bone: status = _solve_two_bone(s) // Fixed name
    case .Mss:      status = _solve_mss(s)
    case .Look_At:  status = _solve_look_at(s)
    }

    if status == .Success {
        skeleton_sync_local_from_global(s.skeleton)
    }
    
    return status
}

is_effector_bone :: proc(solver: ^Solver, bone_idx: int) -> bool {
    if solver == nil do return false
    for eff in solver.effectors {
        if eff.bone_index == bone_idx do return true
    }
    return false
}