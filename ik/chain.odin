package ik

// A chain represents a linear sequence of bone indices.
// If the IK rig has multiple effectors (e.g., two hands), the chains will branch,
// which is why a chain can have child chains.
Chain :: struct {
    // Ordered from base to tip (effector) using bone indices
    nodes:      [dynamic]int,
    children:   [dynamic]^Chain, 
}

// Recursively destroys the chain tree.
chain_destroy :: proc(c: ^Chain) {
    if c == nil do return
    
    for child in c.children {
        chain_destroy(child)
    }
    
    delete(c.children)
    delete(c.nodes)
    free(c)
}

// Builds a single chain upwards from an effector bone index to a specific base bone index.
// Uses the provided allocator (highly recommend context.temp_allocator for this).
build_chain_backwards :: proc(skel: ^Skeleton, effector_idx: int, stop_at_base_idx: int = -1, allocator := context.temp_allocator) -> ^Chain {
    context.allocator = allocator
    
    c := new(Chain)
    c.nodes = make([dynamic]int)
    c.children = make([dynamic]^Chain)
    
    // Walk up the skeleton hierarchy via parent_indices and record bone indices
    current := effector_idx
    for current >= 0 {
        append(&c.nodes, current)
        
        if current == stop_at_base_idx do break
        current = skel.parent_indices[current]
    }
    
    // Reverse the array so it goes from base -> tip
    n := len(c.nodes)
    for i := 0; i < n / 2; i += 1 {
        c.nodes[i], c.nodes[n - 1 - i] = c.nodes[n - 1 - i], c.nodes[i]
    }
    
    return c
}