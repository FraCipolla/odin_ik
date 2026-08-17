package ik

// A chain represents a linear sequence of nodes.
// If the IK rig has multiple effectors (e.g., two hands), the chains will branch,
// which is why a chain can have child chains.
Chain :: struct {
    // Ordered from base to tip (effector)
    nodes:    [dynamic]^Node,
    children: [dynamic]^Chain, 
}

// Recursively destroys the chain tree.
// Note: This does NOT destroy the nodes themselves, only the solver's view of them.
chain_destroy :: proc(c: ^Chain) {
    if c == nil do return
    
    for child in c.children {
        chain_destroy(child)
    }
    
    delete(c.children)
    delete(c.nodes)
    free(c)
}

// Builds a single chain upwards from an effector to a specific base node.
// Uses the provided allocator (highly recommend context.temp_allocator for this).
build_chain_backwards :: proc(effector_node: ^Node, stop_at_base: ^Node, allocator := context.temp_allocator) -> ^Chain {
    context.allocator = allocator
    
    c := new(Chain)
    c.nodes = make([dynamic]^Node)
    c.children = make([dynamic]^Chain)
    
    // Walk up the tree and record nodes
    current := effector_node
    for current != nil {
        // Odin's `inject_at` or prepending is inefficient for large arrays, 
        // so we append now and reverse the array afterwards.
        append(&c.nodes, current)
        
        if current == stop_at_base do break
        current = current.parent
    }
    
    // Reverse the array so it goes from base -> tip
    n := len(c.nodes)
    for i := 0; i < n / 2; i += 1 {
        c.nodes[i], c.nodes[n - 1 - i] = c.nodes[n - 1 - i], c.nodes[i]
    }
    
    return c
}