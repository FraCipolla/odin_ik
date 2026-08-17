package ik

import "core:math/linalg"

Node :: struct {
    guid:            u32,
    parent:          ^Node,
    children:        map[u32]^Node, 
    
    local_position:  [3]ikreal,
    local_rotation:  quat,
    
    global_position: [3]ikreal,
    global_rotation: quat,
    
    effector:        ^Effector,   
    constraint:      ^Constraint, 
    
    user_data:       rawptr,
    segment_length:  ikreal, 
    rest_length: ikreal,
}

node_create :: proc(guid: u32) -> ^Node {
    n := new(Node)
    n.guid = guid
    n.local_rotation = 1
    n.global_rotation = 1
    n.children = make(map[u32]^Node)
    return n
}

node_destroy :: proc(n: ^Node) {
    if n == nil do return

    // Recursively destroy child nodes
    for _, child in n.children {
        node_destroy(child)
    }
    delete(n.children)

    if n.effector != nil {
        effector_destroy(n.effector)
        n.effector = nil
    }

    if n.constraint != nil {
        constraint_destroy(n.constraint)
        n.constraint = nil
    }

    free(n)
}

node_add_child :: proc(parent: ^Node, child: ^Node) {
    child.parent = parent
    parent.children[child.guid] = child
}

node_calculate_global :: proc(n: ^Node) {
    if n == nil do return

    if n.parent != nil {
        n.global_rotation = linalg.mul(n.parent.global_rotation, n.local_rotation)
        rotated_pos := linalg.mul(n.parent.global_rotation, n.local_position)
        n.global_position = n.parent.global_position + rotated_pos
        n.segment_length = linalg.length(n.global_position - n.parent.global_position)
    } else {
        n.global_position = n.local_position
        n.global_rotation = n.local_rotation
        n.segment_length = 0
    }

    // Recursively calculate global positions for all children
    for _, child in n.children {
        node_calculate_global(child)
    }
}

node_sync_local_from_global :: proc(n: ^Node) {
    if n == nil do return

    if n.parent != nil {
        // Built-in `conj` function computes quaternion conjugate
        parent_rot_inv := conj(n.parent.global_rotation)

        n.local_rotation = linalg.mul(parent_rot_inv, n.global_rotation)

        delta_pos := n.global_position - n.parent.global_position
        n.local_position = linalg.mul(parent_rot_inv, delta_pos)
    } else {
        n.local_position = n.global_position
        n.local_rotation = n.global_rotation
    }

    for _, child in n.children {
        node_sync_local_from_global(child)
    }
}