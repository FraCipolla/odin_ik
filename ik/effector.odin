package ik

import "core:math/linalg"

// Effectors map directly to a bone index in the flat skeleton buffer
Effector :: struct {
    bone_index:      int,
    target_position: [3]ikreal,
    target_rotation: quat,
    weight_position: ikreal,
    weight_rotation: ikreal,
    use_pole_target: bool,
    pole_target:     [3]ikreal,
    pole_weight:     ikreal,
}

effector_create :: proc(target_pos: [3]ikreal) -> ^Effector {
    e := new(Effector)
    e.target_position = target_pos
    e.weight_position = 1.0
    e.weight_rotation = 0.0
    e.use_pole_target = false
    e.pole_weight     = 1.0
    return e
}

effector_destroy :: proc(e: ^Effector) {
    if e == nil do return
    free(e)
}