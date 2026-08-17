package ik

import "core:math/linalg"

Effector :: struct {
    target_position: [3]ikreal,
    target_rotation: quat,
    weight_position: ikreal, // 0.0 to 1.0
    weight_rotation: ikreal, // 0.0 to 1.0

    // Pole Target Parameters
    use_pole_target: bool,
    pole_target:     [3]ikreal,
    pole_weight:     ikreal, // 0.0 to 1.0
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