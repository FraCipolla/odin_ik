package ik

import "core:math"
import "core:math/linalg"

Hinge_Constraint :: struct {
    axis:      [3]ikreal, // Axis around which the joint can rotate (e.g. {1, 0, 0})
    min_angle: ikreal,    // Minimum angle limit in radians (e.g. -math.RAD_PER_DEG * 45)
    max_angle: ikreal,    // Maximum angle limit in radians (e.g.  math.RAD_PER_DEG * 90)
}

Cone_Constraint :: struct {
    direction:  [3]ikreal, // Central axis direction of the cone (e.g. {0, 1, 0})
    half_angle: ikreal,    // Cone aperture half-angle in radians (e.g. math.RAD_PER_DEG * 45)
}

// The Tagged Union representing all available constraint types
Constraint :: union {
    Hinge_Constraint,
    Cone_Constraint,
}

// Evaluates the constraint union and clamps the given rotation quaternion
apply_constraint :: proc(c: Constraint, current_rotation: quat) -> quat {
    switch v in c {
    case Hinge_Constraint:
        return _apply_hinge(v, current_rotation)
    case Cone_Constraint:
        return _apply_cone(v, current_rotation)
    }
    return current_rotation
}

@(private="file")
_apply_hinge :: proc(h: Hinge_Constraint, q: quat) -> quat {
    // Ensure canonical form to prevent sign-flip discontinuities
    q_canon := q
    if q_canon.w < 0 {
        q_canon = -q_canon
    }

    axis := linalg.normalize(h.axis)
    qv := [3]ikreal{q_canon.x, q_canon.y, q_canon.z}
    
    proj := linalg.dot(qv, axis)
    twist_v := axis * proj
    
    twist := quaternion(w = q_canon.w, x = twist_v.x, y = twist_v.y, z = twist_v.z)
    
    twist_sq := twist.w * twist.w + twist.x * twist.x + twist.y * twist.y + twist.z * twist.z
    if twist_sq < 0.000001 {
        return q_canon
    }
    twist = linalg.normalize(twist)

    twist_v_len := linalg.length([3]ikreal{twist.x, twist.y, twist.z})
    w_val := twist.w < 0 ? -twist.w : twist.w
    angle := 2.0 * math.atan2(twist_v_len, w_val)
    if linalg.dot([3]ikreal{twist.x, twist.y, twist.z}, axis) < 0 {
        angle = -angle
    }

    clamped_angle := clamp(angle, h.min_angle, h.max_angle)

    twist_inv := conj(twist)
    swing := linalg.mul(q_canon, twist_inv)
    clamped_twist := linalg.quaternion_angle_axis(clamped_angle, axis)

    return linalg.mul(swing, clamped_twist)
}

@(private="file")
_apply_cone :: proc(c: Cone_Constraint, q: quat) -> quat {
    dir := linalg.normalize(c.direction)

    // Rotate central cone axis by joint's current orientation
    v := linalg.mul(q, dir)
    v_norm := linalg.normalize(v)

    dot := linalg.dot(dir, v_norm)
    angle := math.acos(clamp(dot, -1.0, 1.0))

    // Return unmodified if already within acceptable cone angle
    if angle <= c.half_angle {
        return q
    }

    // Find axis orthogonal to central direction and current pointing vector
    rot_axis := linalg.cross(dir, v_norm)
    axis_len := linalg.length(rot_axis)

    if axis_len < 0.0001 do return q

    rot_axis = rot_axis / axis_len

    // Clamp pointing direction to cone boundary
    return linalg.quaternion_angle_axis(c.half_angle, rot_axis)
}

// --- CONSTRUCTOR HELPERS ---

constraint_create_hinge :: proc(axis: [3]ikreal, min_angle, max_angle: ikreal) -> ^Constraint {
    c := new(Constraint)
    c^ = Hinge_Constraint{
        axis      = axis,
        min_angle = min_angle,
        max_angle = max_angle,
    }
    return c
}

constraint_create_cone :: proc(direction: [3]ikreal, half_angle: ikreal) -> ^Constraint {
    c := new(Constraint)
    c^ = Cone_Constraint{
        direction  = direction,
        half_angle = half_angle,
    }
    return c
}

constraint_destroy :: proc(c: ^Constraint) {
    if c == nil do return
    free(c)
}