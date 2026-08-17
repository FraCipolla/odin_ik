package ik

ikreal :: f32
quat   :: quaternion128 // Built-in type alias

Status :: enum {
    Success,
    Invalid_Parameter,
    Out_Of_Memory,
    Not_Converged,
    No_Effectors,
}

Algorithm :: enum {
    Fabrik,
    Two_Bone,
    Mss,
    Look_At,
}