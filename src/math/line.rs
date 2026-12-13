use crate::math::Vec3;

#[derive(Debug, Clone, Copy)]
pub struct Line3D {
    pub point: Vec3,
    pub direction: Vec3,
}
