pub mod line;
pub mod plane;
pub mod vec3;

pub use line::Line3D;
pub use plane::Plane;
pub use vec3::Vec3;

pub const EPSILON: f64 = 1e-6;
