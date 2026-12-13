use super::Vec3;

/// 3D half-space constraint plane defined by a point on the plane and an inward unit normal.
///
/// The `normal` points toward the feasible (collision-free) half-space and is assumed
/// to be normalized (unit length) by all distance and projection methods.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Plane {
    pub point: Vec3,
    pub normal: Vec3,
}

impl Plane {
    /// Creates a new plane. Caller must ensure `normal` is a unit vector.
    #[inline]
    pub const fn new(point: Vec3, normal: Vec3) -> Self {
        Self { point, normal }
    }

    /// Signed distance from `v` to the plane along `normal`.
    ///
    /// Positive values lie in the feasible half-space, zero lies on the plane,
    /// and negative values violate the constraint.
    #[inline]
    pub fn signed_distance(&self, v: Vec3) -> f64 {
        (v - self.point).dot(self.normal)
    }

    /// Orthogonally projects `v` onto the plane (requires unit `normal`).
    #[inline]
    pub fn project(&self, v: Vec3) -> Vec3 {
        v - self.signed_distance(v) * self.normal
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::EPSILON;

    #[test]
    fn test_signed_distance() {
        let plane = Plane::new(Vec3::new(0.0, 0.0, 5.0), Vec3::new(0.0, 0.0, 1.0));
        let safe_v = Vec3::new(2.0, -3.0, 8.0);
        assert!((plane.signed_distance(safe_v) - 3.0).abs() < EPSILON);

        let on_plane = Vec3::new(10.0, 4.0, 5.0);
        assert!(plane.signed_distance(on_plane).abs() < EPSILON);

        let unsafe_v = Vec3::new(1.0, 1.0, 2.0);
        assert!((plane.signed_distance(unsafe_v) - (-3.0)).abs() < EPSILON);
    }

    #[test]
    fn test_project_onto_plane() {
        let plane = Plane::new(Vec3::new(0.0, 0.0, 5.0), Vec3::new(0.0, 0.0, 1.0));
        let v = Vec3::new(3.0, -4.0, 2.0);

        let projected = plane.project(v);
        assert_eq!(projected, Vec3::new(3.0, -4.0, 5.0));
        assert!(plane.signed_distance(projected).abs() < EPSILON);
    }
}
