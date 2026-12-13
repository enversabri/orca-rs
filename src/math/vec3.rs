use super::EPSILON;
use std::ops::{Add, AddAssign, Div, DivAssign, Mul, MulAssign, Neg, Sub, SubAssign};

/// 3D Euclidean vector (for representing position, velocity, or direction).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Vec3 {
    pub const ZERO: Self = Self::new(0.0, 0.0, 0.0);
    pub const X: Self = Self::new(1.0, 0.0, 0.0);
    pub const Y: Self = Self::new(0.0, 1.0, 0.0);
    pub const Z: Self = Self::new(0.0, 0.0, 1.0);

    #[inline]
    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }

    /// Returns a deterministic unit vector perpendicular to `self` without producing `NaN`.
    ///
    /// Tries the cross product with `Z` first to keep lateral evasion in the XY plane during
    /// level flight; falls back to `X` if parallel to `Z`, and returns `Vec3::X` for a zero vector.
    #[inline]
    pub fn fallback_perpendicular(self) -> Self {
        let perp = self.cross(Self::Z);
        if perp.norm_sq() > EPSILON * EPSILON {
            perp.normalize()
        } else {
            let fallback = self.cross(Self::X);
            if fallback.norm_sq() > EPSILON * EPSILON {
                fallback.normalize()
            } else {
                Self::X
            }
        }
    }

    /// Dot product (scalar product) of two vectors.
    #[inline]
    pub fn dot(self, other: Self) -> f64 {
        self.x * other.x + self.y * other.y + self.z * other.z
    }

    /// Right-handed cross product (vector product) of two vectors.
    #[inline]
    pub fn cross(self, other: Self) -> Self {
        Self {
            x: self.y * other.z - self.z * other.y,
            y: self.z * other.x - self.x * other.z,
            z: self.x * other.y - self.y * other.x,
        }
    }

    /// Squared Euclidean norm (preferred in comparisons to avoid `sqrt` overhead).
    #[inline]
    pub fn norm_sq(self) -> f64 {
        self.dot(self)
    }

    /// Euclidean norm (length) of the vector.
    #[inline]
    pub fn norm(self) -> f64 {
        self.norm_sq().sqrt()
    }

    /// Squared Euclidean distance between two points (avoids `sqrt`).
    #[inline]
    pub fn distance_sq(self, other: Self) -> f64 {
        (self - other).norm_sq()
    }

    /// Euclidean distance between two points.
    #[inline]
    pub fn distance(self, other: Self) -> f64 {
        (self - other).norm()
    }

    /// Returns a unit vector; returns `Vec3::ZERO` if the length is below `EPSILON` to prevent `NaN`.
    #[inline]
    pub fn normalize(self) -> Self {
        let n = self.norm();
        if n > EPSILON { self / n } else { Self::ZERO }
    }
}

impl Add for Vec3 {
    type Output = Self;
    #[inline]
    fn add(self, rhs: Self) -> Self {
        Self::new(self.x + rhs.x, self.y + rhs.y, self.z + rhs.z)
    }
}

impl AddAssign for Vec3 {
    #[inline]
    fn add_assign(&mut self, rhs: Self) {
        self.x += rhs.x;
        self.y += rhs.y;
        self.z += rhs.z;
    }
}

impl Sub for Vec3 {
    type Output = Self;
    #[inline]
    fn sub(self, rhs: Self) -> Self {
        Self::new(self.x - rhs.x, self.y - rhs.y, self.z - rhs.z)
    }
}

impl SubAssign for Vec3 {
    #[inline]
    fn sub_assign(&mut self, rhs: Self) {
        self.x -= rhs.x;
        self.y -= rhs.y;
        self.z -= rhs.z;
    }
}

impl Mul<f64> for Vec3 {
    type Output = Self;
    #[inline]
    fn mul(self, rhs: f64) -> Self {
        Self::new(self.x * rhs, self.y * rhs, self.z * rhs)
    }
}

impl Mul<Vec3> for f64 {
    type Output = Vec3;
    #[inline]
    fn mul(self, rhs: Vec3) -> Vec3 {
        Vec3::new(self * rhs.x, self * rhs.y, self * rhs.z)
    }
}

impl MulAssign<f64> for Vec3 {
    #[inline]
    fn mul_assign(&mut self, rhs: f64) {
        self.x *= rhs;
        self.y *= rhs;
        self.z *= rhs;
    }
}

impl Div<f64> for Vec3 {
    type Output = Self;
    #[inline]
    fn div(self, rhs: f64) -> Self {
        // Compute reciprocal once to replace 3 divisions with 3 multiplications.
        let inv = 1.0 / rhs;
        Self::new(self.x * inv, self.y * inv, self.z * inv)
    }
}

impl DivAssign<f64> for Vec3 {
    #[inline]
    fn div_assign(&mut self, rhs: f64) {
        let inv = 1.0 / rhs;
        self.x *= inv;
        self.y *= inv;
        self.z *= inv;
    }
}

impl Neg for Vec3 {
    type Output = Self;
    #[inline]
    fn neg(self) -> Self {
        Self::new(-self.x, -self.y, -self.z)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_basic_arithmetic() {
        let a = Vec3::new(1.0, 2.0, 3.0);
        let b = Vec3::new(4.0, -5.0, 6.0);

        assert_eq!(a + b, Vec3::new(5.0, -3.0, 9.0));
        assert_eq!(a - b, Vec3::new(-3.0, 7.0, -3.0));
        assert_eq!(-a, Vec3::new(-1.0, -2.0, -3.0));

        assert_eq!(a * 2.0, Vec3::new(2.0, 4.0, 6.0));
        assert_eq!(2.0 * a, Vec3::new(2.0, 4.0, 6.0));
        assert_eq!(a / 2.0, Vec3::new(0.5, 1.0, 1.5));

        let mut c = a;
        c += b;
        assert_eq!(c, Vec3::new(5.0, -3.0, 9.0));
        c -= b;
        assert_eq!(c, a);
        c *= 2.0;
        assert_eq!(c, Vec3::new(2.0, 4.0, 6.0));
        c /= 2.0;
        assert_eq!(c, a);
    }

    #[test]
    fn test_dot_and_cross_product() {
        assert!((Vec3::X.dot(Vec3::Y)).abs() < EPSILON);
        assert!((Vec3::X.dot(Vec3::X) - 1.0).abs() < EPSILON);

        assert_eq!(Vec3::X.cross(Vec3::Y), Vec3::Z);
        assert_eq!(Vec3::Y.cross(Vec3::Z), Vec3::X);
        assert_eq!(Vec3::Z.cross(Vec3::X), Vec3::Y);

        assert_eq!(Vec3::Y.cross(Vec3::X), -Vec3::Z);
    }

    #[test]
    fn test_norm_distance_and_normalize() {
        let a = Vec3::new(1.0, 2.0, 3.0);
        let b = Vec3::new(4.0, 6.0, 3.0);

        assert!((a.distance_sq(b) - 25.0).abs() < EPSILON);
        assert!((a.distance(b) - 5.0).abs() < EPSILON);

        let v = Vec3::new(3.0, 4.0, 0.0);
        assert!((v.norm_sq() - 25.0).abs() < EPSILON);
        assert!((v.norm() - 5.0).abs() < EPSILON);

        let unit = v.normalize();
        assert!((unit.norm() - 1.0).abs() < EPSILON);
        assert!((unit.x - 0.6).abs() < EPSILON);
        assert!((unit.y - 0.8).abs() < EPSILON);
    }

    #[test]
    fn test_zero_vector_normalize_is_safe() {
        let scale = EPSILON * 0.1;
        let tiny = Vec3::new(scale, -scale, scale);

        assert_eq!(Vec3::ZERO.normalize(), Vec3::ZERO);
        assert_eq!(tiny.normalize(), Vec3::ZERO);
    }

    #[test]
    fn test_fallback_perpendicular() {
        let v = Vec3::new(3.0, -4.0, 5.0);
        let p = v.fallback_perpendicular();
        assert!(v.dot(p).abs() < EPSILON);
        assert!((p.norm() - 1.0).abs() < EPSILON);

        let pz = Vec3::Z.fallback_perpendicular();
        assert!(Vec3::Z.dot(pz).abs() < EPSILON);
        assert!((pz.norm() - 1.0).abs() < EPSILON);

        let p_neg_z = (-Vec3::Z).fallback_perpendicular();
        assert!((-Vec3::Z).dot(p_neg_z).abs() < EPSILON);
        assert!((p_neg_z.norm() - 1.0).abs() < EPSILON);

        assert_eq!(Vec3::ZERO.fallback_perpendicular(), Vec3::X);
    }
}
