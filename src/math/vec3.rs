use std::ops::{Add, AddAssign, Div, Mul, Neg, Sub, SubAssign};
use super::EPSILON;

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Vec3 {
    #[inline]
    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }

    /// Nokta çarpım (Dot product): İki vektörün aynı yöne ne kadar baktığını ölçer.
    #[inline]
    pub fn dot(self, other: Self) -> f64 {
        self.x * other.x + self.y * other.y + self.z * other.z
    }

    /// Çapraz çarpım (Cross product): İki vektöre de dik olan yeni bir 3B vektör üretir.
    #[inline]
    pub fn cross(self, other: Self) -> Self {
        Self {
            x: self.y * other.z - self.z * other.y,
            y: self.z * other.x - self.x * other.z,
            z: self.x * other.y - self.y * other.x,
        }
    }

    /// Uzunluğun karesi (Karekök almadan hızlı mesafe karşılaştırması için)
    #[inline]
    pub fn norm_sq(self) -> f64 {
        self.dot(self)
    }

    /// Vektörün gerçek uzunluğu (Öklid normu)
    #[inline]
    pub fn norm(self) -> f64 {
        self.norm_sq().sqrt()
    }

    /// Yönünü koruyarak uzunluğunu 1.0 yapar (Birim vektör)
    #[inline]
    pub fn normalize(self) -> Self {
        let n = self.norm();
        if n > EPSILON {
            self / n
        } else {
            Self::default()
        }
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

impl Div<f64> for Vec3 {
    type Output = Self;
    #[inline]
    fn div(self, rhs: f64) -> Self {
        Self::new(self.x / rhs, self.y / rhs, self.z / rhs)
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

        // Simetrik skaler çarpma ve bölme
        assert_eq!(a * 2.0, Vec3::new(2.0, 4.0, 6.0));
        assert_eq!(2.0 * a, Vec3::new(2.0, 4.0, 6.0));
        assert_eq!(a / 2.0, Vec3::new(0.5, 1.0, 1.5));

        // Yerinde atama (AddAssign / SubAssign)
        let mut c = a;
        c += b;
        assert_eq!(c, Vec3::new(5.0, -3.0, 9.0));
        c -= b;
        assert_eq!(c, a);
    }

    #[test]
    fn test_dot_and_cross_product() {
        let i = Vec3::new(1.0, 0.0, 0.0);
        let j = Vec3::new(0.0, 1.0, 0.0);
        let k = Vec3::new(0.0, 0.0, 1.0);

        // Dik vektörlerin nokta çarpımı 0 olmalı
        assert!((i.dot(j)).abs() < EPSILON);
        assert!((i.dot(i) - 1.0).abs() < EPSILON);

        // Sağ el kuralı: i x j = k, j x k = i, k x i = j
        assert_eq!(i.cross(j), k);
        assert_eq!(j.cross(k), i);
        assert_eq!(k.cross(i), j);

        // Ters sırada çapraz çarpım negatif işaret vermeli
        assert_eq!(j.cross(i), -k);
    }

    #[test]
    fn test_norm_and_normalize() {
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
        // Sıfır veya EPSILON altı vektör normalize edildiğinde NaN üretmemeli
        let zero = Vec3::default();
        let tiny = Vec3::new(1e-9, -1e-9, 1e-9);

        assert_eq!(zero.normalize(), Vec3::default());
        assert_eq!(tiny.normalize(), Vec3::default());
    }
}