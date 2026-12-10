use super::Vec3;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Plane {
    /// Düzlemin üzerindeki bir referans noktası
    pub point: Vec3,
    /// Düzlemden dışarı (izin verilen güvenli yarı uzaya) bakan birim normal vektörü
    pub normal: Vec3,
}

impl Plane {
    #[inline]
    pub const fn new(point: Vec3, normal: Vec3) -> Self {
        Self { point, normal }
    }

    /// Bir hız noktasının düzleme olan işaretli dik mesafesini hesaplar.
    /// Pozitif değer güvenli tarafı, negatif değer yasaklı bölgeyi gösterir.
    #[inline]
    pub fn signed_distance(&self, v: Vec3) -> f64 {
        (v - self.point).dot(self.normal)
    }

    /// Verilen hız vektörünü düzlemin üzerine dik olarak iz düşürür (projekte eder).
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
        // z = 5 yüksekliğinde, normali yukarı (+z) bakan yatay düzlem
        let plane = Plane::new(Vec3::new(0.0, 0.0, 5.0), Vec3::new(0.0, 0.0, 1.0));

        // Güvenli tarafta (z = 8 -> +3.0 mesafe)
        let safe_v = Vec3::new(2.0, -3.0, 8.0);
        assert!((plane.signed_distance(safe_v) - 3.0).abs() < EPSILON);

        // Tam düzlemin üzerinde (z = 5 -> 0.0 mesafe)
        let on_plane = Vec3::new(10.0, 4.0, 5.0);
        assert!(plane.signed_distance(on_plane).abs() < EPSILON);

        // Yasaklı tarafta (z = 2 -> -3.0 mesafe)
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