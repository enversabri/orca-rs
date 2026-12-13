use crate::math::Vec3;

/// Represents a moving agent or a static obstacle in the 3D ORCA workspace.
#[derive(Debug, Clone, Copy)]
pub struct Entity {
    /// Current 3D position in meters.
    pub position: Vec3,
    /// Current 3D velocity in meters per second.
    pub velocity: Vec3,
    /// Preferred (goal-directed) 3D velocity in meters per second.
    pub pref_velocity: Vec3,
    /// Collision avoidance radius in meters (physical radius plus any safety margin).
    pub radius: f64,
    /// Maximum allowed speed in meters per second.
    pub max_speed: f64,
    /// If `true`, the entity does not yield; moving agents take 100% of the avoidance responsibility.
    pub is_static: bool,
}

impl Entity {
    /// Creates a new entity with explicit kinematics and avoidance properties.
    pub fn new(
        position: Vec3,
        velocity: Vec3,
        pref_velocity: Vec3,
        radius: f64,
        max_speed: f64,
        is_static: bool,
    ) -> Self {
        Self {
            position,
            velocity,
            pref_velocity,
            radius,
            max_speed,
            is_static,
        }
    }

    /// Convenience constructor for a stationary obstacle with zero velocity and `is_static = true`.
    pub fn static_obstacle(position: Vec3, radius: f64) -> Self {
        Self {
            position,
            velocity: Vec3::ZERO,
            pref_velocity: Vec3::ZERO,
            radius,
            max_speed: 0.0,
            is_static: true,
        }
    }
}
