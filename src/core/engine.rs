use crate::core::lp::solve_lp_3d;
use crate::core::{Entity, Params};
use crate::math::{EPSILON, Plane, Vec3};

/// 3D Optimal Reciprocal Collision Avoidance (ORCA) engine.
#[derive(Debug, Clone, Copy)]
pub struct Engine {
    pub params: Params,
}

impl Default for Engine {
    fn default() -> Self {
        Self::new(Params::default())
    }
}

impl Engine {
    /// Creates a new ORCA engine with the given solver parameters.
    pub fn new(params: Params) -> Self {
        Self { params }
    }

    /// Computes the next collision-free velocity for every entity in the slice.
    ///
    /// Static obstacles (`is_static == true`) always return `Vec3::ZERO`.
    pub fn compute_all(&self, entities: &[Entity]) -> Vec<Vec3> {
        entities
            .iter()
            .enumerate()
            .map(|(i, me)| {
                if me.is_static {
                    Vec3::ZERO
                } else {
                    self.compute_velocity(i, me, entities)
                }
            })
            .collect()
    }

    /// Computes the optimal collision-free velocity for a single entity at `index`.
    ///
    /// Builds ORCA half-space constraints against all threatening neighbors and solves
    /// the resulting 3D linear program, with a deterministic stall-breaking fallback.
    pub fn compute_velocity(&self, index: usize, me: &Entity, entities: &[Entity]) -> Vec3 {
        let mut planes = Vec::with_capacity(entities.len().min(32));

        for (j, other) in entities.iter().enumerate() {
            if index == j {
                continue;
            }

            if !self.is_threat(me, other) {
                continue;
            }

            // Deterministic tie-breaker ensures two perfectly overlapping agents
            // separate in opposite directions instead of sticking together.
            let tie_breaker = if index < j { 1.0 } else { -1.0 };
            planes.push(self.compute_orca_plane(me, other, tie_breaker));
        }

        if planes.is_empty() {
            let speed = me.pref_velocity.norm();
            return if speed > me.max_speed {
                me.pref_velocity * (me.max_speed / speed)
            } else {
                me.pref_velocity
            };
        }

        // 1. Standard 3D LP solve.
        let mut opt_vel = me.pref_velocity;
        let vel = solve_lp_3d(&planes, me.max_speed, opt_vel);

        // 2. Deadlock breaker (right-hand rule):
        // If the agent wants to move fast but the LP collapses its velocity near zero
        // (e.g., exact head-on symmetry or perpendicular wall lock), inject a deterministic
        // lateral bias into `opt_vel` and re-solve once.
        let pref_speed_sq = me.pref_velocity.norm_sq();
        if pref_speed_sq > 0.25 && vel.norm_sq() < pref_speed_sq * 0.04 {
            let dir = me.pref_velocity.normalize();
            let right = dir.fallback_perpendicular();
            opt_vel = (me.pref_velocity + right * (me.max_speed * 0.35)).normalize()
                * me.pref_velocity.norm().min(me.max_speed);
            return solve_lp_3d(&planes, me.max_speed, opt_vel);
        }

        vel
    }

    /// Square-root-free threat filter combining a proximity bubble with a dual-velocity CPA check.
    ///
    /// - Always includes nearby entities to guard against sudden maneuvers.
    /// - For distant entities, evaluates Closest Point of Approach (CPA) using both current
    ///   velocity and preferred velocity to prevent ping-pong oscillation.
    #[inline]
    fn is_threat(&self, me: &Entity, other: &Entity) -> bool {
        let rel_pos = other.position - me.position;
        let dist_sq = rel_pos.norm_sq();
        let combined_r = me.radius + other.radius;

        // 1. Unconditional close-range safety bubble (covers sudden turns).
        let close_r = combined_r * 2.5;
        if dist_sq <= close_r * close_r {
            return true;
        }

        let max_lookahead = self.params.time_horizon * 2.0;
        let safety_r_sq = (combined_r * 1.5) * (combined_r * 1.5);

        // Evaluate CPA for a candidate velocity; returns true if closing within lookahead.
        let check_cpa = |vel: Vec3| -> bool {
            let rel_vel = vel - other.velocity;
            let dot = rel_pos.dot(rel_vel);
            if dot <= 0.0 {
                return false;
            }
            let rel_vel_sq = rel_vel.norm_sq();
            if rel_vel_sq <= EPSILON * EPSILON {
                return false;
            }
            let t_cpa = dot / rel_vel_sq;
            if t_cpa > max_lookahead {
                return false;
            }
            let d_min_sq = (dist_sq - dot * t_cpa).max(0.0);
            d_min_sq <= safety_r_sq
        };

        check_cpa(me.velocity) || check_cpa(me.pref_velocity)
    }

    /// Constructs the 3D ORCA half-space constraint plane induced by `other` on `me`.
    #[inline]
    fn compute_orca_plane(&self, me: &Entity, other: &Entity, tie_breaker: f64) -> Plane {
        let rel_pos = other.position - me.position;
        let rel_vel = me.velocity - other.velocity;
        let dist_sq = rel_pos.norm_sq();
        let combined_r = me.radius + other.radius;
        let combined_r_sq = combined_r * combined_r;

        let inv_time_horizon = 1.0 / self.params.time_horizon;

        let (u, normal) = if dist_sq > combined_r_sq {
            // No collision: project relative velocity onto the truncated velocity obstacle cone.
            let w = rel_vel - inv_time_horizon * rel_pos;
            let w_len_sq = w.norm_sq();
            let dot_product = w.dot(rel_pos);

            if dot_product < 0.0 && dot_product * dot_product > combined_r_sq * w_len_sq {
                // Project onto the front spherical cutoff cap of the truncated cone.
                let w_len = w_len_sq.sqrt();
                let unit_w = if w_len > EPSILON {
                    w / w_len
                } else {
                    (-rel_pos).normalize()
                };
                let n = unit_w;
                let u_vec = (combined_r * inv_time_horizon - w_len) * unit_w;
                (u_vec, n)
            } else {
                // Project onto the conical side surface of the velocity obstacle.
                let leg = (dist_sq - combined_r_sq).sqrt();
                let cross = rel_pos.cross(w);
                let cross_len_sq = cross.norm_sq();

                if cross_len_sq > EPSILON * EPSILON {
                    let sin_theta = combined_r / dist_sq.sqrt();
                    let cos_theta = leg / dist_sq.sqrt();
                    let unit_rel_pos = rel_pos / dist_sq.sqrt();
                    let ortho = cross.cross(unit_rel_pos).normalize();

                    // Cone surface generator direction and its outward unit normal.
                    let cone_dir = unit_rel_pos * cos_theta + ortho * sin_theta;
                    let n = (ortho * cos_theta - unit_rel_pos * sin_theta).normalize();
                    let proj_len = rel_vel.dot(cone_dir);
                    let u_vec = proj_len * cone_dir - rel_vel;
                    (u_vec, n)
                } else {
                    // Degenerate case where `w` and `rel_pos` are collinear: pick a deterministic normal.
                    let n = rel_pos.fallback_perpendicular();
                    let u_vec = (combined_r * inv_time_horizon) * n - rel_vel;
                    (u_vec, n)
                }
            }
        } else {
            // Penetration recovery: safety spheres already overlap; separate within `time_step`.
            let inv_time_step = 1.0 / self.params.time_step;
            let w = rel_vel - inv_time_step * rel_pos;
            let w_len = w.norm();
            let unit_w = if w_len > EPSILON {
                w / w_len
            } else {
                Vec3::X * tie_breaker
            };
            let n = unit_w;
            let u_vec = (combined_r * inv_time_step - w_len) * unit_w;
            (u_vec, n)
        };

        // Take 100% responsibility against static obstacles, 50% against reciprocal moving agents.
        let responsibility = if other.is_static { 1.0 } else { 0.5 };
        let point = me.velocity + responsibility * u;

        Plane::new(point, normal)
    }
}
