use crate::math::{EPSILON, Line3D, Plane, Vec3};

/// Solves the 3D linear program: finds the velocity within the `max_speed` sphere
/// closest to `pref_velocity` that satisfies all ORCA half-space `planes`.
///
/// Falls back to `linear_program_4` if the feasible region is empty (infeasible).
pub(crate) fn solve_lp_3d(planes: &[Plane], max_speed: f64, pref_velocity: Vec3) -> Vec3 {
    let mut result = Vec3::ZERO;
    let plane_fail = linear_program_3(planes, max_speed, pref_velocity, false, &mut result);

    if plane_fail < planes.len() {
        linear_program_4(planes, plane_fail, max_speed, &mut result);
    }

    result
}

/// 1D LP solver: optimizes along the intersection `line` of two planes, clipped by
/// the `radius` sphere and all preceding planes (`0..plane_no`).
///
/// Returns `false` if no valid segment remains on the line.
fn linear_program_1(
    planes: &[Plane],
    plane_no: usize,
    line: &Line3D,
    radius: f64,
    opt_velocity: Vec3,
    direction_opt: bool,
    result: &mut Vec3,
) -> bool {
    // Intersect the line with the origin-centered velocity sphere of `radius`.
    let dot_product = line.point.dot(line.direction);
    let discriminant = dot_product * dot_product + radius * radius - line.point.norm_sq();

    if discriminant < 0.0 {
        return false;
    }

    let sqrt_disc = discriminant.sqrt();
    let mut t_left = -dot_product - sqrt_disc;
    let mut t_right = -dot_product + sqrt_disc;

    // Clip the valid parameter interval [t_left, t_right] against all earlier planes.
    for plane in &planes[..plane_no] {
        let numerator = (plane.point - line.point).dot(plane.normal);
        let denominator = line.direction.dot(plane.normal);

        if denominator.abs() <= EPSILON {
            // Line is parallel to the plane; infeasible if it lies on the forbidden side.
            if numerator > 0.0 {
                return false;
            }
            continue;
        }

        let t = numerator / denominator;
        if denominator > 0.0 {
            t_left = t_left.max(t);
        } else {
            t_right = t_right.min(t);
        }

        if t_left > t_right {
            return false;
        }
    }

    if direction_opt {
        // Optimize for maximum alignment with `opt_velocity` (used by LP4 fallback).
        if opt_velocity.dot(line.direction) > 0.0 {
            *result = line.point + t_right * line.direction;
        } else {
            *result = line.point + t_left * line.direction;
        }
    } else {
        // Project `opt_velocity` onto the line and clamp to the feasible interval.
        let t = line
            .direction
            .dot(opt_velocity - line.point)
            .clamp(t_left, t_right);
        *result = line.point + t * line.direction;
    }

    true
}

/// 2D LP solver: finds the optimal velocity on the circle formed by intersecting
/// `planes[plane_no]` with the `radius` sphere, subject to planes `0..plane_no`.
///
/// Returns `false` if the plane misses the sphere or all prior constraints conflict.
fn linear_program_2(
    planes: &[Plane],
    plane_no: usize,
    radius: f64,
    opt_velocity: Vec3,
    direction_opt: bool,
    result: &mut Vec3,
) -> bool {
    let plane = planes[plane_no];
    let plane_dist = plane.point.dot(plane.normal);
    let plane_dist_sq = plane_dist * plane_dist;
    let radius_sq = radius * radius;

    // Plane does not intersect the max-speed sphere at all.
    if plane_dist_sq > radius_sq {
        return false;
    }

    // Center and squared radius of the 2D circle where the plane slices the sphere.
    let plane_radius_sq = radius_sq - plane_dist_sq;
    let plane_center = plane_dist * plane.normal;

    if direction_opt {
        let plane_opt = opt_velocity - opt_velocity.dot(plane.normal) * plane.normal;
        let plane_opt_sq = plane_opt.norm_sq();

        if plane_opt_sq <= EPSILON * EPSILON {
            *result = plane_center;
        } else {
            *result = plane_center + (plane_radius_sq / plane_opt_sq).sqrt() * plane_opt;
        }
    } else {
        *result = plane.project(opt_velocity);

        // Clamp the projected point back onto the 2D circle boundary if outside the sphere.
        if result.norm_sq() > radius_sq {
            let plane_opt = *result - plane_center;
            let plane_opt_sq = plane_opt.norm_sq();
            *result = plane_center + (plane_radius_sq / plane_opt_sq).sqrt() * plane_opt;
        }
    }

    // Enforce all prior planes; on violation, drop down to 1D along the intersection line.
    for i in 0..plane_no {
        if planes[i].signed_distance(*result) < 0.0 {
            let cross = planes[i].normal.cross(plane.normal);

            // Parallel planes with a violated constraint mean no intersection exists.
            if cross.norm_sq() <= EPSILON * EPSILON {
                return false;
            }

            let line_dir = cross.normalize();
            let line_normal = line_dir.cross(plane.normal);
            let denom = line_normal.dot(planes[i].normal);
            let line_point = plane.point
                + ((planes[i].point - plane.point).dot(planes[i].normal) / denom) * line_normal;

            let line = Line3D {
                point: line_point,
                direction: line_dir,
            };

            if !linear_program_1(
                planes,
                i,
                &line,
                radius,
                opt_velocity,
                direction_opt,
                result,
            ) {
                return false;
            }
        }
    }

    true
}

/// 3D incremental LP solver: applies constraints one by one inside the `radius` sphere.
///
/// Returns `planes.len()` on success, or the index of the first plane that made the
/// problem infeasible (leaving `result` at the last valid solution).
fn linear_program_3(
    planes: &[Plane],
    radius: f64,
    opt_velocity: Vec3,
    direction_opt: bool,
    result: &mut Vec3,
) -> usize {
    if direction_opt {
        *result = opt_velocity * radius;
    } else if opt_velocity.norm_sq() > radius * radius {
        *result = opt_velocity.normalize() * radius;
    } else {
        *result = opt_velocity;
    }

    for i in 0..planes.len() {
        if planes[i].signed_distance(*result) < 0.0 {
            // Preserve the last feasible velocity in case plane `i` fails.
            let temp_result = *result;

            if !linear_program_2(planes, i, radius, opt_velocity, direction_opt, result) {
                *result = temp_result;
                return i;
            }
        }
    }

    planes.len()
}

/// Infeasible LP fallback: minimizes the maximum signed-distance violation across all
/// planes when no strictly collision-free velocity exists inside the `radius` sphere.
fn linear_program_4(planes: &[Plane], begin_plane: usize, radius: f64, result: &mut Vec3) {
    let mut distance = 0.0;

    for i in begin_plane..planes.len() {
        if -planes[i].signed_distance(*result) > distance {
            // Build bisector planes between plane `i` and all earlier planes `0..i`
            // so we can push `result` in `planes[i].normal` without worsening other violations.
            let mut proj_planes = Vec::with_capacity(i);

            for j in 0..i {
                let cross = planes[j].normal.cross(planes[i].normal);
                let point = if cross.norm_sq() <= EPSILON * EPSILON {
                    // Same-direction parallel plane is redundant; opposite-direction uses midpoint.
                    if planes[i].normal.dot(planes[j].normal) > 0.0 {
                        continue;
                    }
                    0.5 * (planes[i].point + planes[j].point)
                } else {
                    let line_normal = cross.cross(planes[i].normal);
                    let denom = line_normal.dot(planes[j].normal);
                    planes[i].point
                        + ((planes[j].point - planes[i].point).dot(planes[j].normal) / denom)
                            * line_normal
                };

                let normal = (planes[j].normal - planes[i].normal).normalize();
                proj_planes.push(Plane::new(point, normal));
            }

            let temp_result = *result;
            // Re-solve with direction optimization along `planes[i].normal` to minimize penetration.
            if linear_program_3(&proj_planes, radius, planes[i].normal, true, result)
                < proj_planes.len()
            {
                *result = temp_result;
            }

            distance = -planes[i].signed_distance(*result);
        }
    }
}
