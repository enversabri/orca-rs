use numpy::ndarray::Array2;
use numpy::{IntoPyArray, PyArray2, PyReadonlyArray1, PyReadonlyArray2};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;

use crate::core::{Engine, Entity, Params};
use crate::math::Vec3;

/// Python wrapper around the 3D ORCA collision avoidance engine.
#[pyclass(name = "OrcaEngine")]
pub struct PyOrcaEngine {
    inner: Engine,
}

#[pymethods]
impl PyOrcaEngine {
    #[new]
    #[pyo3(signature = (time_horizon = 2.0, time_step = 0.05, neighbor_dist = 15.0))]
    fn new(time_horizon: f64, time_step: f64, neighbor_dist: f64) -> Self {
        Self {
            inner: Engine::new(Params {
                time_horizon,
                time_step,
                neighbor_dist,
            }),
        }
    }

    /// Computes collision-free 3D velocities for `N` entities.
    ///
    /// Expects `positions`, `velocities`, and `pref_velocities` of shape `(N, 3)` (float64),
    /// and `radii`, `max_speeds` (float64), `is_static` (bool) of shape `(N,)`.
    /// Releases the Python GIL during the Rust ORCA solve.
    #[allow(clippy::too_many_arguments)]
    fn compute_all<'py>(
        &self,
        py: Python<'py>,
        positions: PyReadonlyArray2<'py, f64>,
        velocities: PyReadonlyArray2<'py, f64>,
        pref_velocities: PyReadonlyArray2<'py, f64>,
        radii: PyReadonlyArray1<'py, f64>,
        max_speeds: PyReadonlyArray1<'py, f64>,
        is_static: PyReadonlyArray1<'py, bool>,
    ) -> PyResult<Bound<'py, PyArray2<f64>>> {
        let pos = positions.as_array();
        let vel = velocities.as_array();
        let pref = pref_velocities.as_array();
        let rad = radii.as_array();
        let max_spd = max_speeds.as_array();
        let stat = is_static.as_array();

        let n = pos.nrows();
        if pos.ncols() != 3 || vel.shape() != [n, 3] || pref.shape() != [n, 3] {
            return Err(PyValueError::new_err(
                "positions, velocities, and pref_velocities must have shape (N, 3)",
            ));
        }
        if rad.len() != n || max_spd.len() != n || stat.len() != n {
            return Err(PyValueError::new_err(
                "radii, max_speeds, and is_static must have shape (N,)",
            ));
        }

        // Pack NumPy views into contiguous Rust structs while holding the GIL.
        let mut entities = Vec::with_capacity(n);
        for i in 0..n {
            entities.push(Entity::new(
                Vec3::new(pos[[i, 0]], pos[[i, 1]], pos[[i, 2]]),
                Vec3::new(vel[[i, 0]], vel[[i, 1]], vel[[i, 2]]),
                Vec3::new(pref[[i, 0]], pref[[i, 1]], pref[[i, 2]]),
                rad[i],
                max_spd[i],
                stat[i],
            ));
        }

        // Release the GIL so other Python threads can run during the 3D ORCA solve.
        let engine = self.inner;
        let out_vels = py.detach(|| engine.compute_all(&entities));

        // Flatten directly into an (N, 3) ndarray with a single allocation.
        let mut flat = Vec::with_capacity(n * 3);
        for v in out_vels {
            flat.push(v.x);
            flat.push(v.y);
            flat.push(v.z);
        }

        let arr = Array2::from_shape_vec((n, 3), flat)
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        Ok(arr.into_pyarray(py))
    }
}

#[pymodule]
pub fn orca_rs(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<PyOrcaEngine>()?;
    Ok(())
}
