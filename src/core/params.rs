/// Configuration parameters controlling the 3D ORCA collision avoidance solver.
#[derive(Debug, Clone, Copy)]
pub struct Params {
    /// Look-ahead time horizon in seconds (`tau`).
    ///
    /// Larger values trigger earlier, smoother evasion maneuvers; smaller values
    /// allow tighter flight formations at the cost of sharper last-second turns.
    pub time_horizon: f64,
    /// Simulation or control loop time step in seconds (`dt`).
    ///
    /// Used as the separation horizon when two entities are already overlapping.
    pub time_step: f64,
    /// Base proximity radius in meters for the unconditional safety bubble.
    ///
    /// Entities within this distance are always evaluated regardless of relative velocity,
    /// while faster distant threats are still caught by the CPA filter.
    pub neighbor_dist: f64,
}

impl Default for Params {
    fn default() -> Self {
        Self {
            time_horizon: 2.0,
            time_step: 0.05,
            neighbor_dist: 15.0,
        }
    }
}
