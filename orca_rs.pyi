import numpy as np
from numpy.typing import NDArray

class OrcaEngine:
    """3D Optimal Reciprocal Collision Avoidance (ORCA) engine."""

    def __init__(
        self,
        time_horizon: float = 2.0,
        time_step: float = 0.05,
        neighbor_dist: float = 15.0,
    ) -> None:
        """Creates a new 3D ORCA engine.

        Args:
            time_horizon: Look-ahead time horizon in seconds (tau).
            time_step: Control loop time step in seconds (dt), used for overlap separation.
            neighbor_dist: Base proximity radius in meters.
        """
        ...

    def compute_all(
        self,
        positions: NDArray[np.float64],
        velocities: NDArray[np.float64],
        pref_velocities: NDArray[np.float64],
        radii: NDArray[np.float64],
        max_speeds: NDArray[np.float64],
        is_static: NDArray[np.bool_],
    ) -> NDArray[np.float64]:
        """Computes collision-free 3D velocities for N entities.

        Releases the Python GIL during the Rust ORCA solve.

        Args:
            positions: Current 3D positions of shape (N, 3), float64.
            velocities: Current 3D velocities of shape (N, 3), float64.
            pref_velocities: Preferred 3D velocities of shape (N, 3), float64.
            radii: Collision avoidance radii of shape (N,), float64.
            max_speeds: Maximum allowed speeds of shape (N,), float64.
            is_static: Static obstacle flags of shape (N,), bool.

        Returns:
            Safe 3D velocities of shape (N, 3), float64.

        Raises:
            ValueError: If input array shapes do not match (N, 3) or (N,).
        """
        ...