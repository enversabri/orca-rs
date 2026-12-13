# orca-rs

Fast, zero-dependency 3D ORCA (Optimal Reciprocal Collision Avoidance) collision avoidance library written in Rust, with native Python/NumPy bindings via PyO3. Designed for UAV swarms, autonomous drones, and multi-agent robotics.

## Features

- **3D Truncated-Cone ORCA Solver:** Computes exact 3D half-space velocity constraints for both moving agents (50/50 reciprocal responsibility) and static obstacles (100% avoidance responsibility).
- **Incremental 3D Linear Program (LP1–LP4):** Dimension-reducing 3D LP solver with an infeasible fallback (`LP4`) that minimizes maximum constraint violation in dense, tightly packed swarms.
- **Sqrt-Free Dual-Velocity CPA Filter:** Fast Closest Point of Approach (CPA) threat filtering using both current and preferred velocities to prevent oscillation while catching high-speed distant threats.
- **Deterministic Deadlock Breaker:** Resolves exact head-on symmetries and perpendicular wall locks without random noise.
- **Zero-Dependency Rust Core:** Custom `Vec3`, `Plane`, and `Line3D` math primitives with minimal allocations.
- **Python & NumPy Integration:** Accepts `(N, 3)` `float64` NumPy arrays, releases the Python GIL during computation, and ships with `.pyi` type stubs for IDE autocompletion.

## Installation

### Python (via Maturin)

Requires Rust toolchain and Python $\ge 3.8$ with `numpy` and `maturin`:

```bash
pip install maturin numpy
maturin develop --release
```

### Rust

Add `orca-rs` to your `Cargo.toml` dependencies.

## Quick Start

### Python (NumPy)

```python
import numpy as np
from orca_rs import OrcaEngine

engine = OrcaEngine(
    time_horizon=2.0,
    time_step=0.05,
    neighbor_dist=15.0,
)

# Two agents flying head-on at z = 10.0m
positions = np.array([
    [-5.0, 0.0, 10.0],
    [ 5.0, 0.0, 10.0],
], dtype=np.float64)

velocities = np.array([
    [ 2.0, 0.0, 0.0],
    [-2.0, 0.0, 0.0],
], dtype=np.float64)

pref_velocities = np.array([
    [ 5.0, 0.0, 0.0],
    [-5.0, 0.0, 0.0],
], dtype=np.float64)

radii = np.array([1.0, 1.0], dtype=np.float64)
max_speeds = np.array([5.0, 5.0], dtype=np.float64)
is_static = np.array([False, False], dtype=bool)

safe_velocities = engine.compute_all(
    positions,
    velocities,
    pref_velocities,
    radii,
    max_speeds,
    is_static,
)

print(safe_velocities)
```

### Rust

```rust
use orca_rs::core::{Engine, Entity, Params};
use orca_rs::math::Vec3;

fn main() {
    let engine = Engine::new(Params {
        time_horizon: 2.0,
        time_step: 0.05,
        neighbor_dist: 15.0,
    });

    let entities = vec![
        Entity::new(
            Vec3::new(-5.0, 0.0, 10.0),
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(5.0, 0.0, 0.0),
            1.0,
            5.0,
            false,
        ),
        Entity::new(
            Vec3::new(5.0, 0.0, 10.0),
            Vec3::new(-2.0, 0.0, 0.0),
            Vec3::new(-5.0, 0.0, 0.0),
            1.0,
            5.0,
            false,
        ),
        Entity::static_obstacle(Vec3::new(0.0, 2.0, 10.0), 1.0),
    ];

    let safe_velocities = engine.compute_all(&entities);
    println!("{safe_velocities:?}");
}
```

## Testing

Run the full unit and swarm integration test suite in release mode:

```bash
cargo test --release
```

To inspect detailed simulation logs (clearances, arrival checks, and 50-agent stress timings):

```bash
cargo test --release --test swarm_simulation -- --nocapture
```

## License

MIT License — see [LICENSE](LICENSE) for details.