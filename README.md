# Dora Quad Robotics

## 🔍 Overview

Dora Quad is a minimal quadrotor autonomy framework written in Rust that provides real-time dynamics simulation, trajectory planning, and control with modern visualization capabilities.

![rerun demo](assets/demo.gif)

## 🎯 Key Features

- 🚁 **Real-time Simulation**
  - High-fidelity quadrotor dynamics with configurable parameters
  - IMU and depth sensor simulation with realistic noise models
  - Optional RK4 integration for accurate dynamics
 
- 🎮 **Advanced Control**
  - PID control for position and attitude with tunable gains
  - Integral windup prevention
  - Support for different control frequencies
  
- 📍 **Rich Trajectory Planning**
  - **Basic**: Hover, Minimum jerk line
  - **Patterns**: Lissajous curves, Circular paths
  - **Navigation**: Waypoint following, Landing sequences
  - **Advanced**: Obstacle avoidance, Minimum snap trajectories
  - **Optimization**: QP-based polynomial trajectory generation
  
- 📊 **Visualization & Debug**
  - Real-time 3D visualization via [rerun.io](https://rerun.io)
  - Depth map rendering with configurable color mapping
  - State telemetry logging
  - Configurable logging frequencies
  
- ⚡ **Performance**
  - Memory-safe Rust implementation
  - Multi-threaded depth rendering
  - Efficient matrix operations via nalgebra

## 🏗️ Architecture

Dora Quad follows a modular architecture that separates concerns and makes the codebase easy to extend.

### Standalone Architecture

```
dora_quad/
├── quadrotor.rs         # Core dynamics and physics
├── error.rs             # Error handling
├── sensors/             # Sensor simulations
│   ├── imu.rs           # IMU with bias and noise modeling
│   └── camera.rs        # Depth camera with ray casting
├── control/             # Control algorithms
│   └── pid.rs           # PID controller implementation
├── planning/            # Trajectory planners
│   ├── hover.rs         # Basic hovering
│   ├── manager.rs       # Planner management and transitions
│   ├── trajectory/      # Trajectory generators
│   │   ├── line.rs      # Minimum jerk line
│   │   ├── lissajous.rs # Lissajous curves
│   │   ├── circle.rs    # Circular paths
│   │   └── landing.rs   # Landing sequences
│   └── advanced/        # Complex planners
│       ├── obstacle_avoidance.rs # Potential field navigation
│       ├── waypoint.rs  # Multi-waypoint trajectories
│       └── qp_poly.rs   # QP-based optimization
└── environment/         # World representation
    ├── obstacle.rs      # Obstacle primitives
    └── maze.rs          # Maze generation
```

### Distributed Architecture (Dora)

The project also includes a distributed implementation using the [Dora](https://github.com/dora-rs/dora) robotics framework:

```
nodes/
├── dora-quad-sim/       # Physics simulation node
├── dora-quad-control/   # PID controller node
├── dora-quad-planner/   # Trajectory planning node (self-contained)
├── dora-quad-camera/    # Depth camera sensor node
└── dora-quad-maze/      # Environment/obstacles node

dataflow/
└── quad_sim_full.yml    # Dora dataflow configuration
```

Each node runs as a separate process and communicates via message passing, enabling:
- Distributed computing across multiple machines
- Hot-reloading of individual components
- Language-agnostic node implementation
- Better fault isolation

## 🚀 Getting Started

### Prerequisites

- [Rust](https://www.rust-lang.org/tools/install)
- [rerun-cli](https://rerun.io/docs/getting-started/installing-viewer)

### Installation from Source

#### Standalone Version
```bash
cargo install rerun-cli
git clone https://github.com/VertexStudio/dora_quad.git
cd dora_quad
cargo run --release config/quad.yaml
```

#### Distributed Version (Dora)
See [nodes/README.md](nodes/README.md) for running the distributed implementation using the Dora robotics framework.

## 🎮 Usage Examples

### Basic Simulation

```rust
use nalgebra::Vector3;
use dora_quad::{Quadrotor, SimulationError};

fn main() -> Result<(), SimulationError> {
    // Create a quadrotor with default parameters
    let mut quad = Quadrotor::new(
        0.01,  // time step (s)
        1.3,   // mass (kg)
        9.81,  // gravity (m/s²)
        0.01,  // drag coefficient
        [0.0347563, 0.0, 0.0, 0.0, 0.0458929, 0.0, 0.0, 0.0, 0.0977], // inertia
    )?;
    
    // Simulate one step
    let thrust = 13.0; // N
    let torque = Vector3::new(0.0, 0.0, 0.0); // N⋅m
    quad.update_dynamics_with_controls_euler(thrust, &torque);
    
    Ok(())
}
```

### Trajectory Planning

```rust
use dora_quad::planning::{PlannerManager, CirclePlanner, PlannerType};
use nalgebra::Vector3;

// Initialize planner manager
let mut planner_manager = PlannerManager::new(
    Vector3::new(0.0, 0.0, 1.0), // initial position
    0.0,                         // initial yaw
);

// Create a circular trajectory
let circle_planner = CirclePlanner {
    center: Vector3::new(0.0, 0.0, 1.0),
    radius: 2.0,
    angular_velocity: 0.5,
    start_position: Vector3::new(2.0, 0.0, 1.0),
    start_time: 0.0,
    duration: 12.56,  // ~2π/0.5
    start_yaw: 0.0,
    end_yaw: 0.0,
    ramp_time: 1.0,
};

// Set the active planner
planner_manager.set_planner(PlannerType::Circle(circle_planner));
```

### Sensor Simulation

```rust
use dora_quad::sensors::{Imu, Camera};

// IMU with noise
let mut imu = Imu::new(
    0.001,  // accelerometer noise std
    0.02,   // gyroscope noise std
    0.0001, // accelerometer bias std
    0.001,  // gyroscope bias std
)?;

// Depth camera
let camera = Camera::new(
    (640, 480),  // resolution
    60.0,        // vertical FOV (degrees)
    0.1,         // near plane
    100.0,       // far plane
);
```

## ⚙️ Configuration

Dora Quad uses YAML configuration files to set simulation parameters. See [`config/quad.yaml`](config/quad.yaml) for a complete example.

```yaml
simulation:
  simulation_frequency: 1000  # Hz
  control_frequency: 100      # Hz
  duration: 20.0              # seconds
  
quadrotor:
  mass: 1.3                   # kg
  gravity: 9.81               # m/s²
  drag_coefficient: 0.01
  
pid_controller:
  pos_gains:
    kp: [7.0, 7.0, 10.0]      # Proportional gains
    kd: [4.0, 4.0, 6.0]       # Derivative gains
    ki: [0.0, 0.0, 0.0]       # Integral gains
    
planner_schedule:
  - step: 0
    planner_type: MinimumJerkLine
    params:
      start_position: [0.0, 0.0, 1.0]
      end_position: [2.0, 0.0, 1.0]
      duration: 3.0
```

## 📊 Visualization with Rerun

Dora Quad integrates with [rerun.io](https://rerun.io) for rich, real-time visualization:

```rust
// Initialize rerun
let rec = rerun::RecordingStreamBuilder::new("dora_quad_simulation")
    .spawn()?;

// Log quadrotor state
log_data(&rec, &quad, &desired_position, &desired_velocity, 
         &measured_accel, &measured_gyro)?;

// Log environment
log_maze_tube(&rec, &maze)?;
log_maze_obstacles(&rec, &maze)?;

// Log trajectory
log_trajectory(&rec, &trajectory)?;
```

## 📄 License

- MIT License ([LICENSE-MIT](LICENSE-MIT)

## 📚 Citation

This project is derived from [Peng](https://github.com/makeecat/Peng).

[![Peng](https://raw.githubusercontent.com/makeecat/Peng/main/assets/Peng.svg)](https://github.com/makeecat/Peng)

```bibtex
@software{peng_quad,
  author       = {Yang Zhou},
  title        = {Peng: A Minimal Quadrotor Autonomy Framework in Rust},
  year         = {2024},
  publisher    = {GitHub},
  journal      = {GitHub repository},
  howpublished = {\url{https://github.com/makeecat/peng}},
}
```