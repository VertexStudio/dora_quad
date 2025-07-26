# Dora Integration Plan: Complete Port of Quadrotor Framework

## Overview

This document provides the complete specification for porting the quadrotor autonomy framework to Dora. The monolithic system will be entirely replaced with a distributed dataflow architecture. No compatibility with the previous system will be maintained.

## Architecture Transformation

### Current Monolithic Architecture
```rust
// Single main.rs with sequential execution
loop {
    maze.update_obstacles();
    planner_manager.update();
    controller.compute_position_control();
    controller.compute_attitude_control();
    quad.update_dynamics();
    imu.update();
    camera.render_depth();
    log_to_rerun();
}
```

### Target Dora Architecture
```
┌───────────────────────────────────────────────────────────────┐
│                      Dora Dataflow Graph                       │
├───────────────────────────────────────────────────────────────┤
│                                                                │
│  Timer ──┬──> Simulator ──> State ──┬──> Controller ────┐     │
│          │        │                 │                    │     │
│          │        └──> IMU Truth ──> IMU ──> IMU Data   │     │
│          │                          │                    ▼     │
│          ├──> Maze ──> Obstacles ───┼─────────> Depth Camera  │
│          │                          │                    │     │
│          └──> Planner ─> Reference ─┘                    │     │
│                   │                                      │     │
│                   └─> Trajectory                         │     │
│                                                          │     │
│               All outputs ──────> Rerun Visualizer <─────┘     │
└───────────────────────────────────────────────────────────────┘
```

## Core Node Specifications

Each node contains the full implementation of its domain. The shared library only contains minimal utilities like message conversion and basic types.

### 1. Quadrotor Simulator Node (`dora-quad-sim`)

**Purpose**: Complete physics simulation and state propagation

**Contains**: Full quadrotor dynamics implementation (previously in `src/quadrotor.rs`)

**Inputs**:
- `tick`: Timer signal (1000Hz)
- `control_commands`: Motor thrust and torque from controller

**Outputs**:
- `state`: Position, velocity, orientation, angular velocity
- `imu_truth`: Ground truth accelerometer and gyroscope readings

**Implementation**:
```rust
// nodes/dora-quad-sim/src/main.rs
use dora_node_api::{DoraNode, Event};
use nalgebra::{Matrix3, Vector3, UnitQuaternion};
use std::sync::Arc;
use arrow::array::*;

// Full quadrotor state and dynamics live here
pub struct Quadrotor {
    pub time_step: f32,
    pub mass: f32,
    pub gravity: f32,
    pub drag_coefficient: f32,
    pub inertia_matrix: Matrix3<f32>,
    pub inertia_matrix_inv: Matrix3<f32>,
    pub position: Vector3<f32>,
    pub velocity: Vector3<f32>,
    pub orientation: UnitQuaternion<f32>,
    pub angular_velocity: Vector3<f32>,
}

impl Quadrotor {
    pub fn new(
        time_step: f32,
        mass: f32,
        gravity: f32,
        drag_coefficient: f32,
        inertia_matrix: [f32; 9],
    ) -> Self {
        let inertia_matrix = Matrix3::from_row_slice(&inertia_matrix);
        let inertia_matrix_inv = inertia_matrix.try_inverse().unwrap();
        
        Self {
            time_step,
            mass,
            gravity,
            drag_coefficient,
            inertia_matrix,
            inertia_matrix_inv,
            position: Vector3::zeros(),
            velocity: Vector3::zeros(),
            orientation: UnitQuaternion::identity(),
            angular_velocity: Vector3::zeros(),
        }
    }
    
    pub fn update_dynamics_with_controls_euler(&mut self, thrust: f32, torque: &Vector3<f32>) {
        let gravity_force = Vector3::new(0.0, 0.0, -self.mass * self.gravity);
        let drag_force = -self.drag_coefficient * self.velocity.norm() * self.velocity;
        let thrust_body = Vector3::new(0.0, 0.0, thrust);
        let thrust_world = self.orientation * thrust_body;
        
        let total_force = thrust_world + gravity_force + drag_force;
        let acceleration = total_force / self.mass;
        
        self.velocity += acceleration * self.time_step;
        self.position += self.velocity * self.time_step;
        
        let angular_acceleration = self.inertia_matrix_inv
            * (torque - self.angular_velocity.cross(&(self.inertia_matrix * self.angular_velocity)));
        
        self.angular_velocity += angular_acceleration * self.time_step;
        
        let omega_quat = UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(
            0.0,
            self.angular_velocity.x,
            self.angular_velocity.y,
            self.angular_velocity.z,
        ));
        let orientation_derivative = self.orientation.into_inner() * omega_quat.into_inner() * 0.5;
        
        let mut new_orientation = self.orientation.into_inner()
            + orientation_derivative * self.time_step;
        new_orientation = new_orientation.normalize();
        self.orientation = UnitQuaternion::from_quaternion(new_orientation);
    }
    
    pub fn update_dynamics_with_controls_rk4(&mut self, thrust: f32, torque: &Vector3<f32>) {
        // RK4 implementation...
    }
    
    pub fn read_imu(&self) -> (Vector3<f32>, Vector3<f32>) {
        let gravity_world = Vector3::new(0.0, 0.0, -self.gravity);
        let specific_force =
            self.orientation.inverse() * (self.velocity / self.time_step - gravity_world);
        let angular_velocity_body = self.orientation.inverse() * self.angular_velocity;
        (specific_force, angular_velocity_body)
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let (mut node, events) = DoraNode::init_from_env()?;
    
    let config_path = std::env::var("CONFIG_PATH").unwrap_or("config/quad.yaml".to_string());
    let config = dora_quad::config::Config::from_yaml(&config_path)?;
    
    let mut quad = Quadrotor::new(
        1.0 / config.simulation.simulation_frequency as f32,
        config.quadrotor.mass,
        config.quadrotor.gravity,
        config.quadrotor.drag_coefficient,
        config.quadrotor.inertia_matrix,
    );
    
    let mut step_count = 0u64;
    let mut thrust = 0.0;
    let mut torque = Vector3::zeros();
    
    for event in events {
        match event {
            Event::Input(input) => {
                match input.id.as_str() {
                    "tick" => {
                        if config.use_rk4_for_dynamics_update {
                            quad.update_dynamics_with_controls_rk4(thrust, &torque);
                        } else {
                            quad.update_dynamics_with_controls_euler(thrust, &torque);
                        }
                        
                        let time = quad.time_step * step_count as f32;
                        let state = dora_quad::messages::state_to_arrow(&quad, time)?;
                        node.send_output("state", state)?;
                        
                        let (accel, gyro) = quad.read_imu();
                        let imu_truth = dora_quad::messages::imu_truth_to_arrow(accel, gyro)?;
                        node.send_output("imu_truth", imu_truth)?;
                        
                        step_count += 1;
                    }
                    "control_commands" => {
                        let commands = dora_quad::messages::arrow_to_control_commands(input.data)?;
                        thrust = commands.thrust;
                        torque = commands.torque;
                    }
                    _ => {}
                }
            }
            _ => {}
        }
    }
    Ok(())
}
```

### 2. Controller Node (`dora-quad-control`)

**Purpose**: Complete PID control implementation

**Contains**: Full PID controller logic (previously in `src/control/pid_controller.rs`)

**Inputs**:
- `tick`: Timer signal
- `state`: Current quadrotor state
- `reference`: Desired position, velocity, and yaw from planner

**Outputs**:
- `control_commands`: Thrust and torque commands
- `control_telemetry`: Debug information including desired orientation

### 3. Planner Manager Node (`dora-quad-planner`)

**Purpose**: Complete trajectory planning implementation

**Contains**: All planner implementations (previously in `src/planning/`)

**Inputs**:
- `tick`: Timer signal
- `state`: Current quadrotor state for replanning
- `obstacles`: Dynamic obstacle positions from maze

**Outputs**:
- `reference`: Current desired position, velocity, and yaw
- `trajectory`: Full planned trajectory for visualization

**Contains All Planners**:
- Hover
- MinimumJerkLine
- Lissajous
- Circle
- ObstacleAvoidance (with full potential field implementation)
- MinimumSnapWaypoint (with OSQP solver)
- QPpolyTraj
- Landing

### 4. IMU Sensor Node (`dora-quad-imu`)

**Purpose**: Complete IMU simulation with noise models

**Contains**: Full IMU implementation (previously in `src/sensors/imu.rs`)

**Inputs**:
- `imu_truth`: Ground truth accelerometer and gyroscope from simulator

**Outputs**:
- `imu_data`: Noisy measurements with bias and noise

**Implementation includes**:
- Bias random walk simulation
- Gaussian noise generation
- Complete sensor model

### 5. Depth Camera Node (`dora-quad-camera`)

**Purpose**: Complete depth rendering system

**Contains**: Full camera and ray casting implementation (previously in `src/sensors/camera.rs`)

**Inputs**:
- `tick`: Timer signal (runs at log frequency, 20Hz)
- `state`: Quadrotor position and orientation
- `obstacles`: Current obstacle positions from maze

**Outputs**:
- `depth_image`: Depth buffer as arrow array
- `camera_info`: Camera intrinsics and configuration

**Implementation**:
```rust
// nodes/dora-quad-camera/src/main.rs
use dora_node_api::{DoraNode, Event};
use nalgebra::{Matrix3, Vector3, UnitQuaternion};
use rayon::prelude::*;

pub struct Camera {
    pub resolution: (usize, usize),
    pub fov_vertical: f32,
    pub fov_horizontal: f32,
    pub vertical_focal_length: f32,
    pub horizontal_focal_length: f32,
    pub near: f32,
    pub far: f32,
    pub aspect_ratio: f32,
    pub ray_directions: Vec<Vector3<f32>>,
    pub depth_buffer: Vec<f32>,
}

impl Camera {
    pub fn new(resolution: (usize, usize), fov_vertical: f32, near: f32, far: f32) -> Self {
        // Full camera initialization with ray direction precomputation
        // ... complete implementation ...
    }
    
    pub fn render_depth(
        &mut self,
        quad_position: &Vector3<f32>,
        quad_orientation: &UnitQuaternion<f32>,
        obstacles: &[Obstacle],
        bounds: ([f32; 3], [f32; 3]),
        use_multi_threading: bool,
    ) {
        // Full ray casting implementation with optional parallelization
        // ... complete implementation ...
    }
}

fn ray_cast(
    origin: &Vector3<f32>,
    rotation_world_to_camera: &Matrix3<f32>,
    direction: &Vector3<f32>,
    obstacles: &[Obstacle],
    bounds: ([f32; 3], [f32; 3]),
    near: f32,
    far: f32,
) -> f32 {
    // Complete ray-sphere and ray-box intersection implementation
    // ... complete implementation ...
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    // Node implementation that owns the camera and performs rendering
}
```

### 6. Environment Node (`dora-quad-maze`)

**Purpose**: Complete environment and obstacle management

**Contains**: Full maze implementation (previously in `src/environment/maze.rs`)

**Inputs**:
- `tick`: Timer signal for updating obstacle positions

**Outputs**:
- `obstacles`: Current obstacle positions, radii, and velocities
- `bounds`: Maze boundaries

**Features**:
- Complete obstacle dynamics
- Boundary collision handling
- Obstacle generation algorithms

## Minimal Shared Library

The shared library (`src/lib.rs`) contains only:

### 1. Message Conversion Utilities (`src/messages.rs`)
```rust
// Only Arrow conversion functions, no business logic
pub fn state_to_arrow(quad: &impl StateProvider, time: f32) -> Result<Arc<dyn Array>, Error> {
    // Arrow serialization only
}

pub fn arrow_to_control_commands(array: Arc<dyn Array>) -> Result<ControlCommands, Error> {
    // Arrow deserialization only
}
```

### 2. Basic Types (`src/types.rs`)
```rust
// Only data structures for message passing
pub struct ControlCommands {
    pub thrust: f32,
    pub torque: Vector3<f32>,
}

pub struct StateData {
    pub position: Vector3<f32>,
    pub velocity: Vector3<f32>,
    pub orientation: UnitQuaternion<f32>,
    pub angular_velocity: Vector3<f32>,
}

pub struct Obstacle {
    pub position: Vector3<f32>,
    pub velocity: Vector3<f32>,
    pub radius: f32,
}
```

### 3. Config Loading (`src/config.rs`)
```rust
// Only YAML parsing, no logic
#[derive(Deserialize)]
pub struct Config {
    pub simulation: SimulationConfig,
    pub quadrotor: QuadrotorConfig,
    // ... other config structs
}
```

## Project Structure

```
dora_quad/
├── Cargo.toml                 # Workspace definition
├── config/
│   └── quad.yaml             # Shared configuration
├── src/                      # Minimal shared library
│   ├── lib.rs               # Re-exports only
│   ├── messages.rs          # Arrow conversion only
│   ├── types.rs             # Basic data structures only
│   └── config.rs            # Config parsing only
├── nodes/                    # All core technology lives here
│   ├── dora-quad-sim/
│   │   ├── Cargo.toml
│   │   └── src/
│   │       ├── main.rs      # Node entry point
│   │       ├── dynamics.rs  # Full quadrotor physics
│   │       └── state.rs     # State management
│   ├── dora-quad-control/
│   │   ├── Cargo.toml
│   │   └── src/
│   │       ├── main.rs      # Node entry point
│   │       ├── pid.rs       # Full PID implementation
│   │       └── control.rs   # Control algorithms
│   ├── dora-quad-planner/
│   │   ├── Cargo.toml
│   │   └── src/
│   │       ├── main.rs      # Node entry point
│   │       ├── planners/    # All planner implementations
│   │       │   ├── hover.rs
│   │       │   ├── minimum_jerk.rs
│   │       │   ├── lissajous.rs
│   │       │   ├── circle.rs
│   │       │   ├── obstacle_avoidance.rs
│   │       │   ├── minimum_snap.rs
│   │       │   └── landing.rs
│   │       └── manager.rs   # Planner scheduling
│   ├── dora-quad-imu/
│   │   ├── Cargo.toml
│   │   └── src/
│   │       ├── main.rs      # Node entry point
│   │       ├── sensor.rs    # Full IMU model
│   │       └── noise.rs     # Noise generation
│   ├── dora-quad-camera/
│   │   ├── Cargo.toml
│   │   └── src/
│   │       ├── main.rs      # Node entry point
│   │       ├── camera.rs    # Camera model
│   │       └── raycast.rs   # Ray casting engine
│   └── dora-quad-maze/
│       ├── Cargo.toml
│       └── src/
│           ├── main.rs      # Node entry point
│           ├── maze.rs      # Maze generation
│           └── obstacles.rs # Obstacle dynamics
└── dataflow/
    └── quad_sim.yml          # Main dataflow configuration
```

## Implementation Steps

### Phase 1: Core Infrastructure
1. Create workspace structure with all node directories
2. Create minimal shared library with only:
   - Arrow message conversion functions
   - Basic shared types for messages
   - Config parsing utilities
3. Move ALL core technology into respective nodes

### Phase 2: Node Implementation
1. Implement `dora-quad-sim` - Move all quadrotor dynamics here
2. Implement `dora-quad-maze` - Move all environment logic here
3. Implement `dora-quad-control` - Move all PID control here
4. Implement `dora-quad-planner` - Move all planning algorithms here
5. Implement `dora-quad-imu` - Move all IMU simulation here
6. Implement `dora-quad-camera` - Move all depth rendering here

### Phase 3: Integration
1. Create dataflow configuration
2. Test inter-node communication
3. Verify timing and synchronization
4. Validate visualization with dora-rerun

## Key Implementation Notes

1. **Core Tech in Nodes**: Each node is a complete, self-contained implementation of its domain.

2. **Minimal Library**: The shared library contains NO business logic, only message conversion and basic types.

3. **Node Autonomy**: Each node can be developed, tested, and deployed independently.

4. **No Shared State**: All state lives within nodes. Communication only through messages.

5. **Performance**: Critical algorithms (like camera ray casting) remain optimized within their nodes.

6. **Modularity**: Want a different controller? Replace the entire controller node.

## Execution Commands

```bash
# Build all nodes
cargo build --workspace --release

# Start Dora daemon
dora up

# Run simulation
dora start dataflow/quad_sim.yml

# Monitor
dora logs --follow

# Stop
dora stop --name quad_sim
```

This architecture ensures that Dora nodes are the primary features, with each node containing the complete implementation of its domain. The shared library is reduced to absolute minimum utilities.