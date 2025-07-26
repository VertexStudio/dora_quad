# Dora Integration Plan: Complete Port of Quadrotor Framework

## Overview

This document provides the complete specification for porting the quadrotor autonomy framework to Dora. The monolithic system will be entirely replaced with a distributed dataflow architecture following Dora patterns and conventions.

## Architecture Transformation

### Current Monolithic Architecture
```rust
// Single main.rs with direct rerun logging
loop {
    maze.update_obstacles();
    planner_manager.update();
    controller.compute_control();
    quad.update_dynamics();
    imu.update();
    camera.render_depth();
    rec.log("world/quad", &Transform3D::from(...)); // Direct rerun calls
    rec.log("world/maze", &Points3D::new(...));     // Direct rerun calls
}
```

### Target Dora Architecture
```
┌─────────────────────────────────────────────────────────────────┐
│                      Dora Dataflow Graph                         │
├─────────────────────────────────────────────────────────────────┤
│                                                                  │
│  Timer ──┬──> Simulator ──> state ──────────────┐               │
│          │        │                              │               │
│          │        └──> imu_truth ──> IMU ──> imu_accel_series   │
│          │                                    imu_gyro_series    │
│          │                                           │           │
│          ├──> Maze ──> obstacles_points3d ──────────┤           │
│          │                                           │           │
│          ├──> Camera ──> camera_depth ───────────────┤           │
│          │                                           ▼           │
│          └──> Planner ─> trajectory_points3d ──> Dora Rerun     │
│                   │      desired_position           Node         │
│                   │                                  │           │
│                   └─> reference ──> Controller ──> control_series│
│                                         │                        │
│                                         └──> control_commands ──┘│
└─────────────────────────────────────────────────────────────────┘
```

## Dora Message Patterns

All nodes output Arrow arrays with metadata. The Dora rerun node interprets these based on ID patterns and metadata.

### Message Format Guidelines

1. **ID Patterns**: Output IDs must contain keywords that trigger specific visualizations:
   - `points3d` - 3D point clouds
   - `depth` - Depth images
   - `image` - RGB images
   - `series` - Time series data
   - `boxes2d` - 2D bounding boxes

2. **Data Format**: Use Arrow arrays (Float32Array, Float64Array, UInt8Array)

3. **Metadata**: Configuration via HashMap<String, Parameter>

## Core Node Specifications

### 1. Quadrotor Simulator Node (`dora-quad-sim`)

**Purpose**: Complete physics simulation and state propagation

**Contains**: Full quadrotor dynamics implementation

**Inputs**:
- `tick`: Timer signal (1000Hz)
- `control_commands`: Motor thrust and torque from controller

**Outputs**:
- `quad_points3d`: Position for visualization
- `state`: Full state for control
- `imu_truth`: Ground truth IMU readings

**Implementation**:
```rust
// nodes/dora-quad-sim/src/main.rs
use dora_node_api::{DoraNode, Event, Parameter};
use nalgebra::{Matrix3, Vector3, UnitQuaternion};
use arrow::array::*;
use std::collections::HashMap;

pub struct Quadrotor {
    // Full quadrotor dynamics implementation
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

fn main() -> eyre::Result<()> {
    let (mut node, events) = DoraNode::init_from_env()?;
    
    let config_path = std::env::var("CONFIG_PATH").unwrap_or("config/quad.yaml".to_string());
    let config = load_config(&config_path)?;
    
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
            Event::Input { id, data, metadata: _ } => {
                match id.as_str() {
                    "tick" => {
                        // Update dynamics
                        if config.use_rk4_for_dynamics_update {
                            quad.update_dynamics_with_controls_rk4(thrust, &torque);
                        } else {
                            quad.update_dynamics_with_controls_euler(thrust, &torque);
                        }
                        
                        let time = quad.time_step * step_count as f32;
                        
                        // Output 1: Position as points3d for visualization
                        let position_array = Float32Array::from(vec![
                            quad.position.x, 
                            quad.position.y, 
                            quad.position.z
                        ]);
                        let mut metadata = HashMap::new();
                        metadata.insert("timestamp".to_string(), Parameter::Float(time as f64));
                        node.send_output_with_metadata(
                            "quad_points3d", 
                            position_array.into(),
                            metadata
                        )?;
                        
                        // Output 2: Full state for control
                        let state_array = Float64Array::from(vec![
                            quad.position.x as f64, quad.position.y as f64, quad.position.z as f64,
                            quad.velocity.x as f64, quad.velocity.y as f64, quad.velocity.z as f64,
                            quad.orientation.w as f64, quad.orientation.i as f64, 
                            quad.orientation.j as f64, quad.orientation.k as f64,
                            quad.angular_velocity.x as f64, quad.angular_velocity.y as f64, 
                            quad.angular_velocity.z as f64,
                        ]);
                        let mut state_metadata = HashMap::new();
                        state_metadata.insert("encoding".to_string(), Parameter::String("state".to_string()));
                        state_metadata.insert("timestamp".to_string(), Parameter::Float(time as f64));
                        node.send_output_with_metadata("state", state_array.into(), state_metadata)?;
                        
                        // Output 3: IMU ground truth
                        let (accel, gyro) = quad.read_imu();
                        let imu_array = Float64Array::from(vec![
                            accel.x as f64, accel.y as f64, accel.z as f64,
                            gyro.x as f64, gyro.y as f64, gyro.z as f64,
                        ]);
                        node.send_output("imu_truth", imu_array.into())?;
                        
                        step_count += 1;
                    }
                    "control_commands" => {
                        // Parse control commands
                        let array = data.as_any().downcast_ref::<Float64Array>().unwrap();
                        thrust = array.value(0) as f32;
                        torque = Vector3::new(
                            array.value(1) as f32,
                            array.value(2) as f32,
                            array.value(3) as f32,
                        );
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

**Contains**: Full PID controller logic

**Inputs**:
- `tick`: Timer signal
- `state`: Current quadrotor state
- `reference`: Desired position, velocity, and yaw from planner

**Outputs**:
- `control_commands`: Thrust and torque commands
- `control_thrust_series`: Thrust for visualization
- `control_torque_x_series`: Torque X for visualization
- `control_torque_y_series`: Torque Y for visualization
- `control_torque_z_series`: Torque Z for visualization

### 3. Planner Manager Node (`dora-quad-planner`)

**Purpose**: Complete trajectory planning implementation

**Contains**: All planner implementations

**Inputs**:
- `tick`: Timer signal
- `state`: Current quadrotor state
- `obstacles_points3d`: Dynamic obstacles from maze

**Outputs**:
- `reference`: Current desired position, velocity, and yaw
- `trajectory_points3d`: Full trajectory for visualization
- `desired_position_points3d`: Current target for visualization

**Implementation Pattern**:
```rust
// Output trajectory as points3d
let trajectory_points: Vec<f32> = planner.get_trajectory()
    .iter()
    .flat_map(|p| vec![p.x, p.y, p.z])
    .collect();

let mut metadata = HashMap::new();
metadata.insert("color".to_string(), Parameter::ListInt(vec![0, 255, 0])); // Green
node.send_output_with_metadata(
    "trajectory_points3d", 
    Float32Array::from(trajectory_points).into(),
    metadata
)?;
```

### 4. IMU Sensor Node (`dora-quad-imu`)

**Purpose**: Complete IMU simulation with noise models

**Contains**: Full IMU implementation with bias and noise

**Inputs**:
- `imu_truth`: Ground truth from simulator

**Outputs**:
- `imu_accel_x_series`: Accelerometer X for time series viz
- `imu_accel_y_series`: Accelerometer Y for time series viz
- `imu_accel_z_series`: Accelerometer Z for time series viz
- `imu_gyro_x_series`: Gyroscope X for time series viz
- `imu_gyro_y_series`: Gyroscope Y for time series viz
- `imu_gyro_z_series`: Gyroscope Z for time series viz

### 5. Depth Camera Node (`dora-quad-camera`)

**Purpose**: Complete depth rendering system

**Contains**: Full camera and ray casting implementation

**Inputs**:
- `tick`: Timer signal (decimated to 20Hz internally)
- `state`: Quadrotor position and orientation
- `obstacles_points3d`: Current obstacles from maze

**Outputs**:
- `camera_depth`: Raw depth buffer for visualization

**Implementation**:
```rust
// Output depth image in Dora format
let depth_array = Float32Array::from(camera.depth_buffer.clone());

let mut metadata = HashMap::new();
metadata.insert("width".to_string(), Parameter::Integer(camera.resolution.0 as i64));
metadata.insert("height".to_string(), Parameter::Integer(camera.resolution.1 as i64));
metadata.insert("focal".to_string(), Parameter::ListInt(vec![
    camera.horizontal_focal_length as i64,
    camera.vertical_focal_length as i64,
]));
metadata.insert("resolution".to_string(), Parameter::ListInt(vec![
    camera.resolution.0 as i64,
    camera.resolution.1 as i64,
]));
metadata.insert("pitch".to_string(), Parameter::Float(0.0));

node.send_output_with_metadata("camera_depth", depth_array.into(), metadata)?;
```

### 6. Environment Node (`dora-quad-maze`)

**Purpose**: Complete environment and obstacle management

**Contains**: Full maze implementation with dynamic obstacles

**Inputs**:
- `tick`: Timer signal for updating obstacle positions

**Outputs**:
- `obstacles_points3d`: Obstacle centers for visualization
- `maze_bounds_boxes3d`: Maze boundaries (if needed)

**Implementation**:
```rust
// Output obstacles as points3d
let obstacle_points: Vec<f32> = maze.obstacles
    .iter()
    .flat_map(|obs| vec![obs.position.x, obs.position.y, obs.position.z])
    .collect();

let radii: Vec<f32> = maze.obstacles
    .iter()
    .map(|obs| obs.radius)
    .collect();

let mut metadata = HashMap::new();
metadata.insert("radii".to_string(), Parameter::ListFloat(radii));
metadata.insert("color".to_string(), Parameter::ListInt(vec![255, 128, 128])); // Red

node.send_output_with_metadata(
    "obstacles_points3d", 
    Float32Array::from(obstacle_points).into(),
    metadata
)?;
```

## Dataflow Configuration

```yaml
# dataflow/quad_sim.yml
nodes:
  # Core timer
  - id: timer
    path: dora/timer/millis/1  # 1000Hz
    outputs:
      - tick

  # Physics simulation
  - id: quad_sim
    build: cargo build -p dora-quad-sim --release
    path: target/release/dora-quad-sim
    inputs:
      tick: timer/tick
      control_commands: controller/control_commands
    outputs:
      - quad_points3d      # For visualization
      - state              # For control
      - imu_truth          # For IMU sensor
    env:
      CONFIG_PATH: config/quad.yaml

  # IMU sensor with noise
  - id: imu
    build: cargo build -p dora-quad-imu --release
    path: target/release/dora-quad-imu
    inputs:
      imu_truth: quad_sim/imu_truth
    outputs:
      - imu_accel_x_series
      - imu_accel_y_series
      - imu_accel_z_series
      - imu_gyro_x_series
      - imu_gyro_y_series
      - imu_gyro_z_series
    env:
      CONFIG_PATH: config/quad.yaml

  # Dynamic environment
  - id: maze
    build: cargo build -p dora-quad-maze --release
    path: target/release/dora-quad-maze
    inputs:
      tick: timer/tick
    outputs:
      - obstacles_points3d
    env:
      CONFIG_PATH: config/quad.yaml

  # Depth camera sensor
  - id: camera
    build: cargo build -p dora-quad-camera --release
    path: target/release/dora-quad-camera
    inputs:
      tick: timer/tick
      state: quad_sim/state
      obstacles_points3d: maze/obstacles_points3d
    outputs:
      - camera_depth
    env:
      CONFIG_PATH: config/quad.yaml

  # Trajectory planning
  - id: planner
    build: cargo build -p dora-quad-planner --release
    path: target/release/dora-quad-planner
    inputs:
      tick: timer/tick
      state: quad_sim/state
      obstacles_points3d: maze/obstacles_points3d
    outputs:
      - reference
      - trajectory_points3d
      - desired_position_points3d
    env:
      CONFIG_PATH: config/quad.yaml

  # PID controller
  - id: controller
    build: cargo build -p dora-quad-control --release
    path: target/release/dora-quad-control
    inputs:
      tick: timer/tick
      state: quad_sim/state
      reference: planner/reference
    outputs:
      - control_commands
      - control_thrust_series
      - control_torque_x_series
      - control_torque_y_series
      - control_torque_z_series
    env:
      CONFIG_PATH: config/quad.yaml

  # Visualization using Dora's rerun node
  - id: rerun
    build: pip install dora-rerun
    path: dora-rerun
    inputs:
      # 3D Points
      quad_position: quad_sim/quad_points3d
      trajectory: planner/trajectory_points3d
      desired_position: planner/desired_position_points3d
      obstacles: maze/obstacles_points3d
      
      # Depth camera
      depth: camera/camera_depth
      
      # Time series
      accel_x: imu/imu_accel_x_series
      accel_y: imu/imu_accel_y_series
      accel_z: imu/imu_accel_z_series
      gyro_x: imu/imu_gyro_x_series
      gyro_y: imu/imu_gyro_y_series
      gyro_z: imu/imu_gyro_z_series
      thrust: controller/control_thrust_series
      torque_x: controller/control_torque_x_series
      torque_y: controller/control_torque_y_series
      torque_z: controller/control_torque_z_series
```

## Minimal Shared Library

The shared library (`src/lib.rs`) contains only:

### 1. Basic Types (`src/types.rs`)
```rust
// Only data structures for message passing
use nalgebra::{Vector3, UnitQuaternion};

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

pub struct ReferenceData {
    pub position: Vector3<f32>,
    pub velocity: Vector3<f32>,
    pub yaw: f32,
}
```

### 2. Config Loading (`src/config.rs`)
```rust
// Only YAML parsing, no logic
use serde::Deserialize;

#[derive(Deserialize)]
pub struct Config {
    pub simulation: SimulationConfig,
    pub quadrotor: QuadrotorConfig,
    pub pid_controller: PIDControllerConfig,
    pub imu: IMUConfig,
    pub maze: MazeConfig,
    pub camera: CameraConfig,
    // ... other config structs
}

impl Config {
    pub fn from_yaml(path: &str) -> Result<Self, Box<dyn std::error::Error>> {
        let file = std::fs::File::open(path)?;
        Ok(serde_yaml::from_reader(file)?)
    }
}
```

## Key Implementation Notes

1. **Arrow Arrays Only**: All inter-node communication uses Arrow arrays
2. **Metadata-Driven**: Configuration parameters go in metadata, not custom messages
3. **ID-Based Visualization**: Output IDs must contain visualization keywords
4. **No Direct Rerun Calls**: Let Dora's rerun node handle all visualization
5. **Flattened Data**: Points and vectors are flattened arrays, not structured
6. **Time Series Convention**: Each scalar value gets its own output with `_series` suffix

## Benefits of This Approach

1. **Leverages Dora Ecosystem**: Uses existing rerun node without modification
2. **Standard Patterns**: Follows Dora conventions for better integration
3. **Flexible Visualization**: Easy to add/remove visualizations by changing dataflow
4. **Performance**: Zero-copy Arrow arrays throughout
5. **Modularity**: Each node remains self-contained with clear interfaces

This architecture maintains all core quadrotor features while fully embracing Dora patterns and the existing rerun visualization capabilities.