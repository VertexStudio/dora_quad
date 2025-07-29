use arrow::array::{Float32Array, Float64Array};
use dora_node_api::{dora_core::config::DataId, DoraNode, Event};
use nalgebra::{Matrix3, UnitQuaternion, Vector3};
use serde::Deserialize;
use std::collections::BTreeMap;
use std::time::Instant;

#[derive(Debug, Deserialize)]
struct SimulationConfig {
    simulation_frequency: f32,
}

#[derive(Debug, Deserialize)]
struct QuadrotorConfig {
    mass: f32,
    gravity: f32,
    drag_coefficient: f32,
    inertia_matrix: [f32; 9],
}

#[derive(Debug, Deserialize)]
struct Config {
    simulation: SimulationConfig,
    quadrotor: QuadrotorConfig,
    use_rk4_for_dynamics_update: bool,
}

pub struct Quadrotor {
    pub time_step: f32,
    pub mass: f32,
    pub gravity: f32,
    pub drag_coefficient: f32,
    pub inertia_matrix: Matrix3<f32>,
    pub inertia_matrix_inv: Matrix3<f32>,
    pub position: Vector3<f32>,
    pub velocity: Vector3<f32>,
    pub acceleration: Vector3<f32>,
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
    ) -> eyre::Result<Self> {
        let inertia_matrix = Matrix3::from_row_slice(&inertia_matrix);
        let inertia_matrix_inv = inertia_matrix
            .try_inverse()
            .ok_or_else(|| eyre::eyre!("Failed to invert inertia matrix"))?;

        Ok(Self {
            time_step,
            mass,
            gravity,
            drag_coefficient,
            inertia_matrix,
            inertia_matrix_inv,
            position: Vector3::zeros(),
            velocity: Vector3::zeros(),
            acceleration: Vector3::zeros(),
            orientation: UnitQuaternion::identity(),
            angular_velocity: Vector3::zeros(),
        })
    }

    pub fn update_dynamics_with_controls_euler(
        &mut self,
        control_thrust: f32,
        control_torque: &Vector3<f32>,
    ) {
        let gravity_force = Vector3::new(0.0, 0.0, -self.mass * self.gravity);
        let drag_force = -self.drag_coefficient * self.velocity.norm() * self.velocity;
        let thrust_world = self.orientation * Vector3::new(0.0, 0.0, control_thrust);
        self.acceleration = (thrust_world + gravity_force + drag_force) / self.mass;
        self.velocity += self.acceleration * self.time_step;
        self.position += self.velocity * self.time_step;

        let inertia_angular_velocity = self.inertia_matrix * self.angular_velocity;
        let gyroscopic_torque = self.angular_velocity.cross(&inertia_angular_velocity);
        let angular_acceleration = self.inertia_matrix_inv * (control_torque - gyroscopic_torque);
        self.angular_velocity += angular_acceleration * self.time_step;
        self.orientation *=
            UnitQuaternion::from_scaled_axis(self.angular_velocity * self.time_step);
    }

    pub fn update_dynamics_with_controls_rk4(
        &mut self,
        control_thrust: f32,
        control_torque: &Vector3<f32>,
    ) {
        // Simplified RK4 implementation - in production, port the full implementation
        // For now, falling back to Euler
        self.update_dynamics_with_controls_euler(control_thrust, control_torque);
    }

    pub fn read_imu(&self) -> (Vector3<f32>, Vector3<f32>) {
        // Return true acceleration and angular velocity in body frame
        let accel_body = self.orientation.inverse() * self.acceleration;
        (accel_body, self.angular_velocity)
    }
}

fn load_config(path: &str) -> eyre::Result<Config> {
    let file = std::fs::File::open(path)?;
    let config: Config = serde_yaml::from_reader(file)?;
    Ok(config)
}

fn main() -> eyre::Result<()> {
    let (mut node, mut events) = DoraNode::init_from_env()?;

    let config_path =
        std::env::var("CONFIG_PATH").unwrap_or_else(|_| "config/quad.yaml".to_string());
    let config = load_config(&config_path)?;

    let mut quad = Quadrotor::new(
        1.0 / config.simulation.simulation_frequency,
        config.quadrotor.mass,
        config.quadrotor.gravity,
        config.quadrotor.drag_coefficient,
        config.quadrotor.inertia_matrix,
    )?;

    let mut _step_count = 0u64;
    let mut thrust = 0.0;
    let mut torque = Vector3::zeros();
    let start_time = Instant::now();

    loop {
        let event = match events.recv() {
            Some(event) => event,
            None => break,
        };
        match event {
            Event::Input {
                id,
                data,
                metadata: _,
            } => {
                match id.as_str() {
                    "tick" => {
                        // Update dynamics
                        if config.use_rk4_for_dynamics_update {
                            quad.update_dynamics_with_controls_rk4(thrust, &torque);
                        } else {
                            quad.update_dynamics_with_controls_euler(thrust, &torque);
                        }

                        let elapsed = start_time.elapsed().as_secs_f32();

                        // Output 1: Position as points3d for visualization
                        let position_array = Float32Array::from(vec![
                            quad.position.x,
                            quad.position.y,
                            quad.position.z,
                        ]);
                        let mut metadata = BTreeMap::new();
                        metadata.insert(
                            "primitive".to_string(),
                            dora_node_api::Parameter::String("points3d".to_string()),
                        );
                        metadata.insert(
                            "timestamp".to_string(),
                            dora_node_api::Parameter::Float(elapsed as f64),
                        );
                        metadata.insert(
                            "color".to_string(),
                            dora_node_api::Parameter::ListInt(vec![0, 0, 255]),
                        );
                        metadata.insert(
                            "radii".to_string(),
                            dora_node_api::Parameter::ListFloat(vec![0.05]),
                        );
                        node.send_output(
                            DataId::from("world/quad/base_link".to_owned()),
                            metadata,
                            position_array,
                        )?;

                        // Output 2: Full state for control
                        let state_array = Float64Array::from(vec![
                            quad.position.x as f64,
                            quad.position.y as f64,
                            quad.position.z as f64,
                            quad.velocity.x as f64,
                            quad.velocity.y as f64,
                            quad.velocity.z as f64,
                            quad.acceleration.x as f64,
                            quad.acceleration.y as f64,
                            quad.acceleration.z as f64,
                            quad.orientation.w as f64,
                            quad.orientation.i as f64,
                            quad.orientation.j as f64,
                            quad.orientation.k as f64,
                            quad.angular_velocity.x as f64,
                            quad.angular_velocity.y as f64,
                            quad.angular_velocity.z as f64,
                        ]);
                        let mut state_metadata = BTreeMap::new();
                        state_metadata.insert(
                            "encoding".to_string(),
                            dora_node_api::Parameter::String("state".to_string()),
                        );
                        state_metadata.insert(
                            "timestamp".to_string(),
                            dora_node_api::Parameter::Float(elapsed as f64),
                        );
                        node.send_output(
                            DataId::from("state".to_owned()),
                            state_metadata,
                            state_array,
                        )?;

                        // Output 3: IMU ground truth
                        let (accel, gyro) = quad.read_imu();
                        let imu_array = Float64Array::from(vec![
                            accel.x as f64,
                            accel.y as f64,
                            accel.z as f64,
                            gyro.x as f64,
                            gyro.y as f64,
                            gyro.z as f64,
                        ]);
                        node.send_output(
                            DataId::from("imu_truth".to_owned()),
                            BTreeMap::new(),
                            imu_array,
                        )?;

                        // Output telemetry series
                        let (roll, pitch, yaw) = quad.orientation.euler_angles();
                        let telemetry_data = [
                            ("world/quad/telemetry/position/x", quad.position.x),
                            ("world/quad/telemetry/position/y", quad.position.y),
                            ("world/quad/telemetry/position/z", quad.position.z),
                            ("world/quad/telemetry/velocity/x", quad.velocity.x),
                            ("world/quad/telemetry/velocity/y", quad.velocity.y),
                            ("world/quad/telemetry/velocity/z", quad.velocity.z),
                            ("world/quad/telemetry/orientation/x", roll),
                            ("world/quad/telemetry/orientation/y", pitch),
                            ("world/quad/telemetry/orientation/z", yaw),
                            ("world/quad/telemetry/accel/x", accel.x),
                            ("world/quad/telemetry/accel/y", accel.y),
                            ("world/quad/telemetry/accel/z", accel.z),
                            ("world/quad/telemetry/gyro/x", gyro.x),
                            ("world/quad/telemetry/gyro/y", gyro.y),
                            ("world/quad/telemetry/gyro/z", gyro.z),
                        ];

                        for (path, value) in telemetry_data {
                            let mut series_metadata = BTreeMap::new();
                            series_metadata.insert(
                                "primitive".to_string(),
                                dora_node_api::Parameter::String("series".to_string()),
                            );
                            let series_array = Float32Array::from(vec![value]);
                            node.send_output(
                                DataId::from(path.to_owned()),
                                series_metadata,
                                series_array,
                            )?;
                        }

                        _step_count += 1;
                    }
                    "control_commands" => {
                        // Parse control commands
                        if let Some(array) = data.as_any().downcast_ref::<Float64Array>() {
                            if array.len() >= 4 {
                                thrust = array.value(0) as f32;
                                torque = Vector3::new(
                                    array.value(1) as f32,
                                    array.value(2) as f32,
                                    array.value(3) as f32,
                                );
                            }
                        }
                    }
                    _ => {}
                }
            }
            _ => {}
        }
    }

    Ok(())
}
