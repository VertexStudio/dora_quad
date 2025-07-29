use arrow::array::{Float32Array, Float64Array};
use dora_node_api::{dora_core::config::DataId, DoraNode, Event};
use nalgebra::{Matrix3, Rotation3, UnitQuaternion, Vector3};
use serde::Deserialize;
use std::collections::BTreeMap;

#[derive(Debug, Deserialize)]
struct PIDGains {
    kp: [f32; 3],
    ki: [f32; 3],
    kd: [f32; 3],
}

#[derive(Debug, Deserialize)]
struct PIDControllerConfig {
    pos_gains: PIDGains,
    att_gains: PIDGains,
    max_integral_pos: Option<[f32; 3]>,
    max_integral_att: Option<[f32; 3]>,
}

#[derive(Debug, Deserialize)]
struct QuadrotorConfig {
    mass: f32,
    gravity: f32,
}

#[derive(Debug, Deserialize)]
struct Config {
    pid_controller: PIDControllerConfig,
    quadrotor: QuadrotorConfig,
}

struct PIDController {
    kpid_pos: [Vector3<f32>; 3],
    kpid_att: [Vector3<f32>; 3],
    integral_pos_error: Vector3<f32>,
    integral_att_error: Vector3<f32>,
    max_integral_pos: Vector3<f32>,
    max_integral_att: Vector3<f32>,
    mass: f32,
    gravity: f32,
}

impl PIDController {
    fn new(config: &Config) -> Self {
        let kpid_pos = [
            Vector3::from(config.pid_controller.pos_gains.kp),
            Vector3::from(config.pid_controller.pos_gains.kd),
            Vector3::from(config.pid_controller.pos_gains.ki),
        ];
        let kpid_att = [
            Vector3::from(config.pid_controller.att_gains.kp),
            Vector3::from(config.pid_controller.att_gains.kd),
            Vector3::from(config.pid_controller.att_gains.ki),
        ];

        Self {
            kpid_pos,
            kpid_att,
            integral_pos_error: Vector3::zeros(),
            integral_att_error: Vector3::zeros(),
            max_integral_pos: Vector3::from(
                config
                    .pid_controller
                    .max_integral_pos
                    .unwrap_or([1.0, 1.0, 1.0]),
            ),
            max_integral_att: Vector3::from(
                config
                    .pid_controller
                    .max_integral_att
                    .unwrap_or([1.0, 1.0, 1.0]),
            ),
            mass: config.quadrotor.mass,
            gravity: config.quadrotor.gravity,
        }
    }

    fn compute_attitude_control(
        &mut self,
        desired_orientation: &UnitQuaternion<f32>,
        current_orientation: &UnitQuaternion<f32>,
        current_angular_velocity: &Vector3<f32>,
        dt: f32,
    ) -> Vector3<f32> {
        let error_orientation = current_orientation.inverse() * desired_orientation;
        let (roll_error, pitch_error, yaw_error) = error_orientation.euler_angles();
        let error_angles = Vector3::new(roll_error, pitch_error, yaw_error);

        self.integral_att_error += error_angles * dt;
        self.integral_att_error = self
            .integral_att_error
            .zip_map(&self.max_integral_att, |int, max| int.clamp(-max, max));

        let error_angular_velocity = -current_angular_velocity;

        self.kpid_att[0].component_mul(&error_angles)
            + self.kpid_att[1].component_mul(&error_angular_velocity)
            + self.kpid_att[2].component_mul(&self.integral_att_error)
    }

    fn compute_position_control(
        &mut self,
        desired_position: &Vector3<f32>,
        desired_velocity: &Vector3<f32>,
        desired_yaw: f32,
        current_position: &Vector3<f32>,
        current_velocity: &Vector3<f32>,
        dt: f32,
    ) -> (f32, UnitQuaternion<f32>) {
        let error_position = desired_position - current_position;
        let error_velocity = desired_velocity - current_velocity;

        self.integral_pos_error += error_position * dt;
        self.integral_pos_error = self
            .integral_pos_error
            .zip_map(&self.max_integral_pos, |int, max| int.clamp(-max, max));

        let acceleration = self.kpid_pos[0].component_mul(&error_position)
            + self.kpid_pos[1].component_mul(&error_velocity)
            + self.kpid_pos[2].component_mul(&self.integral_pos_error);

        let gravity_compensation = Vector3::new(0.0, 0.0, self.gravity);
        let total_acceleration = acceleration + gravity_compensation;
        let total_acc_norm = total_acceleration.norm();
        let thrust = self.mass * total_acc_norm;

        let desired_orientation = if total_acc_norm > 1e-6 {
            let z_body = total_acceleration / total_acc_norm;
            let yaw_rotation = UnitQuaternion::from_euler_angles(0.0, 0.0, desired_yaw);
            let x_body_horizontal = yaw_rotation * Vector3::new(1.0, 0.0, 0.0);
            let y_body = z_body.cross(&x_body_horizontal).normalize();
            let x_body = y_body.cross(&z_body);
            UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(
                Matrix3::from_columns(&[x_body, y_body, z_body]),
            ))
        } else {
            UnitQuaternion::from_euler_angles(0.0, 0.0, desired_yaw)
        };

        (thrust, desired_orientation)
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

    let mut controller = PIDController::new(&config);
    let dt = 0.01; // Control frequency

    let mut current_state: Option<Vec<f64>> = None;
    let mut reference: Option<Vec<f32>> = None;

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
                        if let (Some(state), Some(ref_data)) = (&current_state, &reference) {
                            // Parse state (skip acceleration at indices 6,7,8)
                            let position =
                                Vector3::new(state[0] as f32, state[1] as f32, state[2] as f32);
                            let velocity =
                                Vector3::new(state[3] as f32, state[4] as f32, state[5] as f32);
                            let orientation =
                                UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(
                                    state[9] as f32,
                                    state[10] as f32,
                                    state[11] as f32,
                                    state[12] as f32,
                                ));
                            let angular_velocity =
                                Vector3::new(state[13] as f32, state[14] as f32, state[15] as f32);

                            // Parse reference
                            let desired_position =
                                Vector3::new(ref_data[0], ref_data[1], ref_data[2]);
                            let desired_velocity =
                                Vector3::new(ref_data[3], ref_data[4], ref_data[5]);
                            let desired_yaw = ref_data[6];

                            // Compute position control
                            let (thrust, desired_orientation) = controller
                                .compute_position_control(
                                    &desired_position,
                                    &desired_velocity,
                                    desired_yaw,
                                    &position,
                                    &velocity,
                                    dt,
                                );

                            // Compute attitude control
                            let torque = controller.compute_attitude_control(
                                &desired_orientation,
                                &orientation,
                                &angular_velocity,
                                dt,
                            );

                            // Output control commands
                            let commands = Float64Array::from(vec![
                                thrust as f64,
                                torque.x as f64,
                                torque.y as f64,
                                torque.z as f64,
                            ]);
                            node.send_output(
                                DataId::from("control_commands".to_owned()),
                                BTreeMap::new(),
                                commands,
                            )?;

                            // Output individual components for visualization
                            let thrust_array = Float32Array::from(vec![thrust]);
                            let mut thrust_metadata = BTreeMap::new();
                            thrust_metadata.insert(
                                "primitive".to_string(),
                                dora_node_api::Parameter::String("series".to_string()),
                            );
                            node.send_output(
                                DataId::from("world/quad/telemetry/control/thrust".to_owned()),
                                thrust_metadata,
                                thrust_array,
                            )?;

                            let torque_x = Float32Array::from(vec![torque.x]);
                            let mut torque_x_metadata = BTreeMap::new();
                            torque_x_metadata.insert(
                                "primitive".to_string(),
                                dora_node_api::Parameter::String("series".to_string()),
                            );
                            node.send_output(
                                DataId::from("world/quad/telemetry/control/torque/x".to_owned()),
                                torque_x_metadata,
                                torque_x,
                            )?;

                            let torque_y = Float32Array::from(vec![torque.y]);
                            let mut torque_y_metadata = BTreeMap::new();
                            torque_y_metadata.insert(
                                "primitive".to_string(),
                                dora_node_api::Parameter::String("series".to_string()),
                            );
                            node.send_output(
                                DataId::from("world/quad/telemetry/control/torque/y".to_owned()),
                                torque_y_metadata,
                                torque_y,
                            )?;

                            let torque_z = Float32Array::from(vec![torque.z]);
                            let mut torque_z_metadata = BTreeMap::new();
                            torque_z_metadata.insert(
                                "primitive".to_string(),
                                dora_node_api::Parameter::String("series".to_string()),
                            );
                            node.send_output(
                                DataId::from("world/quad/telemetry/control/torque/z".to_owned()),
                                torque_z_metadata,
                                torque_z,
                            )?;
                        }
                    }
                    "state" => {
                        if let Some(array) = data.as_any().downcast_ref::<Float64Array>() {
                            if array.len() >= 16 {
                                current_state = Some(array.values().to_vec());
                            }
                        }
                    }
                    "reference" => {
                        if let Some(array) = data.as_any().downcast_ref::<Float32Array>() {
                            if array.len() >= 7 {
                                reference = Some(array.values().to_vec());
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
