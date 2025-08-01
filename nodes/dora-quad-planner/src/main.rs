use arrow::array::{Float32Array, Float64Array};
use dora_node_api::{dora_core::config::DataId, DoraNode, Event};
use nalgebra::{UnitQuaternion, Vector3};
use serde::Deserialize;
use std::collections::BTreeMap;

mod planning;
use planning::{
    CirclePlanner, HoverPlanner, LandingPlanner, LissajousPlanner, MinimumJerkLinePlanner,
    MinimumSnapWaypointPlanner, Obstacle, ObstacleAvoidancePlanner, PlannerManager,
    PlannerStepConfig, PlannerType, QPpolyTrajPlanner,
};

#[derive(Debug, Deserialize)]
struct PlannerScheduleConfig {
    step: usize,
    planner_type: String,
    params: Option<serde_yaml::Value>,
}

#[derive(Debug, Deserialize)]
struct Config {
    planner_schedule: Vec<PlannerScheduleConfig>,
}

fn load_config(path: &str) -> eyre::Result<Config> {
    let file = std::fs::File::open(path)?;
    let config: Config = serde_yaml::from_reader(file)?;
    Ok(config)
}

fn parse_state_array(
    array: &Float64Array,
) -> Option<(
    Vector3<f32>,
    Vector3<f32>,
    Vector3<f32>,
    UnitQuaternion<f32>,
    Vector3<f32>,
)> {
    if array.len() >= 16 {
        let position = Vector3::new(
            array.value(0) as f32,
            array.value(1) as f32,
            array.value(2) as f32,
        );
        let velocity = Vector3::new(
            array.value(3) as f32,
            array.value(4) as f32,
            array.value(5) as f32,
        );
        let acceleration = Vector3::new(
            array.value(6) as f32,
            array.value(7) as f32,
            array.value(8) as f32,
        );
        let orientation = UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(
            array.value(9) as f32,
            array.value(10) as f32,
            array.value(11) as f32,
            array.value(12) as f32,
        ));
        let angular_velocity = Vector3::new(
            array.value(13) as f32,
            array.value(14) as f32,
            array.value(15) as f32,
        );
        Some((
            position,
            velocity,
            acceleration,
            orientation,
            angular_velocity,
        ))
    } else {
        None
    }
}

fn parse_obstacles_array(array: &Float64Array) -> Vec<Obstacle> {
    let mut obstacles = Vec::new();
    let obstacle_size = 7; // position (3) + velocity (3) + radius (1)

    for i in (0..array.len()).step_by(obstacle_size) {
        if i + obstacle_size <= array.len() {
            let obstacle = Obstacle {
                position: Vector3::new(
                    array.value(i) as f32,
                    array.value(i + 1) as f32,
                    array.value(i + 2) as f32,
                ),
                velocity: Vector3::new(
                    array.value(i + 3) as f32,
                    array.value(i + 4) as f32,
                    array.value(i + 5) as f32,
                ),
                radius: array.value(i + 6) as f32,
            };
            obstacles.push(obstacle);
        }
    }
    obstacles
}

// Helper to create planners from config in the Dora node context
fn create_planner_from_config(
    config: &PlannerStepConfig,
    current_position: Vector3<f32>,
    current_yaw: f32,
    time: f32,
    obstacles: &[Obstacle],
) -> Option<PlannerType> {
    let params = &config.params;

    // Helper to get f32 from params
    let get_f32 = |key: &str, default: f32| -> f32 {
        params
            .get(key)
            .and_then(|v| v.as_f64())
            .map(|v| v as f32)
            .unwrap_or(default)
    };

    // Helper to get Vector3 from params
    let get_vec3 = |key: &str, default: Vector3<f32>| -> Vector3<f32> {
        params
            .get(key)
            .and_then(|v| v.as_sequence())
            .and_then(|seq| {
                if seq.len() >= 3 {
                    Some(Vector3::new(
                        seq[0].as_f64()? as f32,
                        seq[1].as_f64()? as f32,
                        seq[2].as_f64()? as f32,
                    ))
                } else {
                    None
                }
            })
            .unwrap_or(default)
    };

    // Helper to get Vec<Vector3> from params
    let get_vec3_list = |key: &str| -> Vec<Vector3<f32>> {
        params
            .get(key)
            .and_then(|v| v.as_sequence())
            .and_then(|seq| {
                seq.iter()
                    .map(|item| {
                        item.as_sequence().and_then(|coords| {
                            if coords.len() >= 3 {
                                Some(Vector3::new(
                                    coords[0].as_f64()? as f32,
                                    coords[1].as_f64()? as f32,
                                    coords[2].as_f64()? as f32,
                                ))
                            } else {
                                None
                            }
                        })
                    })
                    .collect::<Option<Vec<_>>>()
            })
            .unwrap_or_default()
    };

    // Helper to get Vec<Vec<f32>> from params (for waypoints with yaw)
    let get_vec4_list = |key: &str| -> Vec<Vec<f32>> {
        params
            .get(key)
            .and_then(|v| v.as_sequence())
            .and_then(|seq| {
                seq.iter()
                    .map(|item| {
                        item.as_sequence().and_then(|coords| {
                            if coords.len() >= 4 {
                                Some(vec![
                                    coords[0].as_f64()? as f32,
                                    coords[1].as_f64()? as f32,
                                    coords[2].as_f64()? as f32,
                                    coords[3].as_f64()? as f32,
                                ])
                            } else {
                                None
                            }
                        })
                    })
                    .collect::<Option<Vec<_>>>()
            })
            .unwrap_or_default()
    };

    // Helper to get Vec<f32> from params
    let get_f32_vec = |key: &str| -> Vec<f32> {
        params
            .get(key)
            .and_then(|v| v.as_sequence())
            .and_then(|seq| {
                seq.iter()
                    .map(|item| item.as_f64().map(|v| v as f32))
                    .collect::<Option<Vec<_>>>()
            })
            .unwrap_or_default()
    };

    match config.planner_type.as_str() {
        "Hover" => Some(PlannerType::Hover(HoverPlanner {
            target_position: get_vec3("position", current_position),
            target_yaw: get_f32("yaw", current_yaw),
        })),
        "MinimumJerkLine" => Some(PlannerType::MinimumJerkLine(MinimumJerkLinePlanner {
            start_position: current_position,
            end_position: get_vec3("end_position", current_position),
            start_yaw: current_yaw,
            end_yaw: get_f32("end_yaw", current_yaw),
            start_time: time,
            duration: get_f32("duration", 5.0),
        })),
        "Circle" => Some(PlannerType::Circle(CirclePlanner {
            center: get_vec3("center", current_position),
            radius: get_f32("radius", 1.0),
            angular_velocity: get_f32("angular_velocity", 1.0),
            start_position: current_position,
            start_time: time,
            duration: get_f32("duration", 10.0),
            start_yaw: current_yaw,
            end_yaw: current_yaw,
            ramp_time: get_f32("ramp_time", 2.0),
        })),
        "Lissajous" => Some(PlannerType::Lissajous(LissajousPlanner {
            start_position: current_position,
            center: get_vec3("center", current_position),
            amplitude: get_vec3("amplitude", Vector3::new(1.0, 1.0, 0.5)),
            frequency: get_vec3("frequency", Vector3::new(1.0, 2.0, 0.5)),
            phase: get_vec3("phase", Vector3::zeros()),
            start_time: time,
            duration: get_f32("duration", 10.0),
            start_yaw: current_yaw,
            end_yaw: get_f32("end_yaw", current_yaw),
            ramp_time: get_f32("ramp_time", 2.0),
        })),
        "Landing" => Some(PlannerType::Landing(LandingPlanner {
            start_position: current_position,
            start_time: time,
            duration: get_f32("duration", 5.0),
            start_yaw: current_yaw,
        })),
        "ObstacleAvoidance" => Some(PlannerType::ObstacleAvoidance(ObstacleAvoidancePlanner {
            target_position: get_vec3("target_position", current_position),
            start_time: time,
            duration: get_f32("duration", 10.0),
            start_yaw: current_yaw,
            end_yaw: get_f32("end_yaw", current_yaw),
            obstacles: obstacles.to_vec(),
            k_att: get_f32("k_att", 0.03),
            k_rep: get_f32("k_rep", 0.01),
            k_vortex: get_f32("k_vortex", 0.005),
            d0: get_f32("d0", 0.5),
            d_target: get_f32("d_target", 0.5),
            max_speed: get_f32("max_speed", 1.0),
        })),
        "MinimumSnapWaypoint" => {
            let waypoints = get_vec3_list("waypoints");
            let yaws = get_f32_vec("yaws");
            let segment_times = get_f32_vec("segment_times");

            if waypoints.len() < 2 {
                eprintln!("MinimumSnapWaypoint requires at least 2 waypoints");
                return None;
            }

            match MinimumSnapWaypointPlanner::new(waypoints, yaws, segment_times, time) {
                Ok(planner) => Some(PlannerType::MinimumSnapWaypoint(planner)),
                Err(e) => {
                    eprintln!("Failed to create MinimumSnapWaypoint planner: {}", e);
                    None
                }
            }
        }
        "QPpolyTraj" => {
            let waypoints = get_vec4_list("waypoints");
            let segment_times = get_f32_vec("segment_times");
            let polyorder = get_f32("polynomial_order", 9.0) as usize;
            let min_deriv = get_f32("minimize_derivative", 3.0) as usize;
            let smooth_upto = get_f32("smooth_upto", 4.0) as usize;
            let max_velocity = get_f32("max_velocity", 4.0);
            let max_acceleration = get_f32("max_acceleration", 2.0);
            let dt = get_f32("dt", 0.1);

            if waypoints.len() < 2 {
                eprintln!("QPpolyTraj requires at least 2 waypoints");
                return None;
            }

            match QPpolyTrajPlanner::new(
                waypoints,
                segment_times,
                polyorder,
                min_deriv,
                smooth_upto,
                max_velocity,
                max_acceleration,
                time,
                dt,
            ) {
                Ok(planner) => Some(PlannerType::QPpolyTraj(planner)),
                Err(e) => {
                    eprintln!("Failed to create QPpolyTraj planner: {}", e);
                    None
                }
            }
        }
        _ => {
            eprintln!("Unknown planner type: {}", config.planner_type);
            None
        }
    }
}

fn main() -> eyre::Result<()> {
    let (mut node, mut events) = DoraNode::init_from_env()?;

    let config_path =
        std::env::var("CONFIG_PATH").unwrap_or_else(|_| "config/quad.yaml".to_string());
    let config = load_config(&config_path)?;

    // Convert config to planner step configs
    let planner_config: Vec<PlannerStepConfig> = config
        .planner_schedule
        .iter()
        .map(|step| PlannerStepConfig {
            step: step.step,
            planner_type: step.planner_type.clone(),
            params: step.params.clone().unwrap_or(serde_yaml::Value::Null),
        })
        .collect();

    // Initialize planner manager with default position
    let mut planner_manager = PlannerManager::new(Vector3::zeros(), 0.0);

    // State tracking
    let mut current_position = Vector3::zeros();
    let mut current_velocity = Vector3::zeros();
    let mut current_orientation = UnitQuaternion::identity();
    let mut obstacles: Vec<Obstacle> = Vec::new();
    let mut step_count = 0u64;
    let start_time = std::time::Instant::now();
    let mut trajectory_points: Vec<Vector3<f32>> = Vec::new();
    let mut last_logged_point = Vector3::zeros();
    let min_distance_threshold = 0.05; // Only log points that are at least 5cm apart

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
                        let time = start_time.elapsed().as_secs_f32();

                        // Update planner based on schedule
                        for planner_step in &planner_config {
                            // Convert step_count to milliseconds (assuming 200Hz = 5ms per step)
                            let current_step_ms = step_count as usize * 5;
                            if planner_step.step == current_step_ms {
                                let current_yaw = current_orientation.euler_angles().2;
                                if let Some(planner) = create_planner_from_config(
                                    planner_step,
                                    current_position,
                                    current_yaw,
                                    time,
                                    &obstacles,
                                ) {
                                    planner_manager.current_planner = planner;
                                    // Don't clear trajectory - keep full history like original
                                    eprintln!("Switched to planner: {}", planner_step.planner_type);
                                }
                            }
                        }

                        // Get desired trajectory from planner
                        let current_yaw = current_orientation.euler_angles().2;
                        let (desired_position, desired_velocity, desired_yaw) = planner_manager
                            .update(
                                current_position,
                                current_velocity,
                                time,
                                &obstacles,
                                current_yaw,
                            )?;

                        // Update trajectory history for visualization (matching original)
                        // Only add point if it's far enough from the last logged point
                        if trajectory_points.is_empty()
                            || (desired_position - last_logged_point).norm()
                                > min_distance_threshold
                        {
                            trajectory_points.push(desired_position);
                            last_logged_point = desired_position;
                        }

                        // Output 1: Reference for controller
                        let reference = vec![
                            desired_position.x,
                            desired_position.y,
                            desired_position.z,
                            desired_velocity.x,
                            desired_velocity.y,
                            desired_velocity.z,
                            desired_yaw,
                        ];
                        let reference_array = Float32Array::from(reference);
                        node.send_output(
                            DataId::from("reference".to_owned()),
                            BTreeMap::new(),
                            reference_array,
                        )?;

                        // Output 2: Full trajectory for visualization
                        let mut trajectory_flat = Vec::new();
                        for point in &trajectory_points {
                            trajectory_flat.push(point.x);
                            trajectory_flat.push(point.y);
                            trajectory_flat.push(point.z);
                        }
                        if !trajectory_flat.is_empty() {
                            let trajectory_array = Float32Array::from(trajectory_flat);
                            let mut traj_metadata = BTreeMap::new();
                            traj_metadata.insert(
                                "primitive".to_string(),
                                dora_node_api::Parameter::String("lines3d".to_string()),
                            );
                            traj_metadata.insert(
                                "color".to_string(),
                                dora_node_api::Parameter::ListInt(vec![0, 255, 0]),
                            );
                            traj_metadata.insert(
                                "radius".to_string(),
                                dora_node_api::Parameter::Float(0.02),
                            );
                            node.send_output(
                                DataId::from("world/quad/trajectory".to_owned()),
                                traj_metadata,
                                trajectory_array,
                            )?;
                        }

                        // Output 3: Current desired position for visualization
                        let desired_pos = Float32Array::from(vec![
                            desired_position.x,
                            desired_position.y,
                            desired_position.z,
                        ]);
                        let mut desired_metadata = BTreeMap::new();
                        desired_metadata.insert(
                            "primitive".to_string(),
                            dora_node_api::Parameter::String("points3d".to_string()),
                        );
                        desired_metadata.insert(
                            "color".to_string(),
                            dora_node_api::Parameter::ListInt(vec![255, 255, 255]),
                        );
                        desired_metadata.insert(
                            "radii".to_string(),
                            dora_node_api::Parameter::ListFloat(vec![0.1]),
                        );
                        node.send_output(
                            DataId::from("world/quad/desired_position".to_owned()),
                            desired_metadata,
                            desired_pos,
                        )?;

                        // Output telemetry series for desired position and velocity
                        let desired_telemetry = [
                            (
                                "world/quad/telemetry/desired_position/x",
                                desired_position.x,
                            ),
                            (
                                "world/quad/telemetry/desired_position/y",
                                desired_position.y,
                            ),
                            (
                                "world/quad/telemetry/desired_position/z",
                                desired_position.z,
                            ),
                            (
                                "world/quad/telemetry/desired_velocity/x",
                                desired_velocity.x,
                            ),
                            (
                                "world/quad/telemetry/desired_velocity/y",
                                desired_velocity.y,
                            ),
                            (
                                "world/quad/telemetry/desired_velocity/z",
                                desired_velocity.z,
                            ),
                        ];

                        for (path, value) in desired_telemetry {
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

                        step_count += 1;
                    }
                    "state" => {
                        // Update current state from simulator
                        if let Some(array) = data.as_any().downcast_ref::<Float64Array>() {
                            if let Some((pos, vel, _accel, orient, _ang_vel)) =
                                parse_state_array(array)
                            {
                                current_position = pos;
                                current_velocity = vel;
                                current_orientation = orient;
                            }
                        }
                    }
                    "obstacles" => {
                        // Update obstacles from maze
                        if let Some(array) = data.as_any().downcast_ref::<Float64Array>() {
                            obstacles = parse_obstacles_array(array);
                        }
                    }
                    "planner_command" => {
                        // Handle dynamic planner switching commands
                        use arrow::array::Array;
                        if let Some(array) =
                            data.as_any().downcast_ref::<arrow::array::StringArray>()
                        {
                            if array.len() > 0 {
                                let planner_type = array.value(0);
                                // For now, only support simple planner switching
                                match planner_type {
                                    "Hover" => {
                                        planner_manager.current_planner =
                                            PlannerType::Hover(HoverPlanner {
                                                target_position: current_position,
                                                target_yaw: 0.0,
                                            });
                                        // Don't clear trajectory - keep full history
                                        eprintln!("Dynamically switched to Hover planner");
                                    }
                                    _ => {
                                        eprintln!(
                                            "Unsupported dynamic planner type: {}",
                                            planner_type
                                        );
                                    }
                                }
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
