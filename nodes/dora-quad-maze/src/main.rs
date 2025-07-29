use arrow::array::{Float32Array, Float64Array};
use dora_node_api::{dora_core::config::DataId, DoraNode, Event};
use nalgebra::Vector3;
use rand::Rng;
use serde::Deserialize;
use std::collections::BTreeMap;

#[derive(Debug, Deserialize)]
struct MazeConfig {
    lower_bounds: [f32; 3],
    upper_bounds: [f32; 3],
    num_obstacles: usize,
    obstacles_velocity_bounds: [f32; 3],
    obstacles_radius_bounds: [f32; 2],
}

#[derive(Debug, Deserialize)]
struct Config {
    maze: MazeConfig,
}

#[derive(Clone)]
struct Obstacle {
    position: Vector3<f32>,
    velocity: Vector3<f32>,
    radius: f32,
}

struct MazeEnvironment {
    obstacles: Vec<Obstacle>,
    bounds_min: Vector3<f32>,
    bounds_max: Vector3<f32>,
    bounds_sent: bool, // Track if we've sent bounds already
}

impl MazeEnvironment {
    fn new(config: &MazeConfig) -> Self {
        let mut rng = rand::rng();
        let mut obstacles = Vec::new();

        // Generate random obstacles
        for _ in 0..config.num_obstacles {
            let position = Vector3::new(
                rng.random_range(config.lower_bounds[0]..config.upper_bounds[0]),
                rng.random_range(config.lower_bounds[1]..config.upper_bounds[1]),
                rng.random_range(config.lower_bounds[2]..config.upper_bounds[2]),
            );

            let velocity = Vector3::new(
                rng.random_range(
                    -config.obstacles_velocity_bounds[0]..config.obstacles_velocity_bounds[0],
                ),
                rng.random_range(
                    -config.obstacles_velocity_bounds[1]..config.obstacles_velocity_bounds[1],
                ),
                rng.random_range(
                    -config.obstacles_velocity_bounds[2]..config.obstacles_velocity_bounds[2],
                ),
            );

            let radius = rng
                .random_range(config.obstacles_radius_bounds[0]..config.obstacles_radius_bounds[1]);

            obstacles.push(Obstacle {
                position,
                velocity,
                radius,
            });
        }

        Self {
            obstacles,
            bounds_min: Vector3::from_row_slice(&config.lower_bounds),
            bounds_max: Vector3::from_row_slice(&config.upper_bounds),
            bounds_sent: false,
        }
    }

    fn update(&mut self, dt: f32) {
        // Update obstacle positions
        for obstacle in &mut self.obstacles {
            obstacle.position += obstacle.velocity * dt;

            // Bounce off boundaries
            for i in 0..3 {
                if obstacle.position[i] - obstacle.radius < self.bounds_min[i] {
                    obstacle.position[i] = self.bounds_min[i] + obstacle.radius;
                    obstacle.velocity[i] = -obstacle.velocity[i];
                } else if obstacle.position[i] + obstacle.radius > self.bounds_max[i] {
                    obstacle.position[i] = self.bounds_max[i] - obstacle.radius;
                    obstacle.velocity[i] = -obstacle.velocity[i];
                }
            }
        }
    }

    fn get_obstacles_array(&self) -> Vec<f64> {
        // Flatten obstacles to array format: [x1, y1, z1, vx1, vy1, vz1, r1, x2, y2, z2, vx2, vy2, vz2, r2, ...]
        let mut data = Vec::with_capacity(self.obstacles.len() * 7);
        for obstacle in &self.obstacles {
            data.push(obstacle.position.x as f64);
            data.push(obstacle.position.y as f64);
            data.push(obstacle.position.z as f64);
            data.push(obstacle.velocity.x as f64);
            data.push(obstacle.velocity.y as f64);
            data.push(obstacle.velocity.z as f64);
            data.push(obstacle.radius as f64);
        }
        data
    }

    fn check_collision(&self, position: &Vector3<f32>, radius: f32) -> Option<usize> {
        for (idx, obstacle) in self.obstacles.iter().enumerate() {
            let distance = (position - &obstacle.position).norm();
            if distance < radius + obstacle.radius {
                return Some(idx);
            }
        }
        None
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

    let mut maze = MazeEnvironment::new(&config.maze);
    let dt = 0.01; // 100Hz update rate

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
                        // Send maze boundaries once as edge lines
                        if !maze.bounds_sent {
                            // Create 12 edges for the box (3 edges per vertex * 4 vertices)
                            let min = maze.bounds_min;
                            let max = maze.bounds_max;

                            // Define the 8 vertices of the box
                            let vertices = [
                                Vector3::new(min.x, min.y, min.z), // 0: bottom-back-left
                                Vector3::new(max.x, min.y, min.z), // 1: bottom-back-right
                                Vector3::new(max.x, max.y, min.z), // 2: bottom-front-right
                                Vector3::new(min.x, max.y, min.z), // 3: bottom-front-left
                                Vector3::new(min.x, min.y, max.z), // 4: top-back-left
                                Vector3::new(max.x, min.y, max.z), // 5: top-back-right
                                Vector3::new(max.x, max.y, max.z), // 6: top-front-right
                                Vector3::new(min.x, max.y, max.z), // 7: top-front-left
                            ];

                            // Define the 12 edges as pairs of vertex indices
                            let edges = [
                                // Bottom edges
                                (0, 1),
                                (1, 2),
                                (2, 3),
                                (3, 0),
                                // Top edges
                                (4, 5),
                                (5, 6),
                                (6, 7),
                                (7, 4),
                                // Vertical edges
                                (0, 4),
                                (1, 5),
                                (2, 6),
                                (3, 7),
                            ];

                            // Create line segments data (pairs of points)
                            let mut line_points = Vec::new();
                            for (i, j) in &edges {
                                let v1 = &vertices[*i];
                                let v2 = &vertices[*j];
                                // Add both endpoints of the line
                                line_points.push(v1.x);
                                line_points.push(v1.y);
                                line_points.push(v1.z);
                                line_points.push(v2.x);
                                line_points.push(v2.y);
                                line_points.push(v2.z);
                            }

                            // Send simple bounds data for camera
                            let bounds_data = Float32Array::from(vec![
                                (min.x + max.x) / 2.0,
                                (min.y + max.y) / 2.0,
                                (min.z + max.z) / 2.0, // center
                                (max.x - min.x) / 2.0,
                                (max.y - min.y) / 2.0,
                                (max.z - min.z) / 2.0, // half_sizes
                            ]);
                            node.send_output(
                                DataId::from("maze_bounds".to_owned()),
                                BTreeMap::new(),
                                bounds_data,
                            )?;

                            // Send box for visualization using boxes3d
                            // Format: center_half_size [center_x, center_y, center_z, half_size_x, half_size_y, half_size_z]
                            let center = (min + max) / 2.0;
                            let half_size = (max - min) / 2.0;

                            let box_data = Float32Array::from(vec![
                                center.x,
                                center.y,
                                center.z,
                                half_size.x,
                                half_size.y,
                                half_size.z,
                            ]);

                            let mut box_metadata = BTreeMap::new();
                            box_metadata.insert(
                                "primitive".to_string(),
                                dora_node_api::Parameter::String("boxes3d".to_string()),
                            );
                            box_metadata.insert(
                                "format".to_string(),
                                dora_node_api::Parameter::String("center_half_size".to_string()),
                            );
                            box_metadata
                                .insert("solid".to_string(), dora_node_api::Parameter::Bool(false));
                            box_metadata.insert(
                                "color".to_string(),
                                dora_node_api::Parameter::ListInt(vec![100, 100, 100]),
                            );

                            node.send_output(
                                DataId::from("world/maze/walls".to_owned()),
                                box_metadata,
                                box_data,
                            )?;

                            maze.bounds_sent = true;
                        }

                        // Update obstacle positions
                        maze.update(dt);

                        // Output obstacle data for planner (with velocity)
                        let obstacles_data = maze.get_obstacles_array();
                        let obstacles_array = Float64Array::from(obstacles_data.clone());

                        node.send_output(
                            DataId::from("obstacles".to_owned()),
                            BTreeMap::new(),
                            obstacles_array,
                        )?;

                        // Also output obstacles as points3d for visualization
                        // Convert from [x,y,z,vx,vy,vz,r,...] to just [x,y,z,x,y,z,...] for all centers
                        let mut obstacle_centers = Vec::new();
                        let mut radii = Vec::new();
                        for chunk in obstacles_data.chunks(7) {
                            if chunk.len() >= 7 {
                                obstacle_centers.push(chunk[0] as f32); // x
                                obstacle_centers.push(chunk[1] as f32); // y
                                obstacle_centers.push(chunk[2] as f32); // z
                                radii.push(chunk[6] as f32); // radius
                            }
                        }
                        let centers_array = Float32Array::from(obstacle_centers);
                        let mut metadata = BTreeMap::new();
                        metadata.insert(
                            "primitive".to_string(),
                            dora_node_api::Parameter::String("points3d".to_string()),
                        );
                        metadata.insert(
                            "color".to_string(),
                            dora_node_api::Parameter::ListInt(vec![255, 128, 128]),
                        );
                        metadata.insert(
                            "radii".to_string(),
                            dora_node_api::Parameter::ListFloat(
                                radii.iter().map(|&r| r as f64).collect(),
                            ),
                        );

                        node.send_output(
                            DataId::from("world/maze/obstacles".to_owned()),
                            metadata,
                            centers_array,
                        )?;
                    }
                    "check_collision" => {
                        // Check for collision with quadrotor
                        if let Some(array) = data.as_any().downcast_ref::<Float32Array>() {
                            if array.len() >= 4 {
                                let position =
                                    Vector3::new(array.value(0), array.value(1), array.value(2));
                                let radius = array.value(3);

                                if let Some(collision_idx) = maze.check_collision(&position, radius)
                                {
                                    // Output collision event
                                    let collision_data =
                                        Float32Array::from(vec![collision_idx as f32]);
                                    node.send_output(
                                        DataId::from("collision".to_owned()),
                                        BTreeMap::new(),
                                        collision_data,
                                    )?;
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
