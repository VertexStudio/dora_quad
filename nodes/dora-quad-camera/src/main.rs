use dora_node_api::{DoraNode, Event, dora_core::config::DataId};
use arrow::array::{Float32Array, Float64Array, UInt8Array};
use nalgebra::{Matrix3, Rotation3, Vector3, UnitQuaternion};
use serde::Deserialize;
use std::collections::BTreeMap;
use rayon::prelude::*;

#[derive(Debug, Deserialize)]
struct CameraConfig {
    resolution: [usize; 2],
    fov_vertical: f32,
    near: f32,
    far: f32,
    rotation_transform: Option<[f32; 9]>,
}

#[derive(Debug, Deserialize)]
struct Config {
    camera: CameraConfig,
}

struct DepthCamera {
    width: usize,
    height: usize,
    fov_vertical: f32,
    near: f32,
    far: f32,
    rotation_transform: Matrix3<f32>,
}

/// Turbo color map function for depth visualization
#[inline]
fn color_map_turbo(gray: f32) -> (u8, u8, u8) {
    let x = gray / 255.0;
    let r = (34.61
        + x * (1172.33 - x * (10793.56 - x * (33300.12 - x * (38394.49 - x * 14825.05)))))
        .clamp(0.0, 255.0) as u8;
    let g = (23.31 + x * (557.33 + x * (1225.33 - x * (3574.96 - x * (1073.77 + x * 707.56)))))
        .clamp(0.0, 255.0) as u8;
    let b = (27.2 + x * (3211.1 - x * (15327.97 - x * (27814.0 - x * (22569.18 - x * 6838.66)))))
        .clamp(0.0, 255.0) as u8;
    (r, g, b)
}

impl DepthCamera {
    fn new(config: &CameraConfig) -> Self {
        // Store the config transform for camera orientation metadata
        let rotation_transform = if let Some(transform) = &config.rotation_transform {
            Matrix3::from_row_slice(transform)
        } else {
            Matrix3::identity()
        };
        
        Self {
            width: config.resolution[0],
            height: config.resolution[1],
            fov_vertical: config.fov_vertical.to_radians(),
            near: config.near,
            far: config.far,
            rotation_transform,
        }
    }
    
    fn render_depth(
        &self,
        camera_position: &Vector3<f32>,
        camera_orientation: &UnitQuaternion<f32>,
        obstacles: &[(Vector3<f32>, f32)], // (position, radius)
        maze_bounds: Option<(Vector3<f32>, Vector3<f32>)>, // (min, max)
    ) -> Vec<f32> {
        let aspect_ratio = self.width as f32 / self.height as f32;
        let fov_horizontal = 2.0 * (aspect_ratio * (self.fov_vertical / 2.0).tan()).atan();
        
        // Use hardcoded transform for ray casting (matching original implementation)
        let hardcoded_transform = Matrix3::new(1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 1.0);
        let rotation_camera_to_world = camera_orientation.to_rotation_matrix().matrix()
            * hardcoded_transform;
        let rotation_world_to_camera = rotation_camera_to_world.transpose();
        
        // Parallel depth rendering
        let depth_buffer: Vec<f32> = (0..self.height)
            .into_par_iter()
            .flat_map(|y| {
                (0..self.width).map(move |x| {
                    // EXACT same ray generation as original
                    let x_ndc = (2.0 * x as f32 / self.width as f32 - 1.0) * aspect_ratio * (self.fov_vertical / 2.0).tan();
                    let y_ndc = (1.0 - 2.0 * y as f32 / self.height as f32) * (self.fov_vertical / 2.0).tan();
                    let ray_camera = Vector3::new(1.0, x_ndc, y_ndc).normalize();
                    
                    // Transform ray to world frame
                    let ray_world = rotation_camera_to_world * ray_camera;
                    
                    let mut min_depth = self.far;
                    
                    // Ray-box intersection for maze walls
                    if let Some((bounds_min, bounds_max)) = maze_bounds {
                        for axis in 0..3 {
                            if ray_world[axis].abs() > 1e-6 {
                                // Check both min and max planes for this axis
                                let t_min = (bounds_min[axis] - camera_position[axis]) / ray_world[axis];
                                let t_max = (bounds_max[axis] - camera_position[axis]) / ray_world[axis];
                                
                                for &t in &[t_min, t_max] {
                                    if t > self.near && t < min_depth {
                                        let hit_point = camera_position + ray_world * t;
                                        let mut inside = true;
                                        
                                        // Check if hit point is within bounds on other axes
                                        for i in 0..3 {
                                            if i != axis && (hit_point[i] < bounds_min[i] - 1e-3 || hit_point[i] > bounds_max[i] + 1e-3) {
                                                inside = false;
                                                break;
                                            }
                                        }
                                        
                                        if inside {
                                            min_depth = t;
                                        }
                                    }
                                }
                            }
                        }
                    }
                    
                    // Ray-sphere intersection for obstacles
                    for (obs_pos, radius) in obstacles {
                        let oc = camera_position - obs_pos;
                        let b = oc.dot(&ray_world);
                        let c = oc.dot(&oc) - radius * radius;
                        let discriminant = b * b - c;
                        
                        if discriminant >= 0.0 {
                            let t = -b - discriminant.sqrt();
                            if t > self.near && t < min_depth {
                                min_depth = t;
                            }
                        }
                    }
                    
                    
                    // EXACT same return as original: (rotation_world_to_camera * direction * closest_hit).x
                    if min_depth < self.far {
                        (rotation_world_to_camera * ray_world * min_depth).x
                    } else {
                        f32::INFINITY
                    }
                })
                .collect::<Vec<f32>>()
            })
            .collect();
        
        depth_buffer
    }
}

fn load_config(path: &str) -> eyre::Result<Config> {
    let file = std::fs::File::open(path)?;
    let config: Config = serde_yaml::from_reader(file)?;
    Ok(config)
}

fn main() -> eyre::Result<()> {
    let (mut node, mut events) = DoraNode::init_from_env()?;
    
    let config_path = std::env::var("CONFIG_PATH").unwrap_or_else(|_| "config/quad.yaml".to_string());
    let config = load_config(&config_path)?;
    
    let camera = DepthCamera::new(&config.camera);
    eprintln!("Camera: Initialized with resolution {}x{}", camera.width, camera.height);
    
    let mut quad_state: Option<Vec<f64>> = None;
    let mut obstacles: Vec<(Vector3<f32>, f32)> = Vec::new();
    let mut maze_bounds: Option<(Vector3<f32>, Vector3<f32>)> = None;
    
    loop {
        let event = match events.recv() {
            Some(event) => event,
            None => break,
        };
        
        match event {
            Event::Input { id, data, metadata: _ } => {
                match id.as_str() {
                    "state" => {
                        // Update quadrotor state
                        if let Some(array) = data.as_any().downcast_ref::<Float64Array>() {
                            if array.len() >= 16 {
                                quad_state = Some(array.values().to_vec());
                            }
                        }
                    }
                    "obstacles" => {
                        // Update obstacle positions
                        if let Some(array) = data.as_any().downcast_ref::<Float64Array>() {
                            obstacles.clear();
                            // Format: [x1, y1, z1, vx1, vy1, vz1, r1, x2, y2, z2, vx2, vy2, vz2, r2, ...]
                            for chunk in array.values().chunks(7) {
                                if chunk.len() == 7 {
                                    obstacles.push((
                                        Vector3::new(chunk[0] as f32, chunk[1] as f32, chunk[2] as f32),
                                        chunk[6] as f32  // radius
                                    ));
                                }
                            }
                        }
                    }
                    "maze_bounds" => {
                        // Update maze boundaries
                        if let Some(array) = data.as_any().downcast_ref::<Float32Array>() {
                            if array.len() >= 6 {
                                let vals = array.values();
                                maze_bounds = Some((
                                    Vector3::new(vals[0], vals[1], vals[2]),  // center
                                    Vector3::new(vals[3], vals[4], vals[5])   // half_sizes
                                ));
                                // Convert to min/max bounds
                                if let Some((center, half_sizes)) = maze_bounds {
                                    maze_bounds = Some((
                                        center - half_sizes,  // min
                                        center + half_sizes   // max
                                    ));
                                }
                                eprintln!("Camera: Updated maze bounds to {:?}", maze_bounds);
                            }
                        }
                    }
                    "render" => {
                        // Render depth image
                        if let Some(state) = &quad_state {
                            let position = Vector3::new(
                                state[0] as f32,
                                state[1] as f32,
                                state[2] as f32,
                            );
                            let orientation = UnitQuaternion::from_quaternion(
                                nalgebra::Quaternion::new(
                                    state[9] as f32,
                                    state[10] as f32,
                                    state[11] as f32,
                                    state[12] as f32,
                                )
                            );
                            
                            // Only log orientation info once in a while to reduce spam
                            static mut FRAME_COUNT: u32 = 0;
                            unsafe {
                                if FRAME_COUNT % 100 == 0 {
                                    eprintln!("Camera: Position at {:?}", position);
                                    eprintln!("Camera: Quad orientation (wxyz): {:?}", orientation);
                                    
                                    // Debug: Check camera's actual view direction
                                    let cam_forward_world = orientation.to_rotation_matrix().matrix() * camera.rotation_transform * Vector3::new(0.0, 0.0, 1.0);
                                    let cam_up_world = orientation.to_rotation_matrix().matrix() * camera.rotation_transform * Vector3::new(0.0, 1.0, 0.0);
                                    let cam_right_world = orientation.to_rotation_matrix().matrix() * camera.rotation_transform * Vector3::new(1.0, 0.0, 0.0);
                                    eprintln!("Camera: Forward direction in world: {:?}", cam_forward_world);
                                    eprintln!("Camera: Up direction in world: {:?}", cam_up_world);
                                    eprintln!("Camera: Right direction in world: {:?}", cam_right_world);
                                    eprintln!("Camera: Maze bounds: {:?}", maze_bounds);
                                }
                                FRAME_COUNT += 1;
                            }
                            
                            let depth_image = camera.render_depth(&position, &orientation, &obstacles, maze_bounds);
                            // Convert to f64 for rerun compatibility
                            let depth_image_f64: Vec<f64> = depth_image.iter().map(|&d| d as f64).collect();
                            let depth_array = Float64Array::from(depth_image_f64);
                            
                            let mut metadata = BTreeMap::new();
                            metadata.insert("width".to_string(), 
                                dora_node_api::Parameter::Integer(camera.width as i64));
                            metadata.insert("height".to_string(), 
                                dora_node_api::Parameter::Integer(camera.height as i64));
                            
                            // Calculate focal lengths from FOV (matching original implementation)
                            let aspect_ratio = camera.width as f32 / camera.height as f32;
                            let fov_horizontal = (aspect_ratio * (camera.fov_vertical / 2.0).tan()).atan() * 2.0;
                            let focal_x = (camera.width as f32 / 2.0) / (fov_horizontal / 2.0).tan();
                            let focal_y = (camera.height as f32 / 2.0) / (camera.fov_vertical / 2.0).tan();
                            
                            // Debug: Log focal lengths occasionally
                            unsafe {
                                static mut DEBUG_COUNT: u32 = 0;
                                if DEBUG_COUNT % 100 == 0 {
                                    eprintln!("Camera: Focal lengths - X (horizontal): {:.2}, Y (vertical): {:.2}", focal_x, focal_y);
                                    eprintln!("Camera: FOV - Vertical: {:.2}°, Horizontal: {:.2}°", 
                                        camera.fov_vertical.to_degrees(), fov_horizontal.to_degrees());
                                }
                                DEBUG_COUNT += 1;
                            }
                            
                            metadata.insert("focal".to_string(),
                                dora_node_api::Parameter::ListFloat(vec![focal_x as f64, focal_y as f64]));
                            metadata.insert("resolution".to_string(),
                                dora_node_api::Parameter::ListInt(vec![camera.width as i64, camera.height as i64]));
                            
                            // Add principal point (center of image)
                            metadata.insert("principal_point".to_string(),
                                dora_node_api::Parameter::ListFloat(vec![
                                    (camera.width as f64 / 2.0),
                                    (camera.height as f64 / 2.0)
                                ]));
                            
                            // Add camera position and orientation for proper 3D reconstruction
                            metadata.insert("camera_position".to_string(),
                                dora_node_api::Parameter::ListFloat(vec![
                                    position.x as f64, 
                                    position.y as f64, 
                                    position.z as f64
                                ]));
                            // Send the actual camera orientation (quad orientation * rotation transform)
                            // This is already computed below as rotated_orientation
                            let camera_rotation_matrix = orientation.to_rotation_matrix().matrix() * camera.rotation_transform;
                            let camera_orientation = UnitQuaternion::from_rotation_matrix(
                                &Rotation3::from_matrix_unchecked(camera_rotation_matrix)
                            );
                            metadata.insert("camera_orientation".to_string(),
                                dora_node_api::Parameter::ListFloat(vec![
                                    camera_orientation.i as f64,
                                    camera_orientation.j as f64, 
                                    camera_orientation.k as f64,
                                    camera_orientation.w as f64
                                ]));
                            metadata.insert("depth_scale".to_string(),
                                dora_node_api::Parameter::Float(1.0)); // Depth is in meters
                            
                            // Add camera view coordinates (RDF = Right-Down-Forward)
                            metadata.insert("view_coordinates".to_string(),
                                dora_node_api::Parameter::String("RDF".to_string()));
                            
                            node.send_output(
                                DataId::from("camera_depth".to_owned()),
                                metadata,
                                depth_array
                            )?;
                            
                            // Also send colorized depth image for visualization
                            let mut rgb_image = Vec::with_capacity(camera.width * camera.height * 3);
                            let min_depth = camera.near;
                            let max_depth = camera.far;
                            let depth_range = max_depth - min_depth;
                            
                            for &depth in &depth_image {
                                if depth.is_finite() && depth < max_depth {
                                    // Normalize depth to 0-255 range for turbo colormap
                                    let normalized = ((depth - min_depth) / depth_range * 255.0).clamp(0.0, 255.0);
                                    let (r, g, b) = color_map_turbo(normalized);
                                    // BGR format for rerun
                                    rgb_image.push(b);
                                    rgb_image.push(g);
                                    rgb_image.push(r);
                                } else {
                                    // Black for invalid/far depths
                                    rgb_image.push(0);
                                    rgb_image.push(0);
                                    rgb_image.push(0);
                                }
                            }
                            
                            let rgb_array = UInt8Array::from(rgb_image);
                            let mut rgb_metadata = BTreeMap::new();
                            rgb_metadata.insert("width".to_string(), 
                                dora_node_api::Parameter::Integer(camera.width as i64));
                            rgb_metadata.insert("height".to_string(), 
                                dora_node_api::Parameter::Integer(camera.height as i64));
                            rgb_metadata.insert("encoding".to_string(),
                                dora_node_api::Parameter::String("bgr8".to_string()));
                            
                            node.send_output(
                                DataId::from("camera_image".to_owned()),
                                rgb_metadata,
                                rgb_array
                            )?;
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