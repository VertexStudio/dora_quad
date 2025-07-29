use dora_node_api::{DoraNode, Event, dora_core::config::DataId};
use arrow::array::{Float32Array, Float64Array};
use nalgebra::Vector3;
use rand_distr::{Normal, Distribution};
use serde::Deserialize;
use std::collections::BTreeMap;

#[derive(Debug, Deserialize)]
struct ImuConfig {
    accel_noise_std: f32,
    gyro_noise_std: f32,
    accel_bias_std: f32,
    gyro_bias_std: f32,
}

#[derive(Debug, Deserialize)]
struct Config {
    imu: ImuConfig,
}

struct ImuSensor {
    accel_noise_std: f32,
    gyro_noise_std: f32,
    accel_bias: Vector3<f32>,
    gyro_bias: Vector3<f32>,
    accel_bias_drift: Normal<f32>,
    gyro_bias_drift: Normal<f32>,
}

impl ImuSensor {
    fn new(config: &ImuConfig) -> Self {
        let mut rng = rand::rng();
        
        // Initialize biases with small random values
        let accel_bias_dist = Normal::new(0.0, config.accel_bias_std).unwrap();
        let gyro_bias_dist = Normal::new(0.0, config.gyro_bias_std).unwrap();
        
        let accel_bias = Vector3::new(
            accel_bias_dist.sample(&mut rng),
            accel_bias_dist.sample(&mut rng),
            accel_bias_dist.sample(&mut rng),
        );
        
        let gyro_bias = Vector3::new(
            gyro_bias_dist.sample(&mut rng),
            gyro_bias_dist.sample(&mut rng),
            gyro_bias_dist.sample(&mut rng),
        );
        
        Self {
            accel_noise_std: config.accel_noise_std,
            gyro_noise_std: config.gyro_noise_std,
            accel_bias,
            gyro_bias,
            accel_bias_drift: Normal::new(0.0, config.accel_bias_std * 0.01).unwrap(),
            gyro_bias_drift: Normal::new(0.0, config.gyro_bias_std * 0.01).unwrap(),
        }
    }
    
    fn measure(&mut self, true_accel: Vector3<f32>, true_gyro: Vector3<f32>, dt: f32) -> (Vector3<f32>, Vector3<f32>) {
        let mut rng = rand::rng();
        
        // Update biases with random walk
        self.accel_bias += Vector3::new(
            self.accel_bias_drift.sample(&mut rng) * dt.sqrt(),
            self.accel_bias_drift.sample(&mut rng) * dt.sqrt(),
            self.accel_bias_drift.sample(&mut rng) * dt.sqrt(),
        );
        
        self.gyro_bias += Vector3::new(
            self.gyro_bias_drift.sample(&mut rng) * dt.sqrt(),
            self.gyro_bias_drift.sample(&mut rng) * dt.sqrt(),
            self.gyro_bias_drift.sample(&mut rng) * dt.sqrt(),
        );
        
        // Add noise and bias
        let accel_noise_dist = Normal::new(0.0, self.accel_noise_std).unwrap();
        let gyro_noise_dist = Normal::new(0.0, self.gyro_noise_std).unwrap();
        
        let accel_noise = Vector3::new(
            accel_noise_dist.sample(&mut rng),
            accel_noise_dist.sample(&mut rng),
            accel_noise_dist.sample(&mut rng),
        );
        
        let gyro_noise = Vector3::new(
            gyro_noise_dist.sample(&mut rng),
            gyro_noise_dist.sample(&mut rng),
            gyro_noise_dist.sample(&mut rng),
        );
        
        let measured_accel = true_accel + self.accel_bias + accel_noise;
        let measured_gyro = true_gyro + self.gyro_bias + gyro_noise;
        
        (measured_accel, measured_gyro)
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
    
    let mut imu = ImuSensor::new(&config.imu);
    let dt = 0.001; // 1000Hz IMU update rate
    
    loop {
        let event = match events.recv() {
            Some(event) => event,
            None => break,
        };
        
        match event {
            Event::Input { id, data, metadata: _ } => {
                match id.as_str() {
                    "imu_truth" => {
                        // Parse true acceleration and angular velocity
                        if let Some(array) = data.as_any().downcast_ref::<Float64Array>() {
                            if array.len() >= 6 {
                                let true_accel = Vector3::new(
                                    array.value(0) as f32,
                                    array.value(1) as f32,
                                    array.value(2) as f32,
                                );
                                let true_gyro = Vector3::new(
                                    array.value(3) as f32,
                                    array.value(4) as f32,
                                    array.value(5) as f32,
                                );
                                
                                // Apply sensor model
                                let (measured_accel, measured_gyro) = imu.measure(true_accel, true_gyro, dt);
                                
                                // Output measured IMU data
                                let imu_data = Float32Array::from(vec![
                                    measured_accel.x,
                                    measured_accel.y,
                                    measured_accel.z,
                                    measured_gyro.x,
                                    measured_gyro.y,
                                    measured_gyro.z,
                                ]);
                                
                                node.send_output(
                                    DataId::from("imu_data".to_owned()), 
                                    BTreeMap::new(), 
                                    imu_data
                                )?;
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