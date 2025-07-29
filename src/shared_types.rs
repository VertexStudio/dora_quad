// Basic types for message passing between Dora nodes
use nalgebra::{UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ControlCommands {
    pub thrust: f32,
    pub torque: Vector3<f32>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StateData {
    pub position: Vector3<f32>,
    pub velocity: Vector3<f32>,
    pub acceleration: Vector3<f32>,
    pub orientation: UnitQuaternion<f32>,
    pub angular_velocity: Vector3<f32>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ReferenceData {
    pub position: Vector3<f32>,
    pub velocity: Vector3<f32>,
    pub yaw: f32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ImuData {
    pub accel: Vector3<f32>,
    pub gyro: Vector3<f32>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ObstacleData {
    pub position: Vector3<f32>,
    pub velocity: Vector3<f32>,
    pub radius: f32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TrajectoryPoint {
    pub position: Vector3<f32>,
    pub velocity: Vector3<f32>,
    pub yaw: f32,
    pub time: f32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PlannerCommand {
    pub planner_type: String,
    pub params: std::collections::HashMap<String, String>,
}
