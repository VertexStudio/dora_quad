use nalgebra::Vector3;
use serde::Deserialize;
use thiserror::Error;

#[derive(Error, Debug)]
pub enum PlannerError {
    #[error("Nalgebra error: {0}")]
    NalgebraError(String),

    #[error("OSQP error: {0}")]
    OSQPError(String),

    #[error("Other error: {0}")]
    OtherError(String),
}

pub trait Planner {
    fn plan(
        &self,
        current_position: Vector3<f32>,
        current_velocity: Vector3<f32>,
        time: f32,
    ) -> (Vector3<f32>, Vector3<f32>, f32);

    fn is_finished(&self, current_position: Vector3<f32>, time: f32) -> Result<bool, PlannerError>;
}

#[derive(Debug, Deserialize)]
pub struct PlannerStepConfig {
    pub step: usize,
    pub planner_type: String,
    pub params: serde_yaml::Value,
}

// Import all planner types here
use crate::planning::{
    CirclePlanner, HoverPlanner, LandingPlanner, LissajousPlanner, MinimumJerkLinePlanner,
    MinimumSnapWaypointPlanner, ObstacleAvoidancePlanner, QPpolyTrajPlanner,
};

// Obstacle type for planning (received from environment node)
#[derive(Debug, Clone)]
pub struct Obstacle {
    pub position: Vector3<f32>,
    #[allow(dead_code)] // May be used for dynamic obstacle avoidance
    pub velocity: Vector3<f32>,
    #[allow(dead_code)] // Should be used for proper collision detection
    pub radius: f32,
}

#[allow(dead_code)]
impl Obstacle {
    pub fn new(position: Vector3<f32>, velocity: Vector3<f32>, radius: f32) -> Self {
        Self {
            position,
            velocity,
            radius,
        }
    }
}

pub enum PlannerType {
    Hover(HoverPlanner),
    MinimumJerkLine(MinimumJerkLinePlanner),
    Lissajous(LissajousPlanner),
    Circle(CirclePlanner),
    Landing(LandingPlanner),
    ObstacleAvoidance(ObstacleAvoidancePlanner),
    MinimumSnapWaypoint(MinimumSnapWaypointPlanner),
    QPpolyTraj(QPpolyTrajPlanner),
}

impl PlannerType {
    pub fn plan(
        &self,
        current_position: Vector3<f32>,
        current_velocity: Vector3<f32>,
        time: f32,
    ) -> (Vector3<f32>, Vector3<f32>, f32) {
        match self {
            PlannerType::Hover(p) => p.plan(current_position, current_velocity, time),
            PlannerType::MinimumJerkLine(p) => p.plan(current_position, current_velocity, time),
            PlannerType::Lissajous(p) => p.plan(current_position, current_velocity, time),
            PlannerType::Circle(p) => p.plan(current_position, current_velocity, time),
            PlannerType::Landing(p) => p.plan(current_position, current_velocity, time),
            PlannerType::ObstacleAvoidance(p) => p.plan(current_position, current_velocity, time),
            PlannerType::MinimumSnapWaypoint(p) => p.plan(current_position, current_velocity, time),
            PlannerType::QPpolyTraj(p) => p.plan(current_position, current_velocity, time),
        }
    }

    pub fn is_finished(
        &self,
        current_position: Vector3<f32>,
        time: f32,
    ) -> Result<bool, PlannerError> {
        match self {
            PlannerType::Hover(p) => p.is_finished(current_position, time),
            PlannerType::MinimumJerkLine(p) => p.is_finished(current_position, time),
            PlannerType::Lissajous(p) => p.is_finished(current_position, time),
            PlannerType::Circle(p) => p.is_finished(current_position, time),
            PlannerType::Landing(p) => p.is_finished(current_position, time),
            PlannerType::ObstacleAvoidance(p) => p.is_finished(current_position, time),
            PlannerType::MinimumSnapWaypoint(p) => p.is_finished(current_position, time),
            PlannerType::QPpolyTraj(p) => p.is_finished(current_position, time),
        }
    }
}

pub struct PlannerManager {
    pub current_planner: PlannerType,
}

impl PlannerManager {
    pub fn new(position: Vector3<f32>, yaw: f32) -> Self {
        Self {
            current_planner: PlannerType::Hover(HoverPlanner {
                target_position: position,
                target_yaw: yaw,
            }),
        }
    }

    pub fn update(
        &mut self,
        current_position: Vector3<f32>,
        current_velocity: Vector3<f32>,
        time: f32,
        obstacles: &[Obstacle],
        current_yaw: f32,
    ) -> Result<(Vector3<f32>, Vector3<f32>, f32), PlannerError> {
        // Check if current planner is finished and switch to hover if needed
        if self.current_planner.is_finished(current_position, time)? {
            eprintln!("Time: {:.2} s, Switching to Hover", time);
            self.current_planner = PlannerType::Hover(HoverPlanner {
                target_position: current_position,
                target_yaw: current_yaw,
            });
        }

        // Update obstacle avoidance planner if needed
        if let PlannerType::ObstacleAvoidance(ref mut planner) = self.current_planner {
            planner.obstacles = obstacles.to_vec();
        }

        let (desired_position, desired_velocity, desired_yaw) =
            self.current_planner
                .plan(current_position, current_velocity, time);

        Ok((desired_position, desired_velocity, desired_yaw))
    }
}
