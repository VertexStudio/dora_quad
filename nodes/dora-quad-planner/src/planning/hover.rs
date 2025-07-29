use crate::planning::{Planner, PlannerError};
use nalgebra::Vector3;

pub struct HoverPlanner {
    pub target_position: Vector3<f32>,
    pub target_yaw: f32,
}

impl Planner for HoverPlanner {
    fn plan(
        &self,
        _current_position: Vector3<f32>,
        _current_velocity: Vector3<f32>,
        _time: f32,
    ) -> (Vector3<f32>, Vector3<f32>, f32) {
        (self.target_position, Vector3::zeros(), self.target_yaw)
    }

    fn is_finished(
        &self,
        _current_position: Vector3<f32>,
        _time: f32,
    ) -> Result<bool, PlannerError> {
        Ok(false) // Hover planner never "finished"
    }
}
