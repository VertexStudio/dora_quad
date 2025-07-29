use crate::planning::{Planner, PlannerError};
use nalgebra::Vector3;

pub struct LandingPlanner {
    pub start_position: Vector3<f32>,
    pub start_time: f32,
    pub duration: f32,
    pub start_yaw: f32,
}

impl Planner for LandingPlanner {
    fn plan(
        &self,
        _current_position: Vector3<f32>,
        _current_velocity: Vector3<f32>,
        time: f32,
    ) -> (Vector3<f32>, Vector3<f32>, f32) {
        let t = ((time - self.start_time) / self.duration).clamp(0.0, 1.0);
        let target_z = self.start_position.z * (1.0 - t);
        let target_position = Vector3::new(self.start_position.x, self.start_position.y, target_z);
        let target_velocity = Vector3::new(0.0, 0.0, -self.start_position.z / self.duration);
        (target_position, target_velocity, self.start_yaw)
    }

    fn is_finished(&self, current_position: Vector3<f32>, time: f32) -> Result<bool, PlannerError> {
        Ok(current_position.z < 0.05 || time >= self.start_time + self.duration)
    }
}
