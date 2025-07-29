use thiserror::Error;

#[derive(Error, Debug)]
pub enum SimulationError {
    #[error("Nalgebra error: {0}")]
    NalgebraError(String),
    
    #[error("OSQP error: {0}")]
    OSQPError(String),
    
    #[error("Other error: {0}")]
    OtherError(String),
}