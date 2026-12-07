use thiserror::Error;

/// Errors from the CAD kernel / STEP import path.
#[derive(Debug, Error)]
pub enum CadError {
    #[error("Datei nicht gefunden: {0}")]
    NotFound(String),
    #[error("Kein STEP/STP-Dateiformat: {0}")]
    InvalidFormat(String),
    #[error("STEP-Import fehlgeschlagen (OCCT): {0}")]
    StepRead(String),
    #[error("Tessellierung fehlgeschlagen: {0}")]
    Tessellation(String),
    #[error("{0}")]
    Other(String),
}

/// Open CASCADE Technology kernel via `opencascade` / `occt-sys`.
pub struct OcctKernel;

impl OcctKernel {
    pub fn new() -> Self {
        Self
    }
}

impl Default for OcctKernel {
    fn default() -> Self {
        Self::new()
    }
}
