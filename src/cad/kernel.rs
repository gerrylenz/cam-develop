/// Errors from the CAD kernel / STEP import path.
#[derive(Debug)]
pub enum CadError {
    NotFound(String),
    InvalidFormat(String),
    StepRead(String),
    Tessellation(String),
    Other(String),
}

impl std::fmt::Display for CadError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NotFound(p) => f.write_str(&t!("cad.err.not_found", path = p)),
            Self::InvalidFormat(p) => f.write_str(&t!("cad.err.invalid_format", path = p)),
            Self::StepRead(m) => f.write_str(&t!("cad.err.step_read", m = m)),
            Self::Tessellation(m) => f.write_str(&t!("cad.err.tessellation", m = m)),
            Self::Other(m) => f.write_str(m),
        }
    }
}

impl std::error::Error for CadError {}

/// Open CASCADE Technology kernel via `opencascade` / `opencascade-sys` (OCCT 8).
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
