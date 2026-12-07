#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DisplayMode {
    Shaded,
    ShadedWithEdges,
    Wireframe,
    HiddenLineRemoval,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StandardView {
    Isometric,
    Front,
    Back,
    Left,
    Right,
    Top,
    Bottom,
}
