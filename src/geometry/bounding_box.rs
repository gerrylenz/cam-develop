use glam::DVec3;

#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Aabb {
    pub min: DVec3,
    pub max: DVec3,
}

impl Aabb {
    pub fn size(&self) -> DVec3 {
        self.max - self.min
    }

    pub fn center(&self) -> DVec3 {
        (self.min + self.max) * 0.5
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::dvec3;

    #[test]
    fn size_and_center() {
        let bb = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(10.0, 20.0, 30.0),
        };
        assert_eq!(bb.size(), dvec3(10.0, 20.0, 30.0));
        assert_eq!(bb.center(), dvec3(5.0, 10.0, 15.0));
    }
}
