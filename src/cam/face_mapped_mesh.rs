//! Reads the buffer of the project's mesh bridge (`native/occt_mesh.hxx`): the
//! triangles of every face of a B-Rep. [`crate::cad::calc_mesh`] makes the
//! calculation mesh of it.
//!
//! The faces come in the order of `TopExp_Explorer(TopAbs_FACE)` of that one
//! B-Rep; their numbers mean nothing for another.

use glam::DVec3;

/// Numbers in front of the faces (`CAM_MESH_HEADER`).
const HEADER_LEN: usize = 23;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FaceOrientation {
    Forward,
    Reversed,
    Internal,
    External,
}

impl FaceOrientation {
    fn from_code(c: f64) -> Option<Self> {
        match c as i64 {
            0 => Some(Self::Forward),
            1 => Some(Self::Reversed),
            2 => Some(Self::Internal),
            3 => Some(Self::External),
            _ => None,
        }
    }
}

/// One face as returned by the bridge (raw OCCT conventions).
#[derive(Debug, Clone, PartialEq)]
pub struct BridgeFaceRaw {
    pub face_index: i64,
    pub orientation: Option<FaceOrientation>,
    /// In the shape's coordinates (the face's location applied).
    pub nodes: Vec<DVec3>,
    /// 1-based node ids in `Poly_Triangle` order (not winding-corrected).
    pub raw_triangles: Vec<[i64; 3]>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct BridgeMeshRaw {
    pub status: i64,
    pub faces: Vec<BridgeFaceRaw>,
}

#[derive(Debug, Clone, PartialEq)]
pub enum FaceMeshError {
    /// Bridge status ≠ 0 (1 read, 2 kernel exception, 3 invalid params, 4 not done).
    Kernel { status: i64 },
    /// Flat buffer malformed.
    Decode(String),
}

impl std::fmt::Display for FaceMeshError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{self:?}")
    }
}

impl std::error::Error for FaceMeshError {}

/// Decode the flat bridge buffer. Strict: any inconsistency → `Decode` error.
pub fn decode_bridge_mesh(flat: &[f64]) -> Result<BridgeMeshRaw, FaceMeshError> {
    if flat.len() < HEADER_LEN {
        return Err(FaceMeshError::Decode(format!("header too short: {}", flat.len())));
    }
    let status = flat[0] as i64;
    if status != 0 {
        return Ok(BridgeMeshRaw { status, faces: vec![] });
    }
    let n_faces = flat[7] as usize;
    let mut i = HEADER_LEN;
    let mut faces = Vec::with_capacity(n_faces);
    let take = |i: &mut usize, n: usize| -> Result<&[f64], FaceMeshError> {
        let s = flat.get(*i..*i + n).ok_or_else(|| FaceMeshError::Decode(format!("truncated at {}", *i)))?;
        *i += n;
        Ok(s)
    };
    for _ in 0..n_faces {
        // Number, orientation, triangulated, two flags; the location (12);
        // deflection, nodes, triangles.
        let h = take(&mut i, 20)?;
        let (triangulated, nn, nt) = (h[2] >= 0.5, h[18] as usize, h[19] as usize);
        if !triangulated && (nn != 0 || nt != 0) {
            return Err(FaceMeshError::Decode("untriangulated face with data".into()));
        }
        let nodes = take(&mut i, 3 * nn)?.chunks_exact(3).map(|c| DVec3::new(c[0], c[1], c[2])).collect();
        // The nodes' normals: not needed.
        take(&mut i, 3 * nn)?;
        let raw_triangles = take(&mut i, 3 * nt)?.chunks_exact(3).map(|c| [c[0] as i64, c[1] as i64, c[2] as i64]).collect();
        faces.push(BridgeFaceRaw { face_index: h[0] as i64, orientation: FaceOrientation::from_code(h[1]), nodes, raw_triangles });
    }
    if i != flat.len() {
        return Err(FaceMeshError::Decode(format!("trailing data: {} of {}", i, flat.len())));
    }
    Ok(BridgeMeshRaw { status, faces })
}

#[cfg(test)]
mod unit_tests {
    use super::*;

    #[test]
    fn decode_rejects_malformed() {
        assert!(matches!(decode_bridge_mesh(&[0.0; 5]), Err(FaceMeshError::Decode(_))));
        let mut h = vec![0.0; HEADER_LEN];
        h[7] = 1.0; // one face announced, none present
        assert!(matches!(decode_bridge_mesh(&h), Err(FaceMeshError::Decode(_))));
        let mut h2 = vec![0.0; HEADER_LEN];
        h2.push(1.0); // trailing data with 0 faces
        assert!(matches!(decode_bridge_mesh(&h2), Err(FaceMeshError::Decode(_))));
        // Points on a face that says it has no triangles.
        let mut h3 = vec![0.0; HEADER_LEN + 20 + 6];
        h3[7] = 1.0;
        h3[HEADER_LEN + 18] = 1.0;
        assert!(matches!(decode_bridge_mesh(&h3), Err(FaceMeshError::Decode(_))));
    }
}
