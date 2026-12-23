//! Phase 13.26 — canonical BLAKE3 identity hashing.
//!
//! Authoritative identity uses 256-bit BLAKE3 digests. An optional FNV-style
//! `fast_u64` filter may be derived from the digest for cheap inequality checks;
//! equality decisions always compare the full digest.
//!
//! BLAKE3 is cryptographically strong against practical collisions but is **not**
//! claimed to be mathematically collision-free.

use glam::DVec3;
use serde::{Deserialize, Serialize};

/// 256-bit identity digest (BLAKE3 default output).
#[derive(Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct IdentityDigest(pub [u8; 32]);

impl IdentityDigest {
    #[cfg(test)]
    pub const ZERO: Self = Self([0u8; 32]);

    #[cfg(test)]
    pub fn from_bytes(bytes: [u8; 32]) -> Self {
        Self(bytes)
    }

    pub fn as_bytes(&self) -> &[u8; 32] {
        &self.0
    }

    /// Cheap filter only — never use alone for acceptance.
    pub fn fast_u64(&self) -> u64 {
        u64::from_le_bytes(self.0[0..8].try_into().unwrap())
    }

    pub fn to_hex(&self) -> String {
        let mut s = String::with_capacity(64);
        for b in &self.0 {
            s.push_str(&format!("{b:02x}"));
        }
        s
    }
}

impl std::fmt::Debug for IdentityDigest {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "IdentityDigest({})", self.to_hex())
    }
}

impl std::fmt::Display for IdentityDigest {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.to_hex())
    }
}

/// Domain-separated incremental hasher.
pub struct CanonicalHasher {
    inner: blake3::Hasher,
}

impl CanonicalHasher {
    pub fn new(domain: &str) -> Self {
        let mut inner = blake3::Hasher::new();
        inner.update(b"cam-develop/identity/v1\0");
        inner.update(domain.as_bytes());
        inner.update(&[0]);
        Self { inner }
    }

    pub fn update(&mut self, bytes: &[u8]) {
        self.inner.update(bytes);
    }

    pub fn tag_u8(&mut self, t: u8) {
        self.inner.update(&[t]);
    }

    pub fn u64(&mut self, v: u64) {
        self.inner.update(&v.to_le_bytes());
    }

    pub fn u32(&mut self, v: u32) {
        self.inner.update(&v.to_le_bytes());
    }

    pub fn usize(&mut self, v: usize) {
        self.u64(v as u64);
    }

    pub fn bool(&mut self, v: bool) {
        self.tag_u8(if v { 1 } else { 0 });
    }

    pub fn str(&mut self, s: &str) {
        self.u64(s.len() as u64);
        self.inner.update(s.as_bytes());
    }

    pub fn bytes_len_prefixed(&mut self, b: &[u8]) {
        self.u64(b.len() as u64);
        self.inner.update(b);
    }

    /// Finite f64; canonicalizes −0.0 → +0.0 via bit pattern of +0.0.
    pub fn f64(&mut self, v: f64) -> Result<(), String> {
        if !v.is_finite() {
            return Err(t!("job_identity.non_finite_value").into());
        }
        let bits = if v == 0.0 {
            0.0f64.to_bits()
        } else {
            v.to_bits()
        };
        self.inner.update(&bits.to_le_bytes());
        Ok(())
    }

    pub fn vec3(&mut self, v: DVec3, ctx: &str) -> Result<(), String> {
        self.f64(v.x)
            .map_err(|_| t!("job_identity.non_finite_at", at = format!("{ctx}.x")))?;
        self.f64(v.y)
            .map_err(|_| t!("job_identity.non_finite_at", at = format!("{ctx}.y")))?;
        self.f64(v.z)
            .map_err(|_| t!("job_identity.non_finite_at", at = format!("{ctx}.z")))?;
        Ok(())
    }

    pub fn finalize(self) -> IdentityDigest {
        IdentityDigest(*self.inner.finalize().as_bytes())
    }
}

/// Hash full B-Rep text content (not ID-only). File-byte identity ≠ geometric
/// equivalence under different serializers; used as content-change detector.
pub fn digest_brep_text(text: &str) -> IdentityDigest {
    let mut h = CanonicalHasher::new("brep_text");
    h.bytes_len_prefixed(text.as_bytes());
    h.finalize()
}

/// Truncate strong digest to u64 for legacy `TargetGeometryId.brep_fingerprint`.
pub fn digest_to_u64(d: &IdentityDigest) -> u64 {
    d.fast_u64()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn neg_zero_matches_pos_zero() {
        let mut a = CanonicalHasher::new("t");
        a.f64(-0.0).unwrap();
        let mut b = CanonicalHasher::new("t");
        b.f64(0.0).unwrap();
        assert_eq!(a.finalize(), b.finalize());
    }

    #[test]
    fn rejects_nan() {
        let mut a = CanonicalHasher::new("t");
        assert!(a.f64(f64::NAN).is_err());
    }

    #[test]
    fn domain_separation() {
        let mut a = CanonicalHasher::new("A");
        a.u64(1);
        let mut b = CanonicalHasher::new("B");
        b.u64(1);
        assert_ne!(a.finalize(), b.finalize());
    }
}
