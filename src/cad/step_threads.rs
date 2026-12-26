//! Thread callouts read from the STEP file text (OCCT gives us geometry
//! only). Two ways real exports carry a thread (NIST PMI test models,
//! CTC 04 / STC 10 / FTC 10):
//!
//! * **Callout text** (AP242 semantic PMI): an „equivalent unicode string“
//!   such as `4X M12x1.75-6H` → its draughting callout → the semantic
//!   definition (dimension / shape aspect) → shape aspects → the geometric
//!   items: cylindrical hole faces or cosmetic thread cylinders.
//! * **Cosmetic thread cylinders** without text (`GEOMETRIC_CURVE_SET
//!   'Thread Cylinder…'`): Ø, axis and length, no pitch — the coarse pitch
//!   is assumed and marked as such.
//!
//! Nothing is guessed beyond that: unknown texts and broken chains are
//! listed with their reason. Coordinates: in an assembly every site is
//! placed by the chain of its part's representation up to the top
//! (`REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION` /
//! `ITEM_DEFINED_TRANSFORMATION`), once per occurrence of the part
//! (accepted 2026-12-05); a part whose placement cannot be followed is
//! listed, not guessed.

use crate::cam::thread::{NPT_SIZES, ThreadSeries, UN_SIZES, coarse_pitch, series_pitch};
use glam::DVec3;
use std::collections::{HashMap, HashSet};

/// A thread as the file specifies it.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct StepThreadSpec {
    pub series: ThreadSeries,
    /// Nominal Ø [mm] (NPT: the pipe OD).
    pub nominal_d: f64,
    pub pitch: f64,
    /// Pitch not in the file (a thread cylinder without text): the coarse
    /// / UNC pitch of the Ø.
    pub pitch_assumed: bool,
    /// „4X“ of the callout (1 without).
    pub count: u32,
    /// The callout text, if any.
    pub text: Option<String>,
    /// Tolerance class such as `6H` (shown only).
    pub class: Option<String>,
    /// `false`: a left-hand thread („LH“ in the callout).
    pub right_hand: bool,
}

/// Where a thread sits (file coordinates, mm).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct StepThreadSite {
    pub point: DVec3,
    pub dir: DVec3,
    /// Radius of the item: the hole face, or the thread cylinder (nominal).
    pub radius: f64,
    /// Thread length (thread cylinders), else `None`.
    pub length: Option<f64>,
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct StepThread {
    pub spec: StepThreadSpec,
    pub sites: Vec<StepThreadSite>,
}

#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct StepThreadScan {
    pub threads: Vec<StepThread>,
    /// What was found but not read, with the reason.
    pub skipped: Vec<String>,
    /// The file places parts (assembly): sites are placed per occurrence.
    pub assembly: bool,
}

impl StepThreadScan {
    /// Another scan's threads as well (a reason is listed once).
    pub fn take_in(&mut self, other: StepThreadScan) {
        self.threads.extend(other.threads);
        for s in other.skipped {
            if !self.skipped.contains(&s) {
                self.skipped.push(s);
            }
        }
        self.assembly |= other.assembly;
    }

    /// Sites into model coordinates (the pose the part was imported with).
    pub fn transform(&mut self, m: glam::DMat4) {
        for t in &mut self.threads {
            for s in &mut t.sites {
                s.point = m.transform_point3(s.point);
                s.dir = m.transform_vector3(s.dir).normalize_or_zero();
            }
        }
    }
}

/// Scan a STEP file (parts arranged by this program: with the threads of
/// their own files, [`crate::cad::arrange`]). `None`: not readable as text.
pub fn scan_file(path: &std::path::Path) -> Option<StepThreadScan> {
    let bytes = std::fs::read(path).ok()?;
    // STEP is ISO 8859-1 / ASCII; non-ASCII bytes only appear in strings.
    let text: String = bytes.iter().map(|&b| b as char).collect();
    let mut scan = scan_text(&text);
    if let Some(r) = crate::cad::arrange::record_of(path) {
        scan.take_in(r.threads);
    }
    Some(scan)
}

/// One entity: its type (`(` for a complex entity) and raw body.
struct Ent {
    ty: String,
    body: String,
}

struct Model {
    ents: HashMap<u64, Ent>,
    refs: HashMap<u64, Vec<u64>>,
    back: HashMap<u64, Vec<u64>>,
    /// Length unit in mm.
    unit: f64,
}

/// Split the DATA section into `#id = body` statements (`;` outside strings).
fn parse(text: &str) -> HashMap<u64, Ent> {
    let data = match text.find("DATA;") {
        Some(i) => &text[i + 5..],
        None => text,
    };
    let mut out = HashMap::new();
    let mut cur = String::new();
    let mut in_str = false;
    for c in data.chars() {
        if c == '\'' {
            in_str = !in_str; // '' (escaped quote) toggles twice
        }
        if c == ';' && !in_str {
            let s = cur.trim();
            if let Some(rest) = s.strip_prefix('#') {
                if let Some(eq) = rest.find('=') {
                    if let Ok(id) = rest[..eq].trim().parse::<u64>() {
                        let body: String = rest[eq + 1..].split_whitespace().collect::<Vec<_>>().join(" ");
                        let ty = if body.starts_with('(') {
                            "(".to_string()
                        } else {
                            body.split('(').next().unwrap_or("").trim().to_string()
                        };
                        out.insert(id, Ent { ty, body });
                    }
                }
            }
            if s.starts_with("ENDSEC") {
                break;
            }
            cur.clear();
            continue;
        }
        cur.push(c);
    }
    out
}

/// `#n` references outside strings, in order.
fn refs_of(body: &str) -> Vec<u64> {
    let mut v = Vec::new();
    let mut in_str = false;
    let b = body.as_bytes();
    let mut i = 0;
    while i < b.len() {
        let c = b[i];
        if c == b'\'' {
            in_str = !in_str;
        } else if c == b'#' && !in_str {
            let mut j = i + 1;
            while j < b.len() && b[j].is_ascii_digit() {
                j += 1;
            }
            if let Ok(n) = body[i + 1..j].parse() {
                v.push(n);
            }
            i = j;
            continue;
        }
        i += 1;
    }
    v
}

/// String literals of a body (`''` → `'`).
fn strings_of(body: &str) -> Vec<String> {
    let mut v = Vec::new();
    let mut cur: Option<String> = None;
    let mut chars = body.chars().peekable();
    while let Some(c) = chars.next() {
        match (&mut cur, c) {
            (None, '\'') => cur = Some(String::new()),
            (Some(s), '\'') => {
                if chars.peek() == Some(&'\'') {
                    chars.next();
                    s.push('\'');
                } else {
                    v.push(cur.take().unwrap());
                }
            }
            (Some(s), c) => s.push(c),
            (None, _) => {}
        }
    }
    v
}

/// Numbers outside strings and references (`#12` is not a number).
fn numbers_of(body: &str) -> Vec<f64> {
    let mut v = Vec::new();
    let mut in_str = false;
    let mut tok = String::new();
    let mut prev_hash = false;
    let flush = |tok: &mut String, prev_hash: bool, v: &mut Vec<f64>| {
        if !tok.is_empty() && !prev_hash {
            if let Ok(x) = tok.parse::<f64>() {
                v.push(x);
            }
        }
        tok.clear();
    };
    let mut hash_tok = false;
    // A digit right after a letter or `_` belongs to a name (AXIS2_…).
    let mut prev_word = false;
    for c in body.chars() {
        if c == '\'' {
            in_str = !in_str;
            continue;
        }
        if in_str {
            continue;
        }
        if c.is_ascii_digit() || c == '.' || c == '-' || c == '+' || ((c == 'E' || c == 'e') && !tok.is_empty()) {
            if tok.is_empty() {
                hash_tok = prev_hash || prev_word;
            }
            tok.push(c);
        } else {
            flush(&mut tok, hash_tok, &mut v);
            hash_tok = false;
        }
        prev_hash = c == '#';
        prev_word = c.is_ascii_alphabetic() || c == '_' || (prev_word && c.is_ascii_digit());
    }
    flush(&mut tok, hash_tok, &mut v);
    v
}

impl Model {
    fn new(text: &str) -> Self {
        let ents = parse(text);
        let mut refs = HashMap::new();
        let mut back: HashMap<u64, Vec<u64>> = HashMap::new();
        for (&id, e) in &ents {
            let r = refs_of(&e.body);
            for &t in &r {
                back.entry(t).or_default().push(id);
            }
            refs.insert(id, r);
        }
        for v in back.values_mut() {
            v.sort_unstable();
        }
        let mut m = Model { ents, refs, back, unit: 1.0 };
        m.unit = m.length_unit();
        m
    }

    fn ty(&self, id: u64) -> &str {
        self.ents.get(&id).map_or("", |e| e.ty.as_str())
    }

    fn body(&self, id: u64) -> &str {
        self.ents.get(&id).map_or("", |e| e.body.as_str())
    }

    fn refs(&self, id: u64) -> &[u64] {
        self.refs.get(&id).map_or(&[], |v| v.as_slice())
    }

    fn back(&self, id: u64) -> &[u64] {
        self.back.get(&id).map_or(&[], |v| v.as_slice())
    }

    /// Length unit [mm] of the global unit context (mm when unknown).
    fn length_unit(&self) -> f64 {
        let mut ids: Vec<_> = self.ents.keys().copied().collect();
        ids.sort_unstable();
        for id in ids {
            let b = self.body(id);
            let Some(i) = b.find("GLOBAL_UNIT_ASSIGNED_CONTEXT") else { continue };
            let close = b[i..].find(')').map_or(b.len(), |j| i + j);
            for u in refs_of(&b[i..close]) {
                let ub = self.body(u);
                if !ub.contains("LENGTH_UNIT") {
                    continue;
                }
                if ub.contains("CONVERSION_BASED_UNIT") {
                    let name = strings_of(ub).into_iter().next().unwrap_or_default().to_ascii_uppercase();
                    return match name.as_str() {
                        "INCH" => 25.4,
                        "FOOT" => 304.8,
                        _ => 1.0,
                    };
                }
                if ub.contains(".MILLI.") {
                    return 1.0;
                }
                if ub.contains(".CENTI.") {
                    return 10.0;
                }
                if ub.contains(".METRE.") {
                    return 1000.0;
                }
            }
        }
        1.0
    }

    fn vec3(&self, id: u64) -> Option<DVec3> {
        let n = numbers_of(self.body(id));
        (n.len() >= 3).then(|| DVec3::new(n[0], n[1], n[2]))
    }

    /// Axis placement → (origin mm, unit z).
    fn axis(&self, id: u64) -> Option<(DVec3, DVec3)> {
        if self.ty(id) != "AXIS2_PLACEMENT_3D" {
            return None;
        }
        let r = self.refs(id);
        let p = self.vec3(*r.first()?)? * self.unit;
        let z = r.get(1).and_then(|&d| self.vec3(d)).unwrap_or(DVec3::Z).normalize_or_zero();
        Some((p, z))
    }

    /// Axis placement → frame (local → representation), with its x axis.
    fn frame(&self, id: u64) -> Option<glam::DMat4> {
        if self.ty(id) != "AXIS2_PLACEMENT_3D" {
            return None;
        }
        let r = self.refs(id);
        let p = self.vec3(*r.first()?)? * self.unit;
        let z = r.get(1).and_then(|&d| self.vec3(d)).unwrap_or(DVec3::Z).normalize_or_zero();
        let xr = r.get(2).and_then(|&d| self.vec3(d)).unwrap_or_else(|| z.any_orthonormal_vector());
        let x = (xr - z * xr.dot(z)).normalize_or_zero();
        if z.length_squared() < 0.5 || x.length_squared() < 0.5 {
            return None;
        }
        let y = z.cross(x);
        Some(glam::DMat4::from_cols(x.extend(0.0), y.extend(0.0), z.extend(0.0), p.extend(1.0)))
    }

    /// A shape representation (the containers of geometry), not a
    /// relationship or a presentation.
    fn is_rep(&self, id: u64) -> bool {
        let t = self.ty(id);
        (t == "SHAPE_REPRESENTATION" || t.ends_with("_SHAPE_REPRESENTATION") || t == "CONSTRUCTIVE_GEOMETRY_REPRESENTATION")
            && t != "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION"
    }

    /// The representations holding an item (back through shells / breps /
    /// curve sets).
    fn reps_of_item(&self, item: u64) -> Vec<u64> {
        let (mut out, mut seen, mut front) = (Vec::new(), HashSet::new(), vec![item]);
        for _ in 0..8 {
            let mut next = Vec::new();
            for id in front {
                for &b in self.back(id) {
                    if !seen.insert(b) {
                        continue;
                    }
                    if self.is_rep(b) {
                        out.push(b);
                    } else if !self.ty(b).contains("RELATIONSHIP") && !self.ty(b).contains("USAGE") {
                        next.push(b);
                    }
                }
            }
            if next.is_empty() {
                break;
            }
            front = next;
        }
        out.sort_unstable();
        out.dedup();
        out
    }

    /// Representation relationships: (child rep, parent rep, child → parent
    /// transform; `None` = same frame). rep_1 is the component, rep_2 the
    /// assembly (CAx-IF assembly practice, as OCCT reads it); the transform
    /// moves transform_item_1 onto transform_item_2.
    /// Also returns the child reps of placements that cannot be read.
    fn rep_edges(&self) -> (Vec<(u64, u64, Option<glam::DMat4>)>, Vec<u64>) {
        let mut ids: Vec<u64> = self.ents.keys().copied().collect();
        ids.sort_unstable();
        let mut out = Vec::new();
        let mut unreadable = Vec::new();
        for id in ids {
            let (t, b) = (self.ty(id), self.body(id));
            if !(t.contains("REPRESENTATION_RELATIONSHIP") || (t == "(" && b.contains("REPRESENTATION_RELATIONSHIP"))) {
                continue;
            }
            let reps: Vec<u64> = self.refs(id).iter().copied().filter(|&r| self.is_rep(r)).collect();
            if reps.len() < 2 {
                continue;
            }
            let idt = self.refs(id).iter().copied().find(|&r| self.ty(r) == "ITEM_DEFINED_TRANSFORMATION");
            let tr = match idt {
                Some(i) => {
                    let r = self.refs(i);
                    match (r.first().and_then(|&a| self.frame(a)), r.get(1).and_then(|&a| self.frame(a))) {
                        (Some(f1), Some(f2)) => Some(f2 * f1.inverse()),
                        _ => {
                            unreadable.push(reps[0]);
                            continue;
                        }
                    }
                }
                None if b.contains("WITH_TRANSFORMATION") => {
                    // Other transform forms: not followed.
                    unreadable.push(reps[0]);
                    continue;
                }
                None => None,
            };
            out.push((reps[0], reps[1], tr));
        }
        (out, unreadable)
    }

    /// Representations in the same frame as `rep` (same-frame relationships).
    fn same_frame(&self, rep: u64, edges: &[(u64, u64, Option<glam::DMat4>)]) -> Vec<u64> {
        let (mut out, mut i) = (vec![rep], 0);
        while i < out.len() {
            let r = out[i];
            for &(c, p, t) in edges {
                if t.is_none() && (c == r || p == r) {
                    let o = if c == r { p } else { c };
                    if !out.contains(&o) {
                        out.push(o);
                    }
                }
            }
            i += 1;
        }
        out
    }

    /// Placements (representation → top) of a representation: one per path
    /// through the assembly; same-frame relationships are crossed both ways.
    fn placements(&self, rep: u64, edges: &[(u64, u64, Option<glam::DMat4>)], visited: &mut Vec<u64>, placed: &mut bool) -> Vec<glam::DMat4> {
        if visited.contains(&rep) || visited.len() > 32 {
            return Vec::new();
        }
        visited.push(rep);
        let mut out = Vec::new();
        for &(c, p, t) in edges {
            match t {
                Some(t) if c == rep => {
                    *placed = true;
                    for m in self.placements(p, edges, visited, placed) {
                        out.push(m * t);
                    }
                }
                None if c == rep || p == rep => {
                    let other = if c == rep { p } else { c };
                    out.extend(self.placements(other, edges, visited, placed));
                }
                _ => {}
            }
        }
        visited.pop();
        if out.is_empty() {
            out.push(glam::DMat4::IDENTITY);
        }
        out
    }

    /// Last number of a body (radius of CIRCLE / CYLINDRICAL_SURFACE).
    fn last_number(&self, id: u64) -> Option<f64> {
        numbers_of(self.body(id)).last().copied()
    }

    /// Site of a cylindrical face.
    fn face_site(&self, face: u64) -> Option<StepThreadSite> {
        let surf = *self.refs(face).iter().find(|&&s| self.ty(s) == "CYLINDRICAL_SURFACE")?;
        let (point, dir) = self.axis(*self.refs(surf).first()?)?;
        let radius = self.last_number(surf)? * self.unit;
        Some(StepThreadSite { point, dir, radius, length: None })
    }

    /// Site of a cosmetic thread curve set: the circle (axis, radius) and
    /// the longest line (length).
    fn curve_set_site(&self, set: u64) -> Option<StepThreadSite> {
        let mut circle = None;
        let mut length: Option<f64> = None;
        for &tc in self.refs(set) {
            let (basis, params) = if self.ty(tc) == "TRIMMED_CURVE" {
                let n = numbers_of(self.body(tc));
                (*self.refs(tc).first()?, n)
            } else {
                (tc, Vec::new())
            };
            match self.ty(basis) {
                "CIRCLE" if circle.is_none() => {
                    let (p, d) = self.axis(*self.refs(basis).first()?)?;
                    circle = Some((p, d, self.last_number(basis)? * self.unit));
                }
                "LINE" => {
                    // LINE('',P,VECTOR('',D,m)); trimmed by parameters t0, t1.
                    let v = self.refs(basis).get(1).copied();
                    let m = v.and_then(|v| self.last_number(v)).unwrap_or(1.0);
                    if params.len() >= 2 {
                        let l = (params[1] - params[0]).abs() * m * self.unit;
                        length = Some(length.map_or(l, |x: f64| x.max(l)));
                    }
                }
                _ => {}
            }
        }
        let (point, dir, radius) = circle?;
        Some(StepThreadSite { point, dir, radius, length })
    }

    /// Shape aspect and its children (composite groups, patterns).
    fn aspects(&self, sa: u64, out: &mut Vec<u64>, seen: &mut HashSet<u64>) {
        if !seen.insert(sa) {
            return;
        }
        out.push(sa);
        for &b in self.back(sa) {
            if self.ty(b) == "SHAPE_ASPECT_RELATIONSHIP" && self.refs(b).first() == Some(&sa) {
                if let Some(&child) = self.refs(b).get(1) {
                    self.aspects(child, out, seen);
                }
            }
        }
    }

    /// Geometric items of a semantic definition (dimension or shape aspect).
    fn items_of_definition(&self, def: u64) -> Vec<u64> {
        let sa = if self.ty(def).contains("SHAPE_ASPECT") { Some(def) } else { self.refs(def).first().copied() };
        let Some(sa) = sa else { return Vec::new() };
        let (mut aspects, mut seen) = (Vec::new(), HashSet::new());
        self.aspects(sa, &mut aspects, &mut seen);
        let mut items = Vec::new();
        for a in aspects {
            for &g in self.back(a) {
                if self.ty(g) == "GEOMETRIC_ITEM_SPECIFIC_USAGE" && self.refs(g).first() == Some(&a) {
                    if let Some(&item) = self.refs(g).last() {
                        items.push(item);
                    }
                }
            }
        }
        items
    }

    /// Definitions a text item belongs to: text → representation →
    /// property definition → callout (characterized item) → model item
    /// associations → definition.
    fn definitions_of_text(&self, text: u64) -> Vec<u64> {
        let mut defs = Vec::new();
        for &rep in self.back(text) {
            for &pdr in self.back(rep) {
                if self.ty(pdr) != "PROPERTY_DEFINITION_REPRESENTATION" {
                    continue;
                }
                let Some(&pd) = self.refs(pdr).first() else { continue };
                let Some(&target) = self.refs(pd).last() else { continue };
                let callout = if self.ty(target) == "CHARACTERIZED_ITEM_WITHIN_REPRESENTATION" {
                    self.refs(target).first().copied()
                } else {
                    None
                };
                match callout {
                    Some(c) => {
                        for &a in self.back(c) {
                            if self.ty(a).starts_with("DRAUGHTING_MODEL_ITEM_ASSOCIATION") {
                                if let Some(&d) = self.refs(a).first() {
                                    defs.push(d);
                                }
                            }
                        }
                    }
                    // The property may name the definition directly.
                    None if self.ty(target).contains("SHAPE_ASPECT") || self.ty(target).starts_with("DIMENSIONAL_") => defs.push(target),
                    None => {}
                }
            }
        }
        defs.sort_unstable();
        defs.dedup();
        defs
    }
}

/// Same axis line and radius (a cylinder split into two half faces).
fn same_site(a: &StepThreadSite, b: &StepThreadSite) -> bool {
    let d = b.point - a.point;
    a.dir.dot(b.dir).abs() > 0.9998 && (d - a.dir * d.dot(a.dir)).length() < 0.01 && (a.radius - b.radius).abs() < 1e-3
}

fn push_site(sites: &mut Vec<StepThreadSite>, s: StepThreadSite) {
    if let Some(o) = sites.iter_mut().find(|o| same_site(o, &s)) {
        if o.length.is_none() {
            o.length = s.length;
        }
    } else {
        sites.push(s);
    }
}

/// The site of an item in every placement of its part (single part: as in
/// the file). `Err`: an assembly whose placement for this item is unknown.
fn placed_sites(
    m: &Model,
    item: u64,
    site: StepThreadSite,
    (edges, unreadable): &(Vec<(u64, u64, Option<glam::DMat4>)>, Vec<u64>),
    assembly: bool,
) -> Result<Vec<StepThreadSite>, String> {
    if !assembly {
        return Ok(vec![site]);
    }
    let edges = edges.as_slice();
    let mut ms: Vec<glam::DMat4> = Vec::new();
    let mut placed = false;
    let reps = m.reps_of_item(item);
    // One occurrence of the part placed in a way not read: the part is not
    // matched at all (fail-closed, no partial guess).
    if reps.iter().any(|&r| m.same_frame(r, edges).iter().any(|x| unreadable.contains(x))) {
        return Err(t!("cad.thread.placement_unreadable", item = item));
    }
    for rep in reps {
        for x in m.placements(rep, edges, &mut Vec::new(), &mut placed) {
            if !ms.iter().any(|y| y.abs_diff_eq(x, 1e-9)) {
                ms.push(x);
            }
        }
    }
    if !placed {
        return Err(t!("cad.thread.placement_unknown", item = item));
    }
    Ok(ms
        .into_iter()
        .map(|x| StepThreadSite {
            point: x.transform_point3(site.point),
            dir: x.transform_vector3(site.dir).normalize_or_zero(),
            ..site
        })
        .collect())
}

pub fn scan_text(text: &str) -> StepThreadScan {
    let m = Model::new(text);
    let mut scan = StepThreadScan {
        assembly: m.ents.values().any(|e| e.ty == "NEXT_ASSEMBLY_USAGE_OCCURRENCE"),
        ..Default::default()
    };
    let edges = if scan.assembly { m.rep_edges() } else { (Vec::new(), Vec::new()) };
    let mut used_sets: HashSet<u64> = HashSet::new();
    let mut ids: Vec<u64> = m.ents.keys().copied().collect();
    ids.sort_unstable();
    // Weg A: callout texts. The same callout often has several texts (one
    // per presentation); one thread per definition set.
    let mut seen_defs: HashSet<Vec<u64>> = HashSet::new();
    for &id in &ids {
        if m.ty(id) != "DESCRIPTIVE_REPRESENTATION_ITEM" {
            continue;
        }
        let Some(raw) = strings_of(m.body(id)).into_iter().nth(1) else { continue };
        let Some(spec) = parse_designation(&raw) else { continue };
        let defs = m.definitions_of_text(id);
        if defs.is_empty() {
            scan.skipped.push(t!("cad.thread.no_geometry", text = clean(&raw)));
            continue;
        }
        if !seen_defs.insert(defs.clone()) {
            continue;
        }
        let mut sites = Vec::new();
        for d in defs {
            for item in m.items_of_definition(d) {
                let site = match m.ty(item) {
                    "ADVANCED_FACE" => m.face_site(item),
                    "GEOMETRIC_CURVE_SET" => {
                        used_sets.insert(item);
                        m.curve_set_site(item)
                    }
                    _ => None,
                };
                if let Some(s) = site {
                    match placed_sites(&m, item, s, &edges, scan.assembly) {
                        Ok(v) => v.into_iter().for_each(|s| push_site(&mut sites, s)),
                        Err(e) => scan.skipped.push(t!("cad.thread.skipped", text = clean(&raw), e = e)),
                    }
                }
            }
        }
        if sites.is_empty() {
            scan.skipped.push(t!("cad.thread.no_cylinder", text = clean(&raw)));
            continue;
        }
        scan.threads.push(StepThread { spec, sites });
    }
    // Weg B: cosmetic thread cylinders no text names.
    let inch = (m.unit - 25.4).abs() < 1e-9;
    for &id in &ids {
        if m.ty(id) != "GEOMETRIC_CURVE_SET" || used_sets.contains(&id) {
            continue;
        }
        let name = strings_of(m.body(id)).into_iter().next().unwrap_or_default();
        if !name.to_ascii_lowercase().contains("thread cylinder") {
            continue;
        }
        let Some(site) = m.curve_set_site(id) else {
            scan.skipped.push(t!("cad.thread.no_circle", text = name, id = id));
            continue;
        };
        let d = 2.0 * site.radius;
        // The pitch is not in the file: the coarse / UNC pitch of the Ø.
        let guess = if inch {
            series_pitch(ThreadSeries::Unc, d).map(|p| (ThreadSeries::Unc, p))
        } else {
            coarse_pitch((d * 1000.0).round() / 1000.0).map(|p| (ThreadSeries::Metric, p))
        };
        let Some((series, pitch)) = guess else {
            scan.skipped.push(t!("cad.thread.no_pitch", d = format!("{d:.3}")));
            continue;
        };
        let spec = StepThreadSpec { series, nominal_d: d, pitch, pitch_assumed: true, count: 1, text: None, class: None, right_hand: true };
        let same = |t: &StepThread| t.spec.text.is_none() && t.spec.pitch_assumed && t.spec.series == series && t.spec.nominal_d == d;
        let placed = match placed_sites(&m, id, site, &edges, scan.assembly) {
            Ok(v) => v,
            Err(e) => {
                scan.skipped.push(t!("cad.thread.skipped", text = name, e = e));
                continue;
            }
        };
        for site in placed {
            match scan.threads.iter_mut().find(|t| same(t)) {
                Some(t) => {
                    push_site(&mut t.sites, site);
                    t.spec.count = t.sites.len() as u32;
                }
                None => scan.threads.push(StepThread { spec: spec.clone(), sites: vec![site] }),
            }
        }
    }
    scan
}

/// Readable callout text (STEP control sequences out).
fn clean(raw: &str) -> String {
    let s = raw.replace("\\\\w", " ").replace("\\w", " ").replace("\\\\n", " ").replace("\\n", " ");
    let s = s.trim_start_matches("DIM").trim();
    s.split_whitespace().collect::<Vec<_>>().join(" ")
}

fn parse_num(s: &str) -> Option<(f64, usize)> {
    let end = s.char_indices().find(|(_, c)| !(c.is_ascii_digit() || *c == '.' || *c == ',')).map_or(s.len(), |(i, _)| i);
    let t = s[..end].trim_end_matches(['.', ',']);
    t.replace(',', ".").parse().ok().map(|x| (x, t.len()))
}

/// Count before a designation: „4X M12“, „2 XM3“, „4x“.
fn count_before(s: &str) -> u32 {
    let t = s.trim_end();
    let t = t.strip_suffix(['X', 'x', '×']).unwrap_or("").trim_end();
    let digits: String = t.chars().rev().take_while(|c| c.is_ascii_digit()).collect::<Vec<_>>().into_iter().rev().collect();
    digits.parse().unwrap_or(1).max(1)
}

/// Tolerance class after the designation: „-6H“, „ - 2B“.
fn class_after(s: &str) -> Option<String> {
    let t = s.trim_start().strip_prefix('-')?.trim_start();
    let c: String = t.chars().take_while(|c| c.is_ascii_alphanumeric()).collect();
    (c.len() >= 2 && c.chars().any(|c| c.is_ascii_alphabetic()) && c.chars().next().is_some_and(|c| c.is_ascii_digit())).then_some(c)
}

/// The callout names a left-hand thread: „LH“, „LEFT HAND“ or „LINKS…“
/// behind the designation (`M8x1.25-6H-LH`; up to the next thread in the
/// same text) or right before it (`LH M8`).
fn left_hand(before: &str, after: &str) -> bool {
    let words = |s: &str| -> Vec<String> { s.split(|c: char| !c.is_alphanumeric()).filter(|w| !w.is_empty()).map(str::to_uppercase).collect() };
    let named = |w: &[String]| {
        w.iter().any(|w| w == "LH" || w == "LEFTHAND" || w == "LINKS" || w == "LINKSGEWINDE")
            || w.windows(2).any(|p| p[0] == "LEFT" && p[1].starts_with("HAND"))
    };
    let next_thread = |w: &String| {
        let size = w.strip_prefix('M').is_some_and(|r| r.starts_with(|c: char| c.is_ascii_digit()));
        size || matches!(w.as_str(), "UNC" | "UNF" | "NPT")
    };
    let mut behind = words(after);
    if let Some(i) = behind.iter().position(next_thread) {
        behind.truncate(i);
    }
    let front = words(before);
    named(&behind) || named(&front[front.len().saturating_sub(1)..]) || (front.len() >= 2 && named(&front[front.len() - 2..]) && front[front.len() - 2] == "LEFT")
}

/// A thread designation inside a callout text: metric `M12x1.75` / `M12`
/// (coarse), Unified `1/4-20 UNC`, `#10-32 UNF`, pipe `1/8-27 NPT`.
pub fn parse_designation(raw: &str) -> Option<StepThreadSpec> {
    let s = raw.replace("\\\\w", " ").replace("\\w", " ").replace("\\\\n", " ").replace("\\n", " ");
    let text = Some(clean(raw));
    // Inch: the series word and the „size-TPI“ before it.
    for (word, series) in [("UNC", ThreadSeries::Unc), ("UNF", ThreadSeries::Unf), ("NPT", ThreadSeries::Npt)] {
        let Some(i) = s.find(word) else { continue };
        let before = s[..i].trim_end();
        let tok_start = before.rfind(char::is_whitespace).map_or(0, |k| k + 1);
        let tok = &before[tok_start..];
        let (size, tpi) = tok.rsplit_once('-')?;
        let tpi: f64 = tpi.trim().parse().ok()?;
        let d_inch = match series {
            ThreadSeries::Npt => NPT_SIZES.iter().find(|r| r.0 == size && (r.2 - tpi).abs() < 1e-9).map(|r| r.1)?,
            _ => UN_SIZES
                .iter()
                .find(|r| r.0 == size && (if series == ThreadSeries::Unc { r.2 } else { r.3 }) as f64 == tpi)
                .map(|r| r.1)?,
        };
        return Some(StepThreadSpec {
            series,
            nominal_d: d_inch * 25.4,
            pitch: 25.4 / tpi,
            pitch_assumed: false,
            count: count_before(&before[..tok_start]),
            text,
            class: class_after(&s[i + word.len()..]),
            right_hand: !left_hand(&before[..tok_start], &s[i + word.len()..]),
        });
    }
    // Metric: „M“ + Ø, not inside a word (an X of „2 XM3“ may precede).
    let b = s.as_bytes();
    for (i, _) in s.match_indices('M') {
        let prev = if i == 0 { b' ' } else { b[i - 1] };
        if prev.is_ascii_alphanumeric() && prev != b'X' && prev != b'x' {
            continue;
        }
        let Some((d, n)) = parse_num(&s[i + 1..]) else { continue };
        let rest = &s[i + 1 + n..];
        let r = rest.trim_start();
        let (pitch, after) = match r.strip_prefix(['x', 'X', '×', '*']) {
            Some(r2) => match parse_num(r2.trim_start()) {
                Some((p, m)) => (Some(p), &r2.trim_start()[m..]),
                None => (None, rest),
            },
            None => (None, rest),
        };
        let pitch = pitch.or_else(|| coarse_pitch(d))?;
        if !(d > 0.5 && pitch > 0.0 && pitch < 0.5 * d) {
            continue;
        }
        let head = &s[..i];
        return Some(StepThreadSpec {
            series: ThreadSeries::Metric,
            nominal_d: d,
            pitch,
            pitch_assumed: false,
            count: count_before(head),
            text,
            class: class_after(after),
            right_hand: !left_hand(head, after),
        });
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn designations() {
        let m = parse_designation("DIM\\\\w4X M12x1.75-6H").unwrap();
        assert_eq!((m.series, m.nominal_d, m.pitch, m.count, m.class.as_deref()), (ThreadSeries::Metric, 12.0, 1.75, 4, Some("6H")));
        assert_eq!(m.text.as_deref(), Some("4X M12x1.75-6H"));
        let m = parse_designation("DIM\\\\w2 XM3 x 0.5-6g").unwrap();
        assert_eq!((m.nominal_d, m.pitch, m.count, m.class.as_deref()), (3.0, 0.5, 2, Some("6g")));
        // Without pitch: the coarse pitch (ISO 261).
        assert_eq!(parse_designation("M8 THRU").map(|m| m.pitch), Some(1.25));
        let u = parse_designation("3X 1/4-20 UNC-2B").unwrap();
        assert_eq!((u.series, u.count, u.class.as_deref()), (ThreadSeries::Unc, 3, Some("2B")));
        assert!((u.nominal_d - 6.35).abs() < 1e-9 && (u.pitch - 1.27).abs() < 1e-9);
        let n = parse_designation("1/8-27 NPT").unwrap();
        assert_eq!(n.series, ThreadSeries::Npt);
        assert!((n.nominal_d - 0.405 * 25.4).abs() < 1e-9);
        // Left-hand threads, and what only looks like one.
        for t in ["M8x1.25-LH", "M8x1.25-6H-LH", "4X M8 LH", "M8x1.25LH", "1/4-20 UNC-2B-LH", "M10 LEFT HAND", "LH M8", "M8 LINKSGEWINDE"] {
            assert!(!parse_designation(t).unwrap().right_hand, "{t}");
        }
        for t in ["M8x1.25-6H", "1/4-20 UNC-2B", "M8 LEFT SIDE", "M8x1.25 / M10-LH", "M8 THRU", "1/8-27 NPT"] {
            assert!(parse_designation(t).unwrap().right_hand, "{t}");
        }
        // Not threads: words with M, plain diameters, unknown sizes.
        for t in ["MATERIAL: 6061", "Ø6 ±0.15", "NOTES (UNLESS OTHERWISE SPECIFIED)", "3/16-20 UNC", "SUM 3"] {
            assert!(parse_designation(t).is_none(), "{t}");
        }
    }

    /// A minimal AP242 chain (as in NIST CTC 04): text → callout →
    /// dimension → pattern → shape aspects → thread cylinders; one more
    /// cylinder without text; an inch unit.
    fn fixture(unit: &str) -> String {
        format!(
            "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n\
#1=({unit});\n\
#2=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1)) REPRESENTATION_CONTEXT('',''));\n\
#10=CARTESIAN_POINT('',(10.,20.,0.));\n#11=DIRECTION('',(0.,0.,1.));\n#12=DIRECTION('',(1.,0.,0.));\n\
#13=AXIS2_PLACEMENT_3D('',#10,#11,#12);\n#14=CIRCLE('',#13,6.0);\n\
#15=TRIMMED_CURVE('',#14,(PARAMETER_VALUE(0.0)),(PARAMETER_VALUE(4.71)),.T.,.PARAMETER.);\n\
#16=DIRECTION('',(0.,0.,-1.));\n#17=VECTOR('',#16,1.0);\n#18=CARTESIAN_POINT('',(16.,20.,0.));\n#19=LINE('',#18,#17);\n\
#20=TRIMMED_CURVE('',#19,(PARAMETER_VALUE(0.0)),(PARAMETER_VALUE(25.0)),.T.,.PARAMETER.);\n\
#21=GEOMETRIC_CURVE_SET('Thread Cylinder.1',(#15,#20));\n\
#30=SHAPE_ASPECT('Position.3',$,#99,.T.);\n#31=COMPOSITE_GROUP_SHAPE_ASPECT('Position.3','pattern',#99,.T.);\n\
#32=SHAPE_ASPECT_RELATIONSHIP('Position.3','',#31,#30);\n#33=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#30,#98,#21);\n\
#34=DIMENSIONAL_SIZE(#31,'diameter');\n#35=DRAUGHTING_CALLOUT('Linear Size.5',(#97));\n\
#36=DRAUGHTING_MODEL_ITEM_ASSOCIATION('','',#34,#96,#35);\n#37=CHARACTERIZED_ITEM_WITHIN_REPRESENTATION('','',#35,#96);\n\
#38=PROPERTY_DEFINITION('pmi validation property','',#37);\n\
#39=DESCRIPTIVE_REPRESENTATION_ITEM('equivalent unicode string','DIM\\\\w1X M12x1.75-6H');\n\
#40=REPRESENTATION('',(#39),#2);\n#41=PROPERTY_DEFINITION_REPRESENTATION(#38,#40);\n\
#50=CARTESIAN_POINT('',(50.,20.,0.));\n#51=AXIS2_PLACEMENT_3D('',#50,#11,#12);\n#52=CIRCLE('',#51,4.0);\n\
#53=TRIMMED_CURVE('',#52,(PARAMETER_VALUE(0.0)),(PARAMETER_VALUE(1.0)),.T.,.PARAMETER.);\n\
#54=GEOMETRIC_CURVE_SET('Thread Cylinder.1',(#53));\n\
ENDSEC;\nEND-ISO-10303-21;\n"
        )
    }

    #[test]
    fn callout_chain_and_bare_cylinders() {
        let s = scan_text(&fixture("LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.)"));
        assert!(!s.assembly && s.skipped.is_empty(), "{:?}", s.skipped);
        assert_eq!(s.threads.len(), 2, "{:?}", s.threads);
        let a = &s.threads[0];
        assert_eq!((a.spec.nominal_d, a.spec.pitch, a.spec.pitch_assumed), (12.0, 1.75, false));
        assert_eq!(a.sites.len(), 1);
        let site = a.sites[0];
        assert!((site.point - DVec3::new(10.0, 20.0, 0.0)).length() < 1e-12 && site.radius == 6.0 && site.length == Some(25.0));
        // The cylinder without text: Ø8 → M8×1.25 assumed.
        let b = &s.threads[1];
        assert_eq!((b.spec.nominal_d, b.spec.pitch, b.spec.pitch_assumed, b.spec.text.clone()), (8.0, 1.25, true, None));
        // Inch file: positions and radii × 25.4; the bare Ø8 inch cylinder fits no UNC size → skipped.
        let s = scan_text(&fixture("LENGTH_UNIT() NAMED_UNIT(*) CONVERSION_BASED_UNIT('INCH',#9)"));
        assert!((s.threads[0].sites[0].radius - 6.0 * 25.4).abs() < 1e-9);
        assert_eq!(s.threads.len(), 1);
        assert!(s.skipped.iter().any(|w| w.contains("ohne Steigung")), "{:?}", s.skipped);
        // A text without geometry link: listed, not guessed.
        let t = scan_text("DATA;\n#1=DESCRIPTIVE_REPRESENTATION_ITEM('equivalent unicode string','M6x1');\n#2=REPRESENTATION('',(#1),#3);\nENDSEC;");
        assert!(t.threads.is_empty() && t.skipped.len() == 1, "{t:?}");
    }

    /// The NIST AP242 test models (testdata/nist).
    #[test]
    fn nist_models() {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/nist");
        let ctc = scan_file(&dir.join("nist_ctc_04_asme1_ap242-e1.stp")).unwrap();
        let summary: Vec<_> = ctc.threads.iter().map(|t| (t.spec.nominal_d, t.spec.pitch, t.spec.pitch_assumed, t.sites.len())).collect();
        eprintln!("CTC04 {summary:?} skipped {:?}", ctc.skipped);
        let m12 = ctc.threads.iter().find(|t| t.spec.text.as_deref() == Some("4X M12x1.75-6H")).expect("M12 callout");
        assert_eq!((m12.spec.count, m12.sites.len(), m12.spec.class.as_deref()), (4, 4, Some("6H")));
        assert!(m12.sites.iter().all(|s| s.radius == 6.0 && s.length == Some(25.0)));
        let m8 = ctc.threads.iter().find(|t| t.spec.pitch_assumed).expect("bare cylinders");
        assert_eq!((m8.spec.nominal_d, m8.spec.pitch, m8.sites.len()), (8.0, 1.25, 12));
        let stc = scan_file(&dir.join("nist_stc_10_asme1_ap242-e2.stp")).unwrap();
        let summary: Vec<_> = stc.threads.iter().map(|t| (t.spec.text.clone(), t.sites.len(), t.sites.iter().map(|s| s.radius).collect::<Vec<_>>())).collect();
        eprintln!("STC10 {summary:?} skipped {:?}", stc.skipped);
        assert!(!stc.threads.is_empty());
        for t in &stc.threads {
            assert_eq!((t.spec.nominal_d, t.spec.pitch, t.spec.count), (3.0, 0.5, 2));
            // Hole faces at the nominal Ø3; two holes per callout.
            assert_eq!(t.sites.len(), 2, "{:?}", t.sites);
            assert!(t.sites.iter().all(|s| (s.radius - 1.5).abs() < 1e-9));
        }
    }
}
