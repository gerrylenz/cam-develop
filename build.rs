//! Compile local OCCT helpers (exact cylinder Radius/Axis/depth).
//! Also emits build identity: number, time, git, fingerprint, rustc, OCCT, profile.

use std::env;
use std::path::{Path, PathBuf};
use std::process::Command;

fn main() {
    #[cfg(windows)]
    embed_windows_icon();
    // windows-gnu: libstdc++ into the exe (link-cplusplus is off, Cargo.toml),
    // so it runs without MinGW on the PATH.
    if env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("windows")
        && env::var("CARGO_CFG_TARGET_ENV").as_deref() == Ok("gnu")
    {
        // As link args they come after the rlibs (OCCT) that need them; the C
        // runtime follows libstdc++ as in g++'s own link line (libmsvcrt.a
        // is the UCRT in UCRT toolchains).
        for arg in ["-Wl,-Bstatic", "-lstdc++", "-lwinpthread", "-lgcc_eh", "-lgcc", "-Wl,-Bdynamic", "-lmingwex", "-lmsvcrt", "-lkernel32"] {
            println!("cargo:rustc-link-arg={arg}");
        }
        // LLD, where scripts/occt-env.sh found it.
        println!("cargo:rerun-if-env-changed=CAM_LLD_DIR");
        if let Ok(dir) = env::var("CAM_LLD_DIR") {
            println!("cargo:rustc-link-arg=-B{dir}");
            println!("cargo:rustc-link-arg=-fuse-ld=lld");
            // The 2 MB stack of the GNU linker; LLD gives 1 MB.
            println!("cargo:rustc-link-arg=-Wl,--stack,2097152");
        }
    }
    emit_build_number();
    let (include_dir, library_dir) = find_occt();
    emit_build_provenance(&include_dir);

    println!("cargo:rerun-if-changed=src/cad/occt_cyl.rs");
    println!("cargo:rerun-if-changed=native/occt_cyl.hxx");
    println!("cargo:rerun-if-changed=native/occt_cyl_bridge.hxx");
    println!("cargo:rerun-if-changed=native/occt_topo.hxx");
    println!("cargo:rerun-if-changed=native/occt_point_class.hxx");
    println!("cargo:rerun-if-changed=native/occt_extrema.hxx");
    println!("cargo:rerun-if-changed=native/occt_bnd.hxx");
    println!("cargo:rerun-if-changed=native/occt_finish.hxx");
    println!("cargo:rerun-if-changed=native/occt_mesh.hxx");
    println!("cargo:rerun-if-changed=native/occt_edges.hxx");
    println!("cargo:rerun-if-env-changed=OCCT_ROOT");
    println!("cargo:rerun-if-env-changed=CARGO_TARGET_DIR");
    cxx_build::bridge("src/cad/occt_cyl.rs")
        .std("c++17")
        .include(&include_dir)
        .include("native")
        .flag_if_supported("-Wno-unused-parameter")
        // OCCT 8 marks the TopTools_*/TColStd_* collection headers deprecated.
        .define("OCCT_NO_DEPRECATED", None)
        // M_PI & co.: MinGW hides them under strict -std=c++17.
        .define("_USE_MATH_DEFINES", None)
        .flag_if_supported("-Wno-deprecated-declarations")
        .compile("cam_occt_cyl");

    println!("cargo:rustc-link-search=native={}", library_dir.display());
    // Same toolkit set as opencascade-sys — needed for Geom_CylindricalSurface symbols.
    // TKBO: BRepAlgoAPI_Section (Phase 14.0 finishing).
    for lib in [
        "TKMath",
        "TKernel",
        "TKG2d",
        "TKG3d",
        "TKGeomBase",
        "TKBRep",
        "TKGeomAlgo",
        "TKTopAlgo",
        "TKBO",
        "TKPrim",
        "TKShHealing",
        "TKBool",
        // Phase 14.35.2: BRepMesh_IncrementalMesh in the project bridge.
        "TKMesh",
    ] {
        println!("cargo:rustc-link-lib=static={lib}");
    }
}

/// The app logo as the exe icon (Explorer, desktop, pinned taskbar entries).
/// The .ico is made by `cargo test --release make_app_logo_ico -- --ignored`.
#[cfg(windows)]
fn embed_windows_icon() {
    const ICO: &str = "assets/icons/app_logo.ico";
    println!("cargo:rerun-if-changed={ICO}");
    if env::var("CARGO_CFG_TARGET_OS").as_deref() != Ok("windows") {
        return;
    }
    if !Path::new(ICO).exists() {
        println!("cargo:warning={ICO} missing: the exe gets no icon");
        return;
    }
    let mut res = winresource::WindowsResource::new();
    res.set_icon(ICO);
    res.compile().expect("embed the Windows exe icon");
}

/// Local cache dir for build artifacts (never the NFS source tree).
fn local_cache_dir() -> PathBuf {
    env::var_os("XDG_CACHE_HOME")
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            // Windows outside Git Bash has no HOME, only USERPROFILE.
            let home = env::var_os("HOME").or_else(|| env::var_os("USERPROFILE"));
            PathBuf::from(home.unwrap_or_else(|| ".".into())).join(".cache")
        })
        .join("cam-develop")
}

/// Monotonic build number + timestamp baked via `env!("CAM_BUILD_*")`.
///
/// Prefer values from `scripts/build.sh` (increments every install).
/// Otherwise bump the local counter when this build script actually runs.
fn emit_build_number() {
    println!("cargo:rerun-if-env-changed=CAM_BUILD_NUMBER");
    println!("cargo:rerun-if-env-changed=CAM_BUILD_TIME");
    let cache = local_cache_dir();
    let counter_path = cache.join("build_number");
    let stamp_path = cache.join("build_number.stamp");
    println!("cargo:rerun-if-changed={}", stamp_path.display());

    // Counts up per build and starts again at 0 when major.minor changes
    // (0.3.x → 0.4.0) — like scripts/build.sh.
    let series_path = cache.join("build_number.series");
    let series = format!(
        "{}.{}",
        env::var("CARGO_PKG_VERSION_MAJOR").unwrap_or_default(),
        env::var("CARGO_PKG_VERSION_MINOR").unwrap_or_default()
    );
    let num = match env::var("CAM_BUILD_NUMBER") {
        Ok(s) => s.trim().parse::<u64>().unwrap_or(0),
        Err(_) => {
            let same_series = std::fs::read_to_string(&series_path).is_ok_and(|s| s.trim() == series);
            let cur = std::fs::read_to_string(&counter_path)
                .ok()
                .and_then(|s| s.trim().parse::<u64>().ok());
            match cur {
                Some(n) if same_series => n.saturating_add(1),
                _ => 0,
            }
        }
    };
    let _ = std::fs::create_dir_all(&cache);
    let _ = std::fs::write(&series_path, format!("{series}\n"));

    let time = env::var("CAM_BUILD_TIME")
        .ok()
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
        .unwrap_or_else(local_build_time);

    let _ = std::fs::create_dir_all(&cache);
    let _ = std::fs::write(&counter_path, format!("{num}\n"));
    let _ = std::fs::write(&stamp_path, format!("{num} {time}\n"));

    println!("cargo:rustc-env=CAM_BUILD_NUMBER={num}");
    println!("cargo:rustc-env=CAM_BUILD_TIME={time}");
}

/// Git + source fingerprint + toolchain/OCCT/profile identity (metadata only).
fn emit_build_provenance(occt_include: &Path) {
    println!("cargo:rerun-if-env-changed=CAM_GIT_COMMIT");
    println!("cargo:rerun-if-env-changed=CAM_GIT_BRANCH");
    println!("cargo:rerun-if-env-changed=CAM_GIT_DIRTY");
    println!("cargo:rerun-if-env-changed=CAM_SOURCE_FINGERPRINT");
    println!("cargo:rerun-if-env-changed=CAM_OCCT_VERSION");

    let manifest = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap_or_else(|| ".".into()));
    let (commit, branch, dirty) = git_identity(&manifest);
    let fingerprint = source_fingerprint(&manifest, &commit, dirty);
    let rustc = rustc_version();
    let occt = occt_version(occt_include);
    let profile = env::var("PROFILE").unwrap_or_else(|_| "unknown".into());

    println!("cargo:rustc-env=CAM_GIT_COMMIT={commit}");
    println!("cargo:rustc-env=CAM_GIT_BRANCH={branch}");
    println!(
        "cargo:rustc-env=CAM_GIT_DIRTY={}",
        if dirty { "true" } else { "false" }
    );
    println!("cargo:rustc-env=CAM_SOURCE_FINGERPRINT={fingerprint}");
    println!("cargo:rustc-env=CAM_RUSTC_VERSION={rustc}");
    println!("cargo:rustc-env=CAM_OCCT_VERSION={occt}");
    println!("cargo:rustc-env=CAM_BUILD_PROFILE={profile}");
}

fn git_identity(manifest: &Path) -> (String, String, bool) {
    let commit = env::var("CAM_GIT_COMMIT")
        .ok()
        .filter(|s| !s.is_empty())
        .or_else(|| git_out(manifest, &["rev-parse", "HEAD"]))
        .unwrap_or_else(|| "unknown".into());
    let branch = env::var("CAM_GIT_BRANCH")
        .ok()
        .filter(|s| !s.is_empty())
        .or_else(|| git_out(manifest, &["rev-parse", "--abbrev-ref", "HEAD"]))
        .unwrap_or_else(|| "unknown".into());
    let dirty = match env::var("CAM_GIT_DIRTY") {
        Ok(s) => matches!(s.trim(), "1" | "true" | "yes" | "dirty"),
        Err(_) => {
            // Empty porcelain = clean. `git_out` maps empty stdout to None, so do not
            // reuse it here (that would falsely mark every clean tree as dirty).
            match Command::new("git")
                .args(["status", "--porcelain"])
                .current_dir(manifest)
                .output()
            {
                Ok(out) if out.status.success() => {
                    !String::from_utf8_lossy(&out.stdout).trim().is_empty()
                }
                _ => true, // git unavailable / failed → do not claim clean
            }
        }
    };
    (commit, branch, dirty)
}

fn git_out(manifest: &Path, args: &[&str]) -> Option<String> {
    let out = Command::new("git")
        .args(args)
        .current_dir(manifest)
        .output()
        .ok()?;
    if !out.status.success() {
        return None;
    }
    let s = String::from_utf8_lossy(&out.stdout).trim().to_string();
    if s.is_empty() { None } else { Some(s) }
}

fn source_fingerprint(manifest: &Path, commit: &str, dirty: bool) -> String {
    if let Ok(s) = env::var("CAM_SOURCE_FINGERPRINT") {
        if !s.trim().is_empty() {
            return s.trim().to_string();
        }
    }
    // Prefer git tree id when clean — exact, cheap, reproducible.
    if !dirty {
        if let Some(tree) = git_out(manifest, &["rev-parse", "HEAD^{tree}"]) {
            return format!("git-tree:{tree}");
        }
    }
    // Dirty (or no git): hash tracked paths + working-tree bytes for dirty paths.
    let mut entries: Vec<String> = Vec::new();
    entries.push(format!("commit:{commit}"));
    entries.push(format!("dirty:{dirty}"));
    if let Some(porcelain) = git_out(manifest, &["status", "--porcelain"]) {
        for line in porcelain.lines() {
            entries.push(format!("status:{line}"));
        }
    }
    if let Some(files) = git_out(manifest, &["ls-files", "-z"]) {
        let mut paths: Vec<&str> = files.split('\0').filter(|p| !p.is_empty()).collect();
        paths.sort_unstable();
        for p in paths {
            if !(p.ends_with(".rs")
                || p.ends_with(".toml")
                || p.ends_with(".hxx")
                || p.ends_with(".h")
                || p.ends_with(".cpp")
                || p.ends_with(".wgsl")
                || p.ends_with(".sh"))
            {
                continue;
            }
            let full = manifest.join(p);
            match std::fs::read(&full) {
                Ok(bytes) => entries.push(format!("{p}={}", hex_sha256(&bytes))),
                Err(_) => entries.push(format!("{p}=MISSING")),
            }
        }
    }
    entries.sort();
    format!("sha256:{}", hex_sha256(entries.join("\n").as_bytes()))
}

fn hex_sha256(bytes: &[u8]) -> String {
    // Minimal SHA-256 (FIPS 180-4) — avoid extra build-dependencies.
    fn rotr(x: u32, n: u32) -> u32 {
        (x >> n) | (x << (32 - n))
    }
    let mut h: [u32; 8] = [
        0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab,
        0x5be0cd19,
    ];
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4,
        0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe,
        0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f,
        0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7,
        0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc,
        0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
        0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116,
        0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
        0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7,
        0xc67178f2,
    ];
    let bit_len = (bytes.len() as u64) * 8;
    let mut msg = bytes.to_vec();
    msg.push(0x80);
    while (msg.len() % 64) != 56 {
        msg.push(0);
    }
    msg.extend_from_slice(&bit_len.to_be_bytes());
    for chunk in msg.chunks_exact(64) {
        let mut w = [0u32; 64];
        for i in 0..16 {
            w[i] = u32::from_be_bytes([
                chunk[i * 4],
                chunk[i * 4 + 1],
                chunk[i * 4 + 2],
                chunk[i * 4 + 3],
            ]);
        }
        for i in 16..64 {
            let s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
            let s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16]
                .wrapping_add(s0)
                .wrapping_add(w[i - 7])
                .wrapping_add(s1);
        }
        let mut a = h[0];
        let mut b = h[1];
        let mut c = h[2];
        let mut d = h[3];
        let mut e = h[4];
        let mut f = h[5];
        let mut g = h[6];
        let mut hh = h[7];
        for i in 0..64 {
            let s1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
            let ch = (e & f) ^ ((!e) & g);
            let t1 = hh
                .wrapping_add(s1)
                .wrapping_add(ch)
                .wrapping_add(K[i])
                .wrapping_add(w[i]);
            let s0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
            let maj = (a & b) ^ (a & c) ^ (b & c);
            let t2 = s0.wrapping_add(maj);
            hh = g;
            g = f;
            f = e;
            e = d.wrapping_add(t1);
            d = c;
            c = b;
            b = a;
            a = t1.wrapping_add(t2);
        }
        h[0] = h[0].wrapping_add(a);
        h[1] = h[1].wrapping_add(b);
        h[2] = h[2].wrapping_add(c);
        h[3] = h[3].wrapping_add(d);
        h[4] = h[4].wrapping_add(e);
        h[5] = h[5].wrapping_add(f);
        h[6] = h[6].wrapping_add(g);
        h[7] = h[7].wrapping_add(hh);
    }
    h.iter().map(|x| format!("{x:08x}")).collect()
}

fn rustc_version() -> String {
    Command::new("rustc")
        .arg("-V")
        .output()
        .ok()
        .and_then(|o| {
            if o.status.success() {
                Some(String::from_utf8_lossy(&o.stdout).trim().to_string())
            } else {
                None
            }
        })
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| "unknown".into())
}

fn occt_version(include_dir: &Path) -> String {
    if let Ok(s) = env::var("CAM_OCCT_VERSION") {
        if !s.trim().is_empty() {
            return s.trim().to_string();
        }
    }
    let hdr = include_dir.join("Standard_Version.hxx");
    if let Ok(text) = std::fs::read_to_string(&hdr) {
        for line in text.lines() {
            let line = line.trim();
            if let Some(rest) = line.strip_prefix("#define OCC_VERSION_COMPLETE") {
                let v = rest.trim().trim_matches('"');
                if !v.is_empty() {
                    return v.to_string();
                }
            }
        }
    }
    "unknown".into()
}

fn local_build_time() -> String {
    // Prefer `date` so we don't pull chrono into build-dependencies.
    if let Ok(out) = std::process::Command::new("date")
        .args(["+%d.%m.%Y %H:%M"])
        .output()
    {
        if out.status.success() {
            let s = String::from_utf8_lossy(&out.stdout).trim().to_string();
            if !s.is_empty() {
                return s;
            }
        }
    }
    "unbekannt".into()
}

fn find_occt() -> (PathBuf, PathBuf) {
    if let Ok(root) = env::var("OCCT_ROOT") {
        let root = PathBuf::from(root);
        let inc = root.join("include");
        let lib = root.join("lib");
        if inc.is_dir() && lib.is_dir() {
            return (inc, lib);
        }
    }

    let target = env::var_os("CARGO_TARGET_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap()).join("target")
        });

    for profile in ["release", "debug"] {
        let base = target.join(profile).join("OCCT");
        let inc = base.join("include");
        let lib = base.join("lib");
        if inc.is_dir() && lib.is_dir() {
            return (inc, lib);
        }
    }

    // Fallback: opencascade-sys OUT occ_info from a prior build.
    if let Ok(manifest) = env::var("CARGO_MANIFEST_DIR") {
        let build = Path::new(&manifest).join("target/release/build");
        if let Ok(entries) = std::fs::read_dir(&build) {
            for ent in entries.flatten() {
                let name = ent.file_name();
                let name = name.to_string_lossy();
                if !name.starts_with("opencascade-sys") {
                    continue;
                }
                let info = ent.path().join("out/share/occ_info.txt");
                if let Some(pair) = parse_occ_info(&info) {
                    return pair;
                }
            }
        }
    }

    panic!(
        "OCCT not found. Build once with opencascade (builtin) or set OCCT_ROOT. \
         Looked under CARGO_TARGET_DIR={{release,debug}}/OCCT"
    );
}

fn parse_occ_info(path: &Path) -> Option<(PathBuf, PathBuf)> {
    let text = std::fs::read_to_string(path).ok()?;
    let mut include_dir = None;
    let mut library_dir = None;
    for line in text.lines() {
        if let Some((k, v)) = line.split_once('=') {
            match k {
                "INCLUDE_DIR" => include_dir = Some(PathBuf::from(v)),
                "LIBRARY_DIR" => library_dir = Some(PathBuf::from(v)),
                _ => {}
            }
        }
    }
    match (include_dir, library_dir) {
        (Some(i), Some(l)) if i.is_dir() && l.is_dir() => Some((i, l)),
        _ => None,
    }
}
