//! Rigid transformations of added data, and keeping the archived source
//! records consistent with them.
//!
//! Data that is not registered to the cloud is aligned by a rigid transform
//! T (rotation + translation, world → world) found interactively. The render
//! points are simply moved; what takes care is the archive, which must
//! export back to the source format AT THE ALIGNED POSITION:
//!
//!   • LAS: coordinates live inside each verbatim record as integers with the
//!     header's scale and offset. They are recomputed from the record itself
//!     (exact doubles, no float round trip) under a new offset, T·(old
//!     offset) — which keeps every integer's magnitude what it was — and the
//!     header blob gets the new offset. Requantising costs at most half a
//!     scale step, the precision the file declares anyway.
//!
//!   • E57: records hold scanner-local coordinates and each scan a pose; the
//!     pose becomes T·pose and the records stay untouched, bit for bit.
//!     Image poses move the same way.
//!
//!   • CRS: the aligned data now lives in the cloud's coordinate system, so
//!     its own CRS declaration is replaced by the cloud's (or dropped).

use crate::ctx::Result;
use serde_json::{json, Value};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rigid {
    pub r: [[f64; 3]; 3],
    pub t: [f64; 3],
}

impl Rigid {
    pub const IDENTITY: Rigid = Rigid { r: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], t: [0.0; 3] };

    /// From a row-major 4×4 matrix; refuses anything that is not a proper
    /// rigid motion (orthonormal rotation with det +1, last row 0 0 0 1).
    pub fn from_matrix(m: &[f64; 16]) -> Result<Rigid> {
        if m.iter().any(|v| !v.is_finite()) {
            return Err("The transformation contains non-finite values".into());
        }
        let r = [[m[0], m[1], m[2]], [m[4], m[5], m[6]], [m[8], m[9], m[10]]];
        let t = [m[3], m[7], m[11]];
        if m[12].abs() > 1e-9 || m[13].abs() > 1e-9 || m[14].abs() > 1e-9 || (m[15] - 1.0).abs() > 1e-9 {
            return Err("The transformation is not affine (last row must be 0 0 0 1)".into());
        }
        for i in 0..3 {
            for j in 0..3 {
                let d: f64 = (0..3).map(|k| r[i][k] * r[j][k]).sum();
                let want = if i == j { 1.0 } else { 0.0 };
                if (d - want).abs() > 1e-6 {
                    return Err("The transformation is not rigid (its rotation part is not orthonormal)".into());
                }
            }
        }
        if det3(&r) < 0.0 {
            return Err("The transformation mirrors the data (rotation determinant −1)".into());
        }
        Ok(Rigid { r, t })
    }

    pub fn to_matrix(&self) -> [f64; 16] {
        let r = &self.r;
        [r[0][0], r[0][1], r[0][2], self.t[0], r[1][0], r[1][1], r[1][2], self.t[1], r[2][0], r[2][1], r[2][2], self.t[2], 0.0, 0.0, 0.0, 1.0]
    }

    pub fn is_identity(&self) -> bool {
        *self == Rigid::IDENTITY
    }

    pub fn apply(&self, p: [f64; 3]) -> [f64; 3] {
        let r = &self.r;
        [
            r[0][0] * p[0] + r[0][1] * p[1] + r[0][2] * p[2] + self.t[0],
            r[1][0] * p[0] + r[1][1] * p[1] + r[1][2] * p[2] + self.t[1],
            r[2][0] * p[0] + r[2][1] * p[1] + r[2][2] * p[2] + self.t[2],
        ]
    }

    /// self ∘ other (other first).
    pub fn compose(&self, o: &Rigid) -> Rigid {
        let mut r = [[0.0; 3]; 3];
        for (i, row) in r.iter_mut().enumerate() {
            for (j, v) in row.iter_mut().enumerate() {
                *v = (0..3).map(|k| self.r[i][k] * o.r[k][j]).sum();
            }
        }
        Rigid { r, t: self.apply(o.t) }
    }

    /// From an E57 pose: unit quaternion (w, x, y, z) and translation.
    pub fn from_pose(q: [f64; 4], t: [f64; 3]) -> Rigid {
        let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
        let (w, x, y, z) = if n > 0.0 { (q[0] / n, q[1] / n, q[2] / n, q[3] / n) } else { (1.0, 0.0, 0.0, 0.0) };
        Rigid {
            r: [
                [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
                [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
                [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
            ],
            t,
        }
    }

    /// The rotation as a unit quaternion (w, x, y, z), w ≥ 0.
    pub fn quaternion(&self) -> [f64; 4] {
        let m = &self.r;
        let tr = m[0][0] + m[1][1] + m[2][2];
        let q = if tr > 0.0 {
            let s = (tr + 1.0).sqrt() * 2.0;
            [0.25 * s, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s]
        } else if m[0][0] > m[1][1] && m[0][0] > m[2][2] {
            let s = (1.0 + m[0][0] - m[1][1] - m[2][2]).sqrt() * 2.0;
            [(m[2][1] - m[1][2]) / s, 0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s]
        } else if m[1][1] > m[2][2] {
            let s = (1.0 + m[1][1] - m[0][0] - m[2][2]).sqrt() * 2.0;
            [(m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s]
        } else {
            let s = (1.0 + m[2][2] - m[0][0] - m[1][1]).sqrt() * 2.0;
            [(m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s]
        };
        let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
        let sgn = if q[0] < 0.0 { -1.0 } else { 1.0 };
        [sgn * q[0] / n, sgn * q[1] / n, sgn * q[2] / n, sgn * q[3] / n]
    }

    /// Parses "m00 m01 … m33" (16 numbers, row-major; commas or spaces).
    pub fn parse(s: &str) -> Result<Rigid> {
        let v: std::result::Result<Vec<f64>, _> =
            s.split(|c: char| c.is_whitespace() || c == ',' || c == ';').filter(|t| !t.is_empty()).map(|t| t.parse::<f64>()).collect();
        let v = v.map_err(|_| "The transformation must be 16 numbers".to_string())?;
        if v.len() != 16 {
            return Err(format!("The transformation must be 16 numbers (got {})", v.len()));
        }
        let mut m = [0.0; 16];
        m.copy_from_slice(&v);
        Rigid::from_matrix(&m)
    }
}

fn det3(r: &[[f64; 3]; 3]) -> f64 {
    r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1]) - r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0])
        + r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0])
}

// ── LAS ──────────────────────────────────────────────────────────────────────

const LAS_GLOBAL_ENCODING: usize = 6;
const LAS_VERSION_MINOR: usize = 25;
const LAS_SCALE: usize = 131;
const LAS_OFFSET: usize = 155;
const LAS_MAX_X: usize = 179;

fn rd_f64(b: &[u8], at: usize) -> f64 {
    let mut a = [0u8; 8];
    a.copy_from_slice(&b[at..at + 8]);
    f64::from_le_bytes(a)
}

/// How one LAS source's records are rewritten under T.
#[derive(Clone, Copy, Debug)]
pub struct LasRequant {
    pub t: Rigid,
    pub scale: [f64; 3],
    pub old_off: [f64; 3],
    pub new_off: [f64; 3],
}

impl LasRequant {
    /// From the source's archived public header.
    pub fn new(header: &[u8], t: Rigid) -> Result<LasRequant> {
        if header.len() < 227 {
            return Err("The archived LAS header is too short".into());
        }
        let scale = [rd_f64(header, LAS_SCALE), rd_f64(header, LAS_SCALE + 8), rd_f64(header, LAS_SCALE + 16)];
        let old_off = [rd_f64(header, LAS_OFFSET), rd_f64(header, LAS_OFFSET + 8), rd_f64(header, LAS_OFFSET + 16)];
        if scale.iter().any(|s| !(s.is_finite() && *s > 0.0)) {
            return Err("The archived LAS header has an invalid scale".into());
        }
        let moved = t.apply(old_off);
        let mut new_off = [0.0; 3];
        for k in 0..3 {
            // A whole number of scale steps: tidy, and exact when T is a
            // translation by whole steps.
            new_off[k] = (moved[k] / scale[k]).round() * scale[k];
        }
        Ok(LasRequant { t, scale, old_off, new_off })
    }

    /// Moves the X, Y, Z integers of one record (bytes 0..12 in every point
    /// format). Returns the new world coordinates, as the record now says.
    pub fn apply(&self, rec: &mut [u8]) -> Result<[f64; 3]> {
        let mut w = [0.0; 3];
        for k in 0..3 {
            let mut a = [0u8; 4];
            a.copy_from_slice(&rec[4 * k..4 * k + 4]);
            w[k] = i32::from_le_bytes(a) as f64 * self.scale[k] + self.old_off[k];
        }
        let m = self.t.apply(w);
        let mut out = [0.0; 3];
        for k in 0..3 {
            let q = ((m[k] - self.new_off[k]) / self.scale[k]).round();
            if q < i32::MIN as f64 || q > i32::MAX as f64 {
                return Err("An aligned LAS coordinate does not fit the file's integer range".into());
            }
            rec[4 * k..4 * k + 4].copy_from_slice(&(q as i32).to_le_bytes());
            out[k] = q * self.scale[k] + self.new_off[k];
        }
        Ok(out)
    }

    /// The header with the new offset, the new box and the WKT flag.
    pub fn patch_header(&self, header: &[u8], bmin: [f64; 3], bmax: [f64; 3], wkt: bool) -> Vec<u8> {
        let mut h = header.to_vec();
        for k in 0..3 {
            h[LAS_OFFSET + 8 * k..LAS_OFFSET + 8 * k + 8].copy_from_slice(&self.new_off[k].to_le_bytes());
            // max X, min X, max Y, min Y, max Z, min Z
            h[LAS_MAX_X + 16 * k..LAS_MAX_X + 16 * k + 8].copy_from_slice(&bmax[k].to_le_bytes());
            h[LAS_MAX_X + 16 * k + 8..LAS_MAX_X + 16 * k + 16].copy_from_slice(&bmin[k].to_le_bytes());
        }
        if h[LAS_VERSION_MINOR] >= 4 {
            let mut ge = u16::from_le_bytes([h[LAS_GLOBAL_ENCODING], h[LAS_GLOBAL_ENCODING + 1]]);
            if wkt {
                ge |= 1 << 4;
            }
            h[LAS_GLOBAL_ENCODING..LAS_GLOBAL_ENCODING + 2].copy_from_slice(&ge.to_le_bytes());
        }
        h
    }
}

/// A VLR (or EVLR) region with its coordinate-system records removed and,
/// when `wkt` is given, an OGC WKT record (LASF_Projection / 2112) added.
pub fn replace_las_crs(region: &[u8], extended: bool, wkt: Option<&[u8]>) -> Vec<u8> {
    let hdr_len = if extended { 60 } else { 54 };
    let mut out = Vec::with_capacity(region.len());
    let mut pos = 0usize;
    while pos + hdr_len <= region.len() {
        let p = &region[pos..];
        let user = &p[2..18];
        let ul = user.iter().position(|&c| c == 0).unwrap_or(16);
        let rid = u16::from_le_bytes([p[18], p[19]]);
        let len = if extended {
            let mut a = [0u8; 8];
            a.copy_from_slice(&p[20..28]);
            u64::from_le_bytes(a) as usize
        } else {
            u16::from_le_bytes([p[20], p[21]]) as usize
        };
        let end = (pos + hdr_len).saturating_add(len);
        if end > region.len() {
            out.extend_from_slice(&region[pos..]); // truncated: keep as it was
            return out;
        }
        let crs = &user[..ul] == b"LASF_Projection" && matches!(rid, 34735 | 34736 | 34737 | 2111 | 2112);
        if !crs {
            out.extend_from_slice(&region[pos..end]);
        }
        pos = end;
    }
    out.extend_from_slice(&region[pos..]);
    if let Some(w) = wkt.filter(|w| !w.is_empty()) {
        let mut payload = w.to_vec();
        payload.push(0);
        if extended || payload.len() <= u16::MAX as usize {
            out.extend_from_slice(&0u16.to_le_bytes());
            let mut user = [0u8; 16];
            user[..15].copy_from_slice(b"LASF_Projection");
            out.extend_from_slice(&user);
            out.extend_from_slice(&2112u16.to_le_bytes());
            if extended {
                out.extend_from_slice(&(payload.len() as u64).to_le_bytes());
            } else {
                out.extend_from_slice(&(payload.len() as u16).to_le_bytes());
            }
            let mut desc = [0u8; 32];
            desc[..13].copy_from_slice(b"OGC WKT (CRS)");
            out.extend_from_slice(&desc);
            out.extend_from_slice(&payload);
        }
    }
    out
}

// ── E57 ──────────────────────────────────────────────────────────────────────

fn pose_of(v: &Value) -> Option<Rigid> {
    let r = v.get("rotation")?;
    let t = v.get("translation")?;
    let f = |o: &Value, k: &str| o.get(k).and_then(|x| x.as_f64());
    Some(Rigid::from_pose(
        [f(r, "w")?, f(r, "x")?, f(r, "y")?, f(r, "z")?],
        [f(t, "x")?, f(t, "y")?, f(t, "z")?],
    ))
}

fn pose_json(p: &Rigid) -> Value {
    let q = p.quaternion();
    json!({
        "rotation": { "w": q[0], "x": q[1], "y": q[2], "z": q[3] },
        "translation": { "x": p.t[0], "y": p.t[1], "z": p.t[2] },
    })
}

fn move_poses(list: Option<&mut Vec<Value>>, t: &Rigid) {
    for item in list.into_iter().flatten() {
        let pose = item.get("pose").and_then(pose_of).unwrap_or(Rigid::IDENTITY);
        if let Value::Object(o) = item {
            o.insert("pose".into(), pose_json(&t.compose(&pose)));
        }
    }
}

/// The E57S blob (scans) with every pose moved by T and the coordinate
/// system replaced.
pub fn move_e57_scans(blob: &[u8], t: &Rigid, wkt: &str) -> Result<Vec<u8>> {
    let mut v: Value = serde_json::from_slice(blob).map_err(|e| format!("Archived E57 scan list is not valid JSON: {e}"))?;
    move_poses(v.get_mut("scans").and_then(|s| s.as_array_mut()), t);
    if let Value::Object(o) = &mut v {
        o.insert("coordinateMetadata".into(), json!(wkt));
    }
    Ok(serde_json::to_vec(&v).unwrap_or_default())
}

/// The E57I blob (images) with every pose moved by T.
pub fn move_e57_images(blob: &[u8], t: &Rigid) -> Result<Vec<u8>> {
    let mut v: Value = serde_json::from_slice(blob).map_err(|e| format!("Archived E57 image list is not valid JSON: {e}"))?;
    move_poses(v.get_mut("images").and_then(|s| s.as_array_mut()), t);
    Ok(serde_json::to_vec(&v).unwrap_or_default())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rot_z(a: f64) -> Rigid {
        Rigid { r: [[a.cos(), -a.sin(), 0.0], [a.sin(), a.cos(), 0.0], [0.0, 0.0, 1.0]], t: [10.0, -5.0, 2.0] }
    }

    #[test]
    fn quaternion_round_trip() {
        for &(ax, ang) in &[([1.0f64, 0.0, 0.0], 0.3f64), ([0.0, 1.0, 0.0], 2.9), ([0.3, -0.4, 0.86], -1.7), ([0.0, 0.0, 1.0], 3.1)] {
            let n: f64 = (ax[0] * ax[0] + ax[1] * ax[1] + ax[2] * ax[2]).sqrt();
            let s = (ang / 2.0f64).sin();
            let q = [(ang / 2.0f64).cos(), ax[0] / n * s, ax[1] / n * s, ax[2] / n * s];
            let r = Rigid::from_pose(q, [1.0, 2.0, 3.0]);
            let back = Rigid::from_pose(r.quaternion(), r.t);
            for i in 0..3 {
                for j in 0..3 {
                    assert!((r.r[i][j] - back.r[i][j]).abs() < 1e-12);
                }
            }
            assert!(Rigid::from_matrix(&r.to_matrix()).is_ok());
        }
    }

    #[test]
    fn rejects_non_rigid() {
        let mut m = Rigid::IDENTITY.to_matrix();
        m[0] = 2.0;
        assert!(Rigid::from_matrix(&m).is_err());
        let mut m = Rigid::IDENTITY.to_matrix();
        m[0] = -1.0; // mirror
        assert!(Rigid::from_matrix(&m).is_err());
        assert!(Rigid::parse("1 0 0 5  0 1 0 6  0 0 1 7  0 0 0 1").is_ok());
    }

    #[test]
    fn las_requant_moves_points() {
        let mut h = vec![0u8; 227];
        h[LAS_VERSION_MINOR] = 2;
        for k in 0..3 {
            h[LAS_SCALE + 8 * k..LAS_SCALE + 8 * k + 8].copy_from_slice(&0.001f64.to_le_bytes());
            h[LAS_OFFSET + 8 * k..LAS_OFFSET + 8 * k + 8].copy_from_slice(&(100.0f64 * (k as f64 + 1.0)).to_le_bytes());
        }
        let t = rot_z(0.7);
        let q = LasRequant::new(&h, t).unwrap();
        let mut rec = vec![0u8; 20];
        let ints = [12345i32, -6789, 4242];
        for k in 0..3 {
            rec[4 * k..4 * k + 4].copy_from_slice(&ints[k].to_le_bytes());
        }
        let w = [12.345 + 100.0, -6.789 + 200.0, 4.242 + 300.0];
        let want = t.apply(w);
        let got = q.apply(&mut rec).unwrap();
        for k in 0..3 {
            assert!((got[k] - want[k]).abs() <= 0.0005 + 1e-9);
        }
        let nh = q.patch_header(&h, got, got, false);
        assert_eq!(rd_f64(&nh, LAS_OFFSET), q.new_off[0]);
    }

    #[test]
    fn crs_records_replaced() {
        let mut region = Vec::new();
        let mut vlr = |user: &[u8], rid: u16, payload: &[u8]| {
            region.extend_from_slice(&0u16.to_le_bytes());
            let mut u = [0u8; 16];
            u[..user.len()].copy_from_slice(user);
            region.extend_from_slice(&u);
            region.extend_from_slice(&rid.to_le_bytes());
            region.extend_from_slice(&(payload.len() as u16).to_le_bytes());
            region.extend_from_slice(&[0u8; 32]);
            region.extend_from_slice(payload);
        };
        vlr(b"LASF_Projection", 34735, &[1, 2, 3, 4]);
        vlr(b"LASF_Spec", 4, &[9; 10]);
        vlr(b"LASF_Projection", 2112, b"OLD\0");
        let out = replace_las_crs(&region, false, Some(b"NEW"));
        assert_eq!(crate::las::find_wkt_in_vlrs(&out, false).as_deref(), Some("NEW"));
        assert_eq!(out.len(), 54 + 10 + 54 + 4);
        let none = replace_las_crs(&region, false, None);
        assert_eq!(none.len(), 54 + 10);
    }

    #[test]
    fn e57_pose_composition() {
        let t = rot_z(0.5);
        let pose = Rigid::from_pose([0.9, 0.1, -0.3, 0.2], [1.0, 2.0, 3.0]);
        let blob = serde_json::to_vec(&json!({ "scans": [{ "pose": pose_json(&pose) }], "coordinateMetadata": "X" })).unwrap();
        let out: Value = serde_json::from_slice(&move_e57_scans(&blob, &t, "").unwrap()).unwrap();
        let np = pose_of(&out["scans"][0]["pose"]).unwrap();
        let l = [0.4, -2.0, 7.5];
        let a = np.apply(l);
        let b = t.apply(pose.apply(l));
        for k in 0..3 {
            assert!((a[k] - b[k]).abs() < 1e-9);
        }
        assert_eq!(out["coordinateMetadata"], "");
    }
}
