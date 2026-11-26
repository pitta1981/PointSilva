//! The viewer's per-point flag sidecar, `<cloud>.ooc1mask` (PointMask.cpp).
//!
//! It holds the user's work — hidden points and labels — indexed by
//! (node index, point index within the node). Any change to the tree moves
//! points between nodes, so whoever changes the tree has to carry the flags
//! along: the append does it point by point (see append.rs).
//!
//! Format (little-endian):
//!   u32 magic 'MSK1', u32 version 1, u32 nodeCount, u32 numNonEmpty,
//!   LabelDef[64] (36 B each, 2304 B), then per non-empty node:
//!   i32 nodeIdx, u32 count (= node point count), u8 flags[count].

use crate::ctx::Result;
use std::collections::BTreeMap;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::Mutex;

const MAGIC: u32 = 0x4D53_4B31; // 'MSK1'
const VERSION: u32 = 1;
const LABELS_BYTES: usize = 64 * 36;

pub struct PointMask {
    pub labels: Vec<u8>,
    /// node index → one flag byte per point.
    pub nodes: BTreeMap<u32, Vec<u8>>,
}

#[derive(Debug)]
pub struct MaskCollector {
    labels: Vec<u8>,
    nodes: Mutex<BTreeMap<u32, Vec<u8>>>,
}

impl MaskCollector {
    pub fn new(labels: Vec<u8>) -> Self {
        Self { labels, nodes: Mutex::new(BTreeMap::new()) }
    }

    pub fn record(&self, node: u32, flags: Vec<u8>) {
        if flags.iter().any(|&f| f != 0) {
            self.nodes.lock().unwrap_or_else(|e| e.into_inner()).insert(node, flags);
        }
    }

    pub fn write_to(&self, out: &mut impl Write, node_count: u32) -> std::io::Result<()> {
        let nodes = self.nodes.lock().unwrap_or_else(|e| e.into_inner());
        out.write_all(&MAGIC.to_le_bytes())?;
        out.write_all(&VERSION.to_le_bytes())?;
        out.write_all(&node_count.to_le_bytes())?;
        out.write_all(&(nodes.len() as u32).to_le_bytes())?;
        out.write_all(&self.labels)?;
        for (&node, flags) in nodes.iter() {
            out.write_all(&node.to_le_bytes())?;
            out.write_all(&(flags.len() as u32).to_le_bytes())?;
            out.write_all(flags)?;
        }
        Ok(())
    }
}

/// Combines named and referenced label definitions, returning a slot map per input.
pub fn merge_labels(masks: &[Option<PointMask>]) -> Result<(Vec<u8>, Vec<[u8; 64]>)> {
    let mut labels = vec![0u8; LABELS_BYTES];
    for def in labels.chunks_exact_mut(36) {
        def[32..35].copy_from_slice(&[255, 200, 0]);
    }
    let mut names: Vec<String> = Vec::new();
    let mut identities: BTreeMap<(String, [u8; 3]), u8> = BTreeMap::new();
    let mut maps = vec![[0u8; 64]; masks.len()];
    for (file, mask) in masks.iter().enumerate() {
        let Some(mask) = mask else { continue };
        let mut referenced = [false; 64];
        for flags in mask.nodes.values() {
            for &flag in flags {
                if flag & 2 != 0 { referenced[(flag >> 2) as usize] = true; }
            }
        }
        for slot in 0..64 {
            let def = &mask.labels[slot * 36..(slot + 1) * 36];
            let end = def[..32].iter().position(|&b| b == 0).unwrap_or(32);
            if end == 0 && !referenced[slot] { continue; }
            let name = if end == 0 {
                format!("Unnamed {}-{}", file + 1, slot)
            } else {
                String::from_utf8_lossy(&def[..end]).into_owned()
            };
            let color = [def[32], def[33], def[34]];
            if let Some(&id) = identities.get(&(name.clone(), color)) {
                maps[file][slot] = id;
                continue;
            }
            if names.len() == 64 {
                return Err("The input masks contain more than 64 distinct labels".into());
            }
            let mut number = 1u32;
            let chosen = loop {
                let suffix = if number == 1 { String::new() } else { format!(" ({number})") };
                let limit = 31usize.saturating_sub(suffix.len());
                let mut end = name.len().min(limit);
                while !name.is_char_boundary(end) { end -= 1; }
                let candidate = format!("{}{}", &name[..end], suffix);
                if !names.contains(&candidate) { break candidate; }
                number += 1;
            };
            let id = names.len() as u8;
            let output = &mut labels[id as usize * 36..(id as usize + 1) * 36];
            output[..chosen.len()].copy_from_slice(chosen.as_bytes());
            output[32..35].copy_from_slice(&color);
            names.push(chosen);
            identities.insert((name, color), id);
            maps[file][slot] = id;
        }
    }
    Ok((labels, maps))
}

pub fn sidecar_path(cloud: &Path, suffix: &str) -> PathBuf {
    let mut s = cloud.as_os_str().to_owned();
    s.push(suffix);
    PathBuf::from(s)
}

impl PointMask {
    /// Reads the sidecar if it exists and matches `point_counts` (one entry
    /// per node of the cloud, exactly as PointMask::load accepts it).
    /// Ok(None) when there is no sidecar; an error when there is one that
    /// does not describe this cloud — the caller must not silently drop it.
    pub fn load(path: &Path, point_counts: &[u32]) -> Result<Option<PointMask>> {
        let b = match std::fs::read(path) {
            Ok(b) => b,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(None),
            Err(e) => return Err(format!("Cannot read {}: {e}", path.display())),
        };
        let bad = |why: &str| format!("{} does not match this cloud ({why})", path.display());
        let u32_at = |o: usize| -> Option<u32> {
            b.get(o..o + 4).map(|s| u32::from_le_bytes([s[0], s[1], s[2], s[3]]))
        };
        if u32_at(0) != Some(MAGIC) || u32_at(4) != Some(VERSION) {
            return Err(bad("unknown format"));
        }
        let nc = u32_at(8).ok_or_else(|| bad("truncated"))? as usize;
        let ne = u32_at(12).ok_or_else(|| bad("truncated"))? as usize;
        if nc != point_counts.len() {
            return Err(bad("node count"));
        }
        let labels = b.get(16..16 + LABELS_BYTES).ok_or_else(|| bad("truncated"))?.to_vec();
        let mut at = 16 + LABELS_BYTES;
        let mut nodes = BTreeMap::new();
        for _ in 0..ne {
            let ni = u32_at(at).ok_or_else(|| bad("truncated"))? as i32;
            let cnt = u32_at(at + 4).ok_or_else(|| bad("truncated"))? as usize;
            at += 8;
            if ni < 0 || ni as usize >= nc || point_counts[ni as usize] as usize != cnt {
                return Err(bad("node entry"));
            }
            let f = b.get(at..at + cnt).ok_or_else(|| bad("truncated"))?;
            at += cnt;
            if f.iter().any(|&v| v != 0) && nodes.insert(ni as u32, f.to_vec()).is_some() {
                return Err(bad("duplicate node"));
            }
        }
        Ok(Some(PointMask { labels, nodes }))
    }

    pub fn flags(&self, node: u32) -> Option<&[u8]> {
        self.nodes.get(&node).map(|v| v.as_slice())
    }

    pub fn encode(&self, node_count: u32) -> Vec<u8> {
        let mut o = Vec::new();
        o.extend_from_slice(&MAGIC.to_le_bytes());
        o.extend_from_slice(&VERSION.to_le_bytes());
        o.extend_from_slice(&node_count.to_le_bytes());
        o.extend_from_slice(&(self.nodes.len() as u32).to_le_bytes());
        o.extend_from_slice(&self.labels);
        for (&ni, f) in &self.nodes {
            o.extend_from_slice(&(ni as i32).to_le_bytes());
            o.extend_from_slice(&(f.len() as u32).to_le_bytes());
            o.extend_from_slice(f);
        }
        o
    }
}

/// Writes `bytes` to `path` through a temporary file in the same directory,
/// synced before it is renamed over the destination.
pub fn write_atomic(path: &Path, bytes: &[u8]) -> Result<()> {
    let tmp = sidecar_path(path, ".tmp");
    let io = |e: std::io::Error| format!("Cannot write {}: {e}", path.display());
    {
        let mut f = std::fs::File::create(&tmp).map_err(io)?;
        f.write_all(bytes).map_err(io)?;
        f.sync_all().map_err(io)?;
    }
    std::fs::rename(&tmp, path).map_err(|e| {
        let _ = std::fs::remove_file(&tmp);
        io(e)
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn label_conflicts_are_renamed_and_limit_is_checked() {
        let make = |name: &str, color: [u8; 3]| {
            let mut labels = vec![0u8; LABELS_BYTES];
            labels[..name.len()].copy_from_slice(name.as_bytes());
            labels[32..35].copy_from_slice(&color);
            Some(PointMask { labels, nodes: BTreeMap::new() })
        };
        let masks = [make("Wall", [1, 2, 3]), make("Wall", [3, 2, 1]), make("Wall", [1, 2, 3])];
        let (labels, maps) = merge_labels(&masks).unwrap();
        assert_eq!([maps[0][0], maps[1][0], maps[2][0]], [0, 1, 0]);
        assert_eq!(&labels[36..44], b"Wall (2)");
        let many: Vec<_> = (0..65).map(|i| make(&format!("label-{i}"), [1, 2, 3])).collect();
        assert!(merge_labels(&many).unwrap_err().contains("more than 64"));
    }

    #[test]
    fn round_trip() {
        let dir = tempfile::tempdir().unwrap();
        let p = dir.path().join("c.ooc.ooc1mask");
        let mut labels = vec![0u8; LABELS_BYTES];
        labels[0] = b'A';
        let mut m = PointMask { labels, nodes: BTreeMap::new() };
        m.nodes.insert(2, vec![0, 1, 0, 6]);
        write_atomic(&p, &m.encode(3)).unwrap();
        let r = PointMask::load(&p, &[5, 7, 4]).unwrap().unwrap();
        assert_eq!(r.labels[0], b'A');
        assert_eq!(r.flags(2), Some(&[0u8, 1, 0, 6][..]));
        assert!(PointMask::load(&p, &[5, 7, 3]).is_err());
        assert!(PointMask::load(&dir.path().join("none"), &[1]).unwrap().is_none());
    }
}
