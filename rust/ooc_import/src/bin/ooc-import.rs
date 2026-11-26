//! Standalone command-line front end to the Rust importer, for testing it
//! without the Qt application:
//!
//!   ooc-import SRC.las|SRC.e57 DST.ooc [--streaming|--in-memory]
//!              [--internal-max N] [--leaf-max N] [--max-level N]
//!              [--preserve-order] [--threads N]
//!
//!   ooc-import --merge SRC1 SRC2 [...] DST.ooc [same options]
//!     merges several LAS/E57 files into one multi-source .ooc
//!
//!   ooc-import --append TARGET.ooc SRC1 [SRC2 ...] [--output OUT.ooc] [--threads N]
//!     adds already-registered LAS/E57/OOC data to an existing .ooc, in place
//!     (or into OUT.ooc, leaving TARGET untouched); obsolete data is removed
//!     [--transform "m00 m01 … m33" | --transform-file M.txt]
//!     moves the added data by a rigid transformation (row-major 4×4, world
//!     → world) first: data aligned to the cloud rather than registered
//!     [--memory MB] memory to plan for (default: the machine's); data that
//!     does not fit is inserted out of core
//!
//!   ooc-import --compact [--dry-run] FILE.ooc
//!     removes the data no node refers to any more, in place (--dry-run:
//!     only reports what that would give)
use ooc_import::format::BuildParams;
use ooc_import::{analyze_compact, run_append, run_compact, run_import, run_merge, AppendRequest, Ctx, ImportRequest, MergeRequest, Mode};
use std::path::PathBuf;
use std::time::Instant;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut pos = Vec::new();
    let mut params = BuildParams::default();
    let mut mode = Mode::Auto;
    let mut order = false;
    let mut threads = 0usize;
    let mut merge = false;
    let mut append = false;
    let mut compact = false;
    let mut dry_run = false;
    let mut output: Option<PathBuf> = None;
    let mut transform: Option<String> = None;
    let mut memory_mb: i64 = 0;
    let mut i = 0;
    let num = |v: Option<&String>| -> u32 { v.and_then(|s| s.parse().ok()).unwrap_or_else(|| { eprintln!("bad number"); std::process::exit(2) }) };
    while i < args.len() {
        match args[i].as_str() {
            "--streaming" => mode = Mode::Streaming,
            "--in-memory" => mode = Mode::InMemory,
            "--preserve-order" => order = true,
            "--merge" => merge = true,
            "--append" => append = true,
            "--compact" => compact = true,
            "--dry-run" => dry_run = true,
            "--output" => { i += 1; output = args.get(i).map(PathBuf::from); }
            "--transform" => { i += 1; transform = args.get(i).cloned(); }
            "--transform-file" => {
                i += 1;
                transform = args.get(i).map(|p| std::fs::read_to_string(p).unwrap_or_else(|e| { eprintln!("{p}: {e}"); std::process::exit(2) }));
            }
            "--internal-max" => { i += 1; params.internal_max = num(args.get(i)); }
            "--leaf-max" => { i += 1; params.leaf_max = num(args.get(i)); }
            "--max-level" => { i += 1; params.max_level = num(args.get(i)); }
            "--threads" => { i += 1; threads = num(args.get(i)) as usize; }
            "--memory" => { i += 1; memory_mb = num(args.get(i)) as i64; }
            a => pos.push(a.to_string()),
        }
        i += 1;
    }
    if compact {
        if pos.len() != 1 {
            eprintln!("usage: ooc-import --compact [--dry-run] FILE.ooc");
            std::process::exit(2);
        }
        if dry_run {
            match analyze_compact(&PathBuf::from(&pos[0])) {
                Ok(s) => println!("analysis: v{}, {} bytes, {} unused → {} bytes after compaction ({} saved, {} to move, {} left unused)",
                    s.version, s.bytes_before, s.unused_before, s.bytes_after, s.saved(), s.moved, s.gap_bytes),
                Err(e) => { eprintln!("compact: {e}"); std::process::exit(1); }
            }
            return;
        }
        let ctx = Ctx::default().with_phase(Box::new(|p| eprintln!("[phase] {p}")));
        let t0 = Instant::now();
        match run_compact(&PathBuf::from(&pos[0]), &ctx) {
            Ok(s) => println!("compacted: {} → {} bytes ({} moved, {} unused) in {:.1} ms",
                s.bytes_before, s.bytes_after, s.moved, s.gap_bytes, t0.elapsed().as_secs_f64() * 1000.0),
            Err(e) => { eprintln!("compact: {e}"); std::process::exit(1); }
        }
        return;
    }
    if append {
        if pos.len() < 2 {
            eprintln!("usage: ooc-import --append TARGET.ooc SRC1 [SRC2 ...] [--output OUT.ooc]");
            std::process::exit(2);
        }
        let mut ctx = Ctx::default()
            .with_phase(Box::new(|p| eprintln!("[phase] {p}")))
            .with_log(Box::new(|_, m| eprintln!("{m}")));
        if threads > 0 { ctx.threads = threads; }
        if memory_mb > 0 { ctx.available_memory = memory_mb << 20; }
        let transform = transform.map(|t| match ooc_import::rigid::Rigid::parse(&t) {
            Ok(r) => r.to_matrix(),
            Err(e) => { eprintln!("append: {e}"); std::process::exit(2) }
        });
        let req = AppendRequest { target: PathBuf::from(&pos[0]), srcs: pos[1..].iter().map(PathBuf::from).collect(), output, transform };
        let t0 = Instant::now();
        match run_append(&req, &ctx) {
            Ok(s) => println!("appended {} points: {} points, {} nodes ({} rewritten, {} added), {} sources, {} bytes ({} obsolete removed, {} moved, {} unused){} in {:.1} ms",
                s.points_added, s.points_total, s.nodes_total, s.nodes_rewritten, s.nodes_added, s.sources_total, s.file_bytes,
                s.obsolete_removed, s.moved_bytes, s.dead_bytes,
                if s.mask_carried { ", mask carried" } else { "" }, t0.elapsed().as_secs_f64() * 1000.0),
            Err(e) => { eprintln!("append: {e}"); std::process::exit(1); }
        }
        return;
    }
    if merge {
        if pos.len() < 2 {
            eprintln!("usage: ooc-import --merge SRC1 [SRC2 ...] DST.ooc [options]");
            std::process::exit(2);
        }
        let dst = PathBuf::from(pos.pop().unwrap());
        let mut ctx = Ctx::default().with_phase(Box::new(|p| eprintln!("[phase] {p}")));
        if threads > 0 { ctx.threads = threads; }
        ctx.file_limit = 200;
        let req = MergeRequest { srcs: pos.iter().map(PathBuf::from).collect(), dst, params, store_source_index: order, mode };
        let t0 = Instant::now();
        match run_merge(&req, &ctx) {
            Ok(s) => println!("merged {} sources: {} points, {} nodes, {} bytes, {} in {:.1} ms",
                req.srcs.len(), s.points, s.nodes, s.file_bytes, if s.streaming { "streaming" } else { "in-memory" }, t0.elapsed().as_secs_f64() * 1000.0),
            Err(e) => { eprintln!("merge: {e}"); std::process::exit(1); }
        }
        return;
    }
    if pos.len() != 2 {
        eprintln!("usage: ooc-import SRC DST.ooc [--streaming|--in-memory] [--internal-max N] [--leaf-max N] [--max-level N] [--preserve-order] [--threads N]");
        std::process::exit(2);
    }
    let mut ctx = Ctx::default().with_phase(Box::new(|p| eprintln!("[phase] {p}")));
    if threads > 0 { ctx.threads = threads; }
    ctx.file_limit = 200;
    let req = ImportRequest { src: PathBuf::from(&pos[0]), dst: PathBuf::from(&pos[1]), params, store_source_index: order, mode };
    let t0 = Instant::now();
    match run_import(&req, &ctx) {
        Ok(s) => println!("imported {} points, {} nodes, {} bytes, {} in {:.1} ms",
            s.points, s.nodes, s.file_bytes, if s.streaming { "streaming" } else { "in-memory" }, t0.elapsed().as_secs_f64() * 1000.0),
        Err(e) => { eprintln!("import: {e}"); std::process::exit(1); }
    }
}
