//! Standalone command-line front end to the Rust importer, for testing it
//! without the Qt application:
//!
//!   ooc-import SRC.las|SRC.e57 DST.ooc [--streaming|--in-memory]
//!              [--internal-max N] [--leaf-max N] [--max-level N]
//!              [--preserve-order] [--threads N]
//!
//!   ooc-import --merge SRC1 SRC2 [...] DST.ooc [same options]
//!     merges several LAS/E57 files into one multi-source .ooc
use ooc_import::format::BuildParams;
use ooc_import::{run_import, run_merge, Ctx, ImportRequest, MergeRequest, Mode};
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
    let mut i = 0;
    let num = |v: Option<&String>| -> u32 { v.and_then(|s| s.parse().ok()).unwrap_or_else(|| { eprintln!("bad number"); std::process::exit(2) }) };
    while i < args.len() {
        match args[i].as_str() {
            "--streaming" => mode = Mode::Streaming,
            "--in-memory" => mode = Mode::InMemory,
            "--preserve-order" => order = true,
            "--merge" => merge = true,
            "--internal-max" => { i += 1; params.internal_max = num(args.get(i)); }
            "--leaf-max" => { i += 1; params.leaf_max = num(args.get(i)); }
            "--max-level" => { i += 1; params.max_level = num(args.get(i)); }
            "--threads" => { i += 1; threads = num(args.get(i)) as usize; }
            a => pos.push(a.to_string()),
        }
        i += 1;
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
