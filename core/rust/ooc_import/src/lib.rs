//! Memory-safe LAS / E57 importer and OOC1 v3 writer for PointSilva Core.
//!
//! A Rust re-implementation of the import half of the viewer: the native LAS
//! reader, the E57 reader (metadata, points, images) and the octree builder
//! that writes `.ooc` files — both the in-memory build and the streaming
//! build for clouds larger than RAM. It produces the same OOC1 v3 files as
//! the C++ code (same layout, same blobs, same sampling seeds), so the viewer
//! reads them unchanged and the two implementations can be compared file for
//! file.
//!
//! `unsafe` is denied crate-wide. The single exception is the C ABI in
//! `ffi.rs`, where crossing into C++ cannot be done without it.
#![deny(unsafe_code)]
// Style lints this crate opts out of: index loops over parallel arrays read
// better than zipped iterators here, and the format readers take explicit
// parameter lists rather than ad-hoc option structs.
#![allow(clippy::needless_range_loop, clippy::too_many_arguments, clippy::chunks_exact_to_as_chunks)]

pub mod append;
pub mod bigset;
pub mod color;
pub mod compact;
pub mod ctx;
pub mod e57;
pub mod e57meta;
pub mod ffi;
pub mod format;
pub mod import;
pub mod io;
pub mod las;
pub mod mask;
pub mod merge;
pub mod meta;
pub mod octree;
pub mod reader;
pub mod rigid;
pub mod rng;
pub mod spill;
pub mod streaming;
pub mod writer;

pub use append::{run_append, AppendRequest, AppendSummary};
pub use compact::{analyze_compact, run_compact, CompactSummary};
pub use ctx::Ctx;
pub use import::{run_import, ImportRequest, ImportSummary, Mode};
pub use merge::{run_merge, MergeRequest};
