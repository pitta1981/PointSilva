#!/usr/bin/env python3
"""Writes rust-crates.txt: the crates linked into the Rust importer.

Run it again whenever core/rust/ooc_import/Cargo.lock changes:

    python3 studio/legal/generate_rust_crates.py

Direct and transitive dependencies are taken from `cargo metadata --locked`,
separately for each supported platform; build-time and test-only crates are left
out, since nothing of them ends up in the program. License texts are the files
shipped in each crate. Where a crate offers MIT as one of several licenses, its
Apache-2.0 text is not repeated: MIT is the one relied on.

Format, one block per crate (read by studio/ui/ThirdPartyComponents.cpp):
    @crate <TAB> name <TAB> version <TAB> license <TAB> url <TAB> platforms
    license text
"""
import json
import pathlib
import subprocess

HERE = pathlib.Path(__file__).resolve().parent
MANIFEST = HERE.parents[1] / "core/rust/ooc_import/Cargo.toml"
PLATFORMS = {
    "macos": ["aarch64-apple-darwin", "x86_64-apple-darwin"],
    "linux": ["x86_64-unknown-linux-gnu", "aarch64-unknown-linux-gnu"],
    "windows": ["x86_64-pc-windows-msvc"],
}


def linked(triple):
    """Packages reachable from the importer through normal dependencies."""
    meta = json.loads(subprocess.check_output(
        ["cargo", "metadata", "--format-version", "1", "--locked",
         "--filter-platform", triple, "--manifest-path", str(MANIFEST)]))
    packages = {p["id"]: p for p in meta["packages"]}
    nodes = {n["id"]: n for n in meta["resolve"]["nodes"]}
    root = meta["resolve"]["root"]
    seen, todo = set(), [root]
    while todo:
        for dep in nodes[todo.pop()]["deps"]:
            if dep["pkg"] not in seen and any(k["kind"] is None for k in dep["dep_kinds"]):
                seen.add(dep["pkg"])
                todo.append(dep["pkg"])
    return [packages[i] for i in seen]


def license_text(package):
    folder = pathlib.Path(package["manifest_path"]).parent
    files = sorted(f for f in folder.iterdir() if f.is_file()
                   and f.name.upper().startswith(("LICENSE", "COPYING", "COPYRIGHT", "UNLICENSE", "NOTICE")))
    if any("MIT" in f.name.upper() for f in files):
        files = [f for f in files if "APACHE" not in f.name.upper()]
    return "\n\n".join(f"── {f.name} ──\n\n" + f.read_text(encoding="utf-8").strip() for f in files)


crates = {}
for platform, triples in PLATFORMS.items():
    for triple in triples:
        for p in linked(triple):
            crates.setdefault((p["name"], p["version"]), (p, set()))[1].add(platform)

with open(HERE / "rust-crates.txt", "w", encoding="utf-8", newline="\n") as out:
    for (name, version), (p, platforms) in sorted(crates.items()):
        text = license_text(p)
        if not p["license"] or not text:
            print(f"warning: {name} {version}: no license field or text")
        out.write("\t".join(["@crate", name, version, p["license"] or "[DA VERIFICARE]",
                             p["repository"] or "", ",".join(sorted(platforms))]) + "\n")
        out.write(text + "\n")
print(f"{len(crates)} crates")
