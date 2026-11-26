//! Writes a small two-scan E57 for tests: scanner-local cartesian points
//! (a noisy "room": floor, walls, a box), intensity and colour, each scan
//! with its own pose.
//!
//!   cargo run --release --example make_test_e57 -- out.e57 [points-per-scan]
use e57::{E57Writer, Quaternion, Record, RecordDataType, RecordName, RecordValue, Transform, Translation};

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let out = args.get(1).expect("usage: make_test_e57 OUT.e57 [N]");
    let n: usize = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(60_000);
    let mut w = E57Writer::from_file(out, "{8f1c6e2a-0000-4000-8000-test57000001}").expect("create");
    let poses = [
        ([1.0, 0.0, 0.0, 0.0], [1000.0, 2000.0, 50.0]),
        ([0.9659258262890683, 0.0, 0.0, 0.25881904510252074], [1004.0, 2001.5, 50.2]), // 30° about z
    ];
    let mut seed = 0x2545F4914F6CDD1Du64;
    let mut rnd = move || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 11) as f64 / (1u64 << 53) as f64
    };
    for (s, (q, t)) in poses.iter().enumerate() {
        let proto = vec![
            Record { name: RecordName::CartesianX, data_type: RecordDataType::F64 },
            Record { name: RecordName::CartesianY, data_type: RecordDataType::F64 },
            Record { name: RecordName::CartesianZ, data_type: RecordDataType::F64 },
            Record { name: RecordName::Intensity, data_type: RecordDataType::Single { min: Some(0.0), max: Some(1.0) } },
            Record { name: RecordName::ColorRed, data_type: RecordDataType::Integer { min: 0, max: 255 } },
            Record { name: RecordName::ColorGreen, data_type: RecordDataType::Integer { min: 0, max: 255 } },
            Record { name: RecordName::ColorBlue, data_type: RecordDataType::Integer { min: 0, max: 255 } },
        ];
        let mut pc = w.add_pointcloud(&format!("{{8f1c6e2a-0000-4000-8000-scan0000000{s}}}"), proto).expect("pc");
        pc.set_name(Some(format!("scan {s}")));
        pc.set_transform(Some(Transform {
            rotation: Quaternion { w: q[0], x: q[1], y: q[2], z: q[3] },
            translation: Translation { x: t[0], y: t[1], z: t[2] },
        }));
        // The same room in world space, seen from each pose: world → local.
        let (qw, qx, qy, qz) = (q[0], q[1], q[2], q[3]);
        let rot = [
            [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qw * qz), 2.0 * (qx * qz + qw * qy)],
            [2.0 * (qx * qy + qw * qz), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qw * qx)],
            [2.0 * (qx * qz - qw * qy), 2.0 * (qy * qz + qw * qx), 1.0 - 2.0 * (qx * qx + qy * qy)],
        ];
        for _ in 0..n {
            let k = rnd();
            let (u, v) = (rnd(), rnd());
            let wpt = if k < 0.4 {
                [998.0 + 10.0 * u, 1996.0 + 10.0 * v, 49.0]
            } else if k < 0.6 {
                [998.0 + 10.0 * u, 1996.0, 49.0 + 4.0 * v]
            } else if k < 0.8 {
                [998.0, 1996.0 + 10.0 * u, 49.0 + 4.0 * v]
            } else {
                [1001.0 + 1.5 * u, 1999.0 + 0.8 * v, 49.0 + 1.2 * rnd()]
            };
            let d = [wpt[0] - t[0], wpt[1] - t[1], wpt[2] - t[2]];
            let l: Vec<f64> = (0..3).map(|i| rot[0][i] * d[0] + rot[1][i] * d[1] + rot[2][i] * d[2] + (rnd() - 0.5) * 0.004).collect();
            pc.add_point(vec![
                RecordValue::Double(l[0]),
                RecordValue::Double(l[1]),
                RecordValue::Double(l[2]),
                RecordValue::Single(rnd() as f32),
                RecordValue::Integer((k * 255.0) as i64),
                RecordValue::Integer((u * 255.0) as i64),
                RecordValue::Integer((v * 255.0) as i64),
            ])
            .expect("point");
        }
        pc.finalize().expect("finalize scan");
    }
    w.finalize().expect("finalize");
    println!("{out}: 2 scans × {n} points");
}
