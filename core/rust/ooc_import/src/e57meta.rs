//! E57 metadata: the XML section, read the way libE57Format's Simple API reads
//! it (ReaderImpl::ReadData3D / ReadImage2D / GetE57Root), and its JSON
//! projection (E57Metadata.cpp).
//!
//! The JSON blobs this module writes are read back by the C++ exporter
//! (e57Data3DFromJson / e57Image2DFromJson), so they carry the same keys, the
//! same value types and — where a field is absent from the file — the same
//! format-specific sentinels libE57Format initialises its structs with.

use crate::ctx::Result;
use crate::io::{le_u64, read_up_to};
use roxmltree::Node;
use serde_json::{json, Map, Value};
use std::fs::File;
use std::io::{Read, Seek, SeekFrom};
use std::path::Path;

const FLOAT_MAX: f32 = f32::MAX;
const DOUBLE_MAX: f64 = f64::MAX;
const DOUBLE_MIN: f64 = -f64::MAX;

// ── XML section extraction (e57XmlSection) ───────────────────────────────────
/// The XML section's logical bytes: an E57 file is paged, and the last 4
/// bytes of every page are a CRC that is not part of the document.
pub fn xml_section(path: &Path) -> Result<Vec<u8>> {
    let mut f = File::open(path).map_err(|e| format!("Cannot open {}: {e}", path.display()))?;
    let mut head = [0u8; 48];
    let n = read_up_to(&mut f, &mut head).map_err(|e| e.to_string())?;
    if n < 48 || &head[0..8] != b"ASTM-E57" {
        return Err("Not an E57 file (bad signature)".into());
    }
    let xml_offset = le_u64(&head, 24);
    let xml_length = le_u64(&head, 32);
    let page_size = le_u64(&head, 40);
    if page_size < 8 || xml_length == 0 || xml_length > (1u64 << 30) {
        return Err("E57 header declares an implausible XML section".into());
    }
    let logical_per_page = page_size - 4;
    let mut xml = Vec::with_capacity(xml_length as usize);
    let mut phys = xml_offset;
    let mut remaining = xml_length;
    while remaining > 0 {
        let off_in_page = phys % page_size;
        if off_in_page >= logical_per_page {
            phys += page_size - off_in_page; // on the CRC: skip to the next page
            continue;
        }
        let take = (logical_per_page - off_in_page).min(remaining);
        f.seek(SeekFrom::Start(phys)).map_err(|e| e.to_string())?;
        let start = xml.len();
        xml.resize(start + take as usize, 0);
        f.read_exact(&mut xml[start..]).map_err(|_| "E57 XML section is truncated".to_string())?;
        phys += take;
        remaining -= take;
    }
    Ok(xml)
}

// ── Typed node access with libE57Format's defaults ───────────────────────────

#[derive(Clone, Copy)]
pub struct X<'a, 'i>(pub Node<'a, 'i>);

impl<'a, 'i> X<'a, 'i> {
    /// Qualified element name: "prefix:local" for extension elements.
    pub fn qname(&self) -> String {
        let tn = self.0.tag_name();
        match tn.namespace().and_then(|uri| self.0.lookup_prefix(uri)) {
            Some(p) if !p.is_empty() => format!("{p}:{}", tn.name()),
            _ => tn.name().to_string(),
        }
    }
    pub fn children(&self) -> impl Iterator<Item = X<'a, 'i>> {
        self.0.children().filter(|c| c.is_element()).map(X)
    }
    pub fn get(&self, name: &str) -> Option<X<'a, 'i>> {
        self.children().find(|c| c.qname() == name)
    }
    pub fn defined(&self, name: &str) -> bool {
        self.get(name).is_some()
    }
    pub fn ty(&self) -> &'a str {
        self.0.attribute("type").unwrap_or("")
    }
    fn text(&self) -> &'a str {
        self.0.text().map(str::trim).unwrap_or("")
    }
    fn attr_i64(&self, name: &str, dflt: i64) -> i64 {
        self.0.attribute(name).and_then(|s| s.trim().parse().ok()).unwrap_or(dflt)
    }
    fn attr_f64(&self, name: &str, dflt: f64) -> f64 {
        self.0.attribute(name).and_then(|s| s.trim().parse().ok()).unwrap_or(dflt)
    }
    pub fn string(&self) -> String {
        self.0.text().unwrap_or("").to_string()
    }
    pub fn float(&self) -> f64 {
        self.text().parse().unwrap_or(0.0)
    }
    pub fn int(&self) -> i64 {
        self.text().parse().unwrap_or(0)
    }
    pub fn scale(&self) -> f64 {
        self.attr_f64("scale", 1.0)
    }
    pub fn offset(&self) -> f64 {
        self.attr_f64("offset", 0.0)
    }
    pub fn scaled(&self) -> f64 {
        self.int() as f64 * self.scale() + self.offset()
    }
    pub fn int_min(&self) -> i64 {
        self.attr_i64("minimum", i64::MIN)
    }
    pub fn int_max(&self) -> i64 {
        self.attr_i64("maximum", i64::MAX)
    }
    pub fn is_single(&self) -> bool {
        self.0.attribute("precision") == Some("single")
    }
    pub fn float_min(&self) -> f64 {
        self.attr_f64("minimum", if self.is_single() { -(FLOAT_MAX as f64) } else { DOUBLE_MIN })
    }
    pub fn float_max(&self) -> f64 {
        self.attr_f64("maximum", if self.is_single() { FLOAT_MAX as f64 } else { DOUBLE_MAX })
    }
    pub fn blob(&self) -> (u64, u64) {
        (self.attr_i64("fileOffset", 0) as u64, self.attr_i64("length", 0) as u64)
    }

    fn str_of(&self, name: &str) -> String {
        self.get(name).map(|n| n.string()).unwrap_or_default()
    }
    fn float_of(&self, name: &str) -> f64 {
        self.get(name).map(|n| n.float()).unwrap_or(0.0)
    }
    fn int_of(&self, name: &str) -> i64 {
        self.get(name).map(|n| n.int()).unwrap_or(0)
    }
    fn scaled_of(&self, name: &str) -> f64 {
        self.get(name).map(|n| n.scaled()).unwrap_or(0.0)
    }
}

/// Numerical node types as e57::NumericalNodeType numbers them.
pub const NT_INTEGER: i32 = 0;
pub const NT_SCALED: i32 = 1;
pub const NT_FLOAT: i32 = 2;
pub const NT_DOUBLE: i32 = 3;

// ── Data3D, as libE57Format fills it ─────────────────────────────────────────

#[derive(Clone, Debug)]
pub struct DateTime {
    pub value: f64,
    pub atomic: i32,
}

#[derive(Clone, Debug)]
pub struct Pose {
    pub rot: [f64; 4], // w, x, y, z
    pub tr: [f64; 3],
}

impl Default for Pose {
    fn default() -> Self {
        Pose { rot: [1.0, 0.0, 0.0, 0.0], tr: [0.0; 3] }
    }
}

#[derive(Clone, Debug)]
pub struct PointFields {
    pub cartesian_x: bool,
    pub cartesian_y: bool,
    pub cartesian_z: bool,
    pub cartesian_invalid_state: bool,
    pub spherical_range: bool,
    pub spherical_azimuth: bool,
    pub spherical_elevation: bool,
    pub spherical_invalid_state: bool,
    pub point_range_minimum: f64,
    pub point_range_maximum: f64,
    pub point_range_node_type: i32,
    pub point_range_scale: f64,
    pub angle_minimum: f64,
    pub angle_maximum: f64,
    pub angle_node_type: i32,
    pub angle_scale: f64,
    pub row_index: bool,
    pub row_index_maximum: u32,
    pub column_index: bool,
    pub column_index_maximum: u32,
    pub return_index: bool,
    pub return_count: bool,
    pub return_maximum: u8,
    pub time_stamp: bool,
    pub is_time_stamp_invalid: bool,
    pub time_minimum: f64,
    pub time_maximum: f64,
    pub time_node_type: i32,
    pub time_scale: f64,
    pub intensity: bool,
    pub is_intensity_invalid: bool,
    pub intensity_node_type: i32,
    pub intensity_scale: f64,
    pub color_red: bool,
    pub color_green: bool,
    pub color_blue: bool,
    pub is_color_invalid: bool,
    pub normal_x: bool,
    pub normal_y: bool,
    pub normal_z: bool,
}

impl Default for PointFields {
    fn default() -> Self {
        PointFields {
            cartesian_x: false,
            cartesian_y: false,
            cartesian_z: false,
            cartesian_invalid_state: false,
            spherical_range: false,
            spherical_azimuth: false,
            spherical_elevation: false,
            spherical_invalid_state: false,
            point_range_minimum: DOUBLE_MIN,
            point_range_maximum: DOUBLE_MAX,
            point_range_node_type: NT_FLOAT,
            point_range_scale: 0.0,
            angle_minimum: DOUBLE_MIN,
            angle_maximum: DOUBLE_MAX,
            angle_node_type: NT_FLOAT,
            angle_scale: 0.0,
            row_index: false,
            row_index_maximum: u32::MAX,
            column_index: false,
            column_index_maximum: u32::MAX,
            return_index: false,
            return_count: false,
            return_maximum: u8::MAX,
            time_stamp: false,
            is_time_stamp_invalid: false,
            time_minimum: DOUBLE_MIN,
            time_maximum: DOUBLE_MAX,
            time_node_type: NT_FLOAT,
            time_scale: 0.0,
            intensity: false,
            is_intensity_invalid: false,
            intensity_node_type: NT_FLOAT,
            intensity_scale: 0.0,
            color_red: false,
            color_green: false,
            color_blue: false,
            is_color_invalid: false,
            normal_x: false,
            normal_y: false,
            normal_z: false,
        }
    }
}

#[derive(Clone, Debug)]
pub struct Data3D {
    pub name: String,
    pub guid: String,
    pub description: String,
    pub original_guids: Vec<String>,
    pub sensor_vendor: String,
    pub sensor_model: String,
    pub sensor_serial_number: String,
    pub sensor_hardware_version: String,
    pub sensor_software_version: String,
    pub sensor_firmware_version: String,
    pub temperature: f32,
    pub relative_humidity: f32,
    pub atmospheric_pressure: f32,
    pub acquisition_start: DateTime,
    pub acquisition_end: DateTime,
    pub pose: Pose,
    /// rowMin, rowMax, colMin, colMax, retMin, retMax
    pub index_bounds: [i64; 6],
    /// xMin, xMax, yMin, yMax, zMin, zMax
    pub cartesian_bounds: [f64; 6],
    /// rangeMin, rangeMax, elevMin, elevMax, azStart, azEnd
    pub spherical_bounds: [f64; 6],
    pub intensity_limits: [f64; 2],
    /// rMin, rMax, gMin, gMax, bMin, bMax
    pub color_limits: [f64; 6],
    pub point_fields: PointFields,
    pub point_count: i64,
}

impl Default for Data3D {
    fn default() -> Self {
        let half_pi = std::f64::consts::PI / 2.0;
        Data3D {
            name: String::new(),
            guid: String::new(),
            description: String::new(),
            original_guids: Vec::new(),
            sensor_vendor: String::new(),
            sensor_model: String::new(),
            sensor_serial_number: String::new(),
            sensor_hardware_version: String::new(),
            sensor_software_version: String::new(),
            sensor_firmware_version: String::new(),
            temperature: FLOAT_MAX,
            relative_humidity: FLOAT_MAX,
            atmospheric_pressure: FLOAT_MAX,
            acquisition_start: DateTime { value: 0.0, atomic: 0 },
            acquisition_end: DateTime { value: 0.0, atomic: 0 },
            pose: Pose::default(),
            index_bounds: [0; 6],
            cartesian_bounds: [-DOUBLE_MAX, DOUBLE_MAX, -DOUBLE_MAX, DOUBLE_MAX, -DOUBLE_MAX, DOUBLE_MAX],
            spherical_bounds: [
                0.0,
                DOUBLE_MAX,
                -half_pi,
                half_pi,
                -std::f64::consts::PI,
                std::f64::consts::PI,
            ],
            intensity_limits: [0.0, 0.0],
            color_limits: [0.0; 6],
            point_fields: PointFields::default(),
            point_count: 0,
        }
    }
}

fn read_date_time(n: Option<X>) -> Option<DateTime> {
    let n = n?;
    Some(DateTime {
        value: n.float_of("dateTimeValue"),
        atomic: n.get("isAtomicClockReferenced").map(|a| a.int() as i32).unwrap_or(0),
    })
}

fn read_pose(n: Option<X>, out: &mut Pose) {
    let Some(p) = n else { return };
    if let Some(r) = p.get("rotation") {
        out.rot = [r.float_of("w"), r.float_of("x"), r.float_of("y"), r.float_of("z")];
    }
    if let Some(t) = p.get("translation") {
        out.tr = [t.float_of("x"), t.float_of("y"), t.float_of("z")];
    }
}

/// (minimum, maximum, node type, scale) of a numeric prototype field, as the
/// pointRange / angle / time groups record it. None for an Integer node.
fn numeric_range(n: &X, field: &str) -> Result<Option<(f64, f64, i32, f64)>> {
    match n.ty() {
        "Integer" => Ok(None),
        "ScaledInteger" => {
            let (s, o) = (n.scale(), n.offset());
            Ok(Some((n.int_min() as f64 * s + o, n.int_max() as f64 * s + o, NT_SCALED, s)))
        }
        "Float" => Ok(Some((
            n.float_min(),
            n.float_max(),
            if n.is_single() { NT_FLOAT } else { NT_DOUBLE },
            0.0,
        ))),
        t => Err(format!("invalid node type reading {field} field: {t}")),
    }
}

/// ReaderImpl::ReadData3D for one data3D child.
pub fn read_data3d(scan: X, nor_ext: bool) -> Result<Data3D> {
    let mut d = Data3D::default();
    let points = scan.get("points").ok_or("E57 scan has no points node")?;
    let proto = points.get("prototype").ok_or("E57 scan has no prototype")?;

    d.guid = scan.str_of("guid");
    d.point_count = points.attr_i64("recordCount", 0);
    d.name = scan.str_of("name");
    d.description = scan.str_of("description");
    if let Some(og) = scan.get("originalGuids") {
        d.original_guids = og.children().map(|c| c.string()).collect();
    }
    d.sensor_vendor = scan.str_of("sensorVendor");
    d.sensor_model = scan.str_of("sensorModel");
    d.sensor_serial_number = scan.str_of("sensorSerialNumber");
    d.sensor_hardware_version = scan.str_of("sensorHardwareVersion");
    d.sensor_software_version = scan.str_of("sensorSoftwareVersion");
    d.sensor_firmware_version = scan.str_of("sensorFirmwareVersion");
    if let Some(n) = scan.get("temperature") {
        d.temperature = n.float() as f32;
    }
    if let Some(n) = scan.get("relativeHumidity") {
        d.relative_humidity = n.float() as f32;
    }
    if let Some(n) = scan.get("atmosphericPressure") {
        d.atmospheric_pressure = n.float() as f32;
    }

    if let Some(ib) = scan.get("indexBounds") {
        if ib.defined("rowMaximum") {
            d.index_bounds[0] = ib.int_of("rowMinimum");
            d.index_bounds[1] = ib.int_of("rowMaximum");
        }
        if ib.defined("columnMaximum") {
            d.index_bounds[2] = ib.int_of("columnMinimum");
            d.index_bounds[3] = ib.int_of("columnMaximum");
        }
        if ib.defined("returnMaximum") {
            d.index_bounds[4] = ib.int_of("returnMinimum");
            d.index_bounds[5] = ib.int_of("returnMaximum");
        }
    }

    if let Some(bb) = scan.get("cartesianBounds") {
        let names = ["xMinimum", "xMaximum", "yMinimum", "yMaximum", "zMinimum", "zMaximum"];
        match bb.get("xMinimum").map(|n| n.ty()) {
            Some("ScaledInteger") => {
                for (i, n) in names.iter().enumerate() {
                    d.cartesian_bounds[i] = bb.scaled_of(n);
                }
            }
            Some("Float") => {
                for (i, n) in names.iter().enumerate() {
                    d.cartesian_bounds[i] = bb.float_of(n);
                }
            }
            _ => {}
        }
    }

    if let Some(sb) = scan.get("sphericalBounds") {
        let pairs = [
            ("rangeMinimum", "rangeMaximum", 0usize),
            ("elevationMinimum", "elevationMaximum", 2),
            ("azimuthStart", "azimuthEnd", 4),
        ];
        for (a, b, at) in pairs {
            match sb.get(a).map(|n| n.ty()) {
                Some("ScaledInteger") => {
                    d.spherical_bounds[at] = sb.scaled_of(a);
                    d.spherical_bounds[at + 1] = sb.scaled_of(b);
                }
                Some("Float") => {
                    d.spherical_bounds[at] = sb.float_of(a);
                    d.spherical_bounds[at + 1] = sb.float_of(b);
                }
                _ => {}
            }
        }
    }

    read_pose(scan.get("pose"), &mut d.pose);
    if let Some(dt) = read_date_time(scan.get("acquisitionStart")) {
        d.acquisition_start = dt;
    }
    if let Some(dt) = read_date_time(scan.get("acquisitionEnd")) {
        d.acquisition_end = dt;
    }

    // ── Prototype ────────────────────────────────────────────────────────────
    let pf = &mut d.point_fields;
    pf.cartesian_x = proto.defined("cartesianX");
    pf.cartesian_y = proto.defined("cartesianY");
    pf.cartesian_z = proto.defined("cartesianZ");
    pf.cartesian_invalid_state = proto.defined("cartesianInvalidState");
    pf.point_range_minimum = 0.0;
    pf.point_range_maximum = 0.0;
    let range_src = proto
        .get("cartesianX")
        .map(|n| (n, "cartesianX"))
        .or_else(|| proto.get("sphericalRange").map(|n| (n, "sphericalRange")));
    if let Some((n, name)) = range_src {
        if let Some((mn, mx, nt, sc)) = numeric_range(&n, name)? {
            pf.point_range_minimum = mn;
            pf.point_range_maximum = mx;
            pf.point_range_node_type = nt;
            if nt == NT_SCALED {
                pf.point_range_scale = sc;
            }
        }
    }

    pf.spherical_range = proto.defined("sphericalRange");
    pf.spherical_azimuth = proto.defined("sphericalAzimuth");
    pf.spherical_elevation = proto.defined("sphericalElevation");
    pf.spherical_invalid_state = proto.defined("sphericalInvalidState");
    pf.angle_minimum = 0.0;
    pf.angle_maximum = 0.0;
    if let Some(n) = proto.get("sphericalAzimuth") {
        if n.ty() == "Integer" {
            return Err("invalid node type reading sphericalAzimuth field: Integer".into());
        }
        if let Some((mn, mx, nt, sc)) = numeric_range(&n, "sphericalAzimuth")? {
            pf.angle_minimum = mn;
            pf.angle_maximum = mx;
            pf.angle_node_type = nt;
            if nt == NT_SCALED {
                pf.angle_scale = sc;
            }
        }
    }

    pf.row_index = proto.defined("rowIndex");
    pf.column_index = proto.defined("columnIndex");
    pf.row_index_maximum = 0;
    pf.column_index_maximum = 0;
    if let Some(n) = proto.get("rowIndex") {
        pf.row_index_maximum = n.int_max() as u32;
    }
    if let Some(n) = proto.get("columnIndex") {
        pf.column_index_maximum = n.int_max() as u32;
    }

    pf.return_index = proto.defined("returnIndex");
    pf.return_count = proto.defined("returnCount");
    pf.return_maximum = 0;
    if let Some(n) = proto.get("returnIndex") {
        pf.return_maximum = n.int_max() as u8;
    }

    pf.time_stamp = proto.defined("timeStamp");
    pf.is_time_stamp_invalid = proto.defined("isTimeStampInvalid");
    pf.time_maximum = 0.0;
    pf.time_minimum = 0.0;
    if let Some(n) = proto.get("timeStamp") {
        if n.ty() == "Integer" {
            pf.time_maximum = n.int_max() as f64;
            pf.time_minimum = n.int_min() as f64;
            pf.time_node_type = NT_INTEGER;
        } else if let Some((mn, mx, nt, sc)) = numeric_range(&n, "timeStamp")? {
            pf.time_minimum = mn;
            pf.time_maximum = mx;
            pf.time_node_type = nt;
            if nt == NT_SCALED {
                pf.time_scale = sc;
            }
        }
    }

    pf.intensity = proto.defined("intensity");
    pf.is_intensity_invalid = proto.defined("isIntensityInvalid");
    d.intensity_limits = [0.0, 0.0];
    if let Some(il) = scan.get("intensityLimits") {
        let lim = |name: &str| -> Option<f64> {
            let n = il.get(name)?;
            Some(match n.ty() {
                "ScaledInteger" => n.scaled(),
                "Float" => n.float(),
                "Integer" => n.int() as f64,
                _ => return None,
            })
        };
        if let (Some(mx), Some(mn)) = (lim("intensityMaximum"), lim("intensityMinimum")) {
            d.intensity_limits = [mn, mx];
        }
    }
    if let Some(n) = proto.get("intensity") {
        match n.ty() {
            "Integer" => {
                if d.intensity_limits[1] == 0.0 {
                    d.intensity_limits = [n.int_min() as f64, n.int_max() as f64];
                }
                pf.intensity_node_type = NT_INTEGER;
            }
            "ScaledInteger" => {
                let (s, o) = (n.scale(), n.offset());
                if d.intensity_limits[1] == 0.0 {
                    d.intensity_limits = [n.int_min() as f64 * s + o, n.int_max() as f64 * s + o];
                }
                pf.intensity_node_type = NT_SCALED;
                pf.intensity_scale = s;
            }
            "Float" => {
                d.intensity_limits = [n.float_min(), n.float_max()];
                pf.intensity_node_type = if n.is_single() { NT_FLOAT } else { NT_DOUBLE };
            }
            t => return Err(format!("invalid node type reading intensity field: {t}")),
        }
    }

    pf.color_red = proto.defined("colorRed");
    pf.color_green = proto.defined("colorGreen");
    pf.color_blue = proto.defined("colorBlue");
    pf.is_color_invalid = proto.defined("isColorInvalid");
    d.color_limits = [0.0; 6];
    if let Some(cl) = scan.get("colorLimits") {
        let names = [
            "colorRedMinimum",
            "colorRedMaximum",
            "colorGreenMinimum",
            "colorGreenMaximum",
            "colorBlueMinimum",
            "colorBlueMaximum",
        ];
        match cl.get("colorRedMaximum").map(|n| n.ty()) {
            Some("ScaledInteger") => {
                for (i, n) in names.iter().enumerate() {
                    d.color_limits[i] = cl.scaled_of(n);
                }
            }
            Some("Float") => {
                for (i, n) in names.iter().enumerate() {
                    d.color_limits[i] = cl.float_of(n);
                }
            }
            Some("Integer") => {
                for (i, n) in names.iter().enumerate() {
                    d.color_limits[i] = cl.int_of(n) as f64;
                }
            }
            _ => {}
        }
    }
    // _readColourRanges: limits from the prototype when colorLimits left them 0.
    for (ch, name) in ["colorRed", "colorGreen", "colorBlue"].iter().enumerate() {
        if d.color_limits[ch * 2 + 1] != 0.0 {
            continue;
        }
        let Some(n) = proto.get(name) else { continue };
        match n.ty() {
            "Integer" => {
                d.color_limits[ch * 2] = (n.int_min() as u16) as f64;
                d.color_limits[ch * 2 + 1] = (n.int_max() as u16) as f64;
            }
            "ScaledInteger" => {
                let (s, o) = (n.scale(), n.offset());
                d.color_limits[ch * 2] = (n.int_min() as u16) as f64 * s + o;
                d.color_limits[ch * 2 + 1] = (n.int_max() as u16) as f64 * s + o;
            }
            "Float" => {
                d.color_limits[ch * 2] = (n.float_min() as u16) as f64;
                d.color_limits[ch * 2 + 1] = (n.float_max() as u16) as f64;
            }
            _ => {}
        }
    }

    if nor_ext {
        pf.normal_x = proto.defined("nor:normalX");
        pf.normal_y = proto.defined("nor:normalY");
        pf.normal_z = proto.defined("nor:normalZ");
    }
    Ok(d)
}

fn i64s(v: i64) -> Value {
    Value::String(v.to_string())
}

fn date_time_json(d: &DateTime) -> Value {
    json!({ "dateTimeValue": d.value, "isAtomicClockReferenced": d.atomic })
}

fn pose_json(p: &Pose) -> Value {
    json!({
        "rotation": { "w": p.rot[0], "x": p.rot[1], "y": p.rot[2], "z": p.rot[3] },
        "translation": { "x": p.tr[0], "y": p.tr[1], "z": p.tr[2] },
    })
}

/// e57Data3DToJson.
pub fn data3d_json(d: &Data3D) -> Value {
    let pf = &d.point_fields;
    let fields = json!({
        "cartesianXField": pf.cartesian_x,
        "cartesianYField": pf.cartesian_y,
        "cartesianZField": pf.cartesian_z,
        "cartesianInvalidStateField": pf.cartesian_invalid_state,
        "sphericalRangeField": pf.spherical_range,
        "sphericalAzimuthField": pf.spherical_azimuth,
        "sphericalElevationField": pf.spherical_elevation,
        "sphericalInvalidStateField": pf.spherical_invalid_state,
        "pointRangeMinimum": pf.point_range_minimum,
        "pointRangeMaximum": pf.point_range_maximum,
        "pointRangeNodeType": pf.point_range_node_type,
        "pointRangeScale": pf.point_range_scale,
        "angleMinimum": pf.angle_minimum,
        "angleMaximum": pf.angle_maximum,
        "angleNodeType": pf.angle_node_type,
        "angleScale": pf.angle_scale,
        "rowIndexField": pf.row_index,
        "rowIndexMaximum": i64s(pf.row_index_maximum as i64),
        "columnIndexField": pf.column_index,
        "columnIndexMaximum": i64s(pf.column_index_maximum as i64),
        "returnIndexField": pf.return_index,
        "returnCountField": pf.return_count,
        "returnMaximum": pf.return_maximum as i32,
        "timeStampField": pf.time_stamp,
        "isTimeStampInvalidField": pf.is_time_stamp_invalid,
        "timeMinimum": pf.time_minimum,
        "timeMaximum": pf.time_maximum,
        "timeNodeType": pf.time_node_type,
        "timeScale": pf.time_scale,
        "intensityField": pf.intensity,
        "isIntensityInvalidField": pf.is_intensity_invalid,
        "intensityNodeType": pf.intensity_node_type,
        "intensityScale": pf.intensity_scale,
        "colorRedField": pf.color_red,
        "colorGreenField": pf.color_green,
        "colorBlueField": pf.color_blue,
        "isColorInvalidField": pf.is_color_invalid,
        "normalXField": pf.normal_x,
        "normalYField": pf.normal_y,
        "normalZField": pf.normal_z,
    });
    let ib = &d.index_bounds;
    let cb = &d.cartesian_bounds;
    let sb = &d.spherical_bounds;
    let cl = &d.color_limits;
    let mut o = Map::new();
    o.insert("name".into(), json!(d.name));
    o.insert("guid".into(), json!(d.guid));
    o.insert("description".into(), json!(d.description));
    if !d.original_guids.is_empty() {
        o.insert("originalGuids".into(), json!(d.original_guids));
    }
    o.insert("sensorVendor".into(), json!(d.sensor_vendor));
    o.insert("sensorModel".into(), json!(d.sensor_model));
    o.insert("sensorSerialNumber".into(), json!(d.sensor_serial_number));
    o.insert("sensorHardwareVersion".into(), json!(d.sensor_hardware_version));
    o.insert("sensorSoftwareVersion".into(), json!(d.sensor_software_version));
    o.insert("sensorFirmwareVersion".into(), json!(d.sensor_firmware_version));
    o.insert("temperature".into(), json!(d.temperature as f64));
    o.insert("relativeHumidity".into(), json!(d.relative_humidity as f64));
    o.insert("atmosphericPressure".into(), json!(d.atmospheric_pressure as f64));
    o.insert("acquisitionStart".into(), date_time_json(&d.acquisition_start));
    o.insert("acquisitionEnd".into(), date_time_json(&d.acquisition_end));
    o.insert("pose".into(), pose_json(&d.pose));
    o.insert(
        "indexBounds".into(),
        json!({
            "rowMinimum": i64s(ib[0]), "rowMaximum": i64s(ib[1]),
            "columnMinimum": i64s(ib[2]), "columnMaximum": i64s(ib[3]),
            "returnMinimum": i64s(ib[4]), "returnMaximum": i64s(ib[5]),
        }),
    );
    o.insert(
        "cartesianBounds".into(),
        json!({
            "xMinimum": cb[0], "xMaximum": cb[1], "yMinimum": cb[2],
            "yMaximum": cb[3], "zMinimum": cb[4], "zMaximum": cb[5],
        }),
    );
    o.insert(
        "sphericalBounds".into(),
        json!({
            "rangeMinimum": sb[0], "rangeMaximum": sb[1],
            "elevationMinimum": sb[2], "elevationMaximum": sb[3],
            "azimuthStart": sb[4], "azimuthEnd": sb[5],
        }),
    );
    o.insert(
        "intensityLimits".into(),
        json!({ "intensityMinimum": d.intensity_limits[0], "intensityMaximum": d.intensity_limits[1] }),
    );
    o.insert(
        "colorLimits".into(),
        json!({
            "colorRedMinimum": cl[0], "colorRedMaximum": cl[1],
            "colorGreenMinimum": cl[2], "colorGreenMaximum": cl[3],
            "colorBlueMinimum": cl[4], "colorBlueMaximum": cl[5],
        }),
    );
    o.insert("pointFields".into(), fields);
    o.insert("pointCount".into(), i64s(d.point_count));
    Value::Object(o)
}

// ── Image2D ──────────────────────────────────────────────────────────────────

#[derive(Clone, Debug, Default)]
pub struct RepCore {
    pub jpeg: Option<(u64, u64)>,
    pub png: Option<(u64, u64)>,
    pub mask: Option<(u64, u64)>,
    pub width: i32,
    pub height: i32,
}

/// One image header plus where its pixel data lives.
pub struct Image2D {
    pub json: Value,
    /// (projection, image type, blob offset, blob length), as GetImage2DSizes picks it.
    pub data: Option<(i32, i32, u64, u64)>,
}

fn rep_core(n: &X) -> RepCore {
    RepCore {
        jpeg: n.get("jpegImage").map(|b| b.blob()),
        png: n.get("pngImage").map(|b| b.blob()),
        mask: n.get("imageMask").map(|b| b.blob()),
        width: n.int_of("imageWidth") as i32,
        height: n.int_of("imageHeight") as i32,
    }
}

fn rep_core_json(r: &RepCore, o: &mut Map<String, Value>) {
    o.insert("jpegImageSize".into(), i64s(r.jpeg.map(|b| b.1 as i64).unwrap_or(0)));
    o.insert("pngImageSize".into(), i64s(r.png.map(|b| b.1 as i64).unwrap_or(0)));
    o.insert("imageMaskSize".into(), i64s(r.mask.map(|b| b.1 as i64).unwrap_or(0)));
    o.insert("imageWidth".into(), json!(r.width));
    o.insert("imageHeight".into(), json!(r.height));
}

/// _getImage2DNodeSizes: which blob of a representation holds the image.
fn node_image(n: &X) -> Option<(i32, u64, u64)> {
    if !n.defined("imageWidth") || !n.defined("imageHeight") {
        return None;
    }
    let r = rep_core(n);
    if let Some((off, len)) = r.jpeg {
        return Some((1, off, len));
    }
    if let Some((off, len)) = r.png {
        return Some((2, off, len));
    }
    if let Some((off, len)) = r.mask {
        return Some((3, off, len));
    }
    Some((0, 0, 0))
}

/// ReaderImpl::ReadImage2D + GetImage2DSizes, as e57Image2DToJson projects them.
pub fn read_image2d(img: X) -> Image2D {
    let mut o = Map::new();
    o.insert("name".into(), json!(img.str_of("name")));
    o.insert("guid".into(), json!(img.str_of("guid")));
    o.insert("description".into(), json!(img.str_of("description")));
    let dt = read_date_time(img.get("acquisitionDateTime")).unwrap_or(DateTime { value: 0.0, atomic: 0 });
    o.insert("acquisitionDateTime".into(), date_time_json(&dt));
    o.insert("associatedData3DGuid".into(), json!(img.str_of("associatedData3DGuid")));
    o.insert("sensorVendor".into(), json!(img.str_of("sensorVendor")));
    o.insert("sensorModel".into(), json!(img.str_of("sensorModel")));
    o.insert("sensorSerialNumber".into(), json!(img.str_of("sensorSerialNumber")));
    let mut pose = Pose::default();
    read_pose(img.get("pose"), &mut pose);
    o.insert("pose".into(), pose_json(&pose));

    let mut vis = Map::new();
    rep_core_json(&img.get("visualReferenceRepresentation").map(|n| rep_core(&n)).unwrap_or_default(), &mut vis);
    o.insert("visualReferenceRepresentation".into(), Value::Object(vis));

    // Only the first of pinhole / spherical / cylindrical is read.
    let pin_n = img.get("pinholeRepresentation");
    let sph_n = if pin_n.is_none() { img.get("sphericalRepresentation") } else { None };
    let cyl_n = if pin_n.is_none() && sph_n.is_none() { img.get("cylindricalRepresentation") } else { None };

    let mut pin = Map::new();
    rep_core_json(&pin_n.map(|n| rep_core(&n)).unwrap_or_default(), &mut pin);
    let f = |n: Option<X>, k: &str| n.map(|n| n.float_of(k)).unwrap_or(0.0);
    pin.insert("focalLength".into(), json!(f(pin_n, "focalLength")));
    pin.insert("pixelWidth".into(), json!(f(pin_n, "pixelWidth")));
    pin.insert("pixelHeight".into(), json!(f(pin_n, "pixelHeight")));
    pin.insert("principalPointX".into(), json!(f(pin_n, "principalPointX")));
    pin.insert("principalPointY".into(), json!(f(pin_n, "principalPointY")));
    o.insert("pinholeRepresentation".into(), Value::Object(pin));

    let mut sph = Map::new();
    rep_core_json(&sph_n.map(|n| rep_core(&n)).unwrap_or_default(), &mut sph);
    sph.insert("pixelWidth".into(), json!(f(sph_n, "pixelWidth")));
    sph.insert("pixelHeight".into(), json!(f(sph_n, "pixelHeight")));
    o.insert("sphericalRepresentation".into(), Value::Object(sph));

    let mut cyl = Map::new();
    rep_core_json(&cyl_n.map(|n| rep_core(&n)).unwrap_or_default(), &mut cyl);
    cyl.insert("pixelWidth".into(), json!(f(cyl_n, "pixelWidth")));
    cyl.insert("pixelHeight".into(), json!(f(cyl_n, "pixelHeight")));
    cyl.insert("radius".into(), json!(f(cyl_n, "radius")));
    cyl.insert("principalPointY".into(), json!(f(cyl_n, "principalPointY")));
    o.insert("cylindricalRepresentation".into(), Value::Object(cyl));

    // GetImage2DSizes: visual reference first, then the projections in order.
    let reps = [
        ("visualReferenceRepresentation", 1),
        ("pinholeRepresentation", 2),
        ("sphericalRepresentation", 3),
        ("cylindricalRepresentation", 4),
    ];
    let mut data = None;
    for (name, proj) in reps {
        if let Some(n) = img.get(name) {
            if let Some((ty, off, len)) = node_image(&n) {
                if ty != 0 && len > 0 {
                    data = Some((proj, ty, off, len));
                }
            }
            break;
        }
    }
    Image2D { json: Value::Object(o), data }
}

/// Root-level fields (GetE57Root).
pub struct Root {
    pub format_name: String,
    pub guid: String,
    pub version_major: i64,
    pub version_minor: i64,
    pub library_version: String,
    pub coordinate_metadata: String,
}

pub fn read_root(root: X) -> Root {
    Root {
        format_name: root.str_of("formatName"),
        guid: root.str_of("guid"),
        version_major: root.int_of("versionMajor"),
        version_minor: root.int_of("versionMinor"),
        library_version: root.str_of("e57LibraryVersion"),
        coordinate_metadata: root.str_of("coordinateMetadata"),
    }
}

/// Whether an extension namespace prefix is declared on the root element.
pub fn has_extension_prefix(root: &Node, prefix: &str) -> bool {
    root.namespaces().any(|ns| ns.name() == Some(prefix))
}

pub fn extension_uri(root: &Node, prefix: &str) -> Option<String> {
    root.namespaces().find(|ns| ns.name() == Some(prefix)).map(|ns| ns.uri().to_string())
}
