//! Dependency-free STL reader for profile creation.
//!
//! Binary and ASCII STL are supported. The mesh itself is never copied into
//! the avionics repo: only the numeric geometry derived here is written to the
//! profile manifest. Rocket meshes stay local, unversioned inputs.

use crate::json::Json;
use std::fs;
use std::path::Path;

/// Geometry extracted from a mesh, always reported in metres.
#[derive(Clone, Debug, PartialEq)]
pub struct Mesh {
    pub name: String,
    pub triangles: usize,
    pub units: String,
    pub bounds_min: [f64; 3],
    pub bounds_max: [f64; 3],
    pub extent_m: [f64; 3],
    pub volume_m3: f64,
}

fn scale_for(units: &str) -> Result<f64, String> {
    match units.trim().to_ascii_lowercase().as_str() {
        "mm" => Ok(0.001),
        "cm" => Ok(0.01),
        "m" | "metre" | "meter" => Ok(1.0),
        "in" | "inch" | "inches" => Ok(0.0254),
        other => Err(format!(
            "unsupported STL units '{other}'; use mm, cm, m or in"
        )),
    }
}

fn f32_at(bytes: &[u8], at: usize) -> Result<f32, String> {
    let chunk: [u8; 4] = bytes
        .get(at..at + 4)
        .ok_or("truncated STL: short float")?
        .try_into()
        .unwrap();
    Ok(f32::from_le_bytes(chunk))
}

fn mesh_from_triangles(
    name: String,
    units: &str,
    triangles: Vec<[[f64; 3]; 3]>,
) -> Result<Mesh, String> {
    let scale = scale_for(units)?;
    if triangles.is_empty() {
        return Err("STL contains no triangles".to_string());
    }
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    let mut signed_volume = 0.0f64;
    for tri in &triangles {
        for point in tri {
            for axis in 0..3 {
                let v = point[axis] * scale;
                if !v.is_finite() {
                    return Err("STL contains a non-finite vertex".to_string());
                }
                min[axis] = min[axis].min(v);
                max[axis] = max[axis].max(v);
            }
        }
        let a = tri[0];
        let b = tri[1];
        let c = tri[2];
        let cross = [
            b[1] * c[2] - b[2] * c[1],
            b[2] * c[0] - b[0] * c[2],
            b[0] * c[1] - b[1] * c[0],
        ];
        signed_volume += (a[0] * cross[0] + a[1] * cross[1] + a[2] * cross[2]) / 6.0;
    }
    Ok(Mesh {
        name,
        triangles: triangles.len(),
        units: units.to_ascii_lowercase(),
        bounds_min: min,
        bounds_max: max,
        extent_m: [max[0] - min[0], max[1] - min[1], max[2] - min[2]],
        volume_m3: (signed_volume * scale * scale * scale).abs(),
    })
}

fn parse_binary(bytes: &[u8], units: &str) -> Result<Mesh, String> {
    if bytes.len() < 84 {
        return Err("truncated binary STL header".to_string());
    }
    let count = u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize;
    let expected = 84usize.saturating_add(count.saturating_mul(50));
    if bytes.len() < expected {
        return Err(format!(
            "truncated binary STL: {count} triangles need {expected} bytes, got {}",
            bytes.len()
        ));
    }
    let mut triangles = Vec::with_capacity(count.min(1_000_000));
    for i in 0..count {
        let base = 84 + i * 50;
        let mut tri = [[0.0f64; 3]; 3];
        for vertex in 0..3 {
            for axis in 0..3 {
                tri[vertex][axis] = f32_at(bytes, base + 12 + vertex * 12 + axis * 4)? as f64;
            }
        }
        triangles.push(tri);
    }
    let name = String::from_utf8_lossy(&bytes[..80])
        .trim_end_matches('\0')
        .trim()
        .to_string();
    mesh_from_triangles(name, units, triangles)
}

fn parse_ascii(src: &str, units: &str) -> Result<Mesh, String> {
    let mut points = Vec::<[f64; 3]>::new();
    let mut name = String::new();
    for line in src.lines() {
        let text = line.trim();
        if name.is_empty() && text.to_ascii_lowercase().starts_with("solid ") {
            name = text[6..].trim().to_string();
        }
        if !text.to_ascii_lowercase().starts_with("vertex") {
            continue;
        }
        let mut parts = text.split_whitespace();
        parts.next(); // "vertex"
        let mut point = [0.0f64; 3];
        for axis in 0..3 {
            let token = parts
                .next()
                .ok_or_else(|| format!("ASCII STL vertex needs 3 values: {text}"))?;
            point[axis] = token
                .parse::<f64>()
                .map_err(|_| format!("bad STL vertex value '{token}'"))?;
        }
        points.push(point);
    }
    if points.len() % 3 != 0 {
        return Err(format!(
            "ASCII STL has {} vertices; expected a multiple of 3",
            points.len()
        ));
    }
    let triangles = points.chunks(3).map(|c| [c[0], c[1], c[2]]).collect();
    mesh_from_triangles(name, units, triangles)
}

/// Read a binary or ASCII STL file. `units` describes its coordinate scale.
pub fn read(path: &Path, units: &str) -> Result<Mesh, String> {
    let bytes = fs::read(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
    let ascii = bytes
        .get(..5)
        .map(|head| head.eq_ignore_ascii_case(b"solid"))
        .unwrap_or(false)
        && !bytes.windows(6).any(|w| w.eq_ignore_ascii_case(b"facet"));
    if ascii {
        let src = std::str::from_utf8(&bytes)
            .map_err(|_| "ASCII STL is not valid UTF-8".to_string())?;
        parse_ascii(src, units)
    } else {
        parse_binary(&bytes, units)
    }
}

/// Convert mesh metrics into the JSON block written to `profile.json`.
pub fn as_json(mesh: &Mesh) -> Json {
    let number = |v: f64| Json::Num(v);
    let vector = |v: [f64; 3]| Json::Arr(v.iter().map(|x| number(*x)).collect());
    Json::Obj(vec![
        ("source".to_string(), Json::Str(mesh.name.clone())),
        ("units".to_string(), Json::Str(mesh.units.clone())),
        ("triangles".to_string(), Json::Num(mesh.triangles as f64)),
        ("bounds_min_m".to_string(), vector(mesh.bounds_min)),
        ("bounds_max_m".to_string(), vector(mesh.bounds_max)),
        ("extent_m".to_string(), vector(mesh.extent_m)),
        ("volume_m3".to_string(), number(mesh.volume_m3)),
    ])
}

pub fn from_json(value: &Json) -> Result<Mesh, String> {
    let vec3 = |key: &str| -> Result<[f64; 3], String> {
        let items = value
            .get(key)
            .and_then(Json::items)
            .ok_or_else(|| format!("geometry.{key} missing"))?;
        if items.len() != 3 {
            return Err(format!("geometry.{key} needs 3 numbers"));
        }
        let mut out = [0.0; 3];
        for (i, item) in items.iter().enumerate() {
            out[i] = item.num().ok_or_else(|| format!("geometry.{key}[{i}] not a number"))?;
        }
        Ok(out)
    };
    let extent = vec3("extent_m")?;
    Ok(Mesh {
        name: value
            .get("source")
            .and_then(Json::text)
            .unwrap_or("unknown")
            .to_string(),
        triangles: value
            .get("triangles")
            .and_then(Json::num)
            .unwrap_or(0.0) as usize,
        units: value
            .get("units")
            .and_then(Json::text)
            .unwrap_or("mm")
            .to_string(),
        bounds_min: vec3("bounds_min_m")?,
        bounds_max: vec3("bounds_max_m")?,
        extent_m: extent,
        volume_m3: value
            .get("volume_m3")
            .and_then(Json::num)
            .unwrap_or(0.0),
    })
}

/// Parse a JSON number vector with either `_m` or `_mm` keys.
pub fn length(value: &Json, key: &str, default: f64) -> Result<f64, String> {
    let metres = key.strip_suffix("_m").unwrap_or(key);
    if let Some(v) = value.get(&format!("{metres}_m")).and_then(Json::num) {
        return Ok(v);
    }
    if let Some(v) = value.get(&format!("{metres}_mm")).and_then(Json::num) {
        return Ok(v / 1000.0);
    }
    Ok(default)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn binary_stl() -> Vec<u8> {
        let mut bytes = vec![0u8; 84 + 50];
        bytes[..13].copy_from_slice(b"test triangle");
        bytes[80..84].copy_from_slice(&1u32.to_le_bytes());
        let verts = [[0.0f32, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 20.0, 0.0]];
        for (i, v) in verts.iter().enumerate() {
            for (axis, value) in v.iter().enumerate() {
                let at = 84 + 12 + i * 12 + axis * 4;
                bytes[at..at + 4].copy_from_slice(&value.to_le_bytes());
            }
        }
        bytes
    }

    #[test]
    fn reads_binary_stl_in_millimetres() {
        let path = std::env::temp_dir().join("rocket-profile-stl-test.stl");
        fs::write(&path, binary_stl()).unwrap();
        let mesh = read(&path, "mm").unwrap();
        fs::remove_file(&path).unwrap();
        assert_eq!(mesh.triangles, 1);
        assert_eq!(mesh.extent_m, [0.01, 0.02, 0.0]);
        // One vertex is at the origin, so the tetrahedral sum is zero; the
        // extent check above is what verifies millimetre scaling here.
        assert_eq!(mesh.volume_m3, 0.0);
    }

    #[test]
    fn reads_ascii_stl() {
        let src = "solid plate\n facet normal 0 0 1\n  outer loop\n\
                   vertex 0 0 0\n vertex 1 0 0\n vertex 0 2 0\n\
                  endloop\n endfacet\nendsolid plate\n";
        let path = std::env::temp_dir().join("rocket-profile-ascii-test.stl");
        fs::write(&path, src).unwrap();
        let mesh = read(&path, "m").unwrap();
        fs::remove_file(&path).unwrap();
        assert_eq!(mesh.name, "plate");
        assert_eq!(mesh.extent_m, [1.0, 2.0, 0.0]);
    }

    #[test]
    fn rejects_bad_units_and_short_binary() {
        let path = std::env::temp_dir().join("rocket-profile-short-test.stl");
        fs::write(&path, [0u8; 20]).unwrap();
        assert!(read(&path, "mm").is_err());
        assert!(scale_for("parsecs").is_err());
        fs::remove_file(&path).unwrap();
    }
}
