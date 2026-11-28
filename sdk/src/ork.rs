//! Pure-Rust OpenRocket (`.ork`) to CAD/profile glue.
//!
//! A design is a ZIP archive containing one XML member. This module reads it
//! without crates or Python, generates watertight binary STL plates for the
//! body and each fin copy, and emits the compact `components.json` manifest the
//! profile builder consumes. Meshes stay local and unversioned; only text is
//! ever copied into a rocket profile.

use crate::json::{self, Json};
use crate::stl;
use crate::surfaces::fmt_g;
use std::fs;
use std::path::Path;

const SECTION_TAGS: [&str; 5] = ["nosecone", "bodytube", "transition", "tube", "innertube"];
const FIN_TAGS: [&str; 3] = ["trapezoidfinset", "freeformfinset", "finset"];
const TAU: f64 = std::f64::consts::PI * 2.0;
const EPS: f64 = 1e-9;

#[derive(Clone, Debug)]
struct Node {
    tag: String,
    attrs: Vec<(String, String)>,
    text: String,
    children: Vec<Node>,
}

impl Node {
    fn attr(&self, key: &str) -> Option<&str> {
        self.attrs
            .iter()
            .find(|(k, _)| k == key)
            .map(|(_, v)| v.as_str())
    }

    fn find(&self, tag: &str) -> Option<&Node> {
        self.children.iter().find(|child| child.tag == tag)
    }

    fn value(&self, tag: &str) -> Option<String> {
        self.find(tag).map(|child| child.text.trim().to_string())
    }

    fn number(&self, tag: &str) -> Option<f64> {
        let raw = self.value(tag)?;
        if raw.is_empty() || raw == "auto" {
            return None;
        }
        raw.parse().ok()
    }

    fn collect<'a>(&'a self, tag: &str, out: &mut Vec<&'a Node>) {
        if self.tag == tag {
            out.push(self);
        }
        for child in &self.children {
            child.collect(tag, out);
        }
    }
}

// ---------------------------------------------------------------------------
// Minimal XML reader: elements, attributes and direct character data are all
// the OpenRocket schema needs. No namespaces or DTD resolution are required.
// ---------------------------------------------------------------------------

struct Xml<'a> {
    bytes: &'a [u8],
    pos: usize,
}

fn decode_entities(text: &str) -> String {
    let mut out = String::new();
    let mut rest = text;
    while let Some(at) = rest.find('&') {
        out.push_str(&rest[..at]);
        rest = &rest[at + 1..];
        match rest.find(';') {
            Some(end) => {
                let entity = &rest[..end];
                let decoded = match entity {
                    "lt" => Some('<'),
                    "gt" => Some('>'),
                    "amp" => Some('&'),
                    "quot" => Some('"'),
                    "apos" => Some('\''),
                    _ if entity.starts_with("#x") || entity.starts_with("#X") => {
                        u32::from_str_radix(&entity[2..], 16)
                            .ok()
                            .and_then(char::from_u32)
                    }
                    _ if entity.starts_with('#') => entity[1..].parse::<u32>().ok().and_then(char::from_u32),
                    _ => None,
                };
                match decoded {
                    Some(c) => out.push(c),
                    None => {
                        out.push('&');
                        out.push_str(entity);
                        out.push(';');
                    }
                }
                rest = &rest[end + 1..];
            }
            None => {
                out.push('&');
                break;
            }
        }
    }
    out.push_str(rest);
    out
}

impl<'a> Xml<'a> {
    fn starts(&self, text: &str) -> bool {
        self.bytes.get(self.pos..self.pos + text.len()) == Some(text.as_bytes())
    }

    fn skip_to(&mut self, marker: &str) -> Result<(), String> {
        match self.bytes[self.pos..]
            .windows(marker.len())
            .position(|w| w == marker.as_bytes())
        {
            Some(at) => {
                self.pos += at + marker.len();
                Ok(())
            }
            None => Err(format!("unterminated '{marker}' in XML")),
        }
    }

    fn name(&mut self) -> Result<String, String> {
        let start = self.pos;
        while self.pos < self.bytes.len()
            && !self.bytes[self.pos].is_ascii_whitespace()
            && !matches!(self.bytes[self.pos], b'/' | b'>' | b'=')
        {
            self.pos += 1;
        }
        if start == self.pos {
            return Err(format!("expected XML name at byte {}", self.pos));
        }
        Ok(String::from_utf8_lossy(&self.bytes[start..self.pos]).into_owned())
    }

    fn space(&mut self) {
        while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_whitespace() {
            self.pos += 1;
        }
    }

    fn element(&mut self) -> Result<Node, String> {
        if self.bytes.get(self.pos) != Some(&b'<') {
            return Err(format!("expected '<' at byte {}", self.pos));
        }
        self.pos += 1;
        let tag = self.name()?;
        let mut node = Node {
            tag,
            attrs: Vec::new(),
            text: String::new(),
            children: Vec::new(),
        };
        loop {
            self.space();
            if self.starts("/>") {
                self.pos += 2;
                return Ok(node);
            }
            if self.bytes.get(self.pos) == Some(&b'>') {
                self.pos += 1;
                break;
            }
            let key = self.name()?;
            self.space();
            if self.bytes.get(self.pos) != Some(&b'=') {
                return Err(format!("XML attribute '{key}' has no value"));
            }
            self.pos += 1;
            self.space();
            let quote = *self
                .bytes
                .get(self.pos)
                .ok_or("unterminated XML attribute")?;
            if quote != b'"' && quote != b'\'' {
                return Err("XML attribute value must be quoted".to_string());
            }
            self.pos += 1;
            let start = self.pos;
            while self.pos < self.bytes.len() && self.bytes[self.pos] != quote {
                self.pos += 1;
            }
            let value = String::from_utf8_lossy(&self.bytes[start..self.pos]).into_owned();
            if self.pos >= self.bytes.len() {
                return Err("unterminated XML attribute".to_string());
            }
            self.pos += 1;
            node.attrs.push((key, decode_entities(&value)));
        }
        loop {
            if self.pos >= self.bytes.len() {
                return Err(format!("XML element '{}' was not closed", node.tag));
            }
            if self.starts("</") {
                self.pos += 2;
                let close = self.name()?;
                self.space();
                if self.bytes.get(self.pos) != Some(&b'>') {
                    return Err("bad XML closing tag".to_string());
                }
                self.pos += 1;
                if close != node.tag {
                    return Err(format!("XML closing tag '{close}' does not match '{}'", node.tag));
                }
                return Ok(node);
            }
            if self.starts("<?") {
                self.pos += 2;
                self.skip_to("?>")?;
            } else if self.starts("<!--") {
                self.pos += 4;
                self.skip_to("-->")?;
            } else if self.starts("<![CDATA[") {
                self.pos += 9;
                let start = self.pos;
                self.skip_to("]]>")?;
                let text = String::from_utf8_lossy(&self.bytes[start..self.pos - 3]);
                if !text.trim().is_empty() {
                    node.text.push_str(&text);
                }
            } else if self.bytes[self.pos] == b'<' {
                let child = self.element()?;
                node.children.push(child);
            } else {
                let start = self.pos;
                while self.pos < self.bytes.len() && self.bytes[self.pos] != b'<' {
                    self.pos += 1;
                }
                let text = String::from_utf8_lossy(&self.bytes[start..self.pos]);
                if !text.trim().is_empty() {
                    node.text.push_str(&decode_entities(&text));
                }
            }
        }
    }
}

fn parse_xml(bytes: &[u8]) -> Result<Node, String> {
    let mut xml = Xml { bytes, pos: 0 };
    loop {
        xml.space();
        if xml.starts("<?") {
            xml.pos += 2;
            xml.skip_to("?>")?;
        } else if xml.starts("<!--") {
            xml.pos += 4;
            xml.skip_to("-->")?;
        } else {
            break;
        }
    }
    xml.element()
}

// ---------------------------------------------------------------------------
// ZIP reader with a self-contained DEFLATE decoder (stored, fixed and dynamic
// Huffman blocks). OpenRocket writes a single deflated XML member.
// ---------------------------------------------------------------------------

fn u16_at(bytes: &[u8], at: usize) -> Result<u16, String> {
    let chunk: [u8; 2] = bytes
        .get(at..at + 2)
        .ok_or("truncated ZIP archive")?
        .try_into()
        .unwrap();
    Ok(u16::from_le_bytes(chunk))
}

fn u32_at(bytes: &[u8], at: usize) -> Result<u32, String> {
    let chunk: [u8; 4] = bytes
        .get(at..at + 4)
        .ok_or("truncated ZIP archive")?
        .try_into()
        .unwrap();
    Ok(u32::from_le_bytes(chunk))
}

struct Bits<'a> {
    data: &'a [u8],
    pos: usize,
    bit: u8,
}

impl<'a> Bits<'a> {
    fn read(&mut self, count: u8) -> Result<u32, String> {
        let mut value = 0u32;
        for i in 0..count {
            let byte = *self.data.get(self.pos).ok_or("truncated DEFLATE stream")?;
            value |= (((byte >> self.bit) & 1) as u32) << i;
            self.bit += 1;
            if self.bit == 8 {
                self.bit = 0;
                self.pos += 1;
            }
        }
        Ok(value)
    }

    fn align(&mut self) {
        if self.bit != 0 {
            self.bit = 0;
            self.pos += 1;
        }
    }
}

struct Huffman {
    table: Vec<Vec<i16>>,
}

fn reverse_bits(code: u32, len: usize) -> usize {
    let mut out = 0usize;
    for i in 0..len {
        out |= (((code >> i) & 1) as usize) << (len - 1 - i);
    }
    out
}

impl Huffman {
    fn new(lengths: &[u8], max_bits: usize) -> Result<Self, String> {
        let mut counts = vec![0u32; max_bits + 1];
        for &len in lengths {
            if len as usize > max_bits {
                return Err("DEFLATE code length out of range".to_string());
            }
            counts[len as usize] += 1;
        }
        let mut next = vec![0u32; max_bits + 1];
        let mut code = 0u32;
        for bits in 1..=max_bits {
            code = (code + counts[bits - 1]) << 1;
            next[bits] = code;
        }
        let mut table = vec![Vec::new(); max_bits + 1];
        for bits in 1..=max_bits {
            table[bits] = vec![-1; 1 << bits];
        }
        for (symbol, &len) in lengths.iter().enumerate() {
            if len == 0 {
                continue;
            }
            let code = next[len as usize];
            next[len as usize] += 1;
            table[len as usize][reverse_bits(code, len as usize)] = symbol as i16;
        }
        Ok(Self { table })
    }

    fn decode(&self, bits: &mut Bits<'_>) -> Result<u16, String> {
        let mut code = 0u32;
        for len in 1..self.table.len() {
            code |= bits.read(1)? << (len - 1);
            let symbol = self.table[len][code as usize];
            if symbol >= 0 {
                return Ok(symbol as u16);
            }
        }
        Err("invalid DEFLATE Huffman code".to_string())
    }
}

const LEN_BASE: [u16; 29] = [
    3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115,
    131, 163, 195, 227, 258,
];
const LEN_EXTRA: [u8; 29] = [
    0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0,
];
const DIST_BASE: [u16; 30] = [
    1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537,
    2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577,
];
const DIST_EXTRA: [u8; 30] = [
    0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12,
    13, 13,
];

fn fixed_trees() -> Result<(Huffman, Huffman), String> {
    let mut lit = vec![0u8; 288];
    for (symbol, len) in lit.iter_mut().enumerate() {
        *len = match symbol {
            0..=143 => 8,
            144..=255 => 9,
            256..=279 => 7,
            _ => 8,
        };
    }
    Ok((Huffman::new(&lit, 15)?, Huffman::new(&[5u8; 30], 15)?))
}

fn dynamic_trees(bits: &mut Bits<'_>) -> Result<(Huffman, Huffman), String> {
    let hlit = bits.read(5)? as usize + 257;
    let hdist = bits.read(5)? as usize + 1;
    let hclen = bits.read(4)? as usize + 4;
    let order = [16usize, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15];
    let mut code_lengths = [0u8; 19];
    for &index in order.iter().take(hclen) {
        code_lengths[index] = bits.read(3)? as u8;
    }
    let codes = Huffman::new(&code_lengths, 7)?;
    let mut lengths = Vec::with_capacity(hlit + hdist);
    while lengths.len() < hlit + hdist {
        let symbol = codes.decode(bits)?;
        match symbol {
            0..=15 => lengths.push(symbol as u8),
            16 => {
                let previous = *lengths.last().ok_or("DEFLATE repeat without a previous code")?;
                let count = bits.read(2)? as usize + 3;
                lengths.extend(std::iter::repeat(previous).take(count));
            }
            17 => {
                let count = bits.read(3)? as usize + 3;
                lengths.extend(std::iter::repeat(0u8).take(count));
            }
            18 => {
                let count = bits.read(7)? as usize + 11;
                lengths.extend(std::iter::repeat(0u8).take(count));
            }
            _ => return Err("invalid DEFLATE code-length symbol".to_string()),
        }
        if lengths.len() > hlit + hdist {
            return Err("DEFLATE code lengths overflow".to_string());
        }
    }
    let (lit, dist) = lengths.split_at(hlit);
    Ok((Huffman::new(lit, 15)?, Huffman::new(dist, 15)?))
}

fn inflate_blocks(data: &[u8], expected: usize) -> Result<Vec<u8>, String> {
    let mut bits = Bits {
        data,
        pos: 0,
        bit: 0,
    };
    let mut out = Vec::with_capacity(expected);
    loop {
        let last = bits.read(1)? != 0;
        let kind = bits.read(2)?;
        let (lit, dist) = match kind {
            0 => {
                bits.align();
                let len = bits.read(16)? as usize;
                let inverse = bits.read(16)? as usize;
                if len != (!inverse & 0xffff) {
                    return Err("DEFLATE stored block length mismatch".to_string());
                }
                for _ in 0..len {
                    out.push(bits.read(8)? as u8);
                }
                if last {
                    break;
                }
                continue;
            }
            1 => fixed_trees()?,
            2 => dynamic_trees(&mut bits)?,
            _ => return Err("reserved DEFLATE block type".to_string()),
        };
        loop {
            let symbol = lit.decode(&mut bits)?;
            match symbol {
                0..=255 => out.push(symbol as u8),
                256 => break,
                257..=285 => {
                    let index = (symbol - 257) as usize;
                    let length = LEN_BASE[index] as usize + bits.read(LEN_EXTRA[index])? as usize;
                    let distance_code = dist.decode(&mut bits)? as usize;
                    if distance_code >= DIST_BASE.len() {
                        return Err("invalid DEFLATE distance code".to_string());
                    }
                    let distance = DIST_BASE[distance_code] as usize
                        + bits.read(DIST_EXTRA[distance_code])? as usize;
                    if distance == 0 || distance > out.len() {
                        return Err("DEFLATE distance exceeds output".to_string());
                    }
                    for _ in 0..length {
                        let copy = out[out.len() - distance];
                        out.push(copy);
                    }
                }
                _ => return Err("invalid DEFLATE length symbol".to_string()),
            }
        }
        if last {
            break;
        }
    }
    if expected != 0 && out.len() != expected {
        return Err(format!(
            "DEFLATE size mismatch: expected {expected} bytes, got {}",
            out.len()
        ));
    }
    Ok(out)
}

fn ork_member(bytes: &[u8]) -> Result<Vec<u8>, String> {
    if bytes.len() < 22 {
        return Err("not a .ork ZIP or XML file".to_string());
    }
    let eocd = (0..=bytes.len() - 22)
        .rev()
        .find(|&at| bytes[at..at + 4] == [0x50, 0x4b, 0x05, 0x06])
        .ok_or("not a .ork ZIP archive")?;
    let entries = u16_at(bytes, eocd + 10)? as usize;
    let mut at = u32_at(bytes, eocd + 16)? as usize;
    for _ in 0..entries {
        if bytes.get(at..at + 4) != Some([0x50, 0x4b, 0x01, 0x02].as_slice()) {
            return Err("bad ZIP central directory".to_string());
        }
        let method = u16_at(bytes, at + 10)?;
        let compressed = u32_at(bytes, at + 20)? as usize;
        let uncompressed = u32_at(bytes, at + 24)? as usize;
        let name_len = u16_at(bytes, at + 28)? as usize;
        let extra_len = u16_at(bytes, at + 30)? as usize;
        let comment_len = u16_at(bytes, at + 32)? as usize;
        let local = u32_at(bytes, at + 42)? as usize;
        let name_at = at + 46;
        let name = bytes
            .get(name_at..name_at + name_len)
            .ok_or("truncated ZIP filename")?;
        let name = String::from_utf8_lossy(name);
        if name.to_ascii_lowercase().ends_with(".ork") {
            if bytes.get(local..local + 4) != Some([0x50, 0x4b, 0x03, 0x04].as_slice()) {
                return Err("bad ZIP local header".to_string());
            }
            let local_name = u16_at(bytes, local + 26)? as usize;
            let local_extra = u16_at(bytes, local + 28)? as usize;
            let start = local + 30 + local_name + local_extra;
            let data = bytes
                .get(start..start + compressed)
                .ok_or("truncated ZIP member")?;
            return match method {
                0 => Ok(data.to_vec()),
                8 => inflate_blocks(data, uncompressed),
                other => Err(format!("unsupported ZIP compression method {other}")),
            };
        }
        at = name_at + name_len + extra_len + comment_len;
    }
    Err(".ork archive has no XML member".to_string())
}

fn load_ork(path: &Path) -> Result<Node, String> {
    let bytes = fs::read(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
    let xml = if bytes.starts_with(b"PK") {
        ork_member(&bytes)?
    } else {
        bytes
    };
    parse_xml(&xml)
}

fn axial_position(element: &Node, aft_x: f64, fore_x: Option<f64>) -> f64 {
    let Some(position) = element.find("position") else {
        return aft_x;
    };
    let Ok(raw) = position.text.trim().parse::<f64>() else {
        return aft_x;
    };
    match position.attr("type").unwrap_or("bottom").trim().to_ascii_lowercase().as_str() {
        "absolute" => raw,
        "top" => fore_x.unwrap_or(aft_x) + raw,
        _ => aft_x + raw,
    }
}

#[derive(Clone, Debug)]
struct Section {
    kind: String,
    name: String,
    shape: String,
    length_m: f64,
    fore_radius_m: f64,
    aft_radius_m: f64,
    x0_m: f64,
    x1_m: f64,
}

impl Section {
    fn as_json(&self) -> Json {
        Json::Obj(vec![
            ("kind".to_string(), Json::Str(self.kind.clone())),
            ("name".to_string(), Json::Str(self.name.clone())),
            ("shape".to_string(), Json::Str(self.shape.clone())),
            ("length_m".to_string(), Json::Num(self.length_m)),
            ("fore_radius_m".to_string(), Json::Num(self.fore_radius_m)),
            ("aft_radius_m".to_string(), Json::Num(self.aft_radius_m)),
            ("x0_m".to_string(), Json::Num(self.x0_m)),
            ("x1_m".to_string(), Json::Num(self.x1_m)),
        ])
    }
}

#[derive(Clone, Debug)]
struct Fin {
    index: usize,
    name: String,
    kind: String,
    count: usize,
    raw_count: usize,
    x_m: f64,
    radius_offset_m: f64,
    angle_offset_deg: f64,
    thickness_m: f64,
    outline: Vec<(f64, f64)>,
    movable: bool,
    deflection_range_deg: [f64; 2],
    stl: Vec<String>,
}

fn fin_set(element: &Node, parent_x: f64, index: usize) -> Result<Fin, String> {
    let raw_count = element
        .number("fincount")
        .or_else(|| element.number("instancecount"))
        .unwrap_or(1.0) as usize;
    let root_chord = element.number("rootchord");
    let tip_chord = element.number("tipchord").unwrap_or(0.0);
    let sweep = element.number("sweeplength").unwrap_or(0.0);
    let height = element.number("height").unwrap_or(0.0);
    let thickness = element.number("thickness");
    let mut outline = Vec::new();
    if let Some(points) = element.find("finpoints") {
        for point in &points.children {
            if point.tag == "point" {
                let x = point.attr("x").and_then(|v| v.parse().ok()).unwrap_or(0.0);
                let y = point.attr("y").and_then(|v| v.parse().ok()).unwrap_or(0.0);
                outline.push((x, y));
            }
        }
    }
    if outline.is_empty() {
        if let (Some(root), Some(thickness)) = (root_chord, thickness) {
            if height > 0.0 && thickness > 0.0 {
                outline = vec![
                    (0.0, 0.0),
                    (sweep, height),
                    (sweep + tip_chord, height),
                    (root, 0.0),
                ];
            }
        }
    }
    if outline.len() < 3 || thickness.map_or(true, |t| t <= 0.0) {
        return Err(format!("fin set {index}: unsupported planform or thickness"));
    }
    let raw_name = element.value("name").unwrap_or_default();
    let mut name = String::new();
    for c in raw_name.chars() {
        if c.is_ascii_alphanumeric() {
            name.push(c.to_ascii_lowercase());
        } else {
            name.push('_');
        }
    }
    let name = name.trim_matches('_').split('_').filter(|s| !s.is_empty()).collect::<Vec<_>>().join("_");
    Ok(Fin {
        index,
        name: if name.is_empty() { "fin".to_string() } else { name },
        kind: "fin".to_string(),
        count: raw_count.clamp(1, 4),
        raw_count,
        x_m: axial_position(element, parent_x, None),
        radius_offset_m: element.number("radiusoffset").unwrap_or(0.0),
        angle_offset_deg: element.number("angleoffset").unwrap_or(0.0),
        thickness_m: thickness.unwrap(),
        outline,
        movable: false,
        deflection_range_deg: [-15.0, 15.0],
        stl: Vec::new(),
    })
}

#[derive(Default)]
struct Collector {
    sections: Vec<Section>,
    fins: Vec<Fin>,
    motor: Vec<(String, Json)>,
    mass: f64,
    moment: f64,
}

impl Collector {
    fn walk(&mut self, element: &Node, cursor: f64, stack: bool) -> Result<(), String> {
        let mut cursor = cursor;
        for child in &element.children {
            match child.tag.as_str() {
                "subcomponents" | "stage" | "rocket" => self.walk(child, cursor, stack)?,
                "motor" => {}
                tag if SECTION_TAGS.contains(&tag) => {
                    let Some(length) = child.number("length") else { continue };
                    if length <= 0.0 {
                        continue;
                    }
                    let radius = child.number("radius");
                    let mut fore = child.number("foreradius");
                    let mut aft = child.number("aftradius");
                    if fore.is_none() {
                        fore = Some(if tag == "nosecone" { 0.0 } else { radius.unwrap_or(0.0) });
                    }
                    if aft.is_none() {
                        aft = radius.or(fore);
                    }
                    let (fore, aft) = (fore.unwrap(), aft.unwrap());
                    if fore <= 0.0 && aft <= 0.0 {
                        continue;
                    }
                    if stack {
                        let x0 = axial_position(child, cursor, Some(cursor));
                        let x1 = x0 + length;
                        self.sections.push(Section {
                            kind: tag.to_string(),
                            name: child.value("name").unwrap_or_else(|| tag.to_string()),
                            shape: child.value("shape").unwrap_or_else(|| "conical".to_string()),
                            length_m: length,
                            fore_radius_m: fore,
                            aft_radius_m: aft,
                            x0_m: x0,
                            x1_m: x1,
                        });
                        for sub in child.children.iter().filter(|n| n.tag == "subcomponents") {
                            self.walk(sub, x1, false)?;
                        }
                        cursor = x1;
                    } else {
                        for sub in child.children.iter().filter(|n| n.tag == "subcomponents") {
                            self.walk(sub, cursor, false)?;
                        }
                    }
                }
                tag if FIN_TAGS.contains(&tag) => {
                    let index = self.fins.len();
                    self.fins.push(fin_set(child, cursor, index)?);
                }
                "masscomponent" => {
                    let mass = child.number("mass").unwrap_or(0.0);
                    let x = axial_position(child, cursor, Some(cursor));
                    self.mass += mass;
                    self.moment += mass * x;
                }
                _ => {
                    for sub in child.children.iter().filter(|n| n.tag == "subcomponents") {
                        self.walk(sub, cursor, stack)?;
                    }
                }
            }
        }
        Ok(())
    }

    fn collect(root: &Node) -> Result<Self, String> {
        let mut out = Self::default();
        let mut motors = Vec::new();
        root.collect("motor", &mut motors);
        if let Some(motor) = motors.first() {
            for key in ["manufacturer", "designation", "digest", "type"] {
                if let Some(value) = motor.value(key) {
                    if !value.is_empty() {
                        out.motor.push((key.to_string(), Json::Str(value)));
                    }
                }
            }
            if let Some(value) = motor.number("diameter") {
                out.motor.push(("diameter_mm".to_string(), Json::Num(value * 1000.0)));
            }
            if let Some(value) = motor.number("length") {
                out.motor.push(("length_m".to_string(), Json::Num(value)));
            }
            if let Some(value) = motor.number("delay") {
                out.motor.push(("delay_s".to_string(), Json::Num(value)));
            }
        }
        out.walk(root, 0.0, true)?;
        Ok(out)
    }
}

fn radius_at(sections: &[Section], x: f64) -> f64 {
    if sections.is_empty() {
        return 0.038;
    }
    for section in sections {
        if section.x0_m - EPS <= x && x <= section.x1_m + EPS {
            let span = section.x1_m - section.x0_m;
            let t = if span <= EPS { 0.0 } else { (x - section.x0_m) / span };
            return section.fore_radius_m + t * (section.aft_radius_m - section.fore_radius_m);
        }
    }
    let last = sections.last().unwrap();
    if x > last.x1_m { last.aft_radius_m } else { sections[0].fore_radius_m }
}

fn section_radius(section: &Section, x: f64) -> f64 {
    let t = ((x - section.x0_m) / section.length_m).clamp(0.0, 1.0);
    let fore = section.fore_radius_m;
    let aft = section.aft_radius_m;
    if section.shape.eq_ignore_ascii_case("ogive") && aft > 0.0 {
        let rho = (aft * aft + section.length_m * section.length_m) / (2.0 * aft);
        let distance = section.length_m * (1.0 - t);
        return (rho * rho - distance * distance).max(0.0).sqrt().max(0.0) - (rho - aft);
    }
    if ["ellipsoid", "elliptical", "spherical"]
        .iter()
        .any(|s| section.shape.eq_ignore_ascii_case(s))
        && t < 1.0
    {
        return fore.max(aft * (1.0 - (1.0 - t).powi(2)).max(0.0).sqrt());
    }
    fore + t * (aft - fore)
}

// ---------------------------------------------------------------------------
// Mesh generation
// ---------------------------------------------------------------------------

#[derive(Default)]
struct Mesh {
    name: String,
    vertices: Vec<[f64; 3]>,
    triangles: Vec<[usize; 3]>,
}

impl Mesh {
    fn new(name: &str) -> Self {
        Self {
            name: name.to_string(),
            ..Self::default()
        }
    }

    fn add(&mut self, point: [f64; 3]) -> usize {
        self.vertices.push(point);
        self.vertices.len() - 1
    }

    fn tri(&mut self, a: usize, b: usize, c: usize) {
        if a != b && b != c && c != a {
            self.triangles.push([a, b, c]);
        }
    }

    fn quad(&mut self, a: usize, b: usize, c: usize, d: usize) {
        self.tri(a, b, c);
        self.tri(a, c, d);
    }

    fn signed_volume(&self) -> f64 {
        self.triangles
            .iter()
            .map(|&[i, j, k]| {
                let a = self.vertices[i];
                let b = self.vertices[j];
                let c = self.vertices[k];
                (a[0] * (b[1] * c[2] - b[2] * c[1])
                    - a[1] * (b[0] * c[2] - b[2] * c[0])
                    + a[2] * (b[0] * c[1] - b[1] * c[0]))
                    / 6.0
            })
            .sum()
    }

    fn orient(&mut self) {
        if self.signed_volume() < 0.0 {
            for tri in &mut self.triangles {
                tri.swap(1, 2);
            }
        }
    }

    fn check(&self, label: &str) -> Result<(), String> {
        let mut undirected = std::collections::HashMap::<[usize; 2], usize>::new();
        let mut directed = std::collections::HashMap::<[usize; 2], usize>::new();
        for &[i, j, k] in &self.triangles {
            for (a, b) in [(i, j), (j, k), (k, i)] {
                let mut key = [a, b];
                key.sort_unstable();
                *undirected.entry(key).or_insert(0) += 1;
                *directed.entry([a, b]).or_insert(0) += 1;
            }
        }
        let bad = undirected.values().filter(|&&count| count != 2).count();
        let unbalanced = directed
            .iter()
            .filter(|(key, &count)| {
                let [a, b] = **key;
                *directed.get(&[b, a]).unwrap_or(&0) != count
            })
            .count();
        let volume = self.signed_volume();
        if bad > 0 || unbalanced > 0 || volume <= 0.0 {
            return Err(format!(
                "{label}: mesh is not a closed solid ({bad} edges, {unbalanced} directions, volume {volume:.3})"
            ));
        }
        Ok(())
    }
}

fn build_body(sections: &[Section], segments: usize) -> Result<Mesh, String> {
    sections.first().ok_or("no body sections")?;
    let last = sections.last().unwrap();
    let mut mesh = Mesh::new("OpenRocket body");
    let thetas: Vec<f64> = (0..segments).map(|j| TAU * j as f64 / segments as f64).collect();
    let mut stations: Vec<(f64, &Section)> = Vec::new();
    for section in sections {
        let subdivisions = if ["conical", "tube"].iter().any(|s| section.shape.eq_ignore_ascii_case(s)) {
            3
        } else {
            10
        };
        for k in 0..subdivisions {
            let x = section.x0_m + section.length_m * k as f64 / subdivisions as f64;
            stations.push((x, section));
        }
    }
    stations.push((last.x1_m, last));

    let mut rings = Vec::new();
    for (x, section) in &stations {
        let radius = section_radius(section, *x);
        if radius < 1e-6 {
            rings.push(vec![mesh.add([*x, 0.0, 0.0])]);
        } else {
            let ring = thetas
                .iter()
                .map(|theta| mesh.add([*x, radius * theta.cos(), radius * theta.sin()]))
                .collect();
            rings.push(ring);
        }
    }
    for (first_ring, second) in rings.iter().zip(rings.iter().skip(1)) {
        if first_ring.len() == 1 && second.len() == 1 {
            continue;
        }
        if first_ring.len() == 1 {
            for j in 0..segments {
                mesh.tri(first_ring[0], second[(j + 1) % segments], second[j]);
            }
        } else if second.len() == 1 {
            for j in 0..segments {
                mesh.tri(second[0], first_ring[j], first_ring[(j + 1) % segments]);
            }
        } else {
            for j in 0..segments {
                let k = (j + 1) % segments;
                mesh.quad(first_ring[j], first_ring[k], second[k], second[j]);
            }
        }
    }
    if rings[0].len() > 1 {
        let front = mesh.add([stations[0].0, 0.0, 0.0]);
        for j in 0..segments {
            mesh.tri(front, rings[0][(j + 1) % segments], rings[0][j]);
        }
    }
    if rings.last().unwrap().len() > 1 {
        let rear = mesh.add([last.x1_m, 0.0, 0.0]);
        let ring = rings.last().unwrap();
        for j in 0..segments {
            mesh.tri(rear, ring[j], ring[(j + 1) % segments]);
        }
    }
    mesh.orient();
    mesh.check("body.stl")?;
    Ok(mesh)
}

fn signed_area(poly: &[(f64, f64)]) -> f64 {
    poly.iter()
        .zip(poly.iter().cycle().skip(1))
        .map(|((x0, y0), (x1, y1))| x0 * y1 - x1 * y0)
        .sum::<f64>()
        / 2.0
}

fn orient2d(a: (f64, f64), b: (f64, f64), c: (f64, f64)) -> f64 {
    (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
}

fn triangulate(input: &[(f64, f64)]) -> Result<Vec<[usize; 3]>, String> {
    let mut poly = input.to_vec();
    if signed_area(&poly) < 0.0 {
        poly.reverse();
    }
    let mut remaining: Vec<usize> = (0..poly.len()).collect();
    let mut result = Vec::new();
    while remaining.len() > 3 {
        let mut clipped = false;
        for position in 0..remaining.len() {
            let index = remaining[position];
            let previous = remaining[(position + remaining.len() - 1) % remaining.len()];
            let following = remaining[(position + 1) % remaining.len()];
            if orient2d(poly[previous], poly[index], poly[following]) <= EPS {
                continue;
            }
            let blocked = remaining.iter().any(|&other| {
                if other == previous || other == index || other == following {
                    return false;
                }
                let points = [poly[previous], poly[index], poly[following], poly[other]];
                let signs = [
                    orient2d(points[0], points[1], points[3]),
                    orient2d(points[1], points[2], points[3]),
                    orient2d(points[2], points[0], points[3]),
                ];
                signs.iter().all(|s| *s > EPS) || signs.iter().all(|s| *s < -EPS)
            });
            if blocked {
                continue;
            }
            result.push([previous, index, following]);
            remaining.remove(position);
            clipped = true;
            break;
        }
        if !clipped {
            return Err("fin planform could not be triangulated".to_string());
        }
    }
    result.push([remaining[0], remaining[1], remaining[2]]);
    Ok(result)
}

fn build_fin(
    fin: &Fin,
    sections: &[Section],
    copy: usize,
    name: &str,
) -> Result<Mesh, String> {
    let mut outline = fin.outline.clone();
    if signed_area(&outline) < 0.0 {
        outline.reverse();
    }
    let triangles = triangulate(&outline)?;
    let theta = fin.angle_offset_deg.to_radians() + TAU * copy as f64 / fin.count as f64;
    let (cos_t, sin_t) = (theta.cos(), theta.sin());
    let x0 = fin.x_m;
    let r0 = radius_at(sections, x0) + fin.radius_offset_m;
    let half = fin.thickness_m / 2.0;
    let place = |point: (f64, f64), tangential: f64| -> [f64; 3] {
        [
            x0 + point.0,
            (r0 + point.1) * cos_t - tangential * sin_t,
            (r0 + point.1) * sin_t + tangential * cos_t,
        ]
    };
    let mut mesh = Mesh::new(name);
    let top: Vec<usize> = outline.iter().map(|p| mesh.add(place(*p, half))).collect();
    let bottom: Vec<usize> = outline.iter().map(|p| mesh.add(place(*p, -half))).collect();
    for [i, j, k] in triangles {
        mesh.tri(top[i], top[j], top[k]);
        mesh.tri(bottom[i], bottom[k], bottom[j]);
    }
    for index in 0..outline.len() {
        let following = (index + 1) % outline.len();
        mesh.quad(top[index], bottom[index], bottom[following], top[following]);
    }
    mesh.orient();
    mesh.check(name)?;
    Ok(mesh)
}

// ---------------------------------------------------------------------------
// Movable-fin selection and manifest
// ---------------------------------------------------------------------------

fn select_movable(fins: &mut [Fin], selector: &str) -> Result<(), String> {
    for fin in fins.iter_mut() {
        fin.movable = false;
    }
    match selector {
        "none" => {}
        "all" => {
            for fin in fins.iter_mut() {
                fin.movable = true;
            }
        }
        "auto" => {
            let mut chosen = false;
            for fin in fins.iter_mut() {
                if !chosen && fin.raw_count <= 4 {
                    fin.movable = true;
                    chosen = true;
                }
            }
        }
        other => {
            for token in other.split(',').map(str::trim).filter(|s| !s.is_empty()) {
                let found = token
                    .parse::<usize>()
                    .ok()
                    .and_then(|index| fins.iter().position(|f| f.index == index))
                    .or_else(|| fins.iter().position(|f| f.name == token));
                match found {
                    Some(index) => fins[index].movable = true,
                    None => return Err(format!("--movable-fins: unknown fin set '{token}'")),
                }
            }
        }
    }
    let oversized: Vec<String> = fins
        .iter()
        .filter(|f| f.movable && f.raw_count > 4)
        .map(|f| f.name.clone())
        .collect();
    if !oversized.is_empty() {
        return Err(format!(
            "--movable-fins {selector} selected fin sets with more than 4 copies: {}",
            oversized.join(", ")
        ));
    }
    let used: usize = fins.iter().filter(|f| f.movable).map(|f| f.count).sum();
    if used > 4 {
        return Err(format!(
            "--movable-fins {selector} selects {used} movable channels; the CFD pipeline supports at most 4 (use 'auto' or a subset)"
        ));
    }
    Ok(())
}

fn surfaces_config(fins: &[Fin], sections: &[Section]) -> Json {
    let mut groups = Vec::new();
    let mut channel = 0usize;
    for fin in fins {
        let chord = fin
            .outline
            .iter()
            .map(|p| p.0)
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), x| {
                (lo.min(x), hi.max(x))
            });
        let span = fin.outline.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
        let theta = fin.angle_offset_deg.to_radians();
        groups.push(Json::Obj(vec![
            ("name".to_string(), Json::Str(fin.name.clone())),
            ("kind".to_string(), Json::Str(fin.kind.clone())),
            ("count".to_string(), Json::Num(fin.count as f64)),
            (
                "attachment_m".to_string(),
                Json::Arr(
                    [fin.x_m, radius_at(sections, fin.x_m), 0.0]
                        .iter()
                        .map(|v| Json::Num(*v))
                        .collect(),
                ),
            ),
            (
                "span_axis".to_string(),
                Json::Arr([0.0, theta.cos(), theta.sin()].iter().map(|v| Json::Num(*v)).collect()),
            ),
            (
                "deflection_range_deg".to_string(),
                Json::Arr(
                    fin.deflection_range_deg
                        .iter()
                        .map(|v| Json::Num(*v))
                        .collect(),
                ),
            ),
            ("chord_m".to_string(), Json::Num(chord.1 - chord.0)),
            ("span_m".to_string(), Json::Num(span)),
            ("thickness_m".to_string(), Json::Num(fin.thickness_m)),
            ("movable".to_string(), Json::Bool(fin.movable)),
            ("first_channel".to_string(), Json::Num(channel as f64)),
            (
                "stl".to_string(),
                Json::Arr(fin.stl.iter().map(|n| Json::Str(n.clone())).collect()),
            ),
        ]));
        if fin.movable {
            channel += fin.count;
        }
    }
    Json::Obj(vec![
        ("surfaces".to_string(), Json::Arr(groups)),
        ("channels".to_string(), Json::Num(channel as f64)),
    ])
}

fn scale_for(units: &str) -> Result<f64, String> {
    match units {
        "m" => Ok(1.0),
        "mm" => Ok(1000.0),
        "cm" => Ok(100.0),
        "in" => Ok(39.37007874015748),
        other => Err(format!("unknown units '{other}' (use m, mm, cm or in)")),
    }
}

fn fin_json(fin: &Fin) -> Json {
    Json::Obj(vec![
        ("index".to_string(), Json::Num(fin.index as f64)),
        ("name".to_string(), Json::Str(fin.name.clone())),
        ("kind".to_string(), Json::Str(fin.kind.clone())),
        ("count".to_string(), Json::Num(fin.count as f64)),
        ("raw_count".to_string(), Json::Num(fin.raw_count as f64)),
        ("x_m".to_string(), Json::Num(fin.x_m)),
        ("radius_offset_m".to_string(), Json::Num(fin.radius_offset_m)),
        ("angle_offset_deg".to_string(), Json::Num(fin.angle_offset_deg)),
        ("thickness_m".to_string(), Json::Num(fin.thickness_m)),
        (
            "outline".to_string(),
            Json::Arr(
                fin.outline
                    .iter()
                    .map(|p| Json::Arr(vec![Json::Num(p.0), Json::Num(p.1)]))
                    .collect(),
            ),
        ),
        ("movable".to_string(), Json::Bool(fin.movable)),
        (
            "deflection_range_deg".to_string(),
            Json::Arr(
                fin.deflection_range_deg
                    .iter()
                    .map(|v| Json::Num(*v))
                    .collect(),
            ),
        ),
        (
            "stl".to_string(),
            Json::Arr(fin.stl.iter().map(|n| Json::Str(n.clone())).collect()),
        ),
    ])
}

/// Convert an OpenRocket design into local STLs and a text manifest.
///
/// `movable` accepts `all`, `none`, `auto` or a comma-separated list of fin set
/// names/indices. The manifest is returned so the profile builder needs no
/// second read of `components.json`.
pub fn convert(
    ork: &Path,
    out: &Path,
    units: &str,
    segments: usize,
    movable: &str,
    deflection: f64,
) -> Result<Json, String> {
    let scale = scale_for(units)?;
    let root = load_ork(ork)?;
    let mut collector = Collector::collect(&root)?;
    if collector.sections.is_empty() {
        return Err(format!("{}: no body tube, nose cone or transition found", ork.display()));
    }
    if collector.fins.is_empty() {
        return Err(format!("{}: no fin set found", ork.display()));
    }
    select_movable(&mut collector.fins, movable)?;
    for fin in collector.fins.iter_mut() {
        fin.deflection_range_deg = [-deflection.abs(), deflection.abs()];
    }

    fs::create_dir_all(out).map_err(|e| format!("cannot create {}: {e}", out.display()))?;
    let body = build_body(&collector.sections, segments.max(12))?;
    stl::write_binary(
        &out.join("body.stl"),
        &format!("{} units={}", body.name, fmt_g(scale)),
        scale,
        &body.vertices,
        &body.triangles,
    )?;

    let combined = out.join("rocket.stl");
    let header = format!("OpenRocket {}", ork.file_name().unwrap_or_default().to_string_lossy());
    stl::init_binary(&combined, &header)?;
    let mut count = stl::append_binary(&out.join("body.stl"), &combined)?;
    for fin in collector.fins.iter_mut() {
        let mut names = Vec::new();
        for copy in 0..fin.count {
            let name = format!("fin_{}_{}.stl", fin.index, copy);
            let mesh = build_fin(fin, &collector.sections, copy, &name)?;
            stl::write_binary(
                &out.join(&name),
                &format!("{} units={}", mesh.name, fmt_g(scale)),
                scale,
                &mesh.vertices,
                &mesh.triangles,
            )?;
            count += stl::append_binary(&out.join(&name), &combined)?;
            names.push(name);
        }
        fin.stl = names;
    }
    stl::set_count(&combined, count)?;

    let length = collector.sections.last().unwrap().x1_m;
    let max_radius = collector
        .sections
        .iter()
        .map(|s| s.aft_radius_m)
        .fold(0.0f64, f64::max);
    let rocket_name = root
        .find("rocket")
        .and_then(|rocket| rocket.value("name"))
        .filter(|name| !name.is_empty())
        .unwrap_or_else(|| {
            out.file_name()
                .map(|n| n.to_string_lossy().into_owned())
                .unwrap_or_else(|| "rocket".to_string())
        });
    let manifest = Json::Obj(vec![
        ("rocket".to_string(), Json::Str(rocket_name)),
        (
            "source".to_string(),
            Json::Str(fs::canonicalize(ork).unwrap_or_else(|_| ork.to_path_buf()).display().to_string()),
        ),
        ("units".to_string(), Json::Str(units.to_string())),
        (
            "body".to_string(),
            Json::Obj(vec![
                ("length_m".to_string(), Json::Num(length)),
                ("max_radius_m".to_string(), Json::Num(max_radius)),
                (
                    "sections".to_string(),
                    Json::Arr(collector.sections.iter().map(Section::as_json).collect()),
                ),
                ("stl".to_string(), Json::Str("body.stl".to_string())),
            ]),
        ),
        (
            "fins".to_string(),
            Json::Arr(collector.fins.iter().map(fin_json).collect()),
        ),
        ("motor".to_string(), Json::Obj(collector.motor)),
        (
            "mass".to_string(),
            Json::Obj(vec![
                ("component_mass_kg".to_string(), Json::Num(collector.mass)),
                (
                    "component_cg_m".to_string(),
                    Json::Num(if collector.mass > 0.0 {
                        collector.moment / collector.mass
                    } else {
                        0.0
                    }),
                ),
            ]),
        ),
        ("surfaces".to_string(), surfaces_config(&collector.fins, &collector.sections)),
        ("movable_fins".to_string(), Json::Str(movable.to_string())),
    ]);
    fs::write(
        out.join("components.json"),
        format!("{}\n", json::write(&manifest)),
    )
    .map_err(|e| format!("cannot write components.json: {e}"))?;
    fs::write(
        out.join("README.md"),
        format!(
            "# Local meshes generated from `{}`\n\nThese STL files and this manifest are local inputs. The SDK reads the\ncompact `components.json` and never versions the meshes.\n\n- `body.stl` - watertight exterior body\n- `rocket.stl` - body plus every fin, for the visualiser\n- `fin_<set>_<copy>.stl` - one plate per fin copy\n\nMovable-fin selection: `{movable}`.\n",
            ork.file_name().unwrap_or_default().to_string_lossy()
        ),
    )
    .map_err(|e| format!("cannot write CAD README: {e}"))?;
    Ok(manifest)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    const DESIGN: &str = r#"<?xml version='1.0' encoding='utf-8'?>
<openrocket version="1.10">
  <rocket>
    <name>Converter Test</name>
    <subcomponents>
      <stage>
        <name>Sustainer</name>
        <subcomponents>
          <nosecone>
            <name>Nose Cone</name><length>0.1</length><shape>ogive</shape>
            <aftradius>0.02</aftradius><thickness>0.001</thickness>
          </nosecone>
          <bodytube>
            <name>Body Tube</name><length>0.3</length><radius>0.02</radius>
            <motormount>
              <motor>
                <manufacturer>AeroTech</manufacturer><designation>F32T</designation>
                <digest>abc123</digest><diameter>0.024</diameter>
                <length>0.095</length><delay>4.0</delay>
              </motor>
            </motormount>
            <subcomponents>
              <trapezoidfinset>
                <name>Trapezoid Fin Set</name><fincount>2</fincount>
                <position type="bottom">0.0</position>
                <rootchord>0.05</rootchord><tipchord>0.03</tipchord>
                <sweeplength>0.01</sweeplength><height>0.05</height>
                <thickness>0.002</thickness>
              </trapezoidfinset>
              <freeformfinset>
                <name>Freeform Fin Set</name><instancecount>2</instancecount>
                <position type="bottom">-0.1</position><thickness>0.003</thickness>
                <finpoints>
                  <point x="0" y="0"/><point x="0.02" y="0.03"/>
                  <point x="0.04" y="0"/>
                </finpoints>
              </freeformfinset>
              <masscomponent>
                <name>Egg</name><mass>0.06</mass>
                <position type="absolute">0.2</position>
              </masscomponent>
            </subcomponents>
          </bodytube>
        </subcomponents>
      </stage>
    </subcomponents>
  </rocket>
</openrocket>
"#;

    // Raw DEFLATE stream of DESIGN (zlib.compressobj(level=9, wbits=-15)).
    const DESIGN_DEFLATE_B64: &str = "jVVNj5swEL3vr7C45LQx+WjVSo5XbdUce9n8AQMDWBtsZJvtpr++Y74JkPaCPG/Gj5k3Y5u9fBRX8g7GSq1Om9023BBQsU6kyk6byqXPXzYv/InpEpTR8Ru4PjjYbXdhwJ8IYY3HL9FQogD+QyuMc2DIBaxjtAYbv62iWBelVqCcbTCPOpFBZ3UsrxXCUoEZE6yTNBu1hRjxMdjx/UIfwdSg5WNXUJnLebjdMdqumc1FCVxn8h3DGmNKJVJnRCIri/vCPaODzVwu4zcFtnaFSDoA4xzpUpIs0snNVdFi5t/RRy7onGV+GDKfZNUaU65CO20KXSk3dXSue9TjQlWpiF1lwPBvYPQF4pzRCcwSsDJTwuFc8PNhf2F0jMxJE5nhWHARxbs9FtCaCGNtODR1CUePt/acoa8//PppUCCBq7jx4zb0CfjlfZV0ocwWXJBlfcxqL7a9hD9aJqlUFtxClnWvLl0YOUtFXqE7Dgy3xfVPsV39ek5Saiu9jsTdSjgFkXZOF4EvndHOt7DNaO3iXJvER6JGg82cLHsPyt+bcxL7G6ActMaJHiMsB5nlrv1Ba8xJpqdiv3Iqmlb8Q1OWGoAUm/VY8nMbda84bnJCxdDLPgX+W/vn+sboxb+r8PCgQl+CVKWWCwPV/hFd5OMUhAG5+S/lIwzPRQNj49DzmGAbHnuOeRp0NQ90PVQZ7wRr+3Ox1oOfWdbJ7uO9Mp/9vbGoyZ3OIrL6WjnwU75fn/KGbiUTHNXVR4LO79qVcISHl2khxp+r5vFjdHgk+dNf";

    fn decode_base64(text: &str) -> Vec<u8> {
        let mut values = Vec::new();
        for c in text.bytes() {
            let value = match c {
                b'A'..=b'Z' => c - b'A',
                b'a'..=b'z' => c - b'a' + 26,
                b'0'..=b'9' => c - b'0' + 52,
                b'+' => 62,
                b'/' => 63,
                b'=' => break,
                _ => continue,
            };
            values.push(value);
        }
        let mut out = Vec::new();
        for chunk in values.chunks(4) {
            let bits = chunk
                .iter()
                .fold(0u32, |acc, v| (acc << 6) | *v as u32)
                << (6 * (4 - chunk.len()));
            for i in 0..chunk.len() - 1 {
                out.push((bits >> (16 - i * 8)) as u8);
            }
        }
        out
    }

    fn zip(name: &str, method: u16, data: &[u8], original_len: usize) -> Vec<u8> {
        let mut bytes = Vec::new();
        // Local file header.
        bytes.extend_from_slice(&0x04034b50u32.to_le_bytes());
        bytes.extend_from_slice(&20u16.to_le_bytes()); // version needed
        bytes.extend_from_slice(&0u16.to_le_bytes()); // flags
        bytes.extend_from_slice(&method.to_le_bytes());
        bytes.extend_from_slice(&0u16.to_le_bytes()); // time
        bytes.extend_from_slice(&0u16.to_le_bytes()); // date
        bytes.extend_from_slice(&0u32.to_le_bytes()); // CRC
        bytes.extend_from_slice(&(data.len() as u32).to_le_bytes());
        bytes.extend_from_slice(&(original_len as u32).to_le_bytes());
        bytes.extend_from_slice(&(name.len() as u16).to_le_bytes());
        bytes.extend_from_slice(&0u16.to_le_bytes()); // extra length
        bytes.extend_from_slice(name.as_bytes());
        bytes.extend_from_slice(data);

        let central_offset = bytes.len() as u32;
        // Central directory header.
        bytes.extend_from_slice(&0x02014b50u32.to_le_bytes());
        bytes.extend_from_slice(&20u16.to_le_bytes()); // version made by
        bytes.extend_from_slice(&20u16.to_le_bytes()); // version needed
        bytes.extend_from_slice(&0u16.to_le_bytes()); // flags
        bytes.extend_from_slice(&method.to_le_bytes());
        bytes.extend_from_slice(&0u16.to_le_bytes()); // time
        bytes.extend_from_slice(&0u16.to_le_bytes()); // date
        bytes.extend_from_slice(&0u32.to_le_bytes()); // CRC
        bytes.extend_from_slice(&(data.len() as u32).to_le_bytes());
        bytes.extend_from_slice(&(original_len as u32).to_le_bytes());
        bytes.extend_from_slice(&(name.len() as u16).to_le_bytes());
        bytes.extend_from_slice(&0u16.to_le_bytes()); // extra length
        bytes.extend_from_slice(&0u16.to_le_bytes()); // comment length
        bytes.extend_from_slice(&0u16.to_le_bytes()); // disk number
        bytes.extend_from_slice(&0u16.to_le_bytes()); // internal attributes
        bytes.extend_from_slice(&0u32.to_le_bytes()); // external attributes
        bytes.extend_from_slice(&0u32.to_le_bytes()); // local header offset
        bytes.extend_from_slice(name.as_bytes());
        let central_size = bytes.len() as u32 - central_offset;

        bytes.extend_from_slice(&0x06054b50u32.to_le_bytes());
        bytes.extend_from_slice(&0u16.to_le_bytes()); // disk number
        bytes.extend_from_slice(&0u16.to_le_bytes()); // central directory disk
        bytes.extend_from_slice(&1u16.to_le_bytes());
        bytes.extend_from_slice(&1u16.to_le_bytes());
        bytes.extend_from_slice(&central_size.to_le_bytes());
        bytes.extend_from_slice(&central_offset.to_le_bytes());
        bytes.extend_from_slice(&0u16.to_le_bytes()); // comment length
        bytes
    }

    fn temp(name: &str) -> std::path::PathBuf {
        let root = std::env::temp_dir().join(format!("{name}-{:?}", std::thread::current().id()));
        let _ = fs::remove_dir_all(&root);
        fs::create_dir_all(&root).unwrap();
        root
    }

    fn write_design(path: &Path, method: u16, xml: &str) {
        let data = if method == 8 {
            decode_base64(DESIGN_DEFLATE_B64)
        } else {
            xml.as_bytes().to_vec()
        };
        fs::write(path, zip("rocket.ork", method, &data, xml.len())).unwrap();
    }

    fn converted(method: u16, selector: &str, units: &str) -> (std::path::PathBuf, Json) {
        let root = temp("ork-rust-test");
        let design = root.join("design.ork");
        write_design(&design, method, DESIGN);
        let manifest = convert(&design, &root.join("cad"), units, 16, selector, 15.0).unwrap();
        (root.join("cad"), manifest)
    }

    fn stl_triangles(path: &Path) -> usize {
        let bytes = fs::read(path).unwrap();
        assert_eq!(bytes.len(), 84 + 50 * u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize);
        u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize
    }

    #[test]
    fn inflates_deflated_ork_member() {
        let xml = inflate_blocks(&decode_base64(DESIGN_DEFLATE_B64), DESIGN.len()).unwrap();
        assert_eq!(String::from_utf8(xml).unwrap(), DESIGN);
    }

    #[test]
    fn body_sections_motor_and_mass() {
        for method in [0u16, 8] {
            let (_, manifest) = converted(method, "auto", "m");
            let sections = manifest.get("body").unwrap().get("sections").unwrap().items().unwrap();
            let kinds: Vec<&str> = sections
                .iter()
                .map(|s| s.get("kind").unwrap().text().unwrap())
                .collect();
            assert_eq!(kinds, ["nosecone", "bodytube"]);
            assert_eq!(manifest.get("body").unwrap().get("length_m").unwrap().num().unwrap(), 0.4);
            assert_eq!(manifest.get("motor").unwrap().get("digest").unwrap().text().unwrap(), "abc123");
            assert_eq!(manifest.get("motor").unwrap().get("diameter_mm").unwrap().num().unwrap(), 24.0);
            assert_eq!(manifest.get("mass").unwrap().get("component_mass_kg").unwrap().num().unwrap(), 0.06);
            assert_eq!(manifest.get("mass").unwrap().get("component_cg_m").unwrap().num().unwrap(), 0.2);
        }
    }

    #[test]
    fn writes_watertight_stls_and_surface_attachments() {
        let (out, manifest) = converted(8, "auto", "m");
        assert!(stl_triangles(&out.join("body.stl")) > 0);
        assert_eq!(
            stl_triangles(&out.join("rocket.stl")),
            stl_triangles(&out.join("body.stl"))
                + stl_triangles(&out.join("fin_0_0.stl"))
                + stl_triangles(&out.join("fin_0_1.stl"))
                + stl_triangles(&out.join("fin_1_0.stl"))
                + stl_triangles(&out.join("fin_1_1.stl"))
        );
        let surfaces = manifest.get("surfaces").unwrap();
        let groups = surfaces.get("surfaces").unwrap().items().unwrap();
        let attachments: Vec<String> = groups
            .iter()
            .map(|s| {
                let values = s.get("attachment_m").unwrap().items().unwrap();
                format!("{:.4}", values[0].num().unwrap())
            })
            .collect();
        assert_eq!(attachments, ["0.4000", "0.3000"]);
        assert_eq!(surfaces.get("channels").unwrap().num().unwrap(), 2.0);
    }

    #[test]
    fn units_scale_vertices() {
        let (out, manifest) = converted(0, "auto", "mm");
        assert_eq!(manifest.get("units").unwrap().text().unwrap(), "mm");
        let bytes = fs::read(out.join("body.stl")).unwrap();
        let count = u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize;
        let mut max_x = 0.0f32;
        for i in 0..count {
            for vertex in 0..3 {
                let at = 84 + i * 50 + 12 + vertex * 12;
                max_x = max_x.max(f32::from_le_bytes(bytes[at..at + 4].try_into().unwrap()));
            }
        }
        assert!((max_x - 400.0).abs() < 0.01);
    }

    #[test]
    fn movable_selection_modes() {
        let (_, auto) = converted(0, "auto", "m");
        let groups = auto.get("surfaces").unwrap().get("surfaces").unwrap().items().unwrap();
        assert_eq!(
            groups.iter().map(|g| g.get("movable").unwrap().boolean().unwrap()).collect::<Vec<_>>(),
            [true, false]
        );
        let (_, none) = converted(0, "none", "m");
        assert_eq!(none.get("surfaces").unwrap().get("channels").unwrap().num().unwrap(), 0.0);
        let (_, all) = converted(0, "all", "m");
        assert_eq!(all.get("surfaces").unwrap().get("channels").unwrap().num().unwrap(), 4.0);
        let (_, named) = converted(0, "freeform_fin_set", "m");
        let groups = named.get("surfaces").unwrap().get("surfaces").unwrap().items().unwrap();
        assert_eq!(
            groups.iter().map(|g| g.get("movable").unwrap().boolean().unwrap()).collect::<Vec<_>>(),
            [false, true]
        );
        let (_, indexed) = converted(0, "1", "m");
        let groups = indexed.get("surfaces").unwrap().get("surfaces").unwrap().items().unwrap();
        assert_eq!(
            groups.iter().map(|g| g.get("movable").unwrap().boolean().unwrap()).collect::<Vec<_>>(),
            [false, true]
        );
    }

    #[test]
    fn rejects_unknown_fin_and_over_limit() {
        let root = temp("ork-rust-limit-test");
        let design = root.join("design.ork");
        write_design(&design, 0, DESIGN);
        assert!(convert(&design, &root.join("bad"), "m", 16, "missing_fin", 15.0).is_err());
        let oversized = DESIGN.replace("<fincount>2</fincount>", "<fincount>4</fincount>");
        fs::write(&design, zip("rocket.ork", 0, oversized.as_bytes(), oversized.len())).unwrap();
        assert!(convert(&design, &root.join("limit"), "m", 16, "all", 15.0).is_err());
    }
}
