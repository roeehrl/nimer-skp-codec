//! Minimal clean-room XML helpers for parsing and writing `materials/*.xml`
//! color/opacity specifications and metadata descriptors inside VFF containers.

use crate::model::Material;

/// Escape XML text and attribute values.
pub fn escape_xml(input: &str) -> String {
    let mut out = String::with_capacity(input.len());
    for ch in input.chars() {
        match ch {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&apos;"),
            _ => out.push(ch),
        }
    }
    out
}

/// Unescape common XML character entities.
pub fn unescape_xml(input: &str) -> String {
    let mut out = String::with_capacity(input.len());
    let mut rest = input;
    while let Some(pos) = rest.find('&') {
        out.push_str(&rest[..pos]);
        let after = &rest[pos + 1..];
        if let Some(semi) = after.find(';') {
            let ent = &after[..semi];
            match ent {
                "amp" => out.push('&'),
                "lt" => out.push('<'),
                "gt" => out.push('>'),
                "quot" => out.push('"'),
                "apos" => out.push('\''),
                _ if ent.starts_with("#x") || ent.starts_with("#X") => {
                    if let Ok(code) = u32::from_str_radix(&ent[2..], 16) {
                        if let Some(c) = char::from_u32(code) {
                            out.push(c);
                        }
                    }
                }
                _ if ent.starts_with('#') => {
                    if let Ok(code) = ent[1..].parse::<u32>() {
                        if let Some(c) = char::from_u32(code) {
                            out.push(c);
                        }
                    }
                }
                _ => {
                    out.push('&');
                    out.push_str(ent);
                    out.push(';');
                }
            }
            rest = &after[semi + 1..];
        } else {
            out.push('&');
            rest = after;
        }
    }
    out.push_str(rest);
    out
}

fn find_attr(tag_body: &str, attr_name: &str) -> Option<String> {
    let needle = format!("{attr_name}=");
    let mut search = tag_body;
    while let Some(pos) = search.find(&needle) {
        let valid_boundary = pos == 0
            || search
                .as_bytes()
                .get(pos - 1)
                .is_some_and(|b| b.is_ascii_whitespace());
        let val_start = &search[pos + needle.len()..];
        if valid_boundary {
            let mut chars = val_start.chars();
            let quote = chars.next()?;
            if quote == '"' || quote == '\'' {
                let inner = &val_start[quote.len_utf8()..];
                if let Some(end) = inner.find(quote) {
                    return Some(unescape_xml(&inner[..end]));
                }
            }
            return None;
        }
        search = val_start;
    }
    None
}

fn find_child_text(xml: &str, tag: &str) -> Option<String> {
    let open = format!("<{tag}");
    let start = xml.find(&open)?;
    let after_open = &xml[start + open.len()..];
    let gt = after_open.find('>')?;
    let body = &after_open[gt + 1..];
    let close = format!("</{tag}>");
    let end = body.find(&close)?;
    Some(unescape_xml(body[..end].trim()))
}

fn parse_channel(raw: &str) -> Option<u8> {
    let trimmed = raw.trim();
    if let Ok(v) = trimmed.parse::<u8>() {
        return Some(v);
    }
    if let Ok(f) = trimmed.parse::<f64>() {
        if (0.0..=1.0).contains(&f) {
            return Some((f * 255.0).round().clamp(0.0, 255.0) as u8);
        }
        if (0.0..=255.0).contains(&f) {
            return Some(f.round().clamp(0.0, 255.0) as u8);
        }
    }
    None
}

/// Parse a material descriptor XML document (`materials/*.xml`).
/// Supports both attribute style (`<material name="..." red=".." green=".." blue=".." alpha=".."/>`)
/// and child-element style (`<color><r>..</r><g>..</g><b>..</b></color><alpha>..</alpha>`).
pub fn parse_material_xml(fallback_id: &str, xml: &str) -> Option<Material> {
    let lower = xml.to_ascii_lowercase();
    let tag_start = lower.find("<material")?;
    let rest = &xml[tag_start..];
    let tag_end = rest.find('>')?;
    let open_tag = &rest[..tag_end];

    let id = find_attr(open_tag, "id")
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| fallback_id.to_string());
    let name = find_attr(open_tag, "name")
        .or_else(|| find_child_text(xml, "name"))
        .unwrap_or_else(|| fallback_id.to_string());

    let mut r = find_attr(open_tag, "red")
        .or_else(|| find_attr(open_tag, "r"))
        .or_else(|| find_child_text(xml, "red"))
        .or_else(|| find_child_text(xml, "r"))
        .and_then(|s| parse_channel(&s))
        .unwrap_or(204);
    let mut g = find_attr(open_tag, "green")
        .or_else(|| find_attr(open_tag, "g"))
        .or_else(|| find_child_text(xml, "green"))
        .or_else(|| find_child_text(xml, "g"))
        .and_then(|s| parse_channel(&s))
        .unwrap_or(204);
    let mut b = find_attr(open_tag, "blue")
        .or_else(|| find_attr(open_tag, "b"))
        .or_else(|| find_child_text(xml, "blue"))
        .or_else(|| find_child_text(xml, "b"))
        .and_then(|s| parse_channel(&s))
        .unwrap_or(204);

    if let Some(hex) = find_attr(open_tag, "color").or_else(|| find_child_text(xml, "colorHex")) {
        let h = hex.trim().trim_start_matches('#');
        if h.len() == 6 {
            if let (Ok(rr), Ok(gg), Ok(bb)) = (
                u8::from_str_radix(&h[0..2], 16),
                u8::from_str_radix(&h[2..4], 16),
                u8::from_str_radix(&h[4..6], 16),
            ) {
                r = rr;
                g = gg;
                b = bb;
            }
        }
    }

    let opacity = find_attr(open_tag, "opacity")
        .or_else(|| find_attr(open_tag, "alpha"))
        .or_else(|| find_child_text(xml, "opacity"))
        .or_else(|| find_child_text(xml, "alpha"))
        .and_then(|s| s.trim().parse::<f64>().ok())
        .map(|v| if v > 1.0 { v / 255.0 } else { v }.clamp(0.0, 1.0))
        .unwrap_or(1.0);
    let a = (opacity * 255.0).round().clamp(0.0, 255.0) as u8;

    Some(Material {
        id,
        name,
        rgba: [r, g, b, a],
        opacity,
    })
}

/// Emit a clean XML descriptor for a `Material` inside `materials/*.xml`.
pub fn format_material_xml(mat: &Material) -> String {
    format!(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n\
         <material id=\"{id}\" name=\"{name}\" red=\"{r}\" green=\"{g}\" blue=\"{b}\" alpha=\"{a}\" opacity=\"{op:.4}\">\n\
           <color r=\"{r}\" g=\"{g}\" b=\"{b}\" />\n\
           <alpha>{op:.4}</alpha>\n\
         </material>\n",
        id = escape_xml(&mat.id),
        name = escape_xml(&mat.name),
        r = mat.rgba[0],
        g = mat.rgba[1],
        b = mat.rgba[2],
        a = mat.rgba[3],
        op = mat.opacity.clamp(0.0, 1.0),
    )
}
