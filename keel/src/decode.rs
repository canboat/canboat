//! Field decoder: assembled payload -> structured values, against keel's
//! own model. Powers the editor's live decode, `keel decode`, and the R40
//! sample-expectation tests. Independent of the C analyzer by design - the
//! two implementations can differential-test each other over samples/.

use crate::bits::extract_bits;
use crate::model::{Database, Field, Pgn, Protocol};

type Result<T> = std::result::Result<T, String>;

#[derive(Debug, Clone, PartialEq)]
pub enum Value {
    /// value with display precision derived from the field resolution
    /// (mirrors the C: resolution 0.0001 prints 4 decimals - the raw f64
    /// would show binary noise like 0.19190000000000002)
    Number {
        value: f64,
        decimals: u8,
    },
    Lookup {
        value: u64,
        name: Option<String>,
    },
    Bits(Vec<String>),
    Str(String),
    Binary(String), // hex bytes
    Unavailable,
    OutOfRange,
    Reserved,
}

impl std::fmt::Display for Value {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Value::Number { value, decimals } => write!(f, "{:.*}", *decimals as usize, value),
            Value::Lookup {
                value,
                name: Some(n),
            } => write!(f, "{n} ({value})"),
            Value::Lookup { value, name: None } => write!(f, "{value}"),
            Value::Bits(names) => write!(f, "[{}]", names.join(", ")),
            Value::Str(s) => write!(f, "\"{s}\""),
            Value::Binary(h) => write!(f, "0x{h}"),
            Value::Unavailable => write!(f, "Unavailable"),
            Value::OutOfRange => write!(f, "OutOfRange"),
            Value::Reserved => write!(f, "Reserved"),
        }
    }
}

#[derive(Debug, Clone)]
pub struct DecodedField {
    pub id: String,
    pub name: String,
    pub instance: u32, // 1-based, for repeating sets
    pub value: Value,
    /// Resolved SI unit of the value, if any (e.g. "rad", "m/s") - lets
    /// the editor annotate the live decode.
    pub unit: Option<String>,
    /// Root fieldtype when it wants a human rendering the raw number
    /// hides (DATE -> yyyy.mm.dd, TIME/DURATION -> hh:mm:ss).
    pub kind: Option<String>,
    /// Enumeration this field decodes against, when it is a simple pair
    /// or bit lookup that the editor could extend from evidence.
    pub lookup: Option<String>,
    /// "pair" or "bit" for `lookup` above.
    pub lookup_kind: Option<String>,
    /// Values (pair) or set bit positions (bit) seen here that are not
    /// named in the enumeration - i.e. evidence of missing entries.
    pub unnamed: Vec<u64>,
    /// Bit span actually consumed in the payload (variable fields differ
    /// from the declared width) - powers the editor's evidence grid.
    pub bit_offset: usize,
    pub bits: usize,
}

/// Pick the PGN variant whose match fields all match the payload
/// (port of pgn.c getMatchingPgn): first variant with every match field
/// equal wins; a variant without match fields is the catch-all.
pub fn select_variant<'a>(
    db: &'a Database,
    pgn: u32,
    data: &[u8],
    protocol: Protocol,
) -> Option<&'a Pgn> {
    let list = db.flavor_pgns(protocol);
    for p in list.iter().filter(|p| p.pgn == pgn && !p.fallback) {
        let mut bit = 0usize;
        let mut ok = true;
        let mut has_match = false;
        for f in &p.fields {
            if f.match_.is_some() {
                has_match = true;
                let want: i64 = db.resolve_match(f).unwrap_or(0) as i64;
                match extract_bits(data, bit, f.res_bits as usize, false, 0) {
                    Some(e) if e.value == want => {}
                    _ => {
                        ok = false;
                        break;
                    }
                }
            }
            bit += f.res_bits as usize;
        }
        if !has_match || ok {
            return Some(p);
        }
    }
    list.into_iter().find(|p| p.pgn == pgn && p.fallback)
}

/// A variant that agrees with the payload on every match field but one -
/// i.e. the same message shape with a different discriminator. Lets the
/// editor offer "this looks like <id>, clone it and change <field>".
pub struct NearMiss<'a> {
    pub pgn: &'a Pgn,
    pub field_id: String,
    pub field_name: String,
    pub expected: i64,
    pub got: i64,
}

pub fn near_misses<'a>(
    db: &'a Database,
    pgn: u32,
    data: &[u8],
    protocol: Protocol,
) -> Vec<NearMiss<'a>> {
    let mut out = Vec::new();
    let list = db.pgns_of(protocol);
    for p in list.iter().filter(|p| p.pgn == pgn && !p.fallback) {
        let mut bit = 0usize;
        let mut diffs: Vec<(String, String, i64, i64, bool)> = Vec::new();
        for f in &p.fields {
            if f.match_.is_some() {
                let want: i64 = db.resolve_match(f).unwrap_or(0) as i64;
                let got = extract_bits(data, bit, f.res_bits as usize, false, 0).map(|e| e.value);
                if got != Some(want) {
                    // Is this the proprietary preamble (vendor identity)? A
                    // differing manufacturer/industry means a different
                    // vendor's message, not the same shape - don't suggest.
                    let preamble = matches!(
                        f.lookup.as_deref(),
                        Some("MANUFACTURER_CODE") | Some("INDUSTRY_CODE")
                    );
                    diffs.push((
                        f.id.clone(),
                        f.name.clone(),
                        want,
                        got.unwrap_or(-1),
                        preamble,
                    ));
                }
            }
            bit += f.res_bits as usize;
        }
        // exactly one differing match field, and it isn't the vendor preamble
        if diffs.len() == 1 && !diffs[0].4 {
            let (field_id, field_name, expected, got, _) = diffs.into_iter().next().unwrap();
            out.push(NearMiss {
                pgn: p,
                field_id,
                field_name,
                expected,
                got,
            });
        }
    }
    out
}

/// Decode state threaded through the field walk.
struct Ctx {
    bit: usize,
    /// numeric raw values by field order, for countField and indirect lookups
    by_order: std::collections::HashMap<u32, i64>,
    /// pending byte length for the next DYNAMIC_FIELD_VALUE (already
    /// overhead-corrected), set when a dynamicFieldLength field decodes
    dyn_len: Option<usize>,
    /// (fieldtype name, explicit bits, nested lookup) selected by the last
    /// DYNAMIC_FIELD_KEY, applied to the next DYNAMIC_FIELD_VALUE - the
    /// key-value idiom where the key names the value's type and length.
    pending_value: Option<(String, Option<u32>, Option<String>)>,
    /// Static bit offset and width of each field order, i.e. where its FIRST
    /// occurrence sits. Used to resolve an INDIRECT_LOOKUP's key by position.
    static_off: std::collections::HashMap<u32, (usize, usize)>,
    /// (start, size) of each repeating set, 1-based field orders.
    rep_sets: Vec<(u32, u32)>,
}

/// Are two field orders inside the same repeating set?
fn in_same_repeating_set(rep_sets: &[(u32, u32)], a: u32, b: u32) -> bool {
    rep_sets
        .iter()
        .any(|(s, n)| (*s..*s + *n).contains(&a) && (*s..*s + *n).contains(&b))
}

/// Decode `data` as `pgn`, field by field, for checking samples. Each
/// record of a repeating set gets its instance number; the records of a
/// set nested in set 1 are numbered over the whole message.
pub fn decode(db: &Database, pgn: &Pgn, data: &[u8]) -> Result<Vec<DecodedField>> {
    let mut out = Vec::new();
    let mut static_off = std::collections::HashMap::new();
    {
        let mut at = 0usize;
        for f in &pgn.fields {
            static_off.insert(f.order, (at, f.res_bits as usize));
            at += f.res_bits as usize;
        }
    }
    let mut rep_sets = Vec::new();
    for r in [pgn.repeating1.as_ref(), pgn.repeating2.as_ref()]
        .into_iter()
        .flatten()
    {
        if r.count > 0 {
            rep_sets.push((r.start, r.count));
        }
    }
    let mut ctx = Ctx {
        bit: 0,
        by_order: Default::default(),
        dyn_len: None,
        pending_value: None,
        static_off,
        rep_sets,
    };

    let (rep_start, rep_count) = pgn
        .repeating1
        .as_ref()
        .map(|r| (r.start as usize, r.count as usize))
        .unwrap_or((usize::MAX, 0));
    let fixed_end = if rep_count > 0 {
        rep_start - 1
    } else {
        pgn.fields.len()
    };

    for f in &pgn.fields[..fixed_end.min(pgn.fields.len())] {
        decode_one(db, f, data, &mut ctx, 1, &mut out)?;
    }

    if rep_count > 0 {
        let rep = pgn.repeating1.as_ref().unwrap();
        let n: Option<u64> = rep
            .count_field
            .and_then(|cf| ctx.by_order.get(&cf).copied())
            .map(|v| v.max(0) as u64);
        let set = &pgn.fields[rep_start - 1..rep_start - 1 + rep_count];
        let set_bits: usize = set.iter().map(|f| f.res_bits as usize).sum();
        let mut instance = 1u32;
        let mut inner_instance = 0u32;
        loop {
            match n {
                Some(n) if instance as u64 > n => break,
                None if set_bits == 0 || ctx.bit + set_bits > data.len() * 8 => break,
                _ => {}
            }
            if ctx.bit >= data.len() * 8 || instance > 1024 {
                break;
            }
            match pgn.repeating2.as_ref().filter(|r| r.nested && r.count > 0) {
                None => {
                    for f in set {
                        decode_one(db, f, data, &mut ctx, instance, &mut out)?;
                    }
                }
                Some(inner) => {
                    // Set 2 repeats inside each record of set 1; its records are
                    // numbered on across the records of set 1.
                    let before = (inner.start - rep.start) as usize;
                    let inner_set = &set[before..before + inner.count as usize];
                    for f in &set[..before] {
                        decode_one(db, f, data, &mut ctx, instance, &mut out)?;
                    }
                    let m = inner
                        .count_field
                        .and_then(|cf| ctx.by_order.get(&cf).copied())
                        .map(|v| v.max(0) as u64)
                        .unwrap_or(0);
                    for _ in 0..m {
                        if ctx.bit >= data.len() * 8 {
                            break;
                        }
                        inner_instance += 1;
                        for f in inner_set {
                            decode_one(db, f, data, &mut ctx, inner_instance, &mut out)?;
                        }
                    }
                    for f in &set[before + inner.count as usize..] {
                        decode_one(db, f, data, &mut ctx, instance, &mut out)?;
                    }
                }
            }
            instance += 1;
        }
        // fields after the set (incl. a possible second set that is not
        // nested in it): decode once
        for f in &pgn.fields[rep_start - 1 + rep_count..] {
            if ctx.bit >= data.len() * 8 {
                break;
            }
            decode_one(db, f, data, &mut ctx, 1, &mut out)?;
        }
    }
    Ok(out)
}

fn decode_one(
    db: &Database,
    f: &Field,
    data: &[u8],
    ctx: &mut Ctx,
    instance: u32,
    out: &mut Vec<DecodedField>,
) -> Result<()> {
    // A field that a later field continues (R43): decode its own bits with
    // the continuing bits above them, from a scratch buffer, then put the
    // cursor and the reported position back on its own bits.
    if let Some((rel, extra)) = f.res_continuation {
        let own = f.res_bits as usize;
        // Both parts whole, or no join: extract_bits reads a partial range.
        let fits = ctx.bit + rel as usize + extra as usize <= data.len() * 8
            && ctx.bit + own <= data.len() * 8;
        let low = extract_bits(data, ctx.bit, own, false, 0).filter(|_| fits);
        let high = extract_bits(data, ctx.bit + rel as usize, extra as usize, false, 0);
        if let (Some(low), Some(high)) = (low, high) {
            let joined = (low.raw | (high.raw << own)).to_le_bytes();
            let start = ctx.bit;
            ctx.bit = 0;
            decode_bits(db, f, &joined, ctx, instance, out, own + extra as usize)?;
            ctx.bit = start + own;
            if let Some(d) = out.last_mut() {
                d.bit_offset = start;
                d.bits = own;
            }
            return Ok(());
        }
    }
    // The high bits of an earlier field's value: already part of it, so not
    // a value of their own (the runtime decoders leave them out too).
    if f.continues.is_some() {
        ctx.bit += f.res_bits as usize;
        return Ok(());
    }
    decode_bits(db, f, data, ctx, instance, out, f.res_bits as usize)
}

/// Decode `f` at the cursor as a field of `declared_bits` bits.
fn decode_bits(
    db: &Database,
    f: &Field,
    data: &[u8],
    ctx: &mut Ctx,
    instance: u32,
    out: &mut Vec<DecodedField>,
    declared_bits: usize,
) -> Result<()> {
    let start_bit = ctx.bit;
    let ft = &db.fieldtypes[f.ft];
    let root = ft.root_name.as_str();
    let remaining = (data.len() * 8).saturating_sub(ctx.bit);

    // Variable-length fields: DYNAMIC_FIELD_VALUE takes the pending
    // dynamicFieldLength (overhead already subtracted); other variable
    // fields consume the remainder of the payload.
    let has_length = ctx.dyn_len.is_some();
    let bits = if declared_bits == 0 && !matches!(root, "STRING_LAU" | "STRING_LZ") {
        match (root, ctx.dyn_len.take()) {
            ("DYNAMIC_FIELD_VALUE", Some(nbytes)) => (nbytes * 8).min(remaining),
            _ => remaining,
        }
    } else {
        declared_bits
    };

    // Filled by the lookup arms so the caller can flag unnamed values
    // (evidence of missing enumeration entries) to the editor.
    let mut lookup_ref: Option<(String, String)> = None; // (name, kind)
    let mut unnamed: Vec<u64> = Vec::new();
    // Unit taken from a key-selected fieldtype (DYNAMIC_FIELD_VALUE).
    let mut unit_override: Option<String> = None;

    let value = match root {
        "DYNAMIC_FIELD_VALUE" => {
            match ctx.pending_value.take() {
                Some((ftname, ebits, nested)) => {
                    let vft = db.fieldtypes.iter().find(|t| t.name == ftname);
                    let vroot = vft.map(|t| t.root_name.as_str()).unwrap_or("BINARY");
                    // A text is as long as the record says, where it does.
                    let vsize = (has_length && vroot == "STRING_FIX")
                        .then_some(bits)
                        .or_else(|| ebits.map(|b| b as usize))
                        .or_else(|| vft.map(|t| t.size as usize).filter(|&s| s > 0))
                        .unwrap_or(remaining);
                    let vbits = vsize.min(remaining);
                    unit_override = vft.and_then(|t| t.unit.clone());
                    let val = if vroot == "STRING_FIX" {
                        let v = slice_bytes(data, ctx.bit, vbits / 8);
                        let text = v.split(|&b| b == 0).next().unwrap_or_default();
                        Value::Str(decode_text(f, trim_padding(text)))
                    } else if let (Some(nl), "BITLOOKUP") = (&nested, vroot) {
                        match extract_bits(data, ctx.bit, vbits, false, 0) {
                            Some(e) => Value::Bits(
                                (0..(vbits as u64).min(64))
                                    .filter(|b| e.raw & (1u64 << b) != 0)
                                    .map(|b| {
                                        db.lookups
                                            .get(nl)
                                            .and_then(|lk| lk.pairs.iter().find(|(v, _)| *v == b))
                                            .map_or_else(|| format!("bit {b}"), |(_, n)| n.clone())
                                    })
                                    .collect(),
                            ),
                            None => Value::Unavailable,
                        }
                    } else if let Some(nl) = &nested {
                        // the key also names a nested pair enumeration for the value
                        match extract_bits(data, ctx.bit, vbits, false, 0) {
                            Some(e) => {
                                let nm = db.lookups.get(nl).and_then(|lk| {
                                    lk.pairs
                                        .iter()
                                        .find(|(v, _)| *v == e.raw)
                                        .map(|(_, n)| n.clone())
                                });
                                // An unnamed value in the top-of-range sentinels of
                                // its width is "not available", as both runtime
                                // decoders read it (unnamed_dynamic_lookup_value in
                                // the Rust engine, the lookup sentinels in C). Only
                                // for a pair lookup: a bit field (BITLOOKUP) of all
                                // ones is every bit set, not a sentinel.
                                if vroot == "LOOKUP"
                                    && nm.is_none()
                                    && dynamic_sentinel(e.raw, vbits, false).is_some()
                                {
                                    Value::Unavailable
                                } else {
                                    Value::Lookup {
                                        value: e.raw,
                                        name: nm,
                                    }
                                }
                            }
                            None => Value::Unavailable,
                        }
                    } else if vroot == "FLOAT" {
                        match extract_bits(data, ctx.bit, vbits, false, 0) {
                            Some(e) => {
                                let fv = f32::from_bits(e.raw as u32);
                                if fv.is_nan() {
                                    Value::Unavailable
                                } else {
                                    Value::Number {
                                        value: fv as f64,
                                        decimals: 4,
                                    }
                                }
                            }
                            None => Value::Unavailable,
                        }
                    } else if vroot == "NUMBER" {
                        let signed = vft.and_then(|t| t.has_sign) == Some(true);
                        let off = vft.map(|t| t.offset).unwrap_or(0.0);
                        let res = vft.map(|t| t.resolution).unwrap_or(0.0);
                        let e = extract_bits(data, ctx.bit, vbits, signed, off.trunc() as i64);
                        // The payload may end inside the value: what is left of
                        // it is no sentinel, whatever its bits.
                        let special = e
                            .filter(|_| vbits == vsize)
                            .and_then(|e| dynamic_sentinel(e.raw, vbits, signed));
                        match (special, e) {
                            (Some(s), _) => s,
                            (None, Some(e)) if res != 0.0 => Value::Number {
                                value: (e.value as f64 + off.fract()) * res,
                                decimals: number_decimals(res, off),
                            },
                            (None, Some(e)) => Value::Number {
                                value: e.value as f64,
                                decimals: 0,
                            },
                            (None, None) => Value::Unavailable,
                        }
                    } else {
                        Value::Binary(hex(&slice_bits(data, ctx.bit, vbits)))
                    };
                    ctx.bit += vbits;
                    val
                }
                None => {
                    // no key type: fall back to length hint or the remainder
                    let v = slice_bits(data, ctx.bit, bits);
                    ctx.bit += bits;
                    Value::Binary(hex(&v))
                }
            }
        }
        "STRING_FIX" => {
            let v = slice_bytes(data, ctx.bit, bits / 8);
            ctx.bit += bits;
            Value::Str(trim_string_fix(f, &v))
        }
        "STRING_LZ" => {
            let len = byte_at(data, ctx.bit).unwrap_or(0) as usize;
            let v = slice_bytes(data, ctx.bit + 8, len);
            ctx.bit += 8 + (len + 1) * 8; // length byte + chars + terminating zero
            Value::Str(decode_text(f, trim_padding(&v)))
        }
        "STRING_LAU" => {
            let total = byte_at(data, ctx.bit).unwrap_or(0) as usize;
            let control = byte_at(data, ctx.bit + 8).unwrap_or(1);
            let n = total.saturating_sub(2); // count includes length + encoding bytes
            let v = slice_bytes(data, ctx.bit + 16, n);
            ctx.bit += total.max(2) * 8;
            // Control byte 0 is UTF-16LE, anything else 8-bit text. The filler
            // trim only applies to the 8-bit branch: a trailing 00 in UTF-16LE
            // is the high half of an ASCII glyph, not padding, so trimming the
            // raw bytes would lose the character. Matches decode_string_lau in
            // canboat-core and fieldPrintStringLAU in analyzer/print.c.
            if control == 0 {
                let (pairs, _) = v.as_chunks::<2>();
                let units: Vec<u16> = pairs.iter().copied().map(u16::from_le_bytes).collect();
                let text = String::from_utf16_lossy(&units);
                Value::Str(trim_padding_str(&text).to_string())
            } else {
                Value::Str(decode_text(f, trim_padding(&v)))
            }
        }
        "BINARY" | "RESERVED" | "SPARE" | "VARIABLE" | "ISO_NAME" => {
            let v = slice_bits(data, ctx.bit, bits);
            ctx.bit += bits;
            Value::Binary(hex(&v))
        }
        "LOOKUP" | "INDIRECT_LOOKUP" | "DYNAMIC_FIELD_KEY" | "LOOKUP_TYPE_FIELDTYPE" => {
            let e = extract_bits(data, ctx.bit, bits, false, 0);
            ctx.bit += bits;
            match e {
                None => Value::Unavailable,
                Some(e) => {
                    ctx.by_order.insert(f.order, e.value);
                    match sentinel(f, ft.has_sign, e.raw, bits) {
                        Some(s) => s,
                        None => {
                            let name = lookup_name(db, f, e.raw, ctx, data, start_bit);
                            // Only pair enumerations can be extended in place;
                            // triplet/fieldtype/indirect need more context.
                            if let Some(("pair", n)) = f.lookup_ref() {
                                lookup_ref = Some((n.to_string(), "pair".into()));
                                if name.is_none() {
                                    unnamed.push(e.raw);
                                }
                            }
                            // key-value idiom: the key names the type + length of
                            // the following DYNAMIC_FIELD_VALUE.
                            if matches!(root, "DYNAMIC_FIELD_KEY" | "LOOKUP_TYPE_FIELDTYPE") {
                                ctx.pending_value = f
                                    .lookup_fieldtype
                                    .as_ref()
                                    .and_then(|n| db.lookups.get(n))
                                    .and_then(|lk| {
                                        lk.fieldtypes.iter().find(|en| en.value == e.raw)
                                    })
                                    .map(|en| (en.fieldtype.clone(), en.bits, en.lookup.clone()));
                                if let Some(("fieldtype", n)) = f.lookup_ref() {
                                    lookup_ref = Some((n.to_string(), "fieldtype".into()));
                                    if name.is_none() {
                                        unnamed.push(e.raw);
                                    }
                                }
                            }
                            Value::Lookup { value: e.raw, name }
                        }
                    }
                }
            }
        }
        "BITLOOKUP" => {
            let e = extract_bits(data, ctx.bit, bits, false, 0);
            ctx.bit += bits;
            match e {
                None => Value::Unavailable,
                Some(e) => {
                    if let Some(n) = &f.lookup_bits {
                        lookup_ref = Some((n.clone(), "bit".into()));
                    }
                    let named: std::collections::HashMap<u64, &str> = f
                        .lookup_bits
                        .as_ref()
                        .and_then(|n| db.lookups.get(n))
                        .map(|lk| lk.pairs.iter().map(|(b, n)| (*b, n.as_str())).collect())
                        .unwrap_or_default();
                    let mut names = Vec::new();
                    for b in 0..(bits as u64).min(64) {
                        if e.raw & (1u64 << b) != 0 {
                            match named.get(&b) {
                                Some(n) => names.push(n.to_string()),
                                None => {
                                    names.push(format!("bit {b}"));
                                    unnamed.push(b);
                                }
                            }
                        }
                    }
                    Value::Bits(names)
                }
            }
        }
        "DECIMAL" => {
            // Each byte holds a binary 0..99 (NOT BCD), two digits; a
            // trailing 0 pads an odd number of digits and is dropped
            // (mirrors C fieldPrintDecimal).
            let keep = f
                .trailing_zero_is_digit_order
                .zip(f.trailing_zero_is_digit.as_ref())
                .is_some_and(|(order, (_, value))| ctx.by_order.get(&order) == Some(value));
            let v =
                decimal_digits(data, ctx.bit, bits, keep).map_or(Value::Unavailable, Value::Str);
            ctx.bit += bits;
            v
        }
        "FLOAT" => {
            // 32-bit IEEE-754, no resolution scaling; NaN = unavailable
            let e = extract_bits(data, ctx.bit, bits, false, 0);
            ctx.bit += bits;
            match e {
                Some(e) => {
                    let v = f32::from_bits(e.raw as u32);
                    if v.is_nan() {
                        Value::Unavailable
                    } else {
                        Value::Number {
                            value: v as f64,
                            decimals: 4,
                        }
                    }
                }
                None => Value::Unavailable,
            }
        }
        _ => {
            // numeric family (NUMBER, TIME, DURATION, DATE, PGN, MMSI, ...)
            let signed = ft.has_sign == Some(true);
            let e = extract_bits(data, ctx.bit, bits, signed, f.res_offset.trunc() as i64);
            ctx.bit += bits;
            match e {
                None => Value::Unavailable,
                Some(e) => {
                    ctx.by_order.insert(f.order, e.value);
                    if f.dynamic_field_length {
                        let overhead = f.dynamic_field_length_overhead as usize;
                        ctx.dyn_len = Some((e.value.max(0) as usize).saturating_sub(overhead));
                    }
                    match sentinel(f, ft.has_sign, e.raw, bits) {
                        Some(s) => s,
                        None if f.res_resolution != 0.0 => Value::Number {
                            value: (e.value as f64 + f.res_offset.fract()) * f.res_resolution,
                            decimals: number_decimals(f.res_resolution, f.res_offset),
                        },
                        None => Value::Number {
                            value: e.value as f64,
                            decimals: 0,
                        },
                    }
                }
            }
        }
    };

    let unit = match &value {
        // a key-selected value carries its type's unit, not the field's
        Value::Number { .. } => unit_override.or_else(|| f.res_unit.clone()),
        _ => None,
    };
    let kind = match (&value, root) {
        (Value::Number { .. }, "DATE" | "TIME" | "DURATION") => Some(root.to_string()),
        _ => None,
    };
    let (lookup, lookup_kind) = match lookup_ref {
        Some((n, k)) => (Some(n), Some(k)),
        None => (None, None),
    };
    out.push(DecodedField {
        id: f.id.clone(),
        name: f.name.clone(),
        instance,
        value,
        unit,
        kind,
        lookup,
        lookup_kind,
        unnamed,
        bit_offset: start_bit,
        bits: ctx.bit - start_bit,
    });
    Ok(())
}

/// What the `bits` bits `raw` of a key-selected value say when they are one
/// of the top-of-range sentinels of that width (C's reservedCountForSize),
/// counted from the signed maximum when `signed`.
fn dynamic_sentinel(raw: u64, bits: usize, signed: bool) -> Option<Value> {
    let reserved: u64 = match bits {
        8.. => 3,
        4.. => 2,
        2.. => 1,
        _ => return None,
    };
    let all = if bits >= 64 {
        u64::MAX
    } else {
        (1u64 << bits) - 1
    };
    let top = if signed { all >> 1 } else { all };
    match top.checked_sub(raw)? {
        n if n >= reserved => None,
        0 => Some(Value::Unavailable),
        1 => Some(Value::OutOfRange),
        _ => Some(Value::Reserved),
    }
}

/// Top-of-range sentinel classification, mirroring the emitter/analyzer
/// (fieldtype.c reservedCount + explainPGNXML emission conditions).
/// A DECIMAL's digits, without the trailing 0 that pads an odd number of
/// them unless `keep_last` (trailingZeroIsDigit). `None` when not available - all bits set, a byte that is not a
/// digit pair, or a field the packet ends inside - as C `fieldPrintDecimal`.
fn decimal_digits(data: &[u8], bit: usize, bits: usize, keep_last: bool) -> Option<String> {
    if bit + bits > data.len() * 8 {
        return None;
    }
    let bytes = (0..bits / 8)
        .map(|i| extract_bits(data, bit + i * 8, 8, false, 0).map(|e| e.raw as u8))
        .collect::<Option<Vec<u8>>>()?;
    if bytes.is_empty() || bytes.iter().all(|&b| b == 0xff) || bytes.iter().any(|&b| b >= 100) {
        return None;
    }
    let mut s: String = bytes.iter().map(|b| format!("{b:02}")).collect();
    if s.ends_with('0') && !keep_last {
        s.pop();
    }
    Some(s)
}

/// Display decimals for a resolution, like the C printers: enough digits
/// to show the resolution's granularity, none for integer resolutions.
fn decimals_for(resolution: f64) -> u8 {
    if resolution >= 1.0 || resolution <= 0.0 {
        0
    } else {
        (-resolution.log10()).ceil().clamp(0.0, 9.0) as u8
    }
}

/// [`decimals_for`] the resolution, or more when the offset of `offset`
/// raw steps has a fraction that needs them.
fn number_decimals(resolution: f64, offset: f64) -> u8 {
    let d = decimals_for(resolution);
    if offset.fract() == 0.0 {
        d
    } else {
        d.max(crate::derive::decimals_in(offset * resolution))
    }
}

fn sentinel(f: &Field, has_sign: Option<bool>, raw: u64, bits: usize) -> Option<Value> {
    if f.reserved_count == 0 || bits == 0 || bits >= 64 || f.match_.is_some() {
        return None;
    }
    let highbit = if has_sign == Some(true) && f.res_offset == 0.0 {
        bits - 1
    } else {
        bits
    };
    let top = (1u64 << highbit) - 1;
    if raw == top {
        Some(Value::Unavailable)
    } else if f.reserved_count >= 2 && raw == top - 1 {
        Some(Value::OutOfRange)
    } else if f.reserved_count >= 3 && raw == top - 2 {
        Some(Value::Reserved)
    } else {
        None
    }
}

fn lookup_name(
    db: &Database,
    f: &Field,
    raw: u64,
    ctx: &Ctx,
    data: &[u8],
    self_bit: usize,
) -> Option<String> {
    let (kind, name) = f.lookup_ref()?;
    let lk = db.lookups.get(name)?;
    match kind {
        "pair" => lk
            .pairs
            .iter()
            .find(|(v, _)| *v == raw)
            .map(|(_, n)| n.clone()),
        "fieldtype" => lk
            .fieldtypes
            .iter()
            .find(|e| e.value == raw)
            .map(|e| e.name.clone()),
        "triplet" => {
            // Resolve the key by POSITION, not by decode order. A static
            // offset locates only a field's first occurrence, which is right
            // when the key lives outside the value's repeating set - including
            // the forward reference in PGN 60928, where deviceFunction
            // (order 5) is keyed on deviceClass (order 7). When key and value
            // share a repeating set the distance between them is fixed, so the
            // key is found relative to where the value actually is.
            let v1 = (|| -> Option<i64> {
                let key_order = f.lookup_indirect_order?;
                let (key_static, key_bits) = *ctx.static_off.get(&key_order)?;
                let at = if in_same_repeating_set(&ctx.rep_sets, f.order, key_order) {
                    let (self_static, _) = *ctx.static_off.get(&f.order)?;
                    self_bit.checked_sub(self_static.checked_sub(key_static)?)?
                } else {
                    key_static
                };
                crate::bits::extract_bits(data, at, key_bits, false, 0).map(|e| e.value)
            })()
            .unwrap_or(-1);
            lk.triplets
                .iter()
                .find(|(a, b, _)| *a == v1.max(0) as u64 && *b == raw)
                .map(|(_, _, n)| n.clone())
        }
        _ => None,
    }
}

fn byte_at(data: &[u8], bit: usize) -> Option<u8> {
    if bit.is_multiple_of(8) {
        data.get(bit / 8).copied()
    } else {
        None
    }
}

/// Bit-exact binary slice: extracts `bits` bits from `bit` (LSB-first per
/// byte, like every N2K field) into bytes. Needed because reserved/binary
/// fields frequently start at non-byte offsets.
fn slice_bits(data: &[u8], bit: usize, bits: usize) -> Vec<u8> {
    let mut out = Vec::with_capacity(bits.div_ceil(8));
    let mut taken = 0;
    while taken < bits {
        let chunk = (bits - taken).min(8);
        match extract_bits(data, bit + taken, chunk, false, 0) {
            Some(e) => out.push(e.raw as u8),
            None => break,
        }
        taken += chunk;
    }
    out
}

fn slice_bytes(data: &[u8], bit: usize, nbytes: usize) -> Vec<u8> {
    let start = bit / 8;
    if start >= data.len() {
        return Vec::new();
    }
    let end = (start + nbytes).min(data.len());
    data[start..end].to_vec()
}

fn trim_string_fix(f: &Field, v: &[u8]) -> String {
    let end = v
        .iter()
        .position(|&b| b == 0xff || b == b'@' || b == 0)
        .unwrap_or(v.len());
    decode_text(f, &v[..end]).trim_end().to_string()
}

/// Strip the trailing filler run canboat's `printString` strips: 0xff (the
/// NMEA 2000 "unknown" byte), NUL, '@' (the AIS "unknown" filler, which shows
/// up at the end of badly converted AIS names) and whitespace. An all-filler
/// field is an *unset* field: both the C analyzer and canboat-rs report it as
/// empty, and without this it decodes to a run of U+00FF instead.
///
/// The byte set matches `is_string_padding` in canboat-core -- including 0x0b,
/// which `is_ascii_whitespace` does not cover.
fn trim_padding(v: &[u8]) -> &[u8] {
    let end = v
        .iter()
        .rposition(|&b| !matches!(b, 0xff | 0x00 | b'@' | 0x0b) && !b.is_ascii_whitespace())
        .map_or(0, |i| i + 1);
    &v[..end]
}

/// The str-level counterpart of [`trim_padding`], for text that came out of a
/// UTF-16LE field: the filler is trimmed after conversion rather than before,
/// since the raw bytes interleave NULs that are part of the encoding.
fn trim_padding_str(s: &str) -> &str {
    s.trim_end_matches(|c: char| {
        matches!(c, '\u{0}' | '\u{ff}' | '@' | '\u{b}') || c.is_whitespace()
    })
}

/// Decode a run of 8-bit string bytes into text.
///
/// NMEA 2000 leaves the meaning of a byte >= 0x80 undefined in an 8-bit string
/// field, and devices disagree. On one bus: a Fusion sends UTF-8 (`c5 ab` =
/// U+016B in samples/fusion-126998-utf8.raw) while a B&G sends Latin-1 (`e6` =
/// 'ae-ligature' in samples/bandg-129285-latin1.raw) -- in the same field type,
/// under the same STRING_LAU control byte. So the encoding cannot be read off
/// the field type or the control byte; it has to come from the bytes. Valid
/// UTF-8 is taken as UTF-8, anything else as Latin-1, which maps every byte to
/// a codepoint and so cannot fail. See canboat#864.
/// Read an 8-bit string field. UTF-8 wins when the bytes are well-formed;
/// otherwise they are read in the field's declared `encoding:` (Latin-1 when
/// it declares none). See `crate::charset` for why the fallback is a per-field
/// choice, and `decode_text` in canboat-core for the runtime's copy of this.
fn decode_text(f: &Field, v: &[u8]) -> String {
    match std::str::from_utf8(v) {
        Ok(s) => s.to_string(),
        Err(_) => crate::charset::decode(f.encoding.as_deref(), v),
    }
}

fn hex(v: &[u8]) -> String {
    v.iter().map(|b| format!("{b:02x}")).collect()
}

#[cfg(test)]
mod tests {
    use super::{Value, dynamic_sentinel};

    #[test]
    fn a_key_selected_value_has_the_sentinels_of_its_width_and_sign() {
        for (raw, bits, signed, expected) in [
            (0x7fff, 16, true, "Some(Unavailable)"),
            (0x7ffe, 16, true, "Some(OutOfRange)"),
            (0x7ffd, 16, true, "Some(Reserved)"),
            (0x7ffc, 16, true, "None"),
            (0xfe0c, 16, true, "None"), // -500
            (0xffff, 16, true, "None"), // -1
            (0xffff, 16, false, "Some(Unavailable)"),
            (0x7fff, 16, false, "None"),
            (0xe, 4, false, "Some(OutOfRange)"),
            (0xd, 4, false, "None"),
            (u64::MAX, 64, false, "Some(Unavailable)"),
            (1, 1, false, "None"),
        ] {
            let got: Option<Value> = dynamic_sentinel(raw, bits, signed);
            assert_eq!(format!("{got:?}"), expected, "{raw:#x}");
        }
    }
}
