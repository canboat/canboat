// (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

//! Encode a PGN from field values into a wire [`RawFrame`] — the
//! inverse of [`crate::engine::decode`].
//!
//! The entry point is [`PgnDatabase::encode`] /
//! [`PgnDatabase::encode_by_pgn`] (by id / by number), or
//! [`PgnDatabase::encode_for`] with a generated `pgn::…` constant, which
//! hand back a [`PgnBuilder`] for a specific schema PGN variant. Set
//! field values by a compile-checked `field::…` constant
//! ([`push`](PgnBuilder::push) — the O(1) default) or by schema name
//! ([`push_by_name`](PgnBuilder::push_by_name)), mirroring the decode
//! side's [`DecodedPgn::field`] / [`DecodedPgn::field_by_name`];
//! then [`build`](PgnBuilder::build) packs them at their schema bit
//! offsets — LSB-first, exactly the layout [`crate::engine::bits::extract_bits`]
//! reads back — and returns a [`RawFrame`]. Because the result is a
//! `RawFrame`, any [`crate::engine::format`] writer (PLAIN, YDWG02, Actisense,
//! `.ebl`) turns it into wire text/bytes.
//!
//! Fields the caller doesn't set are filled automatically: a field with
//! a `match_value` (the raw value that selects this PGN variant) gets
//! that value, so proprietary/variant PGNs come out valid without the
//! caller restating their manufacturer/industry/selector fields; a
//! `Spare` field gets zero; everything else gets its "not available"
//! sentinel (the schema `unknown_value`, else all-ones).
//!
//! Scope: every self-contained field type encodes — the numeric,
//! enum/lookup, PGN/MMSI, `FLOAT`, `ISO_NAME`, `BINARY` and all four
//! string families (`STRING_FIX`/`LZ`/`LAU`). The key/value family
//! ([`DynamicFieldKey`](FieldType::DynamicFieldKey) /
//! [`DynamicFieldValue`](FieldType::DynamicFieldValue), e.g. PGN 130845
//! `simnetKeyValue`) encodes as the decoder reads it: the KEY is a
//! fixed-width scalar (its code, or its name), and the VALUE is either its
//! bytes, written verbatim, or a value written with the type the key
//! resolves to, as wide as the record's length or that type says. Left
//! unset, a VALUE is "unknown", all ones, when its width is known; the
//! last record of a message may also stop short, as one cut off by the
//! end of the frame decodes. The PGN 126208 group-function
//! `DYNAMIC_FIELD_LENGTH` can't be defaulted in isolation and returns
//! [`EncodeError::NotFixedLength`].

use std::error::Error;
use std::fmt;

use crate::engine::decode::field_present;
use crate::engine::types::{FieldInfo, FieldRef, FieldType, PacketType, PgnInfo};

use crate::engine::db::PgnDatabase;
use crate::engine::frame::RawFrame;

/// A value to place into a PGN field when encoding. Owned and
/// caller-constructible (unlike the decode [`crate::engine::FieldValue`], which
/// borrows `&'static` schema references).
#[derive(Debug, Clone, PartialEq)]
pub enum EncodeValue {
    /// A physical value in the field's unit (e.g. `1.23` rad/s).
    /// Inverse of the decoder's `raw * resolution + offset + unit_offset`.
    Number(f64),
    /// An integer value. Means exactly what the same [`Number`] would: a
    /// value in the field's unit, so `1000` and `1000.0` W encode alike.
    /// On a field whose value is a code (a `LOOKUP` / `BITLOOKUP` code,
    /// a PGN, MMSI or ISO NAME) it is that code. Kept apart from `Number`
    /// so that a field without scaling takes it exactly, beyond `f64`'s
    /// 53 bits.
    ///
    /// [`Number`]: EncodeValue::Number
    Int(i64),
    /// The field's wire bits, written verbatim: no scaling and no range
    /// check, so it can write a sentinel ("not available", "error") on
    /// purpose. The only way to ask for raw bits; build it with
    /// [`Raw`].
    Raw(u64),
    /// A `LOOKUP` / `BITLOOKUP` selected by its label (e.g. `"Apparent"`).
    Lookup(String),
    /// Text for a `STRING_FIX` / `STRING_LZ` / `STRING_LAU` field.
    Text(String),
    /// Raw bytes for a `BINARY` field.
    Bytes(Vec<u8>),
    /// A PGN number for a `PGN`-type field (packed as its bit-width,
    /// LSB-first → little-endian bytes).
    Pgn(u32),
    /// Leave the field at its "not available" sentinel.
    NotAvailable,
}

/// The wire bits of a field, for [`PgnBuilder::push`]: `push(f, Raw(0xffff))`
/// writes them verbatim, where `push(f, 0xffff)` is a value in the field's
/// unit. See [`EncodeValue::Raw`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Raw(pub u64);

impl From<Raw> for EncodeValue {
    fn from(v: Raw) -> Self {
        EncodeValue::Raw(v.0)
    }
}

impl From<f64> for EncodeValue {
    fn from(v: f64) -> Self {
        EncodeValue::Number(v)
    }
}
impl From<i64> for EncodeValue {
    fn from(v: i64) -> Self {
        EncodeValue::Int(v)
    }
}
impl From<i32> for EncodeValue {
    fn from(v: i32) -> Self {
        EncodeValue::Int(v as i64)
    }
}
impl From<u32> for EncodeValue {
    fn from(v: u32) -> Self {
        EncodeValue::Int(v as i64)
    }
}
impl From<&str> for EncodeValue {
    fn from(v: &str) -> Self {
        EncodeValue::Text(v.to_string())
    }
}
impl From<String> for EncodeValue {
    fn from(v: String) -> Self {
        EncodeValue::Text(v)
    }
}
impl From<Vec<u8>> for EncodeValue {
    fn from(v: Vec<u8>) -> Self {
        EncodeValue::Bytes(v)
    }
}
impl From<&[u8]> for EncodeValue {
    fn from(v: &[u8]) -> Self {
        EncodeValue::Bytes(v.to_vec())
    }
}

/// Why a message could not be encoded. Non-exhaustive: new ways to fail
/// can be added without a breaking release.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub enum EncodeError {
    /// No PGN with this schema id (e.g. `"isoRequest"`).
    NoSuchPgnId(String),
    /// No PGN with this number in the schema.
    NoSuchPgn(u32),
    /// This PGN number has several schema variants; use
    /// [`PgnDatabase::encode`] with the specific id.
    AmbiguousPgn { pgn: u32, variants: usize },
    /// No field with this name/id in the PGN.
    NoSuchField { pgn_id: &'static str, field: String },
    /// A `LOOKUP` field was given a label that isn't in its table.
    UnknownLookupLabel { field: &'static str, label: String },
    /// A label the field's lookup gives to more than one code.
    AmbiguousLookupLabel { field: &'static str, label: String },
    /// A value doesn't fit the field's bit width / range. `range` is the
    /// field's valid range in the schema's unit, when the value is a
    /// number outside it.
    ValueOutOfRange {
        field: &'static str,
        value: f64,
        range: Option<(f64, f64)>,
    },
    /// A group-function *dynamic* field (`VARIABLE` /
    /// `DYNAMIC_FIELD_KEY`/`LENGTH`/`VALUE`) was left unset — its width is
    /// determined by sibling fields, so it can't be defaulted in isolation.
    NotFixedLength(&'static str),
    /// The field type can't accept the [`EncodeValue`] variant given.
    TypeMismatch {
        field: &'static str,
        expected: &'static str,
    },
    /// The packed byte length didn't match the PGN's declared length —
    /// an internal consistency failure (repeating/variable PGN, or a
    /// schema/encoder mismatch).
    LengthMismatch { pgn: u32, expected: u32, got: usize },
    /// A group-function `VARIABLE` value could not be resolved against
    /// the referenced PGN's field (missing/unknown target PGN or
    /// FIELD_INDEX).
    VariableUnresolved {
        field: &'static str,
        reason: &'static str,
    },
    /// [`PgnBuilder::add_set_instance`] / [`PgnBuilder::push_in_set`]
    /// was called for a repeating set this PGN does not declare.
    NoRepeatingSet { pgn_id: &'static str, set: usize },
    /// [`PgnBuilder::push_in_set`] addressed an instance index that was
    /// never created with [`PgnBuilder::add_set_instance`].
    NoSuchInstance {
        pgn_id: &'static str,
        set: usize,
        instance: usize,
    },
    /// The Manufacturer Code / Industry Code header of a 126208 Read or
    /// Write Fields (or their replies) is in the message only when the
    /// commanded PGN is proprietary. `proprietary` says which way it went
    /// wrong: `true` when a proprietary `target_pgn` left `field` unset,
    /// `false` when `field` was set for a PGN that is not proprietary
    /// (`None` when no PGN was set at all).
    ProprietaryHeader {
        field: &'static str,
        target_pgn: Option<u32>,
        proprietary: bool,
    },
}

impl fmt::Display for EncodeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            EncodeError::NoSuchPgnId(id) => write!(f, "no PGN with id '{id}'"),
            EncodeError::NoSuchPgn(p) => write!(f, "no PGN {p} in the schema"),
            EncodeError::AmbiguousPgn { pgn, variants } => {
                write!(f, "PGN {pgn} has {variants} variants; select one by id")
            }
            EncodeError::NoSuchField { pgn_id, field } => {
                write!(f, "PGN '{pgn_id}' has no field '{field}'")
            }
            EncodeError::UnknownLookupLabel { field, label } => {
                write!(f, "field '{field}': '{label}' is not a valid value")
            }
            EncodeError::AmbiguousLookupLabel { field, label } => {
                write!(
                    f,
                    "field '{field}': '{label}' names more than one code; give the code"
                )
            }
            EncodeError::ValueOutOfRange {
                field,
                value,
                range: Some((min, max)),
            } => {
                write!(
                    f,
                    "field '{field}': value {value} is outside its range {min} to {max}"
                )
            }
            EncodeError::ValueOutOfRange {
                field,
                value,
                range: None,
            } => {
                write!(f, "field '{field}': value {value} out of range")
            }
            EncodeError::NotFixedLength(field) => {
                write!(
                    f,
                    "field '{field}': dynamic group-function field must be set explicitly"
                )
            }
            EncodeError::VariableUnresolved { field, reason } => {
                write!(f, "field '{field}': {reason}")
            }
            EncodeError::NoRepeatingSet { pgn_id, set } => {
                write!(f, "PGN '{pgn_id}' has no repeating field set {set}")
            }
            EncodeError::NoSuchInstance {
                pgn_id,
                set,
                instance,
            } => {
                write!(
                    f,
                    "PGN '{pgn_id}' set {set}: instance {instance} was never added"
                )
            }
            EncodeError::TypeMismatch { field, expected } => {
                write!(f, "field '{field}': expected {expected}")
            }
            EncodeError::ProprietaryHeader {
                field,
                target_pgn: Some(pgn),
                proprietary: true,
            } => {
                write!(f, "field '{field}' must be set: PGN {pgn} is proprietary")
            }
            EncodeError::ProprietaryHeader {
                field,
                target_pgn: Some(pgn),
                proprietary: false,
            } => {
                write!(
                    f,
                    "field '{field}' is only sent for a proprietary PGN, and {pgn} is not"
                )
            }
            EncodeError::ProprietaryHeader {
                field,
                target_pgn: None,
                ..
            } => {
                write!(
                    f,
                    "field '{field}' is only sent for a proprietary PGN, and no PGN is set"
                )
            }
            EncodeError::LengthMismatch { pgn, expected, got } => {
                write!(f, "PGN {pgn}: packed {got} bytes, schema says {expected}")
            }
        }
    }
}

impl Error for EncodeError {}

/// Fluent builder for one PGN message. Created via
/// [`PgnDatabase::encode`] / [`PgnDatabase::encode_by_pgn`].
pub struct PgnBuilder {
    db: &'static PgnDatabase,
    pgn: &'static PgnInfo,
    prio: u8,
    src: u8,
    dst: u8,
    timestamp: Option<String>,
    /// Staged values per field, indexed by `order - 1`. `None` → fill
    /// with the field default at build time. For fields inside a
    /// repeating set these slots are ignored; instances live in `sets`.
    staged: Vec<Option<Staged>>,
    /// Staged repeating-set instances: `sets[0]` for set 1, `sets[1]`
    /// for set 2. Each instance stages the set's fields by position
    /// within the set (`order - start_field`). Zero instances → the
    /// payload simply ends before the set, mirroring decode.
    sets: [Vec<Vec<Option<Staged>>>; 2],
    /// When set 2 is nested in set 1: for each instance of set 2, the
    /// instance of set 1 that holds it.
    set2_parent: Vec<usize>,
    /// Read the values left out as the decoder leaves them out
    /// ([`read_as_decoded`](Self::read_as_decoded)): off, so a key/value value left
    /// unset is refused rather than sent as "unknown".
    decoded: bool,
}

/// A staged field value: either a scalar bit pattern (numbers, lookups,
/// PGN references) or already-packed bytes (a fixed-length string).
#[derive(Clone)]
enum Staged {
    /// Raw bits, LSB-first, of the field's declared width.
    Scalar(u64),
    /// Byte-aligned payload of exactly `bit_length / 8` bytes.
    Bytes(Vec<u8>),
    /// A Reserved or Spare field's bytes as the decoder prints them: its
    /// value, from bit 0, written over exactly the field's bits
    /// (canboat#1143).
    BitString(Vec<u8>),
    /// A group-function `VARIABLE` value, staged as-given: its width,
    /// scaling and type come from the *referenced* PGN's field, which
    /// is only known at build time (the record's PGN field plus the
    /// instance's FIELD_INDEX select it). Resolved by
    /// [`PgnBuilder::build`] exactly as the decoder resolves it.
    Deferred(EncodeValue),
    /// A `DYNAMIC_FIELD_VALUE` given as a value rather than as its bytes:
    /// its type comes from the record's key, and its width from the key
    /// or the record's length, so [`PgnBuilder::build`] writes it, as the
    /// decoder reads it (canboat#1114).
    Dynamic(EncodeValue),
    /// An `INDIRECT_LOOKUP` given by name: its code depends on the value
    /// of its key field, which may be set after it (60928's Device Class
    /// follows Device Function), so [`PgnBuilder::build`] looks it up.
    Indirect(String),
}

impl PgnBuilder {
    /// Construct for a resolved PGN variant. Crate-internal; callers go
    /// through [`PgnDatabase::encode`].
    pub(crate) fn for_pgn(db: &'static PgnDatabase, pgn: &'static PgnInfo) -> Self {
        Self {
            db,
            pgn,
            // A Quick message has no priority (an 11-bit identifier is
            // only its type); 6 is the ISO 11783 default for the others.
            prio: if db.protocol().standard_frames() {
                0
            } else {
                pgn.priority.unwrap_or(6)
            },
            src: 0,
            dst: 255,
            timestamp: None,
            staged: vec![None; pgn.fields.len()],
            sets: [Vec::new(), Vec::new()],
            set2_parent: Vec::new(),
            decoded: false,
        }
    }

    /// Encode a record as canboat decoded it, for `convert --from json`:
    /// a key/value value the decoder left out as "unknown" is written as
    /// all ones, and the last record of the message may stop short, as
    /// one cut off by the end of the frame decodes, and a repeating set's
    /// count left out is unavailable rather than the number of instances
    /// (canboat#1114).
    /// Without it, as for a command meant for the bus, such a value left
    /// unset is refused.
    pub(crate) fn read_as_decoded(mut self) -> Self {
        self.decoded = true;
        self
    }

    /// Override the CAN priority (default: the schema priority, else 6).
    pub fn priority(mut self, prio: u8) -> Self {
        self.prio = prio;
        self
    }
    /// Set the source address (default 0).
    pub fn source(mut self, src: u8) -> Self {
        self.src = src;
        self
    }
    /// Set the destination address (default 255 = broadcast).
    pub fn destination(mut self, dst: u8) -> Self {
        self.dst = dst;
        self
    }
    /// Stamp a timestamp onto the produced frame (default: none — the
    /// caller/writer decides).
    pub fn timestamp(mut self, ts: impl Into<String>) -> Self {
        self.timestamp = Some(ts.into());
        self
    }

    /// Set a field by its generated [`FieldRef`] constant
    /// (`crate::engine::field::wind_data::WIND_ANGLE`) — the compile-checked,
    /// `O(1)` path, and the recommended default. The exact mirror of the
    /// decode side's [`DecodedPgn::field`](crate::engine::DecodedPgn::field): index
    /// by the field's schema `order` (one array load), with a debug-only
    /// assert that the constant belongs to this builder's PGN — a `&str`
    /// compare, free in release builds, no scan and no hashing.
    ///
    /// The value scales in the builder's unit system: the constant points at
    /// the SI schema, but a field's `order` is identical across unit schemas,
    /// so the builder's own [`FieldInfo`] (in its units) does the staging.
    pub fn push(
        &mut self,
        field: FieldRef,
        value: impl Into<EncodeValue>,
    ) -> Result<&mut Self, EncodeError> {
        debug_assert_eq!(
            field.pgn.id, self.pgn.id,
            "FieldRef/PGN mismatch: a `{}` field ref was used on a `{}` builder",
            field.pgn.id, self.pgn.id,
        );
        let idx = (field.field.order as usize)
            .checked_sub(1)
            .filter(|&i| i < self.pgn.fields.len())
            .ok_or(EncodeError::NoSuchField {
                pgn_id: self.pgn.id,
                field: field.field.id.to_string(),
            })?;
        let staged = self.stage_value(&self.pgn.fields[idx], value.into())?;
        self.staged[idx] = Some(staged);
        Ok(self)
    }

    /// Set a field by schema **name** (`"Wind Speed"`) — an `O(n)` scan, for
    /// callers without a [`FieldRef`] constant (runtime-chosen or
    /// config-driven fields). The mirror of
    /// [`DecodedPgn::field_by_name`](crate::engine::DecodedPgn::field_by_name).
    /// Prefer [`push`](Self::push) with a generated constant wherever the
    /// field is known at compile time: it is O(1) and a typo fails the build
    /// instead of returning [`EncodeError::NoSuchField`] at runtime.
    pub fn push_by_name(
        &mut self,
        field: &str,
        value: impl Into<EncodeValue>,
    ) -> Result<&mut Self, EncodeError> {
        let idx = self.find_by_name(field)?;
        let staged = self.stage_value(&self.pgn.fields[idx], value.into())?;
        self.staged[idx] = Some(staged);
        Ok(self)
    }

    /// Set a field from a textual value, coercing per the field's type
    /// (numbers, `0x`-hex, lookup labels). For CLI `FIELD=VALUE` args, where
    /// `FIELD` may be the schema name (`"Wind Speed"`) or id (`"windSpeed"`).
    pub fn push_arg(&mut self, field: &str, value: &str) -> Result<&mut Self, EncodeError> {
        let idx = self.find_by_name_or_id(field)?;
        let f = &self.pgn.fields[idx];
        let ev = coerce_arg(f, value)?;
        let staged = self.stage_value(f, ev)?;
        self.staged[idx] = Some(staged);
        Ok(self)
    }

    /// Whether `f` is a BINARY field that ends a multi-frame message,
    /// outside any repeating set, such as a catch-all's Data: it is written
    /// only as long as the value given, as the decoder reads only the bytes
    /// that are there, so what decodes encodes back (canboat#1133). A
    /// single frame keeps its 8 bytes, unless it is a record canboat
    /// decoded from a shorter frame (canboat#1152).
    fn open_tail(&self, f: &FieldInfo) -> bool {
        (self.pgn.packet_type != PacketType::Single || self.decoded)
            && f.field_type == Some(FieldType::Binary)
            && f.bit_length.is_some()
            && self
                .pgn
                .fields
                .last()
                .is_some_and(|last| std::ptr::eq(last, f))
            && self.set_layout(1).is_none()
    }

    /// Whether a multi-frame message as canboat decoded it ends before
    /// field `idx`: `next_bit` is on the PGN's `minLength`, and every
    /// field from `idx` on is Reserved or Spare and not given. A single
    /// frame keeps its whole length: most devices fill it to 8 bytes.
    fn ends_at_min_length(&self, idx: usize, next_bit: usize) -> bool {
        self.decoded
            && self.pgn.packet_type != PacketType::Single
            && self
                .pgn
                .min_length
                .is_some_and(|m| next_bit == m as usize * 8)
            && self.set_layout(1).is_none()
            && self.pgn.fields[idx..]
                .iter()
                .zip(&self.staged[idx..])
                .all(|(f, staged)| {
                    staged.is_none()
                        && matches!(
                            f.field_type,
                            Some(FieldType::Reserved) | Some(FieldType::Spare)
                        )
                })
    }

    /// Whether set 2 is nested in set 1.
    fn nested(&self) -> bool {
        self.pgn.repeating_field_set2_parent == Some(1)
    }

    /// Resolve repeating set `set` (1 or 2) to `(start index, size,
    /// count-field index)`, all zero-based, or `None` if this PGN does
    /// not declare that set.
    fn set_layout(&self, set: usize) -> Option<(usize, usize, Option<usize>)> {
        let (start, size, count) = match set {
            1 => (
                self.pgn.repeating_field_set1_start_field,
                self.pgn.repeating_field_set1_size,
                self.pgn.repeating_field_set1_count_field,
            ),
            2 => (
                self.pgn.repeating_field_set2_start_field,
                self.pgn.repeating_field_set2_size,
                self.pgn.repeating_field_set2_count_field,
            ),
            _ => (None, None, None),
        };
        Some((
            start? as usize - 1,
            size? as usize,
            count.map(|c| c as usize - 1),
        ))
    }

    /// Append a new instance of repeating set `set` (1 or 2) and return
    /// its index for [`push_in_set`](Self::push_in_set). Fields left
    /// unset in an instance are filled with their "not available"
    /// defaults at build time, exactly like top-level fields. The set's
    /// count field (when the schema declares one) is set automatically
    /// from the number of instances unless staged explicitly.
    ///
    /// When set 2 is nested in set 1
    /// ([`PgnInfo::repeating_field_set2_parent`]), an instance of set 2
    /// belongs to the latest instance of set 1, and its count field in that
    /// record counts the instances of set 2 it holds.
    pub fn add_set_instance(&mut self, set: usize) -> Result<usize, EncodeError> {
        let (_, size, _) = self.set_layout(set).ok_or(EncodeError::NoRepeatingSet {
            pgn_id: self.pgn.id,
            set,
        })?;
        if set == 2 && self.nested() {
            let parent = self.sets[0]
                .len()
                .checked_sub(1)
                .ok_or(EncodeError::NoSuchInstance {
                    pgn_id: self.pgn.id,
                    set: 1,
                    instance: 0,
                })?;
            self.set2_parent.push(parent);
        }
        let instances = &mut self.sets[set - 1];
        instances.push(vec![None; size]);
        Ok(instances.len() - 1)
    }

    /// Set a field of repeating-set instance `instance` by schema name
    /// (`"Parameter"`) or id (`"parameter"`). The instance must have
    /// been created with [`add_set_instance`](Self::add_set_instance).
    pub fn push_in_set(
        &mut self,
        set: usize,
        instance: usize,
        field: &str,
        value: impl Into<EncodeValue>,
    ) -> Result<&mut Self, EncodeError> {
        let (start, size, _) = self.set_layout(set).ok_or(EncodeError::NoRepeatingSet {
            pgn_id: self.pgn.id,
            set,
        })?;
        let rel = self.pgn.fields[start..start + size]
            .iter()
            .position(|f| f.name == field || f.id == field)
            .ok_or_else(|| EncodeError::NoSuchField {
                pgn_id: self.pgn.id,
                field: field.to_string(),
            })?;
        let f = &self.pgn.fields[start + rel];
        // A VARIABLE value can't be staged yet — its metadata lives in
        // the referenced PGN's field, selected by the record's PGN
        // field and this instance's FIELD_INDEX. Defer to build().
        let staged = if f.field_type == Some(FieldType::Variable) {
            Staged::Deferred(value.into())
        } else {
            self.stage_value(f, value.into())?
        };
        let inst = self.sets[set - 1]
            .get_mut(instance)
            .ok_or(EncodeError::NoSuchInstance {
                pgn_id: self.pgn.id,
                set,
                instance,
            })?;
        inst[rel] = Some(staged);
        Ok(self)
    }

    /// Build the wire frame: pack every field (staged value or default)
    /// LSB-first at its schema offset, verify the length, and return the
    /// [`RawFrame`]. Repeating sets are emitted at their schema position,
    /// one group per staged instance (zero instances → the payload ends
    /// there, mirroring decode); a declared count field left unset is
    /// filled with the instance count.
    pub fn build(&self) -> Result<RawFrame, EncodeError> {
        let indirect = |s: &Option<Staged>| matches!(s, Some(Staged::Indirect(_)));
        if self.staged.iter().any(indirect) || self.sets.iter().flatten().flatten().any(indirect) {
            return self.with_indirect_resolved()?.build();
        }
        let mut buf: Vec<u8> = Vec::new();
        let mut next_bit = 0usize;
        let set1 = self.set_layout(1);
        let set2 = self.set_layout(2);
        let mut idx = 0usize;
        while idx < self.pgn.fields.len() {
            if let Some((start, size, _)) = set1
                && idx == start
                && self.nested()
            {
                self.emit_nested(&mut buf, &mut next_bit)?;
                idx += size;
                continue;
            }
            // A repeating set starts at this field? Emit its staged
            // instances and skip past the group's schema fields.
            let mut in_set = false;
            for (set, (layout, instances)) in [(&set1, &self.sets[0]), (&set2, &self.sets[1])]
                .into_iter()
                .enumerate()
            {
                if let Some((start, size, _)) = *layout
                    && idx == start
                {
                    // The last instance with a group-function value, when no
                    // later set follows it (126208 Write Fields' new values
                    // follow its selection): only there may a target's
                    // trailing BINARY end the message.
                    let later = set == 0 && !self.sets[1].is_empty();
                    let last_value = instances
                        .iter()
                        .rposition(|inst| {
                            inst.iter().any(|s| matches!(s, Some(Staged::Deferred(_))))
                        })
                        .filter(|_| !later);
                    let fields = &self.pgn.fields[start..start + size];
                    // A key/value record that ends the message may stop
                    // short, as one cut off at the end of the frame
                    // decodes: written only up to its last field given,
                    // when more than its value is missing (canboat#1114).
                    let ends_message =
                        !later && idx_after_set_is_end(self.pgn.fields, start + size);
                    let keyed = fields
                        .iter()
                        .any(|f| f.field_type == Some(FieldType::DynamicFieldValue));
                    for (n, inst) in instances.iter().enumerate() {
                        let given =
                            if self.decoded && ends_message && keyed && n + 1 == instances.len() {
                                let given =
                                    inst.iter().rposition(Option::is_some).map_or(0, |j| j + 1);
                                let missing_more_than_value = fields[given..]
                                    .iter()
                                    .any(|f| f.field_type != Some(FieldType::DynamicFieldValue));
                                if missing_more_than_value { given } else { size }
                            } else {
                                size
                            };
                        for (j, f) in fields[..given].iter().enumerate() {
                            match &inst[j] {
                                Some(Staged::Deferred(v)) => self.emit_variable(
                                    &mut buf,
                                    &mut next_bit,
                                    f,
                                    inst,
                                    start,
                                    size,
                                    v,
                                    last_value == Some(n),
                                )?,
                                Some(Staged::Dynamic(v)) => self.emit_dynamic(
                                    &mut buf,
                                    &mut next_bit,
                                    &self.pgn.fields[start..start + size],
                                    inst,
                                    j,
                                    Some(v),
                                    false,
                                )?,
                                None if self.decoded
                                    && f.field_type == Some(FieldType::DynamicFieldValue) =>
                                {
                                    self.emit_dynamic(
                                        &mut buf,
                                        &mut next_bit,
                                        &self.pgn.fields[start..start + size],
                                        inst,
                                        j,
                                        None,
                                        ends_message && n + 1 == instances.len(),
                                    )?
                                }
                                None => {
                                    let fields = &self.pgn.fields[start..start + size];
                                    let derived = continuing_staged(fields, inst, j);
                                    emit_field(
                                        &mut buf,
                                        &mut next_bit,
                                        self.pgn.pgn,
                                        f,
                                        derived.as_ref(),
                                    )?
                                }
                                other => emit_field(
                                    &mut buf,
                                    &mut next_bit,
                                    self.pgn.pgn,
                                    f,
                                    other.as_ref(),
                                )?,
                            }
                        }
                    }
                    idx += size;
                    in_set = true;
                    break;
                }
            }
            if in_set {
                continue;
            }
            let f = &self.pgn.fields[idx];
            if let Some(Staged::Dynamic(v)) = &self.staged[idx] {
                self.emit_dynamic(
                    &mut buf,
                    &mut next_bit,
                    self.pgn.fields,
                    &self.staged,
                    idx,
                    Some(v),
                    false,
                )?;
                idx += 1;
                continue;
            }
            if self.decoded
                && self.staged[idx].is_none()
                && f.field_type == Some(FieldType::DynamicFieldValue)
            {
                self.emit_dynamic(
                    &mut buf,
                    &mut next_bit,
                    self.pgn.fields,
                    &self.staged,
                    idx,
                    None,
                    idx + 1 == self.pgn.fields.len(),
                )?;
                idx += 1;
                continue;
            }
            // An open tail left unset is no bytes at all.
            if self.staged[idx].is_none() && self.open_tail(f) {
                idx += 1;
                continue;
            }
            // A message as canboat decoded it, already at the PGN's
            // `minLength`, ends there when nothing after it is given but
            // Reserved or Spare bits: the decoder leaves those out both
            // when the message stops short of them and when they hold
            // their default, and the shorter form is the one minLength
            // says devices send.
            if self.ends_at_min_length(idx, next_bit) {
                break;
            }
            // The Manufacturer / Industry header of a 126208 Read or Write
            // Fields is in the message exactly when the commanded PGN is
            // proprietary, as decode reads it: required then (bar its
            // Reserved bits), and refused otherwise, as it would shift
            // every later field.
            if f.condition.is_some() {
                let target_pgn = self.staged_target_pgn();
                let staged = self.staged[idx].is_some();
                if !field_present(f.condition, target_pgn) {
                    if staged {
                        return Err(EncodeError::ProprietaryHeader {
                            field: f.name,
                            target_pgn,
                            proprietary: false,
                        });
                    }
                    idx += 1;
                    continue;
                }
                if !staged && f.field_type != Some(FieldType::Reserved) {
                    return Err(EncodeError::ProprietaryHeader {
                        field: f.name,
                        target_pgn,
                        proprietary: true,
                    });
                }
            }
            // A declared count field left unset takes the number of
            // staged instances for its set (0 when none were added — a
            // zero-iteration message, not "unavailable"). Not in a record
            // as canboat decoded it: the decoder leaves a count out only
            // when it was not a number, so it is written as unavailable.
            let auto_count = [(&set1, &self.sets[0]), (&set2, &self.sets[1])]
                .into_iter()
                .find_map(|(layout, instances)| match *layout {
                    Some((_, _, Some(count_idx)))
                        if count_idx == idx && self.staged[idx].is_none() && !self.decoded =>
                    {
                        Some(Staged::Scalar(instances.len() as u64))
                    }
                    _ => None,
                });
            let derived = match self.staged[idx] {
                None => continuing_staged(self.pgn.fields, &self.staged, idx),
                Some(_) => None,
            };
            emit_field(
                &mut buf,
                &mut next_bit,
                self.pgn.pgn,
                f,
                auto_count
                    .as_ref()
                    .or(self.staged[idx].as_ref())
                    .or(derived.as_ref()),
            )?;
            idx += 1;
        }
        // Flush a trailing partial byte (LSB-first packing already grew
        // the buffer as it went, so this is only defensive).
        if !next_bit.is_multiple_of(8) {
            // pad the final byte with 1s (canboat reserved/pad convention)
            let pad = 8 - (next_bit % 8);
            write_bits(&mut buf, &mut next_bit, pad, u64::MAX);
        }
        // An open tail may end the message early, never late, as may one
        // that stopped at its minLength.
        let open = self.pgn.fields.last().is_some_and(|f| self.open_tail(f))
            || (self.decoded
                && self.pgn.packet_type != PacketType::Single
                && self.pgn.min_length.is_some_and(|m| buf.len() == m as usize));
        if let Some(expected) = self.pgn.length
            && (buf.len() > expected as usize || (!open && buf.len() != expected as usize))
        {
            return Err(EncodeError::LengthMismatch {
                pgn: self.pgn.pgn,
                expected,
                got: buf.len(),
            });
        }
        Ok(RawFrame {
            timestamp: self.timestamp.clone(),
            prio: self.prio,
            pgn: self.pgn.pgn,
            src: self.src,
            dst: self.dst,
            data: buf.into_iter().collect(),
        })
    }

    /// Emit the instances of set 1 when set 2 is nested in it: each with
    /// the instances of set 2 it holds, at set 2's place among its fields,
    /// and its count of them filled in when not staged.
    fn emit_nested(&self, buf: &mut Vec<u8>, next_bit: &mut usize) -> Result<(), EncodeError> {
        let (Some((start1, size1, _)), Some((start2, size2, count2))) =
            (self.set_layout(1), self.set_layout(2))
        else {
            return Ok(());
        };
        let fields1 = &self.pgn.fields[start1..start1 + size1];
        let fields2 = &self.pgn.fields[start2..start2 + size2];
        for (n, inst) in self.sets[0].iter().enumerate() {
            let inner: Vec<&Vec<Option<Staged>>> = self.sets[1]
                .iter()
                .zip(&self.set2_parent)
                .filter(|(_, p)| **p == n)
                .map(|(i, _)| i)
                .collect();
            let mut j = 0;
            while j < size1 {
                if start1 + j == start2 {
                    for record in &inner {
                        self.emit_record(buf, next_bit, fields2, record)?;
                    }
                    j += size2;
                    continue;
                }
                if count2 == Some(start1 + j) && inst[j].is_none() && !self.decoded {
                    let count = Staged::Scalar(inner.len() as u64);
                    emit_field(buf, next_bit, self.pgn.pgn, &fields1[j], Some(&count))?;
                } else {
                    self.emit_field_of(buf, next_bit, fields1, inst, j)?;
                }
                j += 1;
            }
        }
        Ok(())
    }

    /// Emit every field of one record of a repeating set.
    fn emit_record(
        &self,
        buf: &mut Vec<u8>,
        next_bit: &mut usize,
        fields: &'static [FieldInfo],
        record: &[Option<Staged>],
    ) -> Result<(), EncodeError> {
        for j in 0..fields.len() {
            self.emit_field_of(buf, next_bit, fields, record, j)?;
        }
        Ok(())
    }

    /// Emit field `j` of a record, `fields` and `record` being its
    /// schema fields and staged values.
    fn emit_field_of(
        &self,
        buf: &mut Vec<u8>,
        next_bit: &mut usize,
        fields: &'static [FieldInfo],
        record: &[Option<Staged>],
        j: usize,
    ) -> Result<(), EncodeError> {
        let f = &fields[j];
        match &record[j] {
            Some(Staged::Dynamic(v)) => {
                self.emit_dynamic(buf, next_bit, fields, record, j, Some(v), false)
            }
            None if self.decoded && f.field_type == Some(FieldType::DynamicFieldValue) => {
                self.emit_dynamic(buf, next_bit, fields, record, j, None, false)
            }
            None => {
                let derived = continuing_staged(fields, record, j);
                emit_field(buf, next_bit, self.pgn.pgn, f, derived.as_ref())
            }
            other => emit_field(buf, next_bit, self.pgn.pgn, f, other.as_ref()),
        }
    }

    /// A copy with every `INDIRECT_LOOKUP` name replaced by its code,
    /// looked up under the value of its key field: in the same record
    /// when the key is in the field's repeating set, else at the top.
    fn with_indirect_resolved(&self) -> Result<Self, EncodeError> {
        let mut out = Self {
            db: self.db,
            pgn: self.pgn,
            prio: self.prio,
            src: self.src,
            dst: self.dst,
            timestamp: self.timestamp.clone(),
            staged: self.staged.clone(),
            sets: self.sets.clone(),
            set2_parent: self.set2_parent.clone(),
            decoded: self.decoded,
        };
        for idx in 0..self.pgn.fields.len() {
            if let Some(Staged::Indirect(label)) = &self.staged[idx] {
                let code = self.indirect_code(idx, 0, &self.staged, label)?;
                out.staged[idx] = Some(Staged::Scalar(code));
            }
        }
        for set in 1..=2 {
            let Some((start, _, _)) = self.set_layout(set) else {
                continue;
            };
            for (n, inst) in self.sets[set - 1].iter().enumerate() {
                for (j, s) in inst.iter().enumerate() {
                    if let Some(Staged::Indirect(label)) = s {
                        let code = self.indirect_code(start + j, start, inst, label)?;
                        out.sets[set - 1][n][j] = Some(Staged::Scalar(code));
                    }
                }
            }
        }
        Ok(out)
    }

    /// The code that INDIRECT_LOOKUP field `idx` names `label` under its
    /// key's value. `record` holds the staged values from field `start`
    /// on: a set's record, or every field (`start` 0).
    fn indirect_code(
        &self,
        idx: usize,
        start: usize,
        record: &[Option<Staged>],
        label: &str,
    ) -> Result<u64, EncodeError> {
        let f = &self.pgn.fields[idx];
        let key = f
            .lookup_indirect_enumeration_field_order
            .and_then(|order| (order as usize).checked_sub(1));
        let key_value = key.and_then(|k| match k.checked_sub(start).and_then(|j| record.get(j)) {
            Some(s) => s.as_ref(),
            None => self.staged.get(k).and_then(Option::as_ref),
        });
        let Some(Staged::Scalar(value1)) = key_value else {
            return Err(EncodeError::TypeMismatch {
                field: f.name,
                expected: "its key field's value, to look up a name under",
            });
        };
        f.lookup_indirect_enumeration
            .and_then(|table| self.db.indirect_lookup_code(table, *value1, label))
            .ok_or_else(|| EncodeError::UnknownLookupLabel {
                field: f.name,
                label: label.to_string(),
            })
    }

    /// The resolved PGN this builder targets (for CLI help / listing).
    pub fn pgn_info(&self) -> &'static PgnInfo {
        self.pgn
    }

    /// Field index by schema name only (for [`push_by_name`](Self::push_by_name)).
    fn find_by_name(&self, name: &str) -> Result<usize, EncodeError> {
        self.pgn
            .fields
            .iter()
            .position(|f| f.name == name)
            .ok_or_else(|| EncodeError::NoSuchField {
                pgn_id: self.pgn.id,
                field: name.to_string(),
            })
    }

    /// Field index by schema name or id (for CLI [`push_arg`](Self::push_arg)).
    fn find_by_name_or_id(&self, key: &str) -> Result<usize, EncodeError> {
        self.pgn
            .fields
            .iter()
            .position(|f| f.name == key || f.id == key)
            .ok_or_else(|| EncodeError::NoSuchField {
                pgn_id: self.pgn.id,
                field: key.to_string(),
            })
    }

    /// Every staged group-function parameter pair across both repeating
    /// sets: the instance's FIELD_INDEX scalar and its deferred VARIABLE
    /// value. Feeds [`match_target_variant`](Self::match_target_variant).
    fn staged_parameter_pairs(&self) -> Vec<(u32, &EncodeValue)> {
        let mut pairs = Vec::new();
        for set in 1..=2 {
            let Some((start, size, _)) = self.set_layout(set) else {
                continue;
            };
            for inst in &self.sets[set - 1] {
                let mut index = None;
                let mut value = None;
                for (j, tf) in self.pgn.fields[start..start + size].iter().enumerate() {
                    match &inst[j] {
                        Some(Staged::Scalar(n)) if tf.field_type == Some(FieldType::FieldIndex) => {
                            index = Some(*n as u32)
                        }
                        Some(Staged::Deferred(v)) => value = Some(v),
                        _ => {}
                    }
                }
                if let (Some(i), Some(v)) = (index, value) {
                    pairs.push((i, v));
                }
            }
        }
        pairs
    }

    /// The PGN the message's PGN field names (a group function's
    /// commanded PGN), when it is staged.
    fn staged_target_pgn(&self) -> Option<u32> {
        self.pgn
            .fields
            .iter()
            .position(|tf| tf.field_type == Some(FieldType::Pgn))
            .and_then(|i| match self.staged[i] {
                Some(Staged::Scalar(p)) => Some(p as u32),
                _ => None,
            })
    }

    /// The definition of a group function's commanded PGN that its
    /// parameters address, as [`build`](Self::build) resolves them: the
    /// variant the staged parameters select, else the catch-all, else the
    /// first definition. `None` when no PGN is staged or it is unknown.
    pub(crate) fn commanded_definition(&self, target_pgn: u32) -> Option<&'static PgnInfo> {
        self.match_target_variant(target_pgn)
            .or_else(|| self.db.fallback_pgn(target_pgn))
            .or_else(|| self.db.first_pgn(target_pgn))
    }

    /// [`commanded_definition`](Self::commanded_definition) for the PGN
    /// the message's PGN field names.
    pub(crate) fn staged_commanded_definition(&self) -> Option<&'static PgnInfo> {
        self.commanded_definition(self.staged_target_pgn()?)
    }

    /// The catch-all definition of the PGN the message's PGN field names,
    /// if it has one.
    pub(crate) fn staged_commanded_fallback(&self) -> Option<&'static PgnInfo> {
        self.db.fallback_pgn(self.staged_target_pgn()?)
    }

    /// Pick the definition of `target_pgn` that the staged parameter
    /// pairs describe — the encode-side mirror of decode's
    /// `match_pgn_by_parameters` (itself a port of the C analyzer's
    /// `getMatchingPgnByParameters`). Like the C, it starts past a
    /// catch-all listed first, so a 126720 request naming Airmar and
    /// proprietary ID 35 uses Airmar's Simulate Mode layout. A candidate
    /// qualifies when every pair that lands on one of its `Match` fields
    /// stages to exactly the match value; the first qualifying variant
    /// wins, and a PGN whose first specific definition has no match
    /// fields is answered by it outright. Returns `None` when nothing
    /// can be narrowed — the caller falls back to the leading
    /// definition, which for 126720 is its catch-all.
    fn match_target_variant(&self, target_pgn: u32) -> Option<&'static PgnInfo> {
        let first = self.db.specific_variants(target_pgn).next()?;
        if !first.fields.iter().any(|fi| fi.match_value.is_some()) {
            return Some(first);
        }
        let pairs = self.staged_parameter_pairs();
        // A proprietary target can only be narrowed by Manufacturer
        // (field 1), normally followed by Industry Code (field 3); like the
        // C, bail out rather than guess when the manufacturer doesn't lead
        // the list. Without field 3 the industry rides in parameter 1's top
        // bits (see `industry_in_manufacturer`), so the manufacturer picks.
        if crate::engine::decode::is_pgn_proprietary(target_pgn)
            && pairs.first().is_none_or(|p| p.0 != 1)
        {
            return None;
        }
        'variant: for cand in self.db.specific_variants(target_pgn) {
            for &(idx, value) in &pairs {
                if idx == 0 {
                    continue 'variant;
                }
                let Some(field) = crate::engine::decode::parameter_field(cand, idx) else {
                    continue 'variant;
                };
                let Some(want) = field.match_value else {
                    continue;
                };
                // A label for a lookup-typed match field, or a match
                // field's description, arrives as Text; retype it the same
                // way emit_variable does.
                let staged_value = match value {
                    EncodeValue::Text(s)
                        if field.lookup_enumeration.is_some()
                            || field.description == Some(s.as_str()) =>
                    {
                        EncodeValue::Lookup(s.clone())
                    }
                    other => other.clone(),
                };
                match self.stage_value(field, staged_value) {
                    Ok(Staged::Scalar(raw)) if raw as i64 == want => {}
                    _ => continue 'variant,
                }
            }
            return Some(cand);
        }
        None
    }

    /// The Industry Code to write in parameter `param_idx`'s top bits: only
    /// for parameter 1, the Manufacturer of a proprietary target, when the
    /// command gives no Industry Code parameter. It is the target
    /// definition's, as the decoder takes it from there.
    fn industry_in_manufacturer(
        &self,
        target_pgn: u32,
        target_info: &'static PgnInfo,
        param_idx: u32,
    ) -> Option<u64> {
        if param_idx != 1
            || !crate::engine::decode::is_pgn_proprietary(target_pgn)
            || self.staged_parameter_pairs().iter().any(|p| p.0 == 3)
        {
            return None;
        }
        crate::engine::decode::parameter_field(target_info, 3)
            .and_then(|f| f.match_value)
            .map(|v| v as u64 & 0b111)
    }

    /// Write a dynamic value given as a value: `fields[at]`, in the scope
    /// `fields` / `staged` (the message's fields, or a repeating set's).
    /// Its type is what the nearest earlier DYNAMIC_FIELD_KEY resolves
    /// to, its width the nearest earlier length field's (less the header
    /// it counts) or else the type's own, as the decoder reads it.
    #[allow(clippy::too_many_arguments)]
    fn emit_dynamic(
        &self,
        buf: &mut Vec<u8>,
        next_bit: &mut usize,
        fields: &[FieldInfo],
        staged: &[Option<Staged>],
        at: usize,
        v: Option<&EncodeValue>,
        ends_message: bool,
    ) -> Result<(), EncodeError> {
        let f = &fields[at];
        let scalar = |i: usize| match staged[i] {
            Some(Staged::Scalar(n)) => Some(n),
            _ => None,
        };
        let entry = (0..at)
            .rev()
            .find(|&i| fields[i].field_type == Some(FieldType::DynamicFieldKey))
            .and_then(|i| {
                let table = fields[i].lookup_field_type_enumeration?;
                self.db.field_type_lookup(table, scalar(i)?)
            });
        let length = (0..at)
            .rev()
            .find(|&i| {
                fields[i].field_type == Some(FieldType::DynamicFieldLength)
                    || fields[i].is_dynamic_length_marker
            })
            .and_then(|i| {
                let n = scalar(i)? as i64 - i64::from(fields[i].dynamic_field_length_overhead);
                u32::try_from(n * 8).ok()
            });
        // Left out by the decoder either as "unknown" (all ones), which
        // only a number or a time can be, or as cut off by the end of the
        // frame: where the message ends, that is the other kinds.
        let sentinel = entry.is_some_and(|e| {
            e.field_type.is_some_and(|ft| {
                ft.starts_with("NUMBER")
                    || ft.starts_with("FIX")
                    || ft.starts_with("UFIX")
                    || matches!(ft, "TIME" | "DURATION")
            })
        });
        let is_text = entry.is_some_and(|e| e.field_type == Some("STRING_FIX"));
        if v.is_none() && ends_message && !sentinel && !is_text {
            return Ok(());
        }
        // Text, padded with NULs as a NAC-3 autopilot sends it. The decoder
        // leaves an empty one out.
        let text = match v {
            Some(EncodeValue::Text(s)) => Some(s.as_str()),
            None => Some(""),
            _ => None,
        };
        if let Some(s) = text.filter(|_| is_text) {
            let len = length
                .or_else(|| entry.and_then(|e| e.bit_length()))
                .ok_or(EncodeError::NotFixedLength(f.name))? as usize
                / 8;
            let text = fit_utf8(s, len).as_bytes();
            let pad = std::iter::repeat_n(&0u8, len - text.len());
            for &b in text.iter().chain(pad) {
                write_bits(buf, next_bit, 8, u64::from(b));
            }
            return Ok(());
        }
        // Digits are a number when the key types the value as one (a NAME
        // or other 64-bit number, which canboat writes as its digits), and
        // otherwise hex bytes, as canboat writes binary data ("10").
        if let Some(EncodeValue::Text(s)) = v
            && s.bytes().all(|b| b.is_ascii_digit())
            && !entry.is_some_and(|e| {
                e.field_type.is_some_and(|ft| {
                    ft.starts_with("NUMBER")
                        || ft.starts_with("FIX")
                        || ft.starts_with("UFIX")
                        || matches!(ft, "ISO_NAME" | "LOOKUP" | "TIME" | "DURATION")
                })
            })
        {
            let bytes = hex_bytes(s).ok_or(EncodeError::TypeMismatch {
                field: f.name,
                expected: "hex bytes for a key/value value the key does not make a number",
            })?;
            for b in bytes {
                write_bits(buf, next_bit, 8, u64::from(b));
            }
            return Ok(());
        }
        let bits = length
            .or_else(|| entry.and_then(|e| e.bit_length()))
            .ok_or(EncodeError::NotFixedLength(f.name))?;
        // Unset is "unknown", which the decoder leaves out: all ones, or
        // for a signed value the largest positive one.
        let raw = match v {
            Some(v) => self.dynamic_raw(f, entry, bits, v)?,
            // A record with no value bytes: nothing to write.
            None if bits == 0 => return Ok(()),
            None if bits <= 64 && entry.is_some_and(dynamic_signed) => {
                (u64::MAX >> (64 - bits)) >> 1
            }
            None if bits <= 64 => u64::MAX >> (64 - bits),
            None => {
                for _ in 0..bits / 8 {
                    write_bits(buf, next_bit, 8, 0xff);
                }
                return Ok(());
            }
        };
        write_bits(buf, next_bit, bits as usize, raw);
        Ok(())
    }

    /// The wire bits of dynamic value `v` for the key's type `entry`,
    /// `bits` wide: the inverse of the decoder's
    /// `decode_dynamic_field_value`.
    fn dynamic_raw(
        &self,
        f: &FieldInfo,
        entry: Option<&crate::engine::types::LookupFieldTypeValue>,
        bits: u32,
        v: &EncodeValue,
    ) -> Result<u64, EncodeError> {
        let mismatch = EncodeError::TypeMismatch {
            field: f.name,
            expected: "value bytes for a dynamic (key/value) field",
        };
        if bits == 0 || bits > 64 {
            return Err(mismatch);
        }
        let mask = u64::MAX >> (64 - bits);
        let is_time =
            entry.is_some_and(|e| matches!(e.field_type, Some("TIME") | Some("DURATION")));
        // A whole number is the wire value, as -nv writes a lookup's code;
        // but for a time it is seconds, as -nv writes a time.
        if let EncodeValue::Raw(r) = v
            && !is_time
        {
            return Ok(r & mask);
        }
        let Some(e) = entry else {
            return Err(mismatch);
        };
        let signed = dynamic_signed(e);
        // The top values of the width are not values but "unknown", "out of
        // range" and "reserved", as for a number of that width anywhere
        // (C's reservedCountForSize): a value is refused there, as a
        // field's own range refuses it. Raw wire bits above still reach
        // them.
        // A NAME reserves its top two only, as the decoder reads it (C's
        // fieldPrintName).
        let reserved: u64 = match bits {
            _ if e.field_type == Some("ISO_NAME") => 2,
            8.. => 3,
            4.. => 2,
            2.. => 1,
            _ => 0,
        };
        // An unscaled whole number stays exact: f64 would round a 64-bit one.
        if let EncodeValue::Int(i) = v
            && e.resolution.unwrap_or(1.0) == 1.0
            && e.unit_offset == 0.0
        {
            let i = i128::from(*i);
            let (min, max_excl) = if signed {
                (-(1i128 << (bits - 1)), 1i128 << (bits - 1))
            } else {
                (0, 1i128 << bits)
            };
            let max_excl = max_excl - i128::from(reserved);
            if !(min..max_excl).contains(&i) {
                return Err(EncodeError::ValueOutOfRange {
                    field: f.name,
                    value: i as f64,
                    range: None,
                });
            }
            return Ok((i as u64) & mask);
        }
        let value = match v {
            EncodeValue::Raw(r) => *r as i64 as f64,
            EncodeValue::Int(i) => *i as f64,
            EncodeValue::Number(x) => *x,
            // A NAME or other 64-bit number given as its digits, as canboat
            // writes it: kept exact when unscaled (canboat#1157), else the
            // value in the key's unit, as a bare number is.
            EncodeValue::Text(s) if !is_time && let Ok(n) = s.parse::<u64>() => {
                if e.resolution.unwrap_or(1.0) == 1.0 && e.unit_offset == 0.0 {
                    // The largest value the key's width holds, short of its
                    // sentinels, as for an Int.
                    let max = (if signed { mask >> 1 } else { mask }) - reserved;
                    if n > max {
                        return Err(EncodeError::ValueOutOfRange {
                            field: f.name,
                            value: n as f64,
                            range: None,
                        });
                    }
                    return Ok(n);
                }
                n as f64
            }
            EncodeValue::Text(s) | EncodeValue::Lookup(s) => {
                if let Some(lv) = e
                    .lookup_enumeration
                    .and_then(|n| self.db.lookup(n))
                    .and_then(|t| t.values.iter().find(|lv| lv.name == s.as_str()))
                {
                    return Ok(lv.value & mask);
                }
                match crate::engine::output::parse_time(s).filter(|_| is_time) {
                    Some(seconds) => seconds,
                    None => return Err(mismatch),
                }
            }
            _ => return Err(mismatch),
        };
        let res = e.resolution.unwrap_or(1.0);
        let raw = ((value - e.unit_offset) / res).round();
        // Exclusive upper bounds: 2^63 - 1 and 2^64 - 1 do not exist as f64.
        let (min, max_excl) = if signed {
            (-(2f64.powi(bits as i32 - 1)), 2f64.powi(bits as i32 - 1))
        } else {
            (0.0, 2f64.powi(bits as i32))
        };
        let max_excl = max_excl - reserved as f64;
        if !(min..max_excl).contains(&raw) {
            return Err(EncodeError::ValueOutOfRange {
                field: f.name,
                value,
                range: None,
            });
        }
        let wire = if signed {
            raw as i64 as u64
        } else {
            raw as u64
        };
        Ok(wire & mask)
    }

    /// Emit a deferred group-function `VARIABLE` value: resolve the
    /// referenced PGN (the record's staged PGN field) and the target
    /// field (this instance's staged FIELD_INDEX), stage the value with
    /// the target field's metadata — width, resolution, lookup table —
    /// and pack it rounded up to whole bytes, mirroring the decoder's
    /// `fieldPrintVariable` byte alignment.
    #[allow(clippy::too_many_arguments)]
    fn emit_variable(
        &self,
        buf: &mut Vec<u8>,
        next_bit: &mut usize,
        f: &FieldInfo,
        inst: &[Option<Staged>],
        start: usize,
        size: usize,
        v: &EncodeValue,
        last: bool,
    ) -> Result<(), EncodeError> {
        let unresolved = |reason| EncodeError::VariableUnresolved {
            field: f.name,
            reason,
        };
        let target_pgn = self
            .staged_target_pgn()
            .ok_or(unresolved("no staged PGN field names the referenced PGN"))?;
        // Resolve the target the way decode does: first let the staged
        // parameter pairs pick the variant (a command that sets
        // Manufacturer=Furuno must use the Furuno variant's widths, not
        // whichever definition happens to be listed first), then fall
        // back to the range catch-all, then to the leading definition.
        // Not the leading definition first: for a proprietary target that
        // is somebody's variant, so a record the decoder read with the
        // catch-all would not encode back (canboat#1131).
        let target_info = self
            .commanded_definition(target_pgn)
            .ok_or(unresolved("referenced PGN is not in the schema"))?;
        let param_idx = self.pgn.fields[start..start + size]
            .iter()
            .enumerate()
            .find(|(_, tf)| tf.field_type == Some(FieldType::FieldIndex))
            .and_then(|(j, _)| match inst[j] {
                Some(Staged::Scalar(n)) => Some(n as u32),
                _ => None,
            })
            .ok_or(unresolved("no staged FIELD_INDEX selects the target field"))?;
        let target_field = crate::engine::decode::parameter_field(target_info, param_idx).ok_or(
            unresolved("FIELD_INDEX is beyond the referenced PGN's fields"),
        )?;
        // A label for a lookup-typed target, or a matched target's
        // description, arrives as Text (the caller cannot know the target's
        // type up front); retype it.
        let is_time = matches!(
            target_field.field_type,
            Some(FieldType::Time) | Some(FieldType::Duration)
        );
        let value = match v {
            EncodeValue::Text(s)
                if target_field.lookup_enumeration.is_some()
                    || (target_field.match_value.is_some()
                        && target_field.description == Some(s.as_str())) =>
            {
                EncodeValue::Lookup(s.clone())
            }
            // A TIME / DURATION target is seconds, as canboat writes it
            // (a whole number too, like any number), and a clock string
            // ("09:10:20.2240") reads as its seconds.
            EncodeValue::Text(s) if is_time => match crate::engine::output::parse_time(s) {
                Some(seconds) => EncodeValue::Number(seconds),
                None => v.clone(),
            },
            // Bytes are hex, as the decoder writes them ("00 05 64").
            EncodeValue::Text(s)
                if matches!(
                    target_field.field_type,
                    Some(FieldType::Binary) | Some(FieldType::Reserved) | Some(FieldType::Spare)
                ) =>
            {
                hex_bytes(s).map_or_else(|| v.clone(), EncodeValue::Bytes)
            }
            other => other.clone(),
        };
        // A BINARY that ends the target's definition, such as a catch-all's
        // Data, is written as long as given in the last parameter, which
        // ends the message (canboat#1131, #1133). Before another, it is
        // padded to its width, as a resolved target's decodes; a catch-all's
        // the decoder reads to the end of the message, so it has to be last.
        let ends_target = target_field.field_type == Some(FieldType::Binary)
            && target_info
                .fields
                .last()
                .is_some_and(|f| std::ptr::eq(f, target_field));
        let staged = if ends_target && last {
            stage_binary(target_field, value, true)?
        } else if ends_target
            && self
                .db
                .fallback_pgn(target_pgn)
                .is_some_and(|catch_all| std::ptr::eq(catch_all, target_info))
        {
            return Err(unresolved(
                "the catch-all's Data takes the rest of the message, so it must be the last parameter",
            ));
        } else {
            self.stage_value(target_field, value)?
        };
        match staged {
            Staged::Scalar(raw) => {
                let bl = target_field
                    .bit_length
                    .ok_or(EncodeError::NotFixedLength(target_field.name))?
                    as usize;
                write_bits(buf, next_bit, bl, raw);
                // A proprietary target's Manufacturer with no Industry Code
                // parameter after it: its two bytes are the whole header
                // word, the reserved bits and the Industry Code on top, as
                // the decoder reads it (match_pgn_by_parameters).
                if let Some(industry) =
                    self.industry_in_manufacturer(target_pgn, target_info, param_idx)
                    && bl == 11
                {
                    write_bits(buf, next_bit, 2, 0b11);
                    write_bits(buf, next_bit, 3, industry);
                }
                // The decoder consumes VARIABLE values rounded up to
                // whole bytes. Pad with 0s: that is what canboatjs
                // transmits and what fielded devices have accepted for
                // years - a strict receiver may treat the pad bits as
                // reserved-zero when parsing a command parameter.
                if !next_bit.is_multiple_of(8) {
                    let pad = 8 - (*next_bit % 8);
                    write_bits(buf, next_bit, pad, 0);
                }
            }
            Staged::Bytes(bytes) => {
                for b in bytes {
                    write_bits(buf, next_bit, 8, u64::from(b));
                }
            }
            Staged::BitString(bytes) => {
                let bl = target_field
                    .bit_length
                    .ok_or(EncodeError::NotFixedLength(target_field.name))?
                    as usize;
                write_bit_string(buf, next_bit, bl, target_field.name, &bytes)?;
                if !next_bit.is_multiple_of(8) {
                    let pad = 8 - (*next_bit % 8);
                    write_bits(buf, next_bit, pad, 0);
                }
            }
            // A key/value record's value takes its type from its key, which
            // a group function does not set.
            Staged::Deferred(_) | Staged::Dynamic(_) => {
                return Err(unresolved(
                    "the target is a key/value value, typed by a key a group function does not set",
                ));
            }
            // Its key is another field of the target PGN, which a group
            // function need not set.
            Staged::Indirect(_) => {
                return Err(unresolved(
                    "the target is an indirect lookup given by name; give its code",
                ));
            }
        }
        Ok(())
    }

    /// Stage a value for field `f`: strings and binary become byte
    /// payloads (self-describing or fixed-width), everything else a
    /// scalar bit pattern.
    fn stage_value(&self, f: &FieldInfo, v: EncodeValue) -> Result<Staged, EncodeError> {
        match f.field_type {
            Some(FieldType::StringFix) => stage_string_fix(f, v, string_fix_pad(self.pgn.pgn)),
            Some(FieldType::StringLz) => stage_string_lz(f, v),
            Some(FieldType::StringLau) => stage_string_lau(f, v),
            Some(FieldType::Binary) => stage_binary(f, v, self.open_tail(f)),
            // Reserved or spare bits given as bytes, as the decoder prints
            // them, are written back as they were.
            Some(FieldType::Reserved) | Some(FieldType::Spare)
                if matches!(v, EncodeValue::Bytes(_)) =>
            {
                stage_bit_string(f, v)
            }
            // DYNAMIC_FIELD_VALUE (the value slot of a key/value PGN like
            // 130845) has no schema `BitLength` — its width and type are
            // set by the sibling KEY and length, so a value other than its
            // bytes is written in build(). The sibling KEY field is a
            // fixed-width scalar, so it takes the normal path below.
            Some(FieldType::DynamicFieldValue) => stage_dynamic_value(f, v),
            Some(FieldType::IndirectLookup) if matches!(v, EncodeValue::Lookup(_)) => {
                let EncodeValue::Lookup(label) = v else {
                    unreachable!()
                };
                Ok(Staged::Indirect(label))
            }
            _ => Ok(Staged::Scalar(self.value_to_raw(f, v)?)),
        }
    }

    /// Convert an [`EncodeValue`] to the raw bit pattern for `f`,
    /// masked/two's-complemented into the field width.
    fn value_to_raw(&self, f: &FieldInfo, v: EncodeValue) -> Result<u64, EncodeError> {
        let bl = f.bit_length.ok_or(EncodeError::NotFixedLength(f.name))?;
        let width = bl + f.continuation.map_or(0, |c| c.bit_length);
        // An integer on a FLOAT is the same value as a Number.
        let v = match (f.field_type, v) {
            (Some(FieldType::Float), EncodeValue::Int(n)) => EncodeValue::Number(n as f64),
            (_, v) => v,
        };
        let raw_i64: i64 = match (f.field_type, v) {
            // Explicit "leave unset".
            (_, EncodeValue::NotAvailable) => return Ok(default_raw(f)),

            // The wire bits, as asked for.
            (_, EncodeValue::Raw(raw)) => return Ok(raw & all_ones(width)),

            // DECIMAL: digit pairs, one byte each, not a binary number.
            (Some(FieldType::Decimal), v) => return decimal_to_raw(f, width, v),

            // A field that selects the PGN variant, named by its
            // description as the decoder writes it (canboat#1153).
            (_, EncodeValue::Lookup(label))
                if f.match_value.is_some()
                    && f.lookup_enumeration.is_none()
                    && f.description == Some(label.as_str()) =>
            {
                f.match_value.unwrap_or_default()
            }

            // Lookup by label → its raw value; or a raw integer.
            (
                Some(FieldType::Lookup) | Some(FieldType::IndirectLookup),
                EncodeValue::Lookup(label),
            ) => self.resolve_lookup(f, &label)? as i64,
            (Some(FieldType::Lookup) | Some(FieldType::IndirectLookup), EncodeValue::Int(n)) => n,

            // A key/value record's key by its name, as the decoder writes
            // it without -nv: the code its field-type lookup gives it.
            // keel rule R24 gives each name to one code, so a second match
            // can't happen with canboat's own database.
            (Some(FieldType::DynamicFieldKey), EncodeValue::Lookup(label)) => {
                let mut named = f
                    .lookup_field_type_enumeration
                    .into_iter()
                    .flat_map(|table| self.db.field_type_lookups_named(table, &label));
                match (named.next(), named.next()) {
                    (Some(e), None) => e.value as i64,
                    (Some(_), Some(_)) => {
                        return Err(EncodeError::AmbiguousLookupLabel {
                            field: f.name,
                            label: label.clone(),
                        });
                    }
                    (None, _) => {
                        return Err(EncodeError::UnknownLookupLabel {
                            field: f.name,
                            label: label.clone(),
                        });
                    }
                }
            }

            // BitLookup: a raw bitmask integer (label-per-bit is phase 2).
            (Some(FieldType::BitLookup), EncodeValue::Int(n)) => n,

            // PGN-type: the requested PGN number.
            (Some(FieldType::Pgn), EncodeValue::Pgn(p)) => p as i64,
            (Some(FieldType::Pgn), EncodeValue::Int(n)) => n,

            // FLOAT: IEEE-754 32-bit — the raw bit pattern, not a scaled
            // integer. (The only non-integer scalar wire form.) A Number is
            // in this schema's unit; undo its resolution and unit offset to
            // get the database's unit the wire carries.
            (Some(FieldType::Float), EncodeValue::Number(x)) => {
                let wire = match f.resolution {
                    Some(r) if r != 0.0 => (x - f.unit_offset) / r,
                    _ => x,
                };
                return Ok(u64::from((wire as f32).to_bits()));
            }

            // Text / binary reach `value_to_raw` only on a scalar field
            // (e.g. a string value handed to a NUMBER) — a type error.
            (_, EncodeValue::Text(_)) | (_, EncodeValue::Bytes(_)) => {
                return Err(EncodeError::TypeMismatch {
                    field: f.name,
                    expected: "a numeric value",
                });
            }

            // A PGN number on any field is just a raw integer.
            (_, EncodeValue::Pgn(p)) => p as i64,

            // A physical value, spelled as an integer or not, is inverted
            // through resolution and offsets…
            (Some(t), EncodeValue::Int(n)) if is_scaled(t) => int_to_raw(f, n)?,
            (_, EncodeValue::Number(x)) => scaled_to_raw(f, x)?,
            // …and on every other field an integer is the code itself.
            (_, EncodeValue::Int(n)) => n,

            // A bare Lookup label on a non-lookup field.
            (_, EncodeValue::Lookup(_)) => {
                return Err(EncodeError::TypeMismatch {
                    field: f.name,
                    expected: "a numeric value",
                });
            }
        };
        Ok(mask_to_width(raw_i64, width))
    }

    fn resolve_lookup(&self, f: &FieldInfo, label: &str) -> Result<u64, EncodeError> {
        let table_name = f.lookup_enumeration.ok_or(EncodeError::TypeMismatch {
            field: f.name,
            expected: "a value for a lookup field",
        })?;
        if let Some(table) = self.db.lookup(table_name) {
            for lv in table.values {
                if lv.name == label || lv.id == Some(label) {
                    return Ok(lv.value);
                }
            }
        }
        Err(EncodeError::UnknownLookupLabel {
            field: f.name,
            label: label.to_string(),
        })
    }
}

/// Whether a field's value is a physical quantity, scaled to and from its
/// wire value (as opposed to a code, where the integer is the value).
fn is_scaled(t: FieldType) -> bool {
    matches!(
        t,
        FieldType::Number
            | FieldType::Decimal
            | FieldType::Float
            | FieldType::Date
            | FieldType::Time
            | FieldType::Duration
    )
}

/// An integer value in the field's unit. Taken exactly when the field
/// has no scaling (resolution 1, no offsets), so a 64-bit counter keeps
/// every bit; otherwise scaled like the same [`EncodeValue::Number`].
fn int_to_raw(f: &FieldInfo, n: i64) -> Result<i64, EncodeError> {
    let unscaled =
        f.resolution.unwrap_or(1.0) == 1.0 && f.offset.unwrap_or(0) == 0 && f.unit_offset == 0.0;
    if !unscaled {
        return scaled_to_raw(f, n as f64);
    }
    if let (Some(min), Some(max)) = (f.range_min, f.range_max)
        && ((n as f64) < min || (n as f64) > max)
    {
        return Err(EncodeError::ValueOutOfRange {
            field: f.name,
            value: n as f64,
            range: Some((min, max)),
        });
    }
    Ok(n)
}

/// A DECIMAL's wire bits: each byte holds two decimal digits as a binary
/// value 0..99, the first two digits in the first byte, the inverse of
/// `decode_decimal`.
///
/// The digits are left-justified and padded with zeros on the right. DSC
/// sends a 9-digit MMSI as a 10-digit address with a 0 added at the end
/// (ITU-R M.585), so 512000953 goes out as 5120009530 (#1081). A digit
/// string is taken as written. An integer has lost the leading zeros a
/// group (0MIDXXXXX) or coast station (00MIDXXXX) MMSI starts with, so
/// one shorter than the field is zero-filled on the left to one digit
/// short of it first: 2241024 is coast station 002241024, 0022410240.
fn decimal_to_raw(f: &FieldInfo, width: u32, v: EncodeValue) -> Result<u64, EncodeError> {
    let integer = !matches!(v, EncodeValue::Text(_));
    let digits = match v {
        EncodeValue::Text(s) => s,
        EncodeValue::Int(n) if n >= 0 => n.to_string(),
        EncodeValue::Number(x) if x >= 0.0 && x.fract() == 0.0 && x < 1e19 => {
            (x as u64).to_string()
        }
        EncodeValue::Int(_) | EncodeValue::Number(_) | EncodeValue::Pgn(_) => {
            return Err(EncodeError::TypeMismatch {
                field: f.name,
                expected: "a positive whole number",
            });
        }
        _ => {
            return Err(EncodeError::TypeMismatch {
                field: f.name,
                expected: "decimal digits",
            });
        }
    };
    if digits.is_empty() || !digits.bytes().all(|b| b.is_ascii_digit()) {
        return Err(EncodeError::TypeMismatch {
            field: f.name,
            expected: "decimal digits",
        });
    }
    let nbytes = width / 8;
    let ndigits = 2 * nbytes as usize;
    let digits = if integer && digits.len() < ndigits {
        format!("{digits:0>w$}", w = ndigits - 1)
    } else {
        digits
    };
    if digits.len() > ndigits {
        return Err(EncodeError::ValueOutOfRange {
            field: f.name,
            value: digits.parse::<f64>().unwrap_or(f64::NAN),
            range: f.range_min.zip(f.range_max),
        });
    }
    let mut raw = 0u64;
    let mut pairs = digits.as_bytes().chunks(2);
    for i in 0..nbytes {
        let pair = match pairs.next() {
            Some([hi, lo]) => (hi - b'0') * 10 + (lo - b'0'),
            Some([hi]) => (hi - b'0') * 10,
            _ => 0,
        };
        raw |= u64::from(pair) << (8 * i);
    }
    Ok(raw)
}

/// Invert the decoder's `raw * resolution + offset + unit_offset`.
/// Mirrors the extraction-signedness quirk: a non-zero schema `offset`
/// forces the field unsigned, so the raw is a plain magnitude.
fn scaled_to_raw(f: &FieldInfo, scaled: f64) -> Result<i64, EncodeError> {
    let scaled = full_turn_angle(f, scaled);
    let resolution = f.resolution.unwrap_or(1.0);
    let display_offset = f.offset.map(|o| o as f64).unwrap_or(0.0);
    let raw = (scaled - f.unit_offset - display_offset) / resolution;
    let rounded = raw.round();
    if !rounded.is_finite() {
        return Err(EncodeError::ValueOutOfRange {
            field: f.name,
            value: scaled,
            range: None,
        });
    }
    // Outside the field's range the raw value would wrap at the field
    // width, or land on a sentinel, and decode as some other value (#970).
    // Compare raw against raw, so a value within half a step of an end
    // still rounds onto it.
    if let (Some(min), Some(max)) = (f.range_min, f.range_max) {
        let raw_of = |v: f64| ((v - f.unit_offset - display_offset) / resolution).round();
        if rounded < raw_of(min) || rounded > raw_of(max) {
            return Err(EncodeError::ValueOutOfRange {
                field: f.name,
                value: scaled,
                range: Some((min, max)),
            });
        }
    }
    Ok(rounded as i64)
}

/// An angle field that covers a full turn (0 to 2 pi rad, 0 to 360 deg)
/// takes a negative angle down to minus half a turn as the same direction:
/// -0.5 rad is 2 pi - 0.5. Signal K and others give a port angle as
/// -pi..0, and before the range check (#970) the wrap at the field width
/// sent those right. Any other value is left as it is.
fn full_turn_angle(f: &FieldInfo, value: f64) -> f64 {
    if f.physical_quantity != Some("ANGLE") || f.range_min != Some(0.0) || value >= 0.0 {
        return value;
    }
    let full = match f.unit {
        Some("rad") => std::f64::consts::TAU,
        Some("deg") => 360.0,
        _ => return value,
    };
    // The top of the range is a step or a rounding short of the full turn.
    match f.range_max {
        Some(max) if max >= full * 0.999 && value >= -full / 2.0 => value + full,
        _ => value,
    }
}

/// The default raw bit pattern for a field the caller left unset.
/// The AIS PGNs with fixed-width text: 129040 Name; 129794 Callsign, Name
/// and Destination; 129809 Name; 129810 Vendor ID and Callsign. Matches
/// canboatjs's `AIS_TEXT_PGNS`, so both encoders send the same bytes.
const AIS_TEXT_PGNS: [u32; 4] = [129040, 129794, 129809, 129810];

/// The byte a `STRING_FIX` field in `pgn` is padded with. AIS pads unused
/// text characters with `@` (6-bit code 0, ITU-R M.1371), and MFDs
/// (Raymarine Axiom, Furuno TZT) show 0xff padding in AIS names as junk.
/// canboat's own startup record (262656) pads with NULs, as its readers
/// write it. Every other fixed string pads with 0xff, the convention real
/// devices and canboatjs use. The decoder trims NUL, 0xff, `@` and space
/// alike.
fn string_fix_pad(pgn: u32) -> u8 {
    if AIS_TEXT_PGNS.contains(&pgn) {
        b'@'
    } else if pgn == crate::engine::startup::CANBOAT_BEM {
        0
    } else {
        0xff
    }
}

/// Stage a `STRING_FIX` field: the UTF-8 bytes right-padded with `pad`
/// ([`string_fix_pad`]) to the field's fixed byte width, shortened to fit
/// when the text is longer.
fn stage_string_fix(f: &FieldInfo, v: EncodeValue, pad: u8) -> Result<Staged, EncodeError> {
    let byte_len = f.bit_length.ok_or(EncodeError::NotFixedLength(f.name))? as usize / 8;
    let text = match v {
        EncodeValue::Text(s) => s,
        EncodeValue::NotAvailable => String::new(),
        // Pre-rendered field content, written verbatim at exactly the
        // field width — for callers that must reproduce a specific
        // capture's padding (fixed strings in the wild are padded with
        // 0xff, 0x00 or '@' depending on the device).
        EncodeValue::Bytes(b) => {
            if b.len() != byte_len {
                return Err(EncodeError::ValueOutOfRange {
                    field: f.name,
                    value: b.len() as f64,
                    range: None,
                });
            }
            return Ok(Staged::Bytes(b));
        }
        _ => {
            return Err(EncodeError::TypeMismatch {
                field: f.name,
                expected: "text",
            });
        }
    };
    let bytes = fit_utf8(&text, byte_len).as_bytes();
    let mut buf = vec![pad; byte_len];
    buf[..bytes.len()].copy_from_slice(bytes);
    Ok(Staged::Bytes(buf))
}

/// `s` shortened to at most `max` bytes, cut on a character boundary: a
/// text too long for its string field is truncated rather than refused,
/// and a partial UTF-8 sequence would be read back as Latin-1.
fn fit_utf8(s: &str, max: usize) -> &str {
    if s.len() <= max {
        return s;
    }
    let mut end = max;
    while !s.is_char_boundary(end) {
        end -= 1;
    }
    &s[..end]
}

/// The text of a string [`EncodeValue`], or an error for the wrong variant.
fn text_of(f: &FieldInfo, v: EncodeValue) -> Result<String, EncodeError> {
    match v {
        EncodeValue::Text(s) => Ok(s),
        EncodeValue::NotAvailable => Ok(String::new()),
        _ => Err(EncodeError::TypeMismatch {
            field: f.name,
            expected: "text",
        }),
    }
}

/// Stage a `STRING_LZ` field: `[length][content][0x00]`, where the length
/// byte counts the content only — what every Fusion device sends, status
/// and commands alike (canboat's `fieldPrintStringLZ` reads the length
/// and content and leaves the NUL). A fixed-width field is `0x00`-padded
/// to its declared byte width. Text too long for the field is shortened
/// so the length byte, content and NUL still fit.
fn stage_string_lz(f: &FieldInfo, v: EncodeValue) -> Result<Staged, EncodeError> {
    let text = text_of(f, v)?;
    let room = match f.bit_length {
        Some(bl) => (bl as usize / 8).saturating_sub(2),
        None => u8::MAX as usize,
    };
    let content = fit_utf8(&text, room.min(u8::MAX as usize)).as_bytes();
    let mut buf = Vec::with_capacity(content.len() + 2);
    buf.push(content.len() as u8);
    buf.extend_from_slice(content);
    buf.push(0);
    if let Some(bl) = f.bit_length {
        buf.resize(bl as usize / 8, 0);
    }
    Ok(Staged::Bytes(buf))
}

/// Stage a `STRING_LAU` field: `[total_len][encoding=1][content]`, where
/// `total_len` counts the two header bytes (canboat's `fieldPrintStringLAU`).
/// Encoding `1` is ASCII/UTF-8. Always variable-length (no padding); text
/// too long for the length byte is shortened.
fn stage_string_lau(f: &FieldInfo, v: EncodeValue) -> Result<Staged, EncodeError> {
    let text = text_of(f, v)?;
    let content = fit_utf8(&text, u8::MAX as usize - 2).as_bytes();
    let mut buf = Vec::with_capacity(content.len() + 2);
    buf.push((content.len() + 2) as u8);
    buf.push(1); // 1 = ASCII / UTF-8
    buf.extend_from_slice(content);
    Ok(Staged::Bytes(buf))
}

/// Hex bytes as the decoder writes them, `"00 05 64"` or `"000564"`;
/// `None` when `s` is not that.
fn hex_bytes(s: &str) -> Option<Vec<u8>> {
    let compact: Vec<u8> = s.bytes().filter(|c| !c.is_ascii_whitespace()).collect();
    if compact.is_empty() || !compact.len().is_multiple_of(2) {
        return None;
    }
    compact
        .chunks(2)
        .map(|pair| u8::from_str_radix(std::str::from_utf8(pair).ok()?, 16).ok())
        .collect()
}

/// Stage a `BINARY` field: raw bytes, `0x00`-padded to the declared byte
/// width when the field is fixed-length.
/// `open_tail`: the field ends the message ([`PgnBuilder::open_tail`]), so
/// a shorter value is not padded to the field's width.
fn stage_binary(f: &FieldInfo, v: EncodeValue, open_tail: bool) -> Result<Staged, EncodeError> {
    let mut bytes = match v {
        EncodeValue::Bytes(b) => b,
        EncodeValue::NotAvailable => Vec::new(),
        // The bits, little-endian, in the field's whole bytes.
        EncodeValue::Raw(raw) if f.bit_length.is_some_and(|bl| bl <= 64) => {
            let width = f.bit_length.unwrap().div_ceil(8) as usize;
            raw.to_le_bytes()[..width].to_vec()
        }
        _ => {
            return Err(EncodeError::TypeMismatch {
                field: f.name,
                expected: "bytes",
            });
        }
    };
    if let Some(bl) = f.bit_length {
        // Not every BINARY field is byte-aligned (the 19-bit AIS
        // Communication State, for one). A sub-64-bit unaligned width
        // stages as a masked scalar so the packer writes exactly `bl`
        // bits; rendered hex always shows whole bytes, so one extra
        // padding byte is tolerated on the way in.
        if bl % 8 != 0 && bl <= 64 {
            let want = bl.div_ceil(8) as usize;
            if bytes.len() > want {
                return Err(EncodeError::ValueOutOfRange {
                    field: f.name,
                    value: bytes.len() as f64,
                    range: None,
                });
            }
            let mut raw: u64 = 0;
            for (i, b) in bytes.iter().enumerate() {
                raw |= u64::from(*b) << (8 * i);
            }
            raw &= u64::MAX >> (64 - bl);
            return Ok(Staged::Scalar(raw));
        }
        let want = bl as usize / 8;
        if bytes.len() > want {
            return Err(EncodeError::ValueOutOfRange {
                field: f.name,
                value: bytes.len() as f64,
                range: None,
            });
        }
        if !open_tail {
            bytes.resize(want, 0);
        }
    }
    Ok(Staged::Bytes(bytes))
}

/// Whether nothing of the message follows field `at`: no fields, or only
/// a second repeating set's (left for its own instances to say).
fn idx_after_set_is_end(fields: &[FieldInfo], at: usize) -> bool {
    at >= fields.len()
}

/// Stage a `DYNAMIC_FIELD_VALUE` field: bytes are written verbatim, as
/// this field carries no declared `BitLength` (its width comes from the
/// resolved sibling KEY), so there is nothing to pad to. A number, label
/// or time waits for [`PgnBuilder::build`], which knows the key.
fn stage_dynamic_value(f: &FieldInfo, v: EncodeValue) -> Result<Staged, EncodeError> {
    match v {
        EncodeValue::Bytes(b) => Ok(Staged::Bytes(b)),
        EncodeValue::NotAvailable => Ok(Staged::Bytes(Vec::new())),
        EncodeValue::Raw(_)
        | EncodeValue::Int(_)
        | EncodeValue::Number(_)
        | EncodeValue::Text(_)
        | EncodeValue::Lookup(_) => Ok(Staged::Dynamic(v)),
        _ => Err(EncodeError::TypeMismatch {
            field: f.name,
            expected: "value bytes for a dynamic (key/value) field",
        }),
    }
}

fn default_raw(f: &FieldInfo) -> u64 {
    // A continued field's value includes the high bits another field holds.
    let bl = f.bit_length.unwrap_or(0) + f.continuation.map_or(0, |c| c.bit_length);
    // A variant-selector field: emit the value that identifies this PGN.
    if let Some(mv) = f.match_value {
        return mask_to_width(mv, bl);
    }
    match f.field_type {
        Some(FieldType::Spare) => 0,
        _ => f.unknown_value.unwrap_or_else(|| all_ones(bl)),
    }
}

/// What a `continues:` field holds when the caller left it unset: the high
/// bits of the value staged for the field it continues (or of that field's
/// default), so setting the one field sets both. `None` for any other field.
fn continuing_staged(fields: &[FieldInfo], staged: &[Option<Staged>], j: usize) -> Option<Staged> {
    let target = fields[j].continues?;
    let t = fields[..j].iter().position(|g| g.id == target)?;
    let low = &fields[t];
    let shift = low.bit_length?;
    let value = match &staged[t] {
        Some(Staged::Scalar(v)) => *v,
        None => default_raw(low),
        _ => return None,
    };
    Some(Staged::Scalar(value >> shift))
}

/// Write the "not available" default for a field left unset by the caller.
/// Emit one field: a staged value verbatim, or the field's "not
/// available" default when unset. Shared by the top-level field walk
/// and repeating-set instance emission in [`PgnBuilder::build`].
fn emit_field(
    buf: &mut Vec<u8>,
    next_bit: &mut usize,
    pgn: u32,
    f: &FieldInfo,
    staged: Option<&Staged>,
) -> Result<(), EncodeError> {
    match staged {
        // A string / binary: its packed bytes are written verbatim
        // (byte-aligned — every string/binary field is).
        Some(Staged::Bytes(bytes)) => {
            for &b in bytes {
                write_bits(buf, next_bit, 8, u64::from(b));
            }
            Ok(())
        }
        Some(Staged::BitString(bytes)) => {
            let bl = f.bit_length.ok_or(EncodeError::NotFixedLength(f.name))? as usize;
            write_bit_string(buf, next_bit, bl, f.name, bytes)
        }
        // A fixed-width scalar (number, lookup, PGN, float, …).
        Some(Staged::Scalar(v)) => {
            let bl = f.bit_length.ok_or(EncodeError::NotFixedLength(f.name))? as usize;
            write_bits(buf, next_bit, bl, *v);
            Ok(())
        }
        // Deferred values are resolved by the instance walk in build();
        // one reaching here means a VARIABLE field outside a repeating
        // set, which the schema does not produce.
        Some(Staged::Deferred(_)) | Some(Staged::Dynamic(_)) | Some(Staged::Indirect(_)) => {
            Err(EncodeError::NotFixedLength(f.name))
        }
        None => write_unset(buf, next_bit, pgn, f),
    }
}

fn write_unset(
    buf: &mut Vec<u8>,
    next_bit: &mut usize,
    pgn: u32,
    f: &FieldInfo,
) -> Result<(), EncodeError> {
    match f.field_type {
        // Fixed string: all padding (the decoder trims it to an empty
        // string), `@` for AIS text.
        Some(FieldType::StringFix) if f.bit_length.is_some() => {
            for _ in 0..f.bit_length.unwrap() as usize / 8 {
                write_bits(buf, next_bit, 8, u64::from(string_fix_pad(pgn)));
            }
        }
        // Binary: all ones over its whole width, which need not be whole
        // bytes: 129038's Communication State is 19 bits (canboat#1121).
        Some(FieldType::Binary) if f.bit_length.is_some() => {
            let mut left = f.bit_length.unwrap() as usize;
            while left > 0 {
                let n = left.min(64);
                write_bits(buf, next_bit, n, all_ones(n as u32));
                left -= n;
            }
        }
        // Variable-length binary: nothing to emit.
        Some(FieldType::Binary) => {}
        // Self-describing strings: the minimal empty form.
        Some(FieldType::StringLz) => write_bits(buf, next_bit, 8, 0), // length 0
        Some(FieldType::StringLau) => {
            write_bits(buf, next_bit, 8, 2); // total_len = 2 (header only)
            write_bits(buf, next_bit, 8, 1); // encoding = ASCII/UTF-8
        }
        // The group-function dynamic types take their width/shape from
        // sibling fields at decode time, so they can't be defaulted in
        // isolation — set them explicitly (or use a purpose-built 126208
        // frame).
        Some(FieldType::Variable)
        | Some(FieldType::DynamicFieldKey)
        | Some(FieldType::DynamicFieldLength)
        | Some(FieldType::DynamicFieldValue) => {
            return Err(EncodeError::NotFixedLength(f.name));
        }
        // Every fixed-width scalar: its default at the field's bit width.
        // One wider than 64 bits (130816's 144-bit Reserved) is all ones,
        // or a spare all zeros, over its whole width.
        _ => {
            let bl = f.bit_length.ok_or(EncodeError::NotFixedLength(f.name))? as usize;
            if bl > 64 {
                let fill = if f.field_type == Some(FieldType::Spare) {
                    0
                } else {
                    u64::MAX
                };
                let mut left = bl;
                while left > 0 {
                    let n = left.min(64);
                    write_bits(buf, next_bit, n, fill);
                    left -= n;
                }
            } else {
                write_bits(buf, next_bit, bl, default_raw(f));
            }
        }
    }
    Ok(())
}

/// Stage Reserved or Spare bytes as the decoder prints them: at most the
/// bytes the field's bits fill.
fn stage_bit_string(f: &FieldInfo, v: EncodeValue) -> Result<Staged, EncodeError> {
    let EncodeValue::Bytes(bytes) = v else {
        unreachable!("stage_value only stages Bytes as a bit string");
    };
    f.bit_length.ok_or(EncodeError::NotFixedLength(f.name))?;
    Ok(Staged::BitString(bytes))
}

/// Write `bits` bits from `bytes`, read as one little-endian bit string
/// that starts at the field's first bit. Bits the bytes don't reach are
/// written as zeros; more bytes than the field's bits fill is an error.
fn write_bit_string(
    buf: &mut Vec<u8>,
    next_bit: &mut usize,
    bits: usize,
    field: &'static str,
    bytes: &[u8],
) -> Result<(), EncodeError> {
    if bytes.len() > bits.div_ceil(8) {
        return Err(EncodeError::ValueOutOfRange {
            field,
            value: bytes.len() as f64,
            range: None,
        });
    }
    let bit = |i: usize| bytes.get(i / 8).is_some_and(|b| b >> (i % 8) & 1 != 0);
    for i in 0..bits {
        write_bits(buf, next_bit, 1, u64::from(bit(i)));
    }
    Ok(())
}

/// Two's-complement / mask `value` into `bits` low bits.
fn mask_to_width(value: i64, bits: u32) -> u64 {
    (value as u64) & all_ones(bits)
}

fn all_ones(bits: u32) -> u64 {
    if bits >= 64 {
        u64::MAX
    } else {
        (1u64 << bits) - 1
    }
}

/// Append `bits` low bits of `value`, LSB-first, growing `buf` as needed
/// — the exact layout [`crate::engine::bits::extract_bits`] reads back.
/// Whether the decoder reads a dynamic value of type `e` as signed.
fn dynamic_signed(e: &crate::engine::types::LookupFieldTypeValue) -> bool {
    e.signed
        || e.field_type.is_some_and(|ft| ft.starts_with("FIX"))
        || (matches!(e.field_type, Some("TIME") | Some("DURATION"))
            && matches!(e.name, "Race Timer" | "Timezone offset"))
}

fn write_bits(buf: &mut Vec<u8>, next_bit: &mut usize, bits: usize, mut value: u64) {
    for _ in 0..bits {
        let idx = *next_bit >> 3;
        let bitpos = *next_bit & 7;
        if bitpos == 0 {
            buf.push(0);
        }
        if value & 1 != 0 {
            buf[idx] |= 1 << bitpos;
        }
        value >>= 1;
        *next_bit += 1;
    }
}

/// Coerce a `FIELD=VALUE` string argument per the field's type.
fn coerce_arg(f: &FieldInfo, s: &str) -> Result<EncodeValue, EncodeError> {
    let s = s.trim();
    if s.eq_ignore_ascii_case("n/a") || s.is_empty() {
        return Ok(EncodeValue::NotAvailable);
    }
    // `raw:N` (decimal or 0x-hex) → the wire bits, verbatim.
    if let Some(raw) = s.strip_prefix("raw:") {
        let raw = raw.trim();
        let parsed = match raw.strip_prefix("0x").or_else(|| raw.strip_prefix("0X")) {
            Some(hex) => u64::from_str_radix(hex, 16),
            None => raw.parse::<u64>(),
        };
        return parsed
            .map(EncodeValue::Raw)
            .map_err(|_| EncodeError::ValueOutOfRange {
                field: f.name,
                value: f64::NAN,
                range: None,
            });
    }
    // 0x-hex → an integer, the same as its decimal spelling. Not on a
    // DECIMAL, whose value is its decimal digits.
    if f.field_type != Some(FieldType::Decimal)
        && let Some(hex) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X"))
        && let Ok(n) = i64::from_str_radix(hex, 16)
    {
        return Ok(EncodeValue::Int(n));
    }
    match f.field_type {
        Some(FieldType::Lookup) | Some(FieldType::IndirectLookup) => {
            // Numeric → raw value; otherwise treat as a label.
            match s.parse::<i64>() {
                Ok(n) => Ok(EncodeValue::Int(n)),
                Err(_) => Ok(EncodeValue::Lookup(s.to_string())),
            }
        }
        Some(FieldType::Pgn) => {
            s.parse::<u32>()
                .map(EncodeValue::Pgn)
                .map_err(|_| EncodeError::ValueOutOfRange {
                    field: f.name,
                    value: f64::NAN,
                    range: None,
                })
        }
        Some(FieldType::StringFix)
        | Some(FieldType::StringLz)
        | Some(FieldType::StringLau)
        | Some(FieldType::Variable) => Ok(EncodeValue::Text(s.to_string())),
        // The digits as written, so a leading zero stays.
        Some(FieldType::Decimal) => Ok(EncodeValue::Text(s.to_string())),
        _ => {
            // Numeric field: a value in the field's unit, however it is
            // spelled (`raw:` above asks for wire bits).
            if let Ok(n) = s.parse::<i64>() {
                Ok(EncodeValue::Int(n))
            } else if let Ok(x) = s.parse::<f64>() {
                Ok(EncodeValue::Number(x))
            } else {
                Err(EncodeError::ValueOutOfRange {
                    field: f.name,
                    value: f64::NAN,
                    range: None,
                })
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn db() -> &'static PgnDatabase {
        PgnDatabase::embedded(crate::engine::Units::Metric)
    }

    /// A number outside its field's range is refused, not wrapped at the
    /// field width (#970): 0.3 semi-circles in the 16-bit Inclination
    /// Angle (range about +/-0.0625, 0.196 rad) used to go out as 0.05.
    #[test]
    fn a_number_outside_its_field_range_is_refused() {
        use crate::engine::field::gps_almanac_data::INCLINATION_ANGLE;
        // The field constants describe the SI schema.
        let si = PgnDatabase::embedded(crate::engine::Units::Si);
        let inclination = |v: f64| {
            si.encode_for(crate::engine::pgn::GPS_ALMANAC_DATA)
                .push(INCLINATION_ANGLE, v)
                .map(|_| ())
        };
        let err = inclination(0.3 * std::f64::consts::PI).unwrap_err();
        assert!(matches!(
            err,
            EncodeError::ValueOutOfRange {
                field: "Inclination Angle",
                range: Some((min, max)),
                ..
            } if min < -0.196 && max > 0.196
        ));
        assert!(err.to_string().contains("outside its range"));
        assert!(inclination(-0.3 * std::f64::consts::PI).is_err());
        // Both ends are in range, and so is a value within half a step
        // past one, which rounds onto it.
        let res = INCLINATION_ANGLE.field.resolution.unwrap();
        let max = INCLINATION_ANGLE.field.range_max.unwrap();
        let min = INCLINATION_ANGLE.field.range_min.unwrap();
        inclination(max).unwrap();
        inclination(min).unwrap();
        inclination(max + res * 0.4).unwrap();
        assert!(inclination(max + res).is_err());
    }

    /// A full-turn angle takes a port angle down to minus half a turn as
    /// the same direction, so -pi..pi senders keep working (#970).
    #[test]
    fn a_full_turn_angle_takes_a_negative_angle_as_the_same_direction() {
        use crate::engine::field::wind_data::WIND_ANGLE;
        let si = PgnDatabase::embedded(crate::engine::Units::Si);
        let wind = |v: f64| {
            let mut b = si.encode_for(crate::engine::pgn::WIND_DATA);
            b.push(WIND_ANGLE, v)?;
            Ok::<_, EncodeError>(b.build()?.data[3..5].to_vec())
        };
        let tau = std::f64::consts::TAU;
        assert_eq!(wind(-0.5).unwrap(), wind(tau - 0.5).unwrap());
        assert_eq!(
            wind(-std::f64::consts::PI).unwrap(),
            wind(std::f64::consts::PI).unwrap()
        );
        // Past half a turn back, or a full turn forward, is still refused.
        assert!(wind(-3.2).is_err());
        assert!(wind(tau + 0.1).is_err());
    }

    /// A DECIMAL goes out as digit pairs and decodes back to the same
    /// digits (#1081), where it used to go out as a binary number that
    /// decoded as not available.
    #[test]
    fn a_decimal_is_digit_pairs_and_round_trips() {
        use crate::engine::decode::FieldValue;
        let address = |v: &str| {
            let mut b = db().encode_for(crate::engine::pgn::DSC_CALL_INFORMATION);
            b.push_arg("dscMessageAddress", v)?;
            b.build()
        };
        let decoded = |v: &str| {
            let frame = address(v).unwrap();
            let decoded = db().decode(&frame).unwrap();
            let f = decoded
                .fields
                .iter()
                .find(|f| f.id() == "dscMessageAddress");
            (frame.data[2..7].to_vec(), f.map(|f| f.value.clone()))
        };

        // Ten digits, a leading zero kept.
        let (wire, value) = decoded("0244123456");
        assert_eq!(wire, [2, 44, 12, 34, 56]);
        assert!(matches!(value, Some(FieldValue::Decimal(d)) if d == "0244123456"));
        // A 9-digit MMSI takes a trailing zero, as DSC sends it, and comes
        // back without it, as the MMSI.
        let (wire, value) = decoded("244060807");
        assert_eq!(wire, [24, 40, 60, 80, 70]);
        assert!(matches!(value, Some(FieldValue::Decimal(d)) if d == "244060807"));
        // The coast station in samples/pgn129808.raw: its leading zeros
        // are part of the MMSI.
        let (wire, value) = decoded("002241024");
        assert_eq!(wire, [0, 22, 41, 2, 40]);
        assert!(matches!(value, Some(FieldValue::Decimal(d)) if d == "002241024"));
        // An integer has lost those zeros, so it is filled out to the 9
        // digits of an MMSI first; ten digits are the whole address.
        let int = |n: i64| {
            let mut b = db().encode_for(crate::engine::pgn::DSC_CALL_INFORMATION);
            b.push_by_name("DSC Message Address", n).unwrap();
            b.build().unwrap().data[2..7].to_vec()
        };
        assert_eq!(int(244123456), [24, 41, 23, 45, 60]);
        assert_eq!(int(2241024), [0, 22, 41, 2, 40]);
        assert_eq!(int(2241024000), [22, 41, 2, 40, 0]);

        // Too many digits, or not digits at all, is refused.
        assert!(matches!(
            address("12345678901"),
            Err(EncodeError::ValueOutOfRange { .. })
        ));
        assert!(matches!(
            address("12ab"),
            Err(EncodeError::TypeMismatch { .. })
        ));
        assert!(matches!(
            address("0x12"),
            Err(EncodeError::TypeMismatch { .. })
        ));
        // raw: still writes the wire bits.
        assert_eq!(address("raw:0xffffffffff").unwrap().data[2..7], [0xff; 5]);
    }

    #[test]
    fn iso_request_matches_c_format_message() {
        // The canboat `format-message` example: request Product Info
        // (126996 = 0x1F014) → PGN 59904, data 14 f0 01.
        let frame = db()
            .encode_for(crate::engine::pgn::ISO_REQUEST)
            .priority(6)
            .destination(255)
            .push(crate::engine::field::iso_request::PGN, 126996u32)
            .unwrap()
            .build()
            .unwrap();
        assert_eq!(frame.pgn, 59904);
        assert_eq!(frame.prio, 6);
        assert_eq!(frame.dst, 255);
        assert_eq!(frame.data.as_slice(), &[0x14, 0xf0, 0x01]);
    }

    /// J1939 temperatures are exact: -40 C is raw 0 of an 8-bit field, 1 K
    /// per bit from 233.15 K, and 100 C is raw 11936 of a 16-bit one,
    /// 0.03125 K per bit from 0.15 K. In SI and in Metric.
    #[test]
    fn j1939_temperatures_encode_exactly() {
        use crate::engine::Units;
        for (units, coolant, fuel, oil) in [
            (Units::Si, 323.15, 233.15, 373.15),
            (Units::Metric, 50.0, -40.0, 100.0),
        ] {
            let db = PgnDatabase::embedded_j1939(units);
            let mut b = db.encode_by_pgn(65262).unwrap();
            b.push_by_name("Engine Coolant Temp", coolant)
                .unwrap()
                .push_by_name("Engine Fuel Temp 1", fuel)
                .unwrap()
                .push_by_name("Engine Oil Temp 1", oil)
                .unwrap();
            let frame = b.build().unwrap();
            assert_eq!(&frame.data[..4], &[90, 0, 0xa0, 0x2e], "{units:?}");
        }
    }

    /// A J1939 DM1 trouble code's SPN is split around the FMI (J1939-73).
    /// Setting the one `spn` field writes both halves; decoding joins them
    /// and names the SPN, and the high-bits field stays out of the output.
    #[test]
    fn a_dm1_spn_is_split_on_encode_and_joined_on_decode() {
        use crate::engine::decode::FieldValue;
        let db = PgnDatabase::embedded_j1939(crate::engine::Units::Si);
        let dtc = |spn: EncodeValue| {
            let mut b = db.encode_by_pgn(65226).unwrap();
            let i = b.add_set_instance(1).unwrap();
            b.push_in_set(1, i, "spn", spn)
                .unwrap()
                .push_in_set(1, i, "fmi", 2u32)
                .unwrap()
                .push_in_set(1, i, "oc", 5u32)
                .unwrap()
                .push_in_set(1, i, "cm", 0u32)
                .unwrap();
            b.build().unwrap()
        };

        // 520192 = 0xf000 + 7 << 16: the 7 lands above the FMI's 5 bits.
        let frame = dtc(EncodeValue::Int(520192));
        assert_eq!(&frame.data[2..6], &[0x00, 0xf0, 0xe2, 0x05]);
        let decoded = db.decode(&frame).unwrap();
        let spn = decoded.fields.iter().find(|f| f.id() == "spn").unwrap();
        assert!(matches!(
            spn.value,
            FieldValue::Lookup {
                value: 520192,
                name: None
            }
        ));
        assert!(decoded.fields.iter().all(|f| f.id() != "spnHigh"));

        // Cut short inside the low SPN bits: the byte that is there is not
        // the SPN, so there is none, as the C decodes it.
        let mut short = frame.clone();
        short.data.truncate(3);
        let decoded = db.decode(&short).unwrap();
        assert!(
            decoded.fields.iter().all(|f| f.id() != "spn"),
            "a cut-off SPN is left out"
        );

        // A name from the SPN lookup encodes as its number.
        let frame = dtc(EncodeValue::Lookup("Engine Oil Pressure".into()));
        assert_eq!(&frame.data[2..6], &[0x64, 0x00, 0x02, 0x05]);
        let decoded = db.decode(&frame).unwrap();
        let spn = decoded.fields.iter().find(|f| f.id() == "spn").unwrap();
        assert!(matches!(
            spn.value,
            FieldValue::Lookup {
                value: 100,
                name: Some("Engine Oil Pressure")
            }
        ));
    }

    #[test]
    fn ambiguous_pgn_number_is_rejected() {
        // 59904 is unique; 126208 (group function) has several variants.
        assert!(db().encode_by_pgn(59904).is_ok());
        assert!(matches!(
            db().encode_by_pgn(126208),
            Err(EncodeError::AmbiguousPgn { pgn: 126208, .. })
        ));
    }

    #[test]
    fn unset_fields_default_and_length_checks() {
        // Encoding with no fields set still produces a schema-length
        // frame (defaults fill in), and match_value selector fields are
        // auto-populated so the variant stays valid.
        let frame = db().encode_for(crate::engine::pgn::ISO_REQUEST).build();
        // isoRequest has a single PGN field with no match_value; unset →
        // not-available (all ones), 3 bytes.
        let f = frame.unwrap();
        assert_eq!(f.data.len(), 3);
        assert_eq!(f.data.as_slice(), &[0xff, 0xff, 0xff]);
    }

    #[test]
    fn wind_data_round_trips_through_decode() {
        // The real invariant: decode(encode(x)) == x. Encode a scaled
        // number, an integer, and a lookup-by-label, then decode the
        // frame back and compare physical values (unit-agnostic — the
        // compiled schema may store angles in degrees, etc.).
        use crate::engine::field::wind_data as wd;
        let db = db();
        let frame = db
            .encode_for(crate::engine::pgn::WIND_DATA)
            .push(wd::SID, 7)
            .unwrap()
            .push(wd::WIND_SPEED, 5.23)
            .unwrap()
            .push(wd::WIND_ANGLE, 1.5)
            .unwrap()
            // The lookup *label* stays a string — value-name constants are
            // out of scope for now.
            .push(wd::REFERENCE, EncodeValue::Lookup("Apparent".into()))
            .unwrap()
            .build()
            .unwrap();
        assert_eq!(frame.pgn, 130306);
        assert_eq!(frame.data.len(), 8);

        let decoded = db.decode(&frame).unwrap();
        assert_eq!(decoded.id, "windData");

        let num = |name: &str| match &decoded.field_by_name(name).unwrap().value {
            crate::engine::FieldValue::Number(x) => *x,
            crate::engine::FieldValue::Integer(n) => *n as f64,
            other => panic!("field {name}: expected a number, got {other:?}"),
        };
        // Within a resolution step (rounding on the way in).
        assert!((num("Wind Speed") - 5.23).abs() < 0.01);
        assert!((num("Wind Angle") - 1.5).abs() < 0.01);
        assert_eq!(num("SID"), 7.0);

        match &decoded.field_by_name("Reference").unwrap().value {
            crate::engine::FieldValue::Lookup { value, name } => {
                assert_eq!(*value, 2);
                assert_eq!(*name, Some("Apparent"));
            }
            other => panic!("Reference: expected lookup, got {other:?}"),
        }
    }

    #[test]
    fn repeating_set_round_trips_through_decode() {
        // 129540 GNSS Sats in View: fixed prefix (sid, mode, reserved,
        // count) then N × {prn, elevation, azimuth, snr, residuals,
        // status}. Stage two instances, leave the count field unset (it
        // must auto-fill with 2), decode the frame back and compare the
        // per-iteration values.
        let db = db();
        let mut b = db.encode("gnssSatsInView").unwrap();
        b.push_by_name("SID", 9).unwrap();
        for (prn, snr) in [(7i64, 30.0f64), (11, 42.5)] {
            let i = b.add_set_instance(1).unwrap();
            b.push_in_set(1, i, "PRN", prn).unwrap();
            b.push_in_set(1, i, "SNR", snr).unwrap();
        }
        let frame = b.build().unwrap();
        assert_eq!(frame.pgn, 129540);

        let decoded = db.decode(&frame).unwrap();
        assert!(decoded.has_repeating_set[0]);
        let count = match &decoded.field_by_name("Sats in View").unwrap().value {
            crate::engine::FieldValue::Integer(n) => *n,
            crate::engine::FieldValue::Number(x) => *x as i64,
            other => panic!("Sats in View: expected a number, got {other:?}"),
        };
        assert_eq!(count, 2, "count field must auto-fill from instances");

        let per_iter = |id: &str| -> Vec<f64> {
            decoded
                .fields
                .iter()
                .filter(|f| f.info.id == id && f.repeat_set == 1)
                .map(|f| match &f.value {
                    crate::engine::FieldValue::Integer(n) => *n as f64,
                    crate::engine::FieldValue::Number(x) => *x,
                    other => panic!("{id}: expected a number, got {other:?}"),
                })
                .collect()
        };
        assert_eq!(per_iter("prn"), vec![7.0, 11.0]);
        let snrs = per_iter("snr");
        assert_eq!(snrs.len(), 2);
        assert!((snrs[0] - 30.0).abs() < 0.01);
        assert!((snrs[1] - 42.5).abs() < 0.01);
    }

    #[test]
    fn repeating_set_errors() {
        let db = db();
        // windData has no repeating sets.
        assert!(matches!(
            db.encode("windData").unwrap().add_set_instance(1),
            Err(EncodeError::NoRepeatingSet { set: 1, .. })
        ));
        // An instance index that was never added is rejected.
        assert!(matches!(
            db.encode("gnssSatsInView")
                .unwrap()
                .push_in_set(1, 0, "PRN", 1),
            Err(EncodeError::NoSuchInstance { instance: 0, .. })
        ));
    }

    #[test]
    fn group_function_value_for_a_reserved_target_is_written_as_its_value() {
        // Parameter 3 of 127258 is its 4-bit Reserved. Bytes for it take
        // the VARIABLE path, which pads the value to a whole byte.
        let db = db();
        let mut b = db.encode("nmeaCommandGroupFunction").unwrap();
        b.push_by_name("PGN", EncodeValue::Pgn(127258)).unwrap();
        let i = b.add_set_instance(1).unwrap();
        b.push_in_set(1, i, "Parameter", 3i64).unwrap();
        b.push_in_set(1, i, "Value", EncodeValue::Bytes(vec![0x05]))
            .unwrap();
        let frame = b.build().map_err(|e| format!("{e}")).unwrap();
        assert_eq!(frame.data[frame.data.len() - 2..], [0x03, 0x05]);

        let mut b = db.encode("nmeaCommandGroupFunction").unwrap();
        b.push_by_name("PGN", EncodeValue::Pgn(127258)).unwrap();
        let i = b.add_set_instance(1).unwrap();
        b.push_in_set(1, i, "Parameter", 3i64).unwrap();
        b.push_in_set(1, i, "Value", EncodeValue::Bytes(vec![0x05, 0x00]))
            .unwrap();
        assert!(b.build().is_err());
    }

    #[test]
    fn group_function_variable_values_encode_via_the_referenced_pgn() {
        // A 126208 Command Group Function for PGN 127250 (Vessel
        // Heading): parameter 2 is the Heading field, whose width
        // (16 bits) and resolution (1e-4 rad) live in 127250, not in
        // 126208. The deferred VARIABLE path must resolve them.
        let db = db();
        let mut b = db.encode("nmeaCommandGroupFunction").unwrap();
        b.push_by_name("PGN", EncodeValue::Pgn(127250)).unwrap();
        let heading_order = db
            .first_pgn(127250)
            .unwrap()
            .fields
            .iter()
            .find(|f| f.id == "heading")
            .unwrap()
            .order as i64;
        let i = b.add_set_instance(1).unwrap();
        b.push_in_set(1, i, "Parameter", heading_order).unwrap();
        b.push_in_set(1, i, "Value", 1.5f64).unwrap();
        let frame = b.build().map_err(|e| format!("{e}")).unwrap();
        assert_eq!(frame.pgn, 126208);

        let decoded = db.decode(&frame).unwrap();
        let val = decoded
            .fields
            .iter()
            .find(|f| f.repeat_set == 1 && f.info.field_type == Some(FieldType::Variable))
            .expect("decoded VARIABLE value");
        match &val.value {
            crate::engine::FieldValue::Number(x) => assert!((x - 1.5).abs() < 0.01, "got {x}"),
            crate::engine::FieldValue::Integer(n) => {
                assert!((*n as f64 - 1.5).abs() < 1.0, "got {n}")
            }
            other => panic!("value: {other:?}"),
        }
    }

    #[test]
    fn variable_target_variant_follows_the_parameter_pairs() {
        // A 126208 Command for PGN 130833, which has three variants:
        // Maretron (listed first), B&G, Furuno. The pairs set
        // Manufacturer=1855/Industry=4, so parameter 5 must use the
        // *Furuno* variant's field 5 — Antenna position X, 16 bits at
        // 0.01 — and not Maretron's Memory Capacity (64 bits at 1),
        // which resolving the leading definition blindly would give.
        // Decode already matches the variant from the pairs (the C's
        // getMatchingPgnByParameters), so without this the encoder
        // produced frames its own decoder mis-read.
        let db = db();
        let mut b = db.encode("nmeaCommandGroupFunction").unwrap();
        b.push_by_name("PGN", EncodeValue::Pgn(130833)).unwrap();
        for (param, value) in [(1i64, 1855f64), (3, 4.0), (5, 3.21)] {
            let i = b.add_set_instance(1).unwrap();
            b.push_in_set(1, i, "Parameter", param).unwrap();
            b.push_in_set(1, i, "Value", value).unwrap();
        }
        let frame = b.build().map_err(|e| format!("{e}")).unwrap();
        // 6 header bytes + (1,manufacturer 11b→2) + (3,industry 3b→1)
        // + (5, 16b→2) pairs = 14 bytes; the Maretron mis-resolution
        // would stretch parameter 5 to 8 bytes (20 total).
        assert_eq!(frame.data.len(), 14, "data: {:02x?}", frame.data);
        // 3.21 at the Furuno resolution of 0.01 → raw 321, LE.
        assert_eq!(
            &frame.data[12..],
            &[0x41, 0x01],
            "data: {:02x?}",
            frame.data
        );

        // Round-trip: the decoder picks the variant independently from
        // the wire bytes and must recover the commanded value.
        let decoded = db.decode(&frame).unwrap();
        let val = decoded
            .fields
            .iter()
            .rfind(|f| f.repeat_set == 1 && f.info.field_type == Some(FieldType::Variable))
            .expect("decoded VARIABLE value");
        match &val.value {
            crate::engine::FieldValue::Number(x) => assert!((x - 3.21).abs() < 0.005, "got {x}"),
            other => panic!("value: {other:?}"),
        }
    }

    #[test]
    fn variable_target_without_narrowing_pairs_uses_the_catch_all() {
        // A proprietary multi-variant target commanded without leading
        // Manufacturer/Industry pairs cannot be narrowed. Like the decoder,
        // the encoder then uses the range's catch-all, not the leading
        // definition (Maretron's, for 130833): a field the catch-all does
        // not have cannot be set, as it would not decode (canboat#1131).
        let db = db();
        let mut b = db.encode("nmeaCommandGroupFunction").unwrap();
        b.push_by_name("PGN", EncodeValue::Pgn(130833)).unwrap();
        let i = b.add_set_instance(1).unwrap();
        b.push_in_set(1, i, "Parameter", 5i64).unwrap();
        b.push_in_set(1, i, "Value", 3f64).unwrap();
        assert!(matches!(
            b.build(),
            Err(EncodeError::VariableUnresolved { .. })
        ));
    }

    /// The catch-all's Data takes the rest of the message, so it can only
    /// be the last parameter; before another it is refused, not cut short.
    #[test]
    fn a_catch_all_data_parameter_must_be_last() {
        let command = |values: &[&str]| {
            let mut b = db().encode("nmeaCommandGroupFunction").unwrap();
            b.push_by_name("PGN", EncodeValue::Pgn(130824)).unwrap();
            for v in values {
                let i = b.add_set_instance(1).unwrap();
                b.push_in_set(1, i, "Parameter", 4i64).unwrap();
                b.push_in_set(1, i, "Value", EncodeValue::Text(v.to_string()))
                    .unwrap();
            }
            b.build()
        };
        assert!(command(&["00 05"]).is_ok());
        assert!(matches!(
            command(&["00 05", "06 07"]),
            Err(EncodeError::VariableUnresolved { .. })
        ));
    }

    /// A command to a Maretron ALM100 for 130824 that the decoder reads
    /// with the catch-all, its parameter 4 as Data, encodes back to the
    /// same bytes (canboat#1131).
    #[test]
    fn a_command_read_with_the_catch_all_encodes_back() {
        let data = [
            0x01, 0x08, 0xff, 0x01, 0xf8, 0x05, 0x04, 0x00, 0x05, 0x64, 0x06, 0x04, 0x00, 0x07,
            0x17, 0x08, 0x0d, 0x50,
        ];
        let frame = RawFrame::new(None, 3, 126208, 128, 164, data.to_vec());
        let decoded = db().decode(&frame).unwrap();
        let list: Vec<_> = decoded
            .fields
            .iter()
            .filter(|f| {
                matches!(
                    f.info.field_type,
                    Some(FieldType::FieldIndex) | Some(FieldType::Variable)
                )
            })
            .collect();
        assert_eq!(list.len(), 2, "one parameter: {list:?}");
        let crate::engine::FieldValue::Binary(value) = &list[1].value else {
            panic!("parameter 4 as Data: {:?}", list[1].value);
        };

        let mut b = db().encode("nmeaCommandGroupFunction").unwrap();
        b.push_by_name("PGN", EncodeValue::Pgn(130824)).unwrap();
        b.push_by_name("Priority", 8i64).unwrap();
        b.push_by_name("Number of Parameters", 5i64).unwrap();
        let i = b.add_set_instance(1).unwrap();
        b.push_in_set(1, i, "Parameter", 4i64).unwrap();
        b.push_in_set(
            1,
            i,
            "Value",
            EncodeValue::Text(
                value
                    .iter()
                    .map(|x| format!("{x:02X}"))
                    .collect::<Vec<_>>()
                    .join(" "),
            ),
        )
        .unwrap();
        assert_eq!(b.build().unwrap().data.to_vec(), data);
    }

    #[test]
    fn variable_without_target_is_a_clear_error() {
        let db = db();
        let mut b = db.encode("nmeaCommandGroupFunction").unwrap();
        let i = b.add_set_instance(1).unwrap();
        b.push_in_set(1, i, "Value", 1i64).unwrap();
        assert!(matches!(
            b.build(),
            Err(EncodeError::VariableUnresolved { .. })
        ));
    }

    #[test]
    fn unknown_lookup_label_is_rejected() {
        assert!(matches!(
            db().encode("windData")
                .unwrap()
                .push_by_name("Reference", EncodeValue::Lookup("Nonsense".into())),
            Err(EncodeError::UnknownLookupLabel { .. })
        ));
    }

    #[test]
    fn an_indirect_lookup_name_is_looked_up_under_its_key() {
        // 60928 Device Function by name, its key Device Class set after
        // it, as a JSON line without -nv gives them (canboat#1155).
        let label = |s: &str| EncodeValue::Lookup(s.into());
        let mut b = db().encode("isoAddressClaim").unwrap();
        b.push_by_name("Device Function", label("Integrated Navigation System"))
            .unwrap()
            .push_by_name("Device Class", label("Navigation"))
            .unwrap();
        let frame = b.build().unwrap();
        assert_eq!(frame.data[5], 175, "Device Function");
        assert_eq!(frame.data[6] >> 1, 60, "Device Class");

        // A name its key's value doesn't list, or no key at all.
        let mut b = db().encode("isoAddressClaim").unwrap();
        b.push_by_name("Device Function", label("Integrated Navigation System"))
            .unwrap()
            .push_by_name("Device Class", label("Propulsion"))
            .unwrap();
        assert!(matches!(
            b.build(),
            Err(EncodeError::UnknownLookupLabel { .. })
        ));
        let mut b = db().encode("isoAddressClaim").unwrap();
        b.push_by_name("Device Function", label("Integrated Navigation System"))
            .unwrap();
        assert!(matches!(b.build(), Err(EncodeError::TypeMismatch { .. })));
    }

    #[test]
    fn no_such_field_and_pgn() {
        assert!(matches!(
            db().encode("isoRequest").unwrap().push_by_name("Nope", 1),
            Err(EncodeError::NoSuchField { .. })
        ));
        assert!(matches!(
            db().encode("notAPgnId"),
            Err(EncodeError::NoSuchPgnId(_))
        ));
    }

    #[test]
    fn string_fix_round_trips() {
        use crate::engine::field::product_information::MODEL_ID;
        let frame = db()
            .encode("productInformation")
            .unwrap()
            .push(MODEL_ID, "SCX-20")
            .unwrap()
            .build()
            .unwrap();
        let d = db().decode(&frame).unwrap();
        assert_eq!(
            d.field(MODEL_ID).and_then(|f| f.value.as_str()),
            Some("SCX-20")
        );
    }

    /// AIS text pads with '@' (ITU-R M.1371), as canboatjs does: MFDs
    /// show 0xff padding in AIS names as junk.
    #[test]
    fn ais_text_is_padded_with_at_signs() {
        use crate::engine::field::ais_class_bstatic_data_msg24_part_a::NAME;
        let frame = db()
            .encode("aisClassBStaticDataMsg24PartA")
            .unwrap()
            .push(NAME, "MERRIMAC")
            .unwrap()
            .build()
            .unwrap();
        assert_eq!(&frame.data[5..25], b"MERRIMAC@@@@@@@@@@@@");
        let d = db().decode(&frame).unwrap();
        assert_eq!(
            d.field(NAME).and_then(|f| f.value.as_str()),
            Some("MERRIMAC")
        );
    }

    /// An unset Binary field is all ones over its whole width, also when
    /// that isn't whole bytes, and the fields after it stay in place
    /// (canboat#1121: 129038's 19-bit Communication State got 16 bits).
    /// The BINARY that ends a multi-frame message is written as long as
    /// the value given, unpadded, and left out when unset; in a single
    /// frame it keeps its width (canboat#1133).
    #[test]
    fn a_trailing_binary_is_written_as_long_as_given() {
        let built = |id: &str, fields: &[(&str, EncodeValue)]| {
            let mut b = db().encode(id)?;
            for (name, v) in fields {
                b.push_by_name(name, v.clone())?;
            }
            b.build().map(|f| f.data.to_vec())
        };
        let navico = [
            ("Manufacturer Code", EncodeValue::Int(275)),
            ("Industry Code", EncodeValue::Int(4)),
        ];
        let data = vec![1, 2, 3, 4, 5, 6, 7, 8, 9, 10];
        let catch_all = "0x1ff000x1ffffManufacturerSpecificFastPacketNonAddressed";
        let mut with = navico.to_vec();
        with.push(("Data", EncodeValue::Bytes(data.clone())));
        let out = built(catch_all, &with).unwrap();
        assert_eq!(out.len(), 2 + data.len(), "{out:02x?}");
        assert_eq!(out[2..], data);
        assert_eq!(
            built(catch_all, &navico).unwrap().len(),
            2,
            "unset: no bytes"
        );

        // As long as the field at most, which fits a fast-packet message.
        let mut long = navico.to_vec();
        long.push(("Data", EncodeValue::Bytes(vec![0; 222])));
        assert!(built(catch_all, &long).is_err());
        long[2] = ("Data", EncodeValue::Bytes(vec![0; 221]));
        assert_eq!(built(catch_all, &long).unwrap().len(), 223);

        // A single frame is padded to its width.
        let single = "0xff000xffffManufacturerProprietarySingleFrameNonAddressed";
        let mut short = navico.to_vec();
        short.push(("Data", EncodeValue::Bytes(vec![1, 2])));
        assert_eq!(built(single, &short).unwrap().len(), 8);
    }

    /// Decoded, then encoded again, a short Navico Bulk Report 2 and a
    /// catch-all come back as the bytes they were.
    #[test]
    fn a_short_trailing_binary_round_trips() {
        let frames = [
            (
                130822,
                vec![
                    0x13, 0x99, 0xff, 0x02, 0x00, 0x09, 0x02, 0x00, 0x01, 0x00, 0x00, 0x00, 0x66,
                    0x6d, 0x24, 0x00, 0x04, 0x43, 0x66, 0xe7, 0x4c, 0x82, 0x50, 0xc0, 0x02, 0x01,
                    0x00, 0xa1, 0x36, 0x00, 0x82, 0x32, 0xc0, 0x02, 0xd2, 0x44, 0xd3, 0x15, 0x00,
                    0x91, 0x47, 0xc0, 0x03, 0x1f, 0x19, 0x36, 0xe8, 0x00, 0xc8, 0xa0, 0xc0, 0x02,
                ],
            ),
            (130816, vec![0x13, 0x99, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10]),
        ];
        for (pgn, data) in frames {
            let frame = RawFrame::new(None, 3, pgn, 32, 255, data.clone());
            let decoded = db().decode(&frame).unwrap();
            let mut b = db().encode(decoded.id).unwrap();
            for f in &decoded.fields {
                let v = match &f.value {
                    crate::engine::FieldValue::Binary(v) => EncodeValue::Bytes(v.to_vec()),
                    crate::engine::FieldValue::Lookup { value, .. } => {
                        EncodeValue::Int(*value as i64)
                    }
                    crate::engine::FieldValue::Number(n) => EncodeValue::Number(*n),
                    crate::engine::FieldValue::Integer(n) => EncodeValue::Int(*n),
                    _ => continue,
                };
                b.push_by_name(f.info.name, v).unwrap();
            }
            assert_eq!(b.build().unwrap().data.to_vec(), data, "{}", decoded.id);
        }
    }

    #[test]
    fn unset_binary_of_odd_width_is_all_ones_and_keeps_the_layout() {
        let mut b = db().encode("aisClassAPositionReport").unwrap();
        b.push_by_name("AIS Transceiver information", EncodeValue::Int(0))
            .unwrap();
        let frame = b.build().unwrap();
        let decoded = db().decode(&frame).unwrap();
        let field = |id: &str| {
            &decoded
                .fields
                .iter()
                .find(|f| f.info.id == id)
                .unwrap()
                .value
        };
        assert!(matches!(
            field("aisTransceiverInformation"),
            crate::engine::FieldValue::Lookup { value: 0, .. }
        ));
        assert!(matches!(
            field("rateOfTurn"),
            crate::engine::FieldValue::NotAvailable
        ));

        // Every Binary field of odd width in the database, unset.
        let bit = |data: &[u8], i: usize| data[i / 8] >> (i % 8) & 1;
        let mut seen = 0;
        for info in db().pgns() {
            let Some(at) = info.fields.iter().position(|f| {
                f.field_type == Some(FieldType::Binary) && f.bit_length.is_some_and(|n| n % 8 != 0)
            }) else {
                continue;
            };
            let Ok(frame) = db().encode(info.id).and_then(|b| b.build()) else {
                continue;
            };
            let f = &info.fields[at];
            let (start, len) = (
                f.bit_offset.unwrap() as usize,
                f.bit_length.unwrap() as usize,
            );
            assert!(
                (start..start + len).all(|i| bit(&frame.data, i) == 1),
                "{} {}",
                info.id,
                f.name
            );
            seen += 1;
        }
        assert!(seen >= 6, "only {seen} PGNs checked");
    }

    /// Unset AIS text is all '@' too, in every PGN of the set.
    #[test]
    fn unset_ais_text_is_all_at_signs() {
        let frame = db()
            .encode("aisClassBStaticDataMsg24PartB")
            .unwrap()
            .build()
            .unwrap();
        assert_eq!(&frame.data[6..20], &[b'@'; 14], "Vendor ID and Callsign");
        for pgn in AIS_TEXT_PGNS {
            let info = db().pgns().find(|p| p.pgn == pgn).unwrap();
            let frame = db().encode(info.id).unwrap().build().unwrap();
            let mut offset = 0;
            for f in info.fields {
                let bits = f.bit_length.unwrap_or(0) as usize;
                if f.field_type == Some(FieldType::StringFix) {
                    let text = &frame.data[offset / 8..(offset + bits) / 8];
                    assert!(
                        text.iter().all(|&b| b == b'@'),
                        "{pgn} {}: {text:?}",
                        f.name
                    );
                }
                offset += bits;
            }
        }
    }

    /// Fixed strings outside AIS keep the 0xff padding.
    #[test]
    fn other_fixed_strings_are_padded_with_0xff() {
        use crate::engine::field::product_information::MODEL_ID;
        let frame = db()
            .encode("productInformation")
            .unwrap()
            .push(MODEL_ID, "SCX-20")
            .unwrap()
            .build()
            .unwrap();
        assert_eq!(&frame.data[4..10], b"SCX-20");
        assert!(frame.data[10..36].iter().all(|&b| b == 0xff));
    }

    #[test]
    fn string_lau_round_trips() {
        use crate::engine::field::configuration_information::INSTALLATION_DESCRIPTION1 as DESC1;
        let frame = db()
            .encode("configurationInformation")
            .unwrap()
            .push(DESC1, "Helm Station")
            .unwrap()
            .build()
            .unwrap();
        let d = db().decode(&frame).unwrap();
        assert_eq!(
            d.field(DESC1).and_then(|f| f.value.as_str()),
            Some("Helm Station")
        );
    }

    #[test]
    fn string_lz_round_trips() {
        use crate::engine::field::navico_ascii_identifier::IDENTIFIER;
        let frame = db()
            .encode("navicoAsciiIdentifier")
            .unwrap()
            .push(IDENTIFIER, "BOW")
            .unwrap()
            .build()
            .unwrap();
        let d = db().decode(&frame).unwrap();
        assert_eq!(
            d.field(IDENTIFIER).and_then(|f| f.value.as_str()),
            Some("BOW")
        );
    }

    #[test]
    fn string_lz_is_written_as_fusion_sends_it() {
        // A Fusion MS-RA70N Set Zone Name, sent by an MFD (canboat's
        // samples/fusion-ms-ra70n-zone-controls.raw): the length byte
        // counts the content, and a NUL follows it.
        use crate::engine::field::fusion_set_zone_name::{NAME, ZONE};
        let frame = db()
            .encode("fusionSetZoneName")
            .unwrap()
            .push(ZONE, 0.0)
            .unwrap()
            .push(NAME, "COCKPIT")
            .unwrap()
            .build()
            .unwrap();
        assert_eq!(
            frame.data.as_slice(),
            &[
                0xa3, 0x99, 0x22, 0x00, 0x00, 0x07, b'C', b'O', b'C', b'K', b'P', b'I', b'T', 0x00
            ]
        );
    }

    #[test]
    fn a_fixed_width_string_lz_keeps_room_for_its_nul() {
        // Fusion RDS Data's text is a 32-byte STRING_LZ: at most 30 bytes
        // of content, then the NUL, then zero padding.
        use crate::engine::field::fusion_rds_data::RDS;
        let long = "x".repeat(40);
        let frame = db()
            .encode("fusionRdsData")
            .unwrap()
            .push(RDS, long.as_str())
            .unwrap()
            .build()
            .unwrap();
        let tail = &frame.data[frame.data.len() - 32..];
        assert_eq!(tail[0], 30);
        assert_eq!(&tail[1..31], "x".repeat(30).as_bytes());
        assert_eq!(tail[31], 0);
    }

    #[test]
    fn too_long_strings_are_shortened_not_refused() {
        // STRING_FIX: Product Information's Model ID is 32 bytes. The cut
        // never splits a character: 'é' is two bytes and would straddle it.
        use crate::engine::field::product_information::MODEL_ID;
        let text = format!("{}é", "a".repeat(31));
        let frame = db()
            .encode("productInformation")
            .unwrap()
            .push(MODEL_ID, text.as_str())
            .unwrap()
            .build()
            .unwrap();
        let d = db().decode(&frame).unwrap();
        assert_eq!(
            d.field(MODEL_ID).and_then(|f| f.value.as_str()),
            Some("a".repeat(31).as_str())
        );

        // STRING_LAU: the length byte counts itself and the control byte,
        // so 253 bytes of content is the most it can carry.
        use crate::engine::field::configuration_information::INSTALLATION_DESCRIPTION1 as DESC1;
        let frame = db()
            .encode("configurationInformation")
            .unwrap()
            .push(DESC1, "y".repeat(300).as_str())
            .unwrap()
            .build()
            .unwrap();
        let d = db().decode(&frame).unwrap();
        assert_eq!(
            d.field(DESC1).and_then(|f| f.value.as_str()).map(str::len),
            Some(253)
        );
    }

    #[test]
    fn binary_round_trips() {
        // A fixed-width (7-byte) BINARY field: a full-width payload round-
        // trips exactly (a shorter one would be 0x00-padded to the width).
        use crate::engine::field::iso_transport_protocol_data_transfer::DATA;
        let payload = vec![0xde_u8, 0xad, 0xbe, 0xef, 0x01, 0x02, 0x03];
        let frame = db()
            .encode("isoTransportProtocolDataTransfer")
            .unwrap()
            .push(DATA, payload.clone())
            .unwrap()
            .build()
            .unwrap();
        let d = db().decode(&frame).unwrap();
        match d.field(DATA).map(|f| &f.value) {
            Some(crate::engine::FieldValue::Binary(v)) => assert_eq!(v, &payload),
            other => panic!("expected binary, got {other:?}"),
        }
    }

    #[test]
    fn float_round_trips() {
        // FLOAT is written as raw IEEE-754 bits (no resolution scaling),
        // so it survives a round-trip within f32 precision.
        use crate::engine::field::garmin_autopilot_heading_to_steer::HEADING_TO_STEER as HTS;
        let frame = db()
            .encode("garminAutopilotHeadingToSteer")
            .unwrap()
            .push(HTS, 1.5)
            .unwrap()
            .build()
            .unwrap();
        let d = db().decode(&frame).unwrap();
        let got = d.field(HTS).and_then(|f| f.value.as_f64()).unwrap();
        assert!((got - 1.5).abs() < 1e-6, "got {got}");
    }

    /// An integer is a value in the field's unit, like the same number
    /// written as a float (#981): 5 m/s is not 0.05 m/s, 300 K not 3 K.
    #[test]
    fn an_integer_is_a_value_in_the_fields_unit() {
        use crate::engine::field::temperature::ACTUAL_TEMPERATURE;
        use crate::engine::field::wind_data::{REFERENCE, WIND_SPEED};
        let si = PgnDatabase::embedded(crate::engine::Units::Si);
        let wind = |v: EncodeValue| {
            si.encode_for(crate::engine::pgn::WIND_DATA)
                .push(WIND_SPEED, v)
                .unwrap()
                .build()
                .unwrap()
                .data
        };
        assert_eq!(wind(5.into()), wind(5.0.into()));
        let temperature = |v: EncodeValue| {
            si.encode_for(crate::engine::pgn::TEMPERATURE)
                .push(ACTUAL_TEMPERATURE, v)
                .unwrap()
                .build()
                .unwrap()
        };
        let frame = temperature(300.into());
        assert_eq!(frame.data, temperature(300.0.into()).data);
        let d = si.decode(&frame).unwrap();
        let got = d.field(ACTUAL_TEMPERATURE).and_then(|f| f.value.as_f64());
        assert!((got.unwrap() - 300.0).abs() < 1e-9, "{got:?}");
        // On a lookup the integer is the code.
        let frame = si
            .encode_for(crate::engine::pgn::WIND_DATA)
            .push(REFERENCE, 2)
            .unwrap()
            .build()
            .unwrap();
        let d = si.decode(&frame).unwrap();
        assert_eq!(
            d.field(REFERENCE).and_then(|f| f.value.as_str()),
            Some("Apparent")
        );
    }

    /// A signed field reaches the full negative end of its bits: NMEA 2000
    /// reserves sentinels at the top only, so -3276.8 A (raw -32768) is a
    /// value, and a step below it is refused.
    #[test]
    fn a_signed_field_takes_its_full_negative_end() {
        use crate::engine::field::battery_status::CURRENT;
        let si = PgnDatabase::embedded(crate::engine::Units::Si);
        let current = |a: f64| {
            si.encode_for(crate::engine::pgn::BATTERY_STATUS)
                .push(CURRENT, a)
                .and_then(|b| b.build())
        };
        let frame = current(-3276.8).unwrap();
        assert_eq!(&frame.data[3..5], &[0x00, 0x80]);
        let d = si.decode(&frame).unwrap();
        let got = d.field(CURRENT).and_then(|f| f.value.as_f64()).unwrap();
        assert!((got + 3276.8).abs() < 1e-9, "{got}");
        assert!(matches!(
            current(-3276.9),
            Err(EncodeError::ValueOutOfRange { .. })
        ));
    }

    /// A temperature sent as signed degrees Celsius is encoded from K or C,
    /// whichever the database is in, also below zero (canboat#1299).
    #[test]
    fn a_celsius_register_encodes_in_both_unit_systems() {
        use crate::engine::Units;
        use crate::engine::field::victron_ve_can_register::{REGISTER_ID, VALUE};
        for (units, value) in [(Units::Si, [268.15, 290.65]), (Units::Metric, [-5.0, 17.5])] {
            let db = PgnDatabase::embedded(units);
            for (value, raw) in value.into_iter().zip([-500i16, 1750]) {
                let frame = db
                    .encode_for(crate::engine::pgn::VICTRON_VE_CAN_REGISTER)
                    .push(REGISTER_ID, 0x2003)
                    .unwrap()
                    .push(VALUE, value)
                    .unwrap()
                    .build()
                    .unwrap();
                assert_eq!(frame.data[4..6], raw.to_le_bytes(), "{units:?}");
                let d = db.decode(&frame).unwrap();
                let got = d.field(VALUE).and_then(|f| f.value.as_f64()).unwrap();
                assert!((got - value).abs() < 1e-9, "{units:?}: {got}");
            }
        }
    }

    /// `Raw` writes the wire bits verbatim, a sentinel included, where an
    /// integer outside the field's range is refused like any number.
    #[test]
    fn raw_writes_the_wire_bits() {
        use crate::engine::field::temperature::{ACTUAL_TEMPERATURE, INSTANCE};
        let si = PgnDatabase::embedded(crate::engine::Units::Si);
        let b = || si.encode_for(crate::engine::pgn::TEMPERATURE);
        assert!(matches!(
            b().push(INSTANCE, 255),
            Err(EncodeError::ValueOutOfRange { .. })
        ));
        let frame = b()
            .push(INSTANCE, Raw(255))
            .unwrap()
            .push(ACTUAL_TEMPERATURE, Raw(0x7531))
            .unwrap()
            .build()
            .unwrap();
        assert_eq!(frame.data[1], 255);
        assert_eq!(&frame.data[3..5], &[0x31, 0x75]);
        // Wider than the field: masked to its width.
        let frame = b().push(INSTANCE, Raw(0x1_23)).unwrap().build().unwrap();
        assert_eq!(frame.data[1], 0x23);
    }

    /// An integer on an unscaled 64-bit field keeps every bit, beyond
    /// what an f64 holds.
    #[test]
    fn an_unscaled_integer_is_exact() {
        let f = FieldInfo {
            resolution: Some(1.0),
            range_min: None,
            range_max: None,
            ..db()
                .pgns()
                .flat_map(|p| p.fields)
                .find(|f| f.field_type == Some(FieldType::Number) && f.bit_length == Some(64))
                .copied()
                .unwrap()
        };
        let n = (1i64 << 60) + 1;
        assert_eq!(int_to_raw(&f, n).unwrap(), n);
    }

    #[test]
    fn format_message_spells_raw_explicitly() {
        use crate::engine::field::wind_data::{REFERENCE, WIND_SPEED};
        let speed = WIND_SPEED.field;
        assert_eq!(coerce_arg(speed, "5").unwrap(), EncodeValue::Int(5));
        assert_eq!(coerce_arg(speed, "0x5").unwrap(), EncodeValue::Int(5));
        assert_eq!(coerce_arg(speed, "5.0").unwrap(), EncodeValue::Number(5.0));
        assert_eq!(
            coerce_arg(speed, "raw:0xffff").unwrap(),
            EncodeValue::Raw(0xffff)
        );
        assert_eq!(coerce_arg(speed, "raw:500").unwrap(), EncodeValue::Raw(500));
        assert!(coerce_arg(speed, "raw:-1").is_err());
        assert_eq!(
            coerce_arg(REFERENCE.field, "2").unwrap(),
            EncodeValue::Int(2)
        );
    }

    #[test]
    fn iso_name_round_trips() {
        // A NAME with the top (arbitrary-address-capable) bit set exercises
        // the full u64 range that an i64 alone couldn't express.
        use crate::engine::field::simnet_data_source_selection::SOURCE;
        let name: u64 = 0xC078_8C00_E7E0_4364;
        let frame = db()
            .encode("simnetDataSourceSelection")
            .unwrap()
            .push(SOURCE, Raw(name))
            .unwrap()
            .build()
            .unwrap();
        let d = db().decode(&frame).unwrap();
        match d.field(SOURCE).map(|f| &f.value) {
            Some(crate::engine::FieldValue::IsoName { value, .. }) => assert_eq!(*value, name),
            other => panic!("expected iso name, got {other:?}"),
        }
    }

    #[test]
    fn simnet_key_value_encodes_key_and_value() {
        // PGN 130845 simnetKeyValue is a key/value PGN: the KEY is a
        // fixed 24-bit DYNAMIC_FIELD_KEY (an integer: the key code) and the VALUE
        // is a DYNAMIC_FIELD_VALUE whose bytes are written verbatim. This
        // is the frame merrimac sends to set Simrad display night mode
        // (key 9983, value 0x04).
        let frame = db()
            .encode("simnetKeyValue")
            .unwrap()
            .destination(255)
            .push_by_name("Address", EncodeValue::Int(255))
            .unwrap()
            .push_by_name("Instance", Raw(255))
            .unwrap()
            .push_by_name("Network Group", EncodeValue::Int(1))
            .unwrap()
            .push_by_name("Source", Raw(255))
            .unwrap()
            .push_by_name("Key", EncodeValue::Int(9983))
            .unwrap()
            .push_by_name("Operation", EncodeValue::Int(1))
            .unwrap()
            .push_by_name("Value", EncodeValue::Bytes(vec![0x04]))
            .unwrap()
            .build()
            .unwrap();
        assert_eq!(frame.pgn, 130845);
        // 6 header bytes (11+2+3+8+8+8+8 = 48 bits) + 3 key + 1 op + 1 value.
        assert_eq!(frame.data.len(), 11);
        // Manufacturer Code (match 1857) + Industry Code (match 4) auto-fill.
        // Key 9983 = 0x26FF, little-endian 24-bit at bytes 6..9.
        assert_eq!(&frame.data[6..9], &[0xff, 0x26, 0x00]);
        assert_eq!(frame.data[9], 0x01); // Operation = Set
        assert_eq!(frame.data[10], 0x04); // Value byte, verbatim
    }

    /// A 64-bit dynamic value takes every value its width holds, and no
    /// more: 2^63 unsigned is not capped, 2^64 is refused, as is 2^63
    /// signed, and a whole number past 2^53 stays exact.
    #[test]
    fn a_64_bit_dynamic_value_keeps_its_whole_range() {
        let entry = |signed| crate::engine::types::LookupFieldTypeValue {
            value: 0,
            name: "test",
            field_type: Some("NUMBER"),
            bits: Some(64),
            resolution: Some(1.0),
            unit: None,
            lookup_enumeration: None,
            lookup_bit_enumeration: None,
            signed,
            precision: 0,
            unit_offset: 0.0,
        };
        let b = db().encode("simnetKeyValue").unwrap();
        let f = b.pgn_info().fields.last().unwrap();
        let raw =
            |signed, x: f64| b.dynamic_raw(f, Some(&entry(signed)), 64, &EncodeValue::Number(x));
        assert_eq!(raw(false, 2f64.powi(63)).unwrap(), 1 << 63);
        assert!(raw(false, 2f64.powi(64)).is_err());
        assert!(raw(true, 2f64.powi(63)).is_err());
        assert_eq!(raw(true, -(2f64.powi(63))).unwrap(), 1 << 63);
        // A whole number past 2^53 keeps its low bit.
        let int = |signed, i: i64| b.dynamic_raw(f, Some(&entry(signed)), 64, &EncodeValue::Int(i));
        assert_eq!(int(false, (1 << 60) + 1).unwrap(), (1 << 60) + 1);
        assert_eq!(
            int(true, -(1 << 60) - 1).unwrap(),
            (-(1i64 << 60) - 1) as u64
        );
        assert!(int(false, -1).is_err());
        let narrow = |i: i64| b.dynamic_raw(f, Some(&entry(true)), 8, &EncodeValue::Int(i));
        assert_eq!(narrow(-128).unwrap(), 0x80);
        assert!(narrow(128).is_err());
    }

    /// A group function addressing a key/value record's value is an
    /// error, not a panic: its type comes from a key the group function
    /// does not set.
    #[test]
    fn a_group_function_for_a_key_value_value_is_an_error() {
        let mut b = db().encode("nmeaCommandGroupFunction").unwrap();
        b.push_by_name("PGN", EncodeValue::Pgn(130845)).unwrap();
        for (parameter, value) in [(1i64, 1857i64), (3, 4), (10, 5)] {
            let i = b.add_set_instance(1).unwrap();
            b.push_in_set(1, i, "Parameter", parameter).unwrap();
            b.push_in_set(1, i, "Value", value).unwrap();
        }
        let err = b.build().unwrap_err().to_string();
        assert!(err.contains("key/value value"), "{err}");
    }

    #[test]
    fn dynamic_field_value_takes_its_type_from_the_key() {
        // The value slot has no declared width: a value is sized and
        // scaled by what the key resolves to (canboat#1114), here
        // Timezone offset, a signed 16-bit duration in 60 s steps.
        let mut b = db().encode("simnetKeyValue").unwrap();
        b.push_by_name("Key", EncodeValue::Lookup("Timezone offset".into()))
            .unwrap();
        b.push_by_name("Value", EncodeValue::Number(-3600.0))
            .unwrap();
        let data = b.build().unwrap().data.to_vec();
        assert_eq!(
            data[data.len() - 2..],
            [0xc4, 0xff],
            "-60 in 16 bits: {data:02x?}"
        );

        // Without a key there is nothing to size it with.
        let mut b = db().encode("simnetKeyValue").unwrap();
        b.push_by_name("Value", EncodeValue::Int(4)).unwrap();
        assert!(b.build().is_err());
    }

    /// A key/value text takes the width of the record's length (#1234).
    #[test]
    fn dynamic_text_round_trips() {
        use crate::engine::field::simnet_parameter_set::{KEY, LENGTH, VALUE};
        for text in ["ENGINE", "1234567890", "10"] {
            let frame = db()
                .encode_for(crate::engine::pgn::SIMNET_PARAMETER_SET)
                .push(KEY, EncodeValue::Lookup("Steering profile name".into()))
                .unwrap()
                .push(LENGTH, 10)
                .unwrap()
                .push(VALUE, text)
                .unwrap()
                .build()
                .unwrap();
            assert_eq!(frame.data.len(), 21, "{text}");
            let mut wire = [0u8; 10];
            wire[..text.len()].copy_from_slice(text.as_bytes());
            assert_eq!(frame.data[11..], wire, "{text}");
            let d = db().decode(&frame).unwrap();
            let got = d.field(VALUE).and_then(|f| f.value.as_str());
            assert_eq!(got, Some(text));
        }
    }

    #[test]
    fn dynamic_group_function_field_is_a_clear_error() {
        // The 126208 group-function dynamic types can't be defaulted in
        // isolation; an unset one inside a staged parameter pair is a
        // descriptive error, not wrong bytes.
        let mut b = db().encode("nmeaRequestGroupFunction").unwrap();
        b.add_set_instance(1).unwrap();
        let err = b.build();
        assert!(
            matches!(err, Err(EncodeError::NotFixedLength(_))),
            "got {err:?}"
        );
    }

    #[test]
    fn zero_instance_repeating_pgn_builds_with_zero_count() {
        // A bare group-function request is a legitimate zero-parameter
        // message: the repeating set is absent from the payload and the
        // count field auto-fills with 0 (a real count, not
        // "unavailable"). The repeating fields' dynamic widths never
        // come into play.
        let frame = db()
            .encode("nmeaRequestGroupFunction")
            .unwrap()
            .build()
            .unwrap();
        assert_eq!(frame.pgn, 126208);
        let decoded = db().decode(&frame).unwrap();
        match &decoded
            .field_by_name("Number of Parameters")
            .expect("count field decoded")
            .value
        {
            crate::engine::FieldValue::Integer(n) => assert_eq!(*n, 0),
            crate::engine::FieldValue::Number(x) => assert_eq!(*x, 0.0),
            other => panic!("count: expected a number, got {other:?}"),
        }
    }

    /// A 126208 Write Fields commanding `pgn`, with one selection pair
    /// and one parameter, header fields left to the caller.
    fn write_fields(pgn: u32) -> PgnBuilder {
        let mut b = db().encode("nmeaWriteFieldsGroupFunction").unwrap();
        b.push_by_name("PGN", EncodeValue::Pgn(pgn)).unwrap();
        b.push_by_name("Unique ID", 0i64).unwrap();
        b
    }

    /// In a Write Fields the new values follow the selection, so a
    /// selection value for the catch-all's Data does not end the message
    /// when there are any: it is refused, not written short.
    #[test]
    fn a_catch_all_selection_before_new_values_is_refused() {
        let build = |with_value: bool| {
            let mut b = write_fields(130824);
            b.push_by_name("Manufacturer Code", 137i64).unwrap();
            b.push_by_name("Industry Code", 4i64).unwrap();
            let i = b.add_set_instance(1).unwrap();
            b.push_in_set(1, i, "selectionParameter", Raw(4)).unwrap();
            b.push_in_set(1, i, "selectionValue", EncodeValue::Text("00 05".into()))
                .unwrap();
            if with_value {
                let i = b.add_set_instance(2).unwrap();
                b.push_in_set(2, i, "parameter", Raw(4)).unwrap();
                b.push_in_set(2, i, "value", EncodeValue::Text("06".into()))
                    .unwrap();
            }
            b.build()
        };
        assert!(build(false).is_ok(), "{:?}", build(false));
        let err = build(true).unwrap_err().to_string();
        assert!(err.contains("must be the last parameter"), "{err}");
    }

    #[test]
    fn group_function_header_is_left_out_for_a_standard_pgn() {
        // A Write Fields for PGN 127508 (not proprietary) has no
        // Manufacturer Code / Industry Code header; writing one shifts
        // every later field by two bytes. Captured as
        // 05 14f201 00 01 01 [01 01] 66 [01 05] (canboat#1002).
        let mut b = write_fields(127508);
        let i = b.add_set_instance(1).unwrap();
        b.push_in_set(1, i, "selectionParameter", Raw(1)).unwrap();
        b.push_in_set(1, i, "selectionValue", Raw(0x66)).unwrap();
        let i = b.add_set_instance(2).unwrap();
        b.push_in_set(2, i, "parameter", Raw(1)).unwrap();
        b.push_in_set(2, i, "value", Raw(5)).unwrap();
        let frame = b.build().unwrap();
        assert_eq!(
            frame.data.as_slice(),
            &[
                0x05, 0x14, 0xf2, 0x01, 0x00, 0x01, 0x01, 0x01, 0x66, 0x01, 0x05
            ]
        );
    }

    #[test]
    fn group_function_header_is_written_for_a_proprietary_pgn() {
        // Furuno's 130845: the header follows the commanded PGN, its
        // Reserved bits all ones -- the bytes the C decodes as
        // Manufacturer Code = Furuno, Industry Code = Marine.
        let mut b = write_fields(130845);
        b.push_by_name("Manufacturer Code", Raw(1855)).unwrap();
        b.push_by_name("Industry Code", Raw(4)).unwrap();
        let frame = b.build().unwrap();
        assert_eq!(
            frame.data.as_slice(),
            &[0x05, 0x1d, 0xff, 0x01, 0x3f, 0x9f, 0x00, 0x00, 0x00]
        );
        let decoded = db().decode(&frame).unwrap();
        assert!(matches!(
            decoded.field_by_name("Manufacturer Code").map(|f| &f.value),
            Some(crate::engine::FieldValue::Lookup { value: 1855, .. })
        ));
    }

    #[test]
    fn group_function_header_must_match_the_commanded_pgn() {
        // Proprietary, but no Manufacturer Code: refused, not sent as
        // "not available".
        let mut b = write_fields(130845);
        b.push_by_name("Industry Code", Raw(4)).unwrap();
        assert_eq!(
            b.build().unwrap_err(),
            EncodeError::ProprietaryHeader {
                field: "Manufacturer Code",
                target_pgn: Some(130845),
                proprietary: true,
            }
        );
        // Standard, but given a header: refused rather than dropped.
        let mut b = write_fields(127508);
        b.push_by_name("Manufacturer Code", Raw(1855)).unwrap();
        assert_eq!(
            b.build().unwrap_err(),
            EncodeError::ProprietaryHeader {
                field: "Manufacturer Code",
                target_pgn: Some(127508),
                proprietary: false,
            }
        );
    }
}
