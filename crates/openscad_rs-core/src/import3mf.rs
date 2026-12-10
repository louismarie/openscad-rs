use crate::error::{ScadError, ScadResult};
use crate::math::{Mat4, Vec3};
use crate::mesh::{merge_many_meshes, weld_mesh, TriangleMesh};
use std::collections::BTreeMap;

pub(crate) const MAX_3MF_ARCHIVE_BYTES: usize = 32 * 1024 * 1024;
const MAX_3MF_ENTRIES: usize = 512;
const MAX_3MF_ENTRY_BYTES: usize = 32 * 1024 * 1024;
const MAX_3MF_TOTAL_BYTES: usize = 64 * 1024 * 1024;
const MAX_3MF_COMPRESSION_RATIO: usize = 100;
const RATIO_CHECK_MIN_BYTES: usize = 256 * 1024;
pub(crate) const MAX_3MF_VERTICES: usize = 1_000_000;
pub(crate) const MAX_3MF_TRIANGLES: usize = 1_000_000;
pub(crate) const MAX_3MF_COMPONENT_DEPTH: usize = 32;

/// Parse a 3MF (OPC ZIP + XML) archive byte buffer into a welded [`TriangleMesh`].
///
/// Supports both uncompressed (`STORE`, method 0) and compressed (`DEFLATE`, method 8)
/// ZIP entries, OPC relationship resolution (`_rels/.rels`), `<basematerials>` colors,
/// `<components>` hierarchies, affine `transform` matrices, and `<model unit="...">` scaling.
///
/// Enforces strict zip-bomb guards (archive size, entry count, streaming uncompressed output
/// cap, compression ratio cap), internal ZIP/OPC path-confinement checks, CRC32 verification,
/// and component recursion depth limits.
pub fn import_3mf(bytes: &[u8]) -> ScadResult<TriangleMesh> {
    if bytes.is_empty() {
        return Err(ScadError::ExportError("empty 3MF archive".to_string()));
    }
    if bytes.len() > MAX_3MF_ARCHIVE_BYTES {
        return Err(ScadError::LimitExceeded(format!(
            "3MF archive size {} exceeds safety limit ({MAX_3MF_ARCHIVE_BYTES} bytes)",
            bytes.len()
        )));
    }

    let entries = extract_zip_entries(bytes)?;
    let model_path = resolve_3mf_model_path(&entries)?;
    let model_bytes = entries.get(&model_path).ok_or_else(|| {
        ScadError::ExportError(format!(
            "3MF model entry '{model_path}' not found in archive"
        ))
    })?;
    let xml = std::str::from_utf8(model_bytes)
        .map_err(|_| ScadError::ExportError("3MF model XML is not valid UTF-8".to_string()))?;

    parse_3mf_model_xml(xml)
}

/// Pure-Rust IEEE 802.3 CRC32 (tableless deterministic computation).
fn crc32_ieee(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &byte in data {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            if (crc & 1) != 0 {
                crc = (crc >> 1) ^ 0xEDB8_8320;
            } else {
                crc >>= 1;
            }
        }
    }
    !crc
}

fn read_u16_le(bytes: &[u8], offset: usize) -> ScadResult<u16> {
    let end = offset
        .checked_add(2)
        .ok_or_else(|| ScadError::ExportError("offset overflow reading u16".to_string()))?;
    let arr: [u8; 2] = bytes
        .get(offset..end)
        .and_then(|s| s.try_into().ok())
        .ok_or_else(|| ScadError::ExportError("unexpected EOF reading 3MF u16".to_string()))?;
    Ok(u16::from_le_bytes(arr))
}

fn read_u32_le(bytes: &[u8], offset: usize) -> ScadResult<u32> {
    let end = offset
        .checked_add(4)
        .ok_or_else(|| ScadError::ExportError("offset overflow reading u32".to_string()))?;
    let arr: [u8; 4] = bytes
        .get(offset..end)
        .and_then(|s| s.try_into().ok())
        .ok_or_else(|| ScadError::ExportError("unexpected EOF reading 3MF u32".to_string()))?;
    Ok(u32::from_le_bytes(arr))
}

fn read_u64_le(bytes: &[u8], offset: usize) -> ScadResult<u64> {
    let end = offset
        .checked_add(8)
        .ok_or_else(|| ScadError::ExportError("offset overflow reading u64".to_string()))?;
    let arr: [u8; 8] = bytes
        .get(offset..end)
        .and_then(|s| s.try_into().ok())
        .ok_or_else(|| ScadError::ExportError("unexpected EOF reading 3MF u64".to_string()))?;
    Ok(u64::from_le_bytes(arr))
}

fn parse_zip64_extra(
    extra: &[u8],
    need_uncomp: bool,
    need_comp: bool,
    need_offset: bool,
) -> ScadResult<(Option<usize>, Option<usize>, Option<usize>)> {
    let mut i = 0usize;
    while i + 4 <= extra.len() {
        let header_id = read_u16_le(extra, i)?;
        let data_size = usize::from(read_u16_le(extra, i + 2)?);
        let data_start = i + 4;
        let data_end = data_start
            .checked_add(data_size)
            .ok_or_else(|| ScadError::ExportError("ZIP64 extra field overflow".to_string()))?;
        if data_end > extra.len() {
            break;
        }
        if header_id == 0x0001 {
            let mut cur = data_start;
            let uncomp = if need_uncomp {
                let v = read_u64_le(extra, cur)?;
                cur += 8;
                Some(usize::try_from(v).map_err(|_| {
                    ScadError::LimitExceeded("3MF ZIP64 uncompressed size overflow".to_string())
                })?)
            } else {
                None
            };
            let comp = if need_comp {
                let v = read_u64_le(extra, cur)?;
                cur += 8;
                Some(usize::try_from(v).map_err(|_| {
                    ScadError::LimitExceeded("3MF ZIP64 compressed size overflow".to_string())
                })?)
            } else {
                None
            };
            let local_off = if need_offset {
                let v = read_u64_le(extra, cur)?;
                Some(usize::try_from(v).map_err(|_| {
                    ScadError::LimitExceeded("3MF ZIP64 local offset overflow".to_string())
                })?)
            } else {
                None
            };
            return Ok((uncomp, comp, local_off));
        }
        i = data_end;
    }
    Ok((None, None, None))
}

/// Validate a ZIP/OPC internal entry path against traversal, absolute paths, and NUL/drive escapes.
fn validate_archive_entry_path(raw: &str, allow_leading_slash: bool) -> ScadResult<String> {
    if raw.is_empty() || raw.contains('\0') || raw.contains('\\') {
        return Err(ScadError::PathViolation(format!(
            "3MF archive entry path '{raw}' violates path confinement"
        )));
    }
    let normalized = if allow_leading_slash {
        raw.strip_prefix('/').unwrap_or(raw)
    } else {
        if raw.starts_with('/') {
            return Err(ScadError::PathViolation(format!(
                "3MF archive entry path '{raw}' must not be absolute"
            )));
        }
        raw
    };
    if normalized.is_empty() || normalized.starts_with('/') {
        return Err(ScadError::PathViolation(format!(
            "3MF archive entry path '{raw}' is invalid"
        )));
    }
    for seg in normalized.split('/') {
        if seg.is_empty() || seg == "." || seg == ".." || seg.contains(':') {
            return Err(ScadError::PathViolation(format!(
                "3MF archive entry path '{raw}' violates path confinement"
            )));
        }
    }
    Ok(normalized.to_string())
}

/// Extract and CRC32-verify all entries from a ZIP archive using its Central Directory,
/// supporting STORE (0) and DEFLATE (8) with strict zip-bomb guards.
pub(crate) fn extract_zip_entries(bytes: &[u8]) -> ScadResult<BTreeMap<String, Vec<u8>>> {
    if bytes.len() < 22 {
        return Err(ScadError::ExportError(
            "3MF archive too short to be a valid ZIP".to_string(),
        ));
    }

    // Locate End of Central Directory (EOCD) record scanning backwards.
    let min_eocd_pos = bytes.len().saturating_sub(22 + 65_535);
    let mut eocd_pos: Option<usize> = None;
    let mut scan = bytes.len() - 22;
    loop {
        if read_u32_le(bytes, scan).ok() == Some(0x0605_4B50) {
            let comment_len = usize::from(read_u16_le(bytes, scan + 20)?);
            if scan + 22 + comment_len == bytes.len() {
                eocd_pos = Some(scan);
                break;
            }
        }
        if scan == min_eocd_pos {
            break;
        }
        scan -= 1;
    }
    let eocd = eocd_pos.ok_or_else(|| {
        ScadError::ExportError("invalid 3MF ZIP: missing End of Central Directory".to_string())
    })?;

    let mut total_entries = usize::from(read_u16_le(bytes, eocd + 10)?);
    let mut cd_size = read_u32_le(bytes, eocd + 12)? as usize;
    let mut cd_offset = read_u32_le(bytes, eocd + 16)? as usize;

    // Resolve ZIP64 End of Central Directory (used unconditionally by lib3mf / OpenSCAD).
    if eocd >= 20 && read_u32_le(bytes, eocd - 20).ok() == Some(0x0706_4B50) {
        let z64_off_u64 = read_u64_le(bytes, eocd - 12)?;
        let z64_off = usize::try_from(z64_off_u64)
            .map_err(|_| ScadError::ExportError("3MF ZIP64 EOCD offset overflow".to_string()))?;
        if z64_off + 56 <= bytes.len() && read_u32_le(bytes, z64_off)? == 0x0606_4B50 {
            let z64_entries = read_u64_le(bytes, z64_off + 32)?;
            let z64_cd_size = read_u64_le(bytes, z64_off + 40)?;
            let z64_cd_off = read_u64_le(bytes, z64_off + 48)?;
            total_entries = usize::try_from(z64_entries)
                .map_err(|_| ScadError::LimitExceeded("3MF ZIP64 entry count overflow".into()))?;
            cd_size = usize::try_from(z64_cd_size)
                .map_err(|_| ScadError::LimitExceeded("3MF ZIP64 CD size overflow".into()))?;
            cd_offset = usize::try_from(z64_cd_off)
                .map_err(|_| ScadError::ExportError("3MF ZIP64 CD offset overflow".into()))?;
        }
    }

    if total_entries > MAX_3MF_ENTRIES {
        return Err(ScadError::LimitExceeded(format!(
            "3MF archive contains {total_entries} entries (limit {MAX_3MF_ENTRIES})"
        )));
    }
    let cd_end = cd_offset.checked_add(cd_size).ok_or_else(|| {
        ScadError::ExportError("3MF central directory offset overflow".to_string())
    })?;
    if cd_end > bytes.len() {
        return Err(ScadError::ExportError(
            "3MF central directory extends past EOF".to_string(),
        ));
    }

    let mut entries: BTreeMap<String, Vec<u8>> = BTreeMap::new();
    let mut total_uncompressed = 0usize;
    let mut pos = cd_offset;

    for _ in 0..total_entries {
        if pos + 46 > cd_end {
            return Err(ScadError::ExportError(
                "truncated 3MF central directory entry".to_string(),
            ));
        }
        let sig = read_u32_le(bytes, pos)?;
        if sig != 0x0201_4B50 {
            return Err(ScadError::ExportError(format!(
                "invalid central directory signature 0x{sig:08x}"
            )));
        }

        let method = read_u16_le(bytes, pos + 10)?;
        let expected_crc = read_u32_le(bytes, pos + 16)?;
        let raw_comp_size = read_u32_le(bytes, pos + 20)?;
        let raw_uncomp_size = read_u32_le(bytes, pos + 24)?;
        let name_len = usize::from(read_u16_le(bytes, pos + 28)?);
        let extra_len = usize::from(read_u16_le(bytes, pos + 30)?);
        let comment_len = usize::from(read_u16_le(bytes, pos + 32)?);
        let raw_local_offset = read_u32_le(bytes, pos + 42)?;

        let name_start = pos + 46;
        let name_end = name_start
            .checked_add(name_len)
            .ok_or_else(|| ScadError::ExportError("ZIP entry name overflow".to_string()))?;
        let extra_end = name_end
            .checked_add(extra_len)
            .ok_or_else(|| ScadError::ExportError("ZIP entry extra overflow".to_string()))?;
        let next_pos = extra_end
            .checked_add(comment_len)
            .ok_or_else(|| ScadError::ExportError("ZIP entry length overflow".to_string()))?;
        if next_pos > cd_end {
            return Err(ScadError::ExportError(
                "truncated 3MF central directory variable fields".to_string(),
            ));
        }

        let mut comp_size = raw_comp_size as usize;
        let mut declared_uncomp = raw_uncomp_size as usize;
        let mut local_offset = raw_local_offset as usize;
        if raw_uncomp_size == u32::MAX || raw_comp_size == u32::MAX || raw_local_offset == u32::MAX
        {
            let extra_slice = bytes.get(name_end..extra_end).unwrap_or(&[]);
            let (z_uncomp, z_comp, z_off) = parse_zip64_extra(
                extra_slice,
                raw_uncomp_size == u32::MAX,
                raw_comp_size == u32::MAX,
                raw_local_offset == u32::MAX,
            )?;
            if let Some(u) = z_uncomp {
                declared_uncomp = u;
            }
            if let Some(c) = z_comp {
                comp_size = c;
            }
            if let Some(o) = z_off {
                local_offset = o;
            }
        }

        let name_raw = bytes
            .get(name_start..name_end)
            .ok_or_else(|| ScadError::ExportError("truncated ZIP entry name".to_string()))?;
        let name_str = std::str::from_utf8(name_raw)
            .map_err(|_| ScadError::ExportError("non-UTF-8 entry name in 3MF".to_string()))?;
        pos = next_pos;

        // Skip directory entries safely after validating path confinement.
        if name_str.ends_with('/') {
            let trimmed = name_str.trim_end_matches('/');
            if !trimmed.is_empty() {
                let _ = validate_archive_entry_path(trimmed, false)?;
            }
            continue;
        }
        let clean_name = validate_archive_entry_path(name_str, false)?;

        // Pre-decompression zip-bomb checks against declared header sizes.
        if declared_uncomp > MAX_3MF_ENTRY_BYTES {
            return Err(ScadError::LimitExceeded(format!(
                "3MF zip bomb rejected: entry '{clean_name}' uncompressed size {declared_uncomp} exceeds limit"
            )));
        }
        if total_uncompressed.saturating_add(declared_uncomp) > MAX_3MF_TOTAL_BYTES {
            return Err(ScadError::LimitExceeded(
                "3MF zip bomb rejected: cumulative uncompressed size exceeds limit".to_string(),
            ));
        }
        if declared_uncomp > RATIO_CHECK_MIN_BYTES
            && declared_uncomp > comp_size.max(1).saturating_mul(MAX_3MF_COMPRESSION_RATIO)
        {
            return Err(ScadError::LimitExceeded(format!(
                "3MF zip bomb rejected: entry '{clean_name}' compression ratio exceeds {MAX_3MF_COMPRESSION_RATIO}x"
            )));
        }

        // Read local file header to locate compressed payload.
        if local_offset + 30 > bytes.len() {
            return Err(ScadError::ExportError(
                "3MF local file header extends past EOF".to_string(),
            ));
        }
        let local_sig = read_u32_le(bytes, local_offset)?;
        if local_sig != 0x0403_4B50 {
            return Err(ScadError::ExportError(format!(
                "invalid 3MF local header signature 0x{local_sig:08x}"
            )));
        }
        let local_name_len = usize::from(read_u16_le(bytes, local_offset + 26)?);
        let local_extra_len = usize::from(read_u16_le(bytes, local_offset + 28)?);
        let data_start = local_offset
            .checked_add(30)
            .and_then(|v| v.checked_add(local_name_len))
            .and_then(|v| v.checked_add(local_extra_len))
            .ok_or_else(|| ScadError::ExportError("3MF local data offset overflow".to_string()))?;
        let data_end = data_start
            .checked_add(comp_size)
            .ok_or_else(|| ScadError::ExportError("3MF compressed data overflow".to_string()))?;
        let comp_slice = bytes.get(data_start..data_end).ok_or_else(|| {
            ScadError::ExportError(format!("truncated payload for 3MF entry '{clean_name}'"))
        })?;

        let remaining_budget = MAX_3MF_TOTAL_BYTES.saturating_sub(total_uncompressed);
        let entry_cap = MAX_3MF_ENTRY_BYTES.min(remaining_budget);

        let payload = match method {
            0 => {
                if comp_size != declared_uncomp {
                    return Err(ScadError::ExportError(format!(
                        "3MF STORE entry '{clean_name}' size mismatch"
                    )));
                }
                if comp_slice.len() > entry_cap {
                    return Err(ScadError::LimitExceeded(
                        "3MF zip bomb rejected: entry size exceeds budget".to_string(),
                    ));
                }
                comp_slice.to_vec()
            }
            8 => {
                // Enforce streaming ratio cap even if header declared_uncomp was forged.
                let ratio_cap = comp_size
                    .max(1)
                    .saturating_mul(MAX_3MF_COMPRESSION_RATIO)
                    .max(RATIO_CHECK_MIN_BYTES);
                let stream_cap = entry_cap.min(ratio_cap);
                inflate_raw(comp_slice, stream_cap)?
            }
            other => {
                return Err(ScadError::ExportError(format!(
                    "unsupported ZIP compression method {other} in 3MF entry '{clean_name}'"
                )));
            }
        };

        let actual_crc = crc32_ieee(&payload);
        if actual_crc != expected_crc {
            return Err(ScadError::ExportError(format!(
                "CRC32 mismatch in 3MF entry '{clean_name}' (expected 0x{expected_crc:08x}, got 0x{actual_crc:08x})"
            )));
        }

        total_uncompressed = total_uncompressed.saturating_add(payload.len());
        entries.insert(clean_name, payload);
    }

    Ok(entries)
}

// ---------------------------------------------------------------------------
// Pure-Rust RFC 1951 DEFLATE (raw inflate) decoder with strict streaming cap
// ---------------------------------------------------------------------------

struct BitReader<'a> {
    data: &'a [u8],
    byte_pos: usize,
    bit_buf: u64,
    bit_cnt: u32,
}

impl<'a> BitReader<'a> {
    fn new(data: &'a [u8]) -> Self {
        Self {
            data,
            byte_pos: 0,
            bit_buf: 0,
            bit_cnt: 0,
        }
    }

    fn ensure_bits(&mut self, n: u32) -> ScadResult<()> {
        while self.bit_cnt < n {
            let Some(&b) = self.data.get(self.byte_pos) else {
                return Err(ScadError::ExportError(
                    "unexpected EOF in 3MF DEFLATE stream".to_string(),
                ));
            };
            self.byte_pos += 1;
            self.bit_buf |= u64::from(b) << self.bit_cnt;
            self.bit_cnt += 8;
        }
        Ok(())
    }

    fn read_bits(&mut self, n: u32) -> ScadResult<u32> {
        if n == 0 {
            return Ok(0);
        }
        self.ensure_bits(n)?;
        let val = (self.bit_buf & ((1u64 << n) - 1)) as u32;
        self.bit_buf >>= n;
        self.bit_cnt -= n;
        Ok(val)
    }

    fn align_to_byte(&mut self) {
        let discard = self.bit_cnt & 7;
        self.bit_buf >>= discard;
        self.bit_cnt -= discard;
    }

    fn read_u16_aligned(&mut self) -> ScadResult<u16> {
        let lo = self.read_bits(8)? as u16;
        let hi = self.read_bits(8)? as u16;
        Ok(lo | (hi << 8))
    }

    fn read_exact_bytes(
        &mut self,
        count: usize,
        out: &mut Vec<u8>,
        max_out: usize,
    ) -> ScadResult<()> {
        if out.len().saturating_add(count) > max_out {
            return Err(ScadError::LimitExceeded(
                "3MF zip bomb rejected: DEFLATE uncompressed output exceeds safety limit"
                    .to_string(),
            ));
        }
        let mut remaining = count;
        while remaining > 0 && self.bit_cnt >= 8 {
            out.push((self.bit_buf & 0xFF) as u8);
            self.bit_buf >>= 8;
            self.bit_cnt -= 8;
            remaining -= 1;
        }
        if remaining > 0 {
            let end = self.byte_pos.checked_add(remaining).ok_or_else(|| {
                ScadError::ExportError("DEFLATE stored block overflow".to_string())
            })?;
            let slice = self.data.get(self.byte_pos..end).ok_or_else(|| {
                ScadError::ExportError("truncated DEFLATE stored block".to_string())
            })?;
            out.extend_from_slice(slice);
            self.byte_pos = end;
        }
        Ok(())
    }
}

struct HuffmanTree {
    counts: [u16; 16],
    symbols: Vec<u16>,
    max_bits: usize,
}

impl HuffmanTree {
    fn from_lengths(lengths: &[u8]) -> ScadResult<Self> {
        let mut counts = [0u16; 16];
        let mut max_bits = 0usize;
        for &len in lengths {
            let l = usize::from(len);
            if l > 15 {
                return Err(ScadError::ExportError(
                    "invalid Huffman code length (>15) in 3MF DEFLATE".to_string(),
                ));
            }
            if l > 0 {
                if let Some(slot) = counts.get_mut(l) {
                    *slot = slot.saturating_add(1);
                }
                if l > max_bits {
                    max_bits = l;
                }
            }
        }

        let mut offsets = [0usize; 16];
        let mut total = 0usize;
        for bits in 1..=15 {
            if let Some(slot) = offsets.get_mut(bits) {
                *slot = total;
            }
            total += usize::from(counts.get(bits).copied().unwrap_or(0));
        }

        // Validate Kraft inequality (allow empty or single-symbol distance trees).
        if max_bits > 0 {
            let mut left: i32 = 1;
            for bits in 1..=max_bits {
                left <<= 1;
                left -= i32::from(counts.get(bits).copied().unwrap_or(0));
                if left < 0 {
                    return Err(ScadError::ExportError(
                        "oversubscribed Huffman tree in 3MF DEFLATE".to_string(),
                    ));
                }
            }
        }

        let mut symbols = vec![0u16; total];
        for (sym, &len) in lengths.iter().enumerate() {
            let l = usize::from(len);
            if l > 0 {
                if let Some(off) = offsets.get_mut(l) {
                    if let Some(dst) = symbols.get_mut(*off) {
                        *dst = sym as u16;
                    }
                    *off += 1;
                }
            }
        }

        Ok(Self {
            counts,
            symbols,
            max_bits,
        })
    }

    fn decode(&self, reader: &mut BitReader<'_>) -> ScadResult<u16> {
        let mut code: i32 = 0;
        let mut first: i32 = 0;
        let mut index: usize = 0;
        for len in 1..=self.max_bits {
            let bit = reader.read_bits(1)? as i32;
            code |= bit;
            let count = i32::from(self.counts.get(len).copied().unwrap_or(0));
            if code - count < first {
                let sym_idx = index + (code - first) as usize;
                return self.symbols.get(sym_idx).copied().ok_or_else(|| {
                    ScadError::ExportError("invalid Huffman symbol lookup in 3MF".to_string())
                });
            }
            index += count as usize;
            first = (first + count) << 1;
            code <<= 1;
        }
        Err(ScadError::ExportError(
            "invalid Huffman code in 3MF DEFLATE stream".to_string(),
        ))
    }
}

fn fixed_huffman_trees() -> ScadResult<(HuffmanTree, HuffmanTree)> {
    let mut lit_lens = [0u8; 288];
    for (i, slot) in lit_lens.iter_mut().enumerate() {
        *slot = if i <= 143 {
            8
        } else if i <= 255 {
            9
        } else if i <= 279 {
            7
        } else {
            8
        };
    }
    let dist_lens = [5u8; 32];
    Ok((
        HuffmanTree::from_lengths(&lit_lens)?,
        HuffmanTree::from_lengths(&dist_lens)?,
    ))
}

fn dynamic_huffman_trees(reader: &mut BitReader<'_>) -> ScadResult<(HuffmanTree, HuffmanTree)> {
    const CL_ORDER: [usize; 19] = [
        16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15,
    ];
    let hlit = (reader.read_bits(5)? as usize) + 257;
    let hdist = (reader.read_bits(5)? as usize) + 1;
    let hclen = (reader.read_bits(4)? as usize) + 4;
    if hlit > 286 || hdist > 30 {
        return Err(ScadError::ExportError(
            "invalid dynamic Huffman header counts in 3MF DEFLATE".to_string(),
        ));
    }

    let mut cl_lens = [0u8; 19];
    for &idx in CL_ORDER.iter().take(hclen) {
        if let Some(slot) = cl_lens.get_mut(idx) {
            *slot = reader.read_bits(3)? as u8;
        }
    }
    let cl_tree = HuffmanTree::from_lengths(&cl_lens)?;

    let total = hlit + hdist;
    let mut lengths = Vec::with_capacity(total);
    while lengths.len() < total {
        let sym = cl_tree.decode(reader)?;
        match sym {
            0..=15 => lengths.push(sym as u8),
            16 => {
                let prev = *lengths.last().ok_or_else(|| {
                    ScadError::ExportError("DEFLATE repeat code 16 with no previous length".into())
                })?;
                let repeat = (reader.read_bits(2)? as usize) + 3;
                if lengths.len() + repeat > total {
                    return Err(ScadError::ExportError(
                        "DEFLATE code length repeat overflow".to_string(),
                    ));
                }
                lengths.resize(lengths.len() + repeat, prev);
            }
            17 => {
                let repeat = (reader.read_bits(3)? as usize) + 3;
                if lengths.len() + repeat > total {
                    return Err(ScadError::ExportError(
                        "DEFLATE zero repeat 17 overflow".to_string(),
                    ));
                }
                lengths.resize(lengths.len() + repeat, 0);
            }
            18 => {
                let repeat = (reader.read_bits(7)? as usize) + 11;
                if lengths.len() + repeat > total {
                    return Err(ScadError::ExportError(
                        "DEFLATE zero repeat 18 overflow".to_string(),
                    ));
                }
                lengths.resize(lengths.len() + repeat, 0);
            }
            _ => {
                return Err(ScadError::ExportError(
                    "invalid code-length symbol in 3MF DEFLATE".to_string(),
                ));
            }
        }
    }

    let lit_slice = lengths
        .get(..hlit)
        .ok_or_else(|| ScadError::ExportError("DEFLATE literal lengths slice error".into()))?;
    let dist_slice = lengths
        .get(hlit..)
        .ok_or_else(|| ScadError::ExportError("DEFLATE distance lengths slice error".into()))?;
    Ok((
        HuffmanTree::from_lengths(lit_slice)?,
        HuffmanTree::from_lengths(dist_slice)?,
    ))
}

pub(crate) fn inflate_raw(data: &[u8], max_out: usize) -> ScadResult<Vec<u8>> {
    const LEN_BASE: [usize; 29] = [
        3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115,
        131, 163, 195, 227, 258,
    ];
    const LEN_EXTRA: [u32; 29] = [
        0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0,
    ];
    const DIST_BASE: [usize; 30] = [
        1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537,
        2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577,
    ];
    const DIST_EXTRA: [u32; 30] = [
        0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12,
        13, 13,
    ];

    let mut reader = BitReader::new(data);
    let mut out: Vec<u8> = Vec::with_capacity(data.len().min(max_out));

    loop {
        let bfinal = reader.read_bits(1)?;
        let btype = reader.read_bits(2)?;

        match btype {
            0 => {
                reader.align_to_byte();
                let len = reader.read_u16_aligned()?;
                let nlen = reader.read_u16_aligned()?;
                if len != !nlen {
                    return Err(ScadError::ExportError(
                        "corrupt stored block length in 3MF DEFLATE".to_string(),
                    ));
                }
                reader.read_exact_bytes(usize::from(len), &mut out, max_out)?;
            }
            1 | 2 => {
                let (lit_tree, dist_tree) = if btype == 1 {
                    fixed_huffman_trees()?
                } else {
                    dynamic_huffman_trees(&mut reader)?
                };
                loop {
                    let sym = lit_tree.decode(&mut reader)?;
                    if sym < 256 {
                        if out.len() >= max_out {
                            return Err(ScadError::LimitExceeded(
                                "3MF zip bomb rejected: DEFLATE output exceeds safety limit"
                                    .to_string(),
                            ));
                        }
                        out.push(sym as u8);
                    } else if sym == 256 {
                        break;
                    } else if sym <= 285 {
                        let li = usize::from(sym - 257);
                        let (Some(&base_len), Some(&extra_l)) =
                            (LEN_BASE.get(li), LEN_EXTRA.get(li))
                        else {
                            return Err(ScadError::ExportError(
                                "invalid DEFLATE length symbol".to_string(),
                            ));
                        };
                        let length = base_len + (reader.read_bits(extra_l)? as usize);

                        let dsym = dist_tree.decode(&mut reader)? as usize;
                        let (Some(&base_dist), Some(&extra_d)) =
                            (DIST_BASE.get(dsym), DIST_EXTRA.get(dsym))
                        else {
                            return Err(ScadError::ExportError(
                                "invalid DEFLATE distance symbol".to_string(),
                            ));
                        };
                        let dist = base_dist + (reader.read_bits(extra_d)? as usize);
                        if dist == 0 || dist > out.len() {
                            return Err(ScadError::ExportError(
                                "invalid DEFLATE back-reference distance".to_string(),
                            ));
                        }
                        if out.len().saturating_add(length) > max_out {
                            return Err(ScadError::LimitExceeded(
                                "3MF zip bomb rejected: DEFLATE output exceeds safety limit"
                                    .to_string(),
                            ));
                        }
                        for _ in 0..length {
                            let src_idx = out.len() - dist;
                            let byte = out.get(src_idx).copied().unwrap_or(0);
                            out.push(byte);
                        }
                    } else {
                        return Err(ScadError::ExportError(format!(
                            "reserved DEFLATE literal/length symbol {sym}"
                        )));
                    }
                }
            }
            _ => {
                return Err(ScadError::ExportError(
                    "invalid DEFLATE block type 3 in 3MF".to_string(),
                ));
            }
        }

        if bfinal != 0 {
            break;
        }
    }

    Ok(out)
}

// ---------------------------------------------------------------------------
// 3MF OPC Relationship + XML Model Parser
// ---------------------------------------------------------------------------

#[derive(Debug, Clone)]
pub(crate) enum XmlToken {
    Start {
        name: String,
        attrs: BTreeMap<String, String>,
        self_closing: bool,
    },
    End {
        name: String,
    },
}

fn strip_xml_ns(raw: &str) -> String {
    match raw.rsplit_once(':') {
        Some((_, local)) => local.to_ascii_lowercase(),
        None => raw.to_ascii_lowercase(),
    }
}

pub(crate) fn tokenize_xml_tags(xml: &str) -> Vec<XmlToken> {
    let bytes = xml.as_bytes();
    let n = bytes.len();
    let mut i = 0usize;
    let mut tokens = Vec::new();

    while i < n {
        let Some(&b) = bytes.get(i) else {
            break;
        };
        if b != b'<' {
            i += 1;
            continue;
        }
        // Skip comments <!-- ... -->
        if bytes.get(i..i + 4) == Some(b"<!--") {
            i += 4;
            while i + 2 < n {
                if bytes.get(i..i + 3) == Some(b"-->") {
                    i += 3;
                    break;
                }
                i += 1;
            }
            continue;
        }
        // Skip processing instructions <? ... ?> and <!DOCTYPE ...>
        if matches!(bytes.get(i + 1), Some(b'?') | Some(b'!')) {
            i += 2;
            while i < n && bytes.get(i) != Some(&b'>') {
                i += 1;
            }
            if i < n {
                i += 1;
            }
            continue;
        }

        // Find matching '>' respecting quoted attribute strings.
        let start = i + 1;
        let mut j = start;
        let mut quote: Option<u8> = None;
        while j < n {
            let Some(&ch) = bytes.get(j) else {
                break;
            };
            if let Some(q) = quote {
                if ch == q {
                    quote = None;
                }
            } else if ch == b'"' || ch == b'\'' {
                quote = Some(ch);
            } else if ch == b'>' {
                break;
            }
            j += 1;
        }
        if j >= n {
            break;
        }
        let inner = xml.get(start..j).unwrap_or("").trim();
        i = j + 1;

        if inner.is_empty() {
            continue;
        }
        if let Some(rest) = inner.strip_prefix('/') {
            let name_raw = rest.split_whitespace().next().unwrap_or("");
            if !name_raw.is_empty() {
                tokens.push(XmlToken::End {
                    name: strip_xml_ns(name_raw),
                });
            }
            continue;
        }

        let (body, self_closing) = match inner.strip_suffix('/') {
            Some(b_str) => (b_str.trim(), true),
            None => (inner, false),
        };
        let (name_raw, attr_str) = match body.find(|c: char| c.is_ascii_whitespace()) {
            Some(sp) => (
                body.get(..sp).unwrap_or(""),
                body.get(sp..).unwrap_or("").trim(),
            ),
            None => (body, ""),
        };
        if name_raw.is_empty() {
            continue;
        }
        let attrs = parse_xml_attrs(attr_str);
        tokens.push(XmlToken::Start {
            name: strip_xml_ns(name_raw),
            attrs,
            self_closing,
        });
    }

    tokens
}

fn parse_xml_attrs(s: &str) -> BTreeMap<String, String> {
    let mut attrs = BTreeMap::new();
    let bytes = s.as_bytes();
    let n = bytes.len();
    let mut i = 0usize;

    while i < n {
        while i < n && bytes.get(i).is_some_and(u8::is_ascii_whitespace) {
            i += 1;
        }
        let key_start = i;
        while i < n
            && bytes
                .get(i)
                .is_some_and(|&c| !c.is_ascii_whitespace() && c != b'=')
        {
            i += 1;
        }
        let key_raw = s.get(key_start..i).unwrap_or("").trim();
        while i < n && bytes.get(i).is_some_and(u8::is_ascii_whitespace) {
            i += 1;
        }
        if bytes.get(i) != Some(&b'=') {
            break;
        }
        i += 1;
        while i < n && bytes.get(i).is_some_and(u8::is_ascii_whitespace) {
            i += 1;
        }
        let Some(&q) = bytes.get(i) else {
            break;
        };
        if q != b'"' && q != b'\'' {
            break;
        }
        i += 1;
        let val_start = i;
        while i < n && bytes.get(i) != Some(&q) {
            i += 1;
        }
        let val = s.get(val_start..i).unwrap_or("").to_string();
        if i < n {
            i += 1;
        }
        if !key_raw.is_empty() {
            attrs.insert(strip_xml_ns(key_raw), val);
        }
    }

    attrs
}

pub(crate) fn resolve_3mf_model_path(entries: &BTreeMap<String, Vec<u8>>) -> ScadResult<String> {
    if let Some(rels_bytes) = entries.get("_rels/.rels") {
        if let Ok(rels_xml) = std::str::from_utf8(rels_bytes) {
            for tok in tokenize_xml_tags(rels_xml) {
                if let XmlToken::Start { name, attrs, .. } = tok {
                    if name == "relationship" {
                        let is_3dmodel = attrs
                            .get("type")
                            .is_some_and(|t| t.to_ascii_lowercase().ends_with("/3dmodel"));
                        if is_3dmodel {
                            if let Some(target) = attrs.get("target") {
                                let clean = validate_archive_entry_path(target, true)?;
                                if entries.contains_key(&clean) {
                                    return Ok(clean);
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    if entries.contains_key("3D/3dmodel.model") {
        return Ok("3D/3dmodel.model".to_string());
    }
    for k in entries.keys() {
        if k.to_ascii_lowercase().ends_with(".model") {
            return Ok(k.clone());
        }
    }
    Err(ScadError::ExportError(
        "3MF archive does not contain a .model file".to_string(),
    ))
}

#[derive(Debug, Clone)]
struct ThreeMfObject {
    mesh: Option<TriangleMesh>,
    components: Vec<(String, Mat4)>,
}

pub(crate) fn parse_hex_color_rgba(hex: &str) -> Option<[u8; 4]> {
    let s = hex.trim().strip_prefix('#')?;
    if s.len() == 6 {
        let r = u8::from_str_radix(s.get(0..2)?, 16).ok()?;
        let g = u8::from_str_radix(s.get(2..4)?, 16).ok()?;
        let b = u8::from_str_radix(s.get(4..6)?, 16).ok()?;
        Some([r, g, b, 255])
    } else if s.len() == 8 {
        let r = u8::from_str_radix(s.get(0..2)?, 16).ok()?;
        let g = u8::from_str_radix(s.get(2..4)?, 16).ok()?;
        let b = u8::from_str_radix(s.get(4..6)?, 16).ok()?;
        let a = u8::from_str_radix(s.get(6..8)?, 16).ok()?;
        Some([r, g, b, a])
    } else {
        None
    }
}

/// Parse 3MF 12-float row-vector transform `"m00 m01 m02 m10 m11 m12 m20 m21 m22 m30 m31 m32"`
/// into our column-vector [`Mat4`].
pub(crate) fn parse_3mf_transform(raw: &str) -> ScadResult<Mat4> {
    let mut vals = [0.0f64; 12];
    let mut count = 0usize;
    for tok in raw.split_whitespace() {
        if count >= 12 {
            return Err(ScadError::ExportError(format!(
                "3MF transform has more than 12 values: '{raw}'"
            )));
        }
        let v: f64 = tok.parse().map_err(|_| {
            ScadError::ExportError(format!("invalid float '{tok}' in 3MF transform"))
        })?;
        if !v.is_finite() {
            return Err(ScadError::ExportError(
                "3MF transform contains non-finite value".to_string(),
            ));
        }
        if let Some(slot) = vals.get_mut(count) {
            *slot = v;
        }
        count += 1;
    }
    if count != 12 {
        return Err(ScadError::ExportError(format!(
            "3MF transform requires 12 floats, got {count}"
        )));
    }
    Ok(Mat4 {
        m: [
            [vals[0], vals[3], vals[6], vals[9]],
            [vals[1], vals[4], vals[7], vals[10]],
            [vals[2], vals[5], vals[8], vals[11]],
            [0.0, 0.0, 0.0, 1.0],
        ],
    })
}

fn parse_3mf_model_xml(xml: &str) -> ScadResult<TriangleMesh> {
    let tokens = tokenize_xml_tags(xml);

    let mut materials: BTreeMap<String, Vec<Option<[u8; 4]>>> = BTreeMap::new();
    let mut objects: BTreeMap<String, ThreeMfObject> = BTreeMap::new();
    let mut build_items: Vec<(String, Mat4)> = Vec::new();

    let mut cur_mat_id: Option<String> = None;
    let mut cur_obj_id: Option<String> = None;
    let mut cur_obj_default_color: Option<[u8; 4]> = None;
    let mut cur_vertices: Vec<Vec3> = Vec::new();
    let mut cur_triangles: Vec<[usize; 3]> = Vec::new();
    let mut cur_tri_colors: Vec<Option<[u8; 4]>> = Vec::new();
    let mut cur_has_mesh = false;
    let mut cur_components: Vec<(String, Mat4)> = Vec::new();
    let mut in_mesh = false;
    let mut in_build = false;

    for tok in tokens {
        match tok {
            XmlToken::Start {
                name,
                attrs,
                self_closing,
            } => match name.as_str() {
                "basematerials" => {
                    if let Some(id) = attrs.get("id") {
                        materials.entry(id.clone()).or_default();
                        if !self_closing {
                            cur_mat_id = Some(id.clone());
                        }
                    }
                }
                "base" => {
                    if let Some(ref mid) = cur_mat_id {
                        let color = attrs
                            .get("displaycolor")
                            .and_then(|c| parse_hex_color_rgba(c));
                        if let Some(list) = materials.get_mut(mid) {
                            list.push(color);
                        }
                    }
                }
                "object" => {
                    if let Some(id) = attrs.get("id") {
                        cur_obj_id = Some(id.clone());
                        cur_obj_default_color = lookup_material_color(
                            &materials,
                            attrs.get("pid"),
                            attrs.get("pindex"),
                        );
                        cur_vertices.clear();
                        cur_triangles.clear();
                        cur_tri_colors.clear();
                        cur_has_mesh = false;
                        cur_components.clear();
                        if self_closing {
                            cur_obj_id = None;
                        }
                    }
                }
                "mesh" => {
                    if cur_obj_id.is_some() && !self_closing {
                        in_mesh = true;
                        cur_has_mesh = true;
                    }
                }
                "vertex" if in_mesh => {
                    if cur_vertices.len() >= MAX_3MF_VERTICES {
                        return Err(ScadError::LimitExceeded(
                            "3MF vertex count exceeds safety limit".to_string(),
                        ));
                    }
                    let x = parse_attr_f64(&attrs, "x")?;
                    let y = parse_attr_f64(&attrs, "y")?;
                    let z = parse_attr_f64(&attrs, "z")?;
                    cur_vertices.push(Vec3(x, y, z));
                }
                "triangle" if in_mesh => {
                    if cur_triangles.len() >= MAX_3MF_TRIANGLES {
                        return Err(ScadError::LimitExceeded(
                            "3MF triangle count exceeds safety limit".to_string(),
                        ));
                    }
                    let v1 = parse_attr_usize(&attrs, "v1")?;
                    let v2 = parse_attr_usize(&attrs, "v2")?;
                    let v3 = parse_attr_usize(&attrs, "v3")?;
                    if v1 >= cur_vertices.len()
                        || v2 >= cur_vertices.len()
                        || v3 >= cur_vertices.len()
                    {
                        return Err(ScadError::ExportError(format!(
                            "3MF triangle vertex index ({v1}, {v2}, {v3}) out of bounds (vertices={})",
                            cur_vertices.len()
                        )));
                    }
                    cur_triangles.push([v1, v2, v3]);
                    let tri_col = lookup_material_color(
                        &materials,
                        attrs.get("pid"),
                        attrs.get("pindex").or_else(|| attrs.get("p1")),
                    )
                    .or(cur_obj_default_color);
                    cur_tri_colors.push(tri_col);
                }
                "component" if cur_obj_id.is_some() => {
                    if let Some(oid) = attrs.get("objectid") {
                        let mat = match attrs.get("transform") {
                            Some(t) => parse_3mf_transform(t)?,
                            None => Mat4::identity(),
                        };
                        cur_components.push((oid.clone(), mat));
                    }
                }
                "build" => {
                    if !self_closing {
                        in_build = true;
                    }
                }
                "item" if in_build => {
                    if let Some(oid) = attrs.get("objectid") {
                        let mat = match attrs.get("transform") {
                            Some(t) => parse_3mf_transform(t)?,
                            None => Mat4::identity(),
                        };
                        build_items.push((oid.clone(), mat));
                    }
                }
                _ => {}
            },
            XmlToken::End { name } => match name.as_str() {
                "basematerials" => {
                    cur_mat_id = None;
                }
                "mesh" => {
                    in_mesh = false;
                }
                "object" => {
                    if let Some(oid) = cur_obj_id.take() {
                        let mesh = if cur_has_mesh && !cur_triangles.is_empty() {
                            let has_any_color = cur_tri_colors.iter().any(Option::is_some);
                            Some(TriangleMesh {
                                vertices: std::mem::take(&mut cur_vertices),
                                triangles: std::mem::take(&mut cur_triangles),
                                triangle_colors: if has_any_color {
                                    std::mem::take(&mut cur_tri_colors)
                                } else {
                                    Vec::new()
                                },
                            })
                        } else {
                            cur_vertices.clear();
                            cur_triangles.clear();
                            cur_tri_colors.clear();
                            None
                        };
                        objects.insert(
                            oid,
                            ThreeMfObject {
                                mesh,
                                components: std::mem::take(&mut cur_components),
                            },
                        );
                    }
                    cur_obj_default_color = None;
                    in_mesh = false;
                }
                "build" => {
                    in_build = false;
                }
                _ => {}
            },
        }
    }

    if objects.is_empty() {
        return Err(ScadError::ExportError(
            "3MF model contains no <object> definitions".to_string(),
        ));
    }

    let root_mat = Mat4::identity();
    let mut parts: Vec<TriangleMesh> = Vec::new();
    let mut total_tris = 0usize;

    if build_items.is_empty() {
        for oid in objects.keys() {
            collect_3mf_object(oid, &root_mat, &objects, 0, &mut total_tris, &mut parts)?;
        }
    } else {
        for (oid, item_mat) in &build_items {
            let mat = root_mat.mul(item_mat);
            collect_3mf_object(oid, &mat, &objects, 0, &mut total_tris, &mut parts)?;
        }
    }

    if parts.is_empty() {
        return Ok(TriangleMesh::empty());
    }
    Ok(weld_mesh(&merge_many_meshes(parts)))
}

fn collect_3mf_object(
    oid: &str,
    transform: &Mat4,
    objects: &BTreeMap<String, ThreeMfObject>,
    depth: usize,
    total_tris: &mut usize,
    out: &mut Vec<TriangleMesh>,
) -> ScadResult<()> {
    if depth > MAX_3MF_COMPONENT_DEPTH {
        return Err(ScadError::LimitExceeded(format!(
            "3MF component nesting depth exceeded safety limit ({MAX_3MF_COMPONENT_DEPTH})"
        )));
    }
    let Some(obj) = objects.get(oid) else {
        return Err(ScadError::ExportError(format!(
            "3MF references unknown object id '{oid}'"
        )));
    };
    if let Some(ref mesh) = obj.mesh {
        *total_tris = total_tris.saturating_add(mesh.triangles.len());
        if *total_tris > MAX_3MF_TRIANGLES {
            return Err(ScadError::LimitExceeded(
                "3MF expanded triangle count exceeds safety limit".to_string(),
            ));
        }
        let mut inst = mesh.clone();
        inst.transform(transform);
        out.push(inst);
    }
    for (child_id, child_mat) in &obj.components {
        let next_mat = transform.mul(child_mat);
        collect_3mf_object(child_id, &next_mat, objects, depth + 1, total_tris, out)?;
    }
    Ok(())
}

fn lookup_material_color(
    materials: &BTreeMap<String, Vec<Option<[u8; 4]>>>,
    pid: Option<&String>,
    pindex: Option<&String>,
) -> Option<[u8; 4]> {
    let pid = pid?;
    let idx: usize = pindex?.parse().ok()?;
    materials.get(pid)?.get(idx).copied().flatten()
}

pub(crate) fn parse_attr_f64(attrs: &BTreeMap<String, String>, key: &str) -> ScadResult<f64> {
    let raw = attrs
        .get(key)
        .ok_or_else(|| ScadError::ExportError(format!("missing 3MF attribute '{key}'")))?;
    let v: f64 = raw.trim().parse().map_err(|_| {
        ScadError::ExportError(format!("invalid float '{raw}' for 3MF attribute '{key}'"))
    })?;
    if !v.is_finite() {
        return Err(ScadError::ExportError(format!(
            "non-finite float in 3MF attribute '{key}'"
        )));
    }
    Ok(v)
}

pub(crate) fn parse_attr_usize(attrs: &BTreeMap<String, String>, key: &str) -> ScadResult<usize> {
    let raw = attrs
        .get(key)
        .ok_or_else(|| ScadError::ExportError(format!("missing 3MF attribute '{key}'")))?;
    raw.trim().parse().map_err(|_| {
        ScadError::ExportError(format!("invalid index '{raw}' for 3MF attribute '{key}'"))
    })
}
