//! Read-only PG500 board policy. Only recognized topology and table revisions are accepted.
use super::{
    pmu_volt::BitPerfTables,
    rom_bit::{self, BitTokenId},
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Monitor {
    pub addr: u8,
    pub shunt_q8: [u16; 3],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Board {
    pub port: u8,
    pub pmu_sensor_bus: bool,
    pub monitors: [Monitor; 2],
    /// (device, provider) in logical TGP relation order.
    pub inputs: [(u8, u8); 3],
    pub limits_mw: [u32; 3],
    pub hbm_sites: [u8; 4],
    pub hbm_device: u8,
    pub memory_channel: u8,
    pub policy_delay_us: u16,
    pub policy_up_uv: u32,
    pub policy_down_uv: u32,
    pub settle_us: u16,
    pub min_uv: u32,
    pub max_uv: u32,
    pub base_uv: u32,
    pub scale_uv: i32,
}

fn word(s: &[u8], off: usize) -> Option<u16> {
    Some(u16::from_le_bytes(s.get(off..)?.get(..2)?.try_into().ok()?))
}
fn dword(s: &[u8], off: usize) -> Option<u32> {
    Some(u32::from_le_bytes(s.get(off..)?.get(..4)?.try_into().ok()?))
}

pub const PROM_LIMIT: usize = 512 * 1024;

#[derive(Clone, Copy)]
enum ImageKind {
    Legacy,
    Efi,
    Extension,
}

fn image_extent(
    mut byte: impl FnMut(usize) -> Option<u8>,
    available: usize,
    kind: ImageKind,
) -> Option<(usize, bool)> {
    let mut word = |at| Some(u16::from_le_bytes([byte(at)?, byte(at + 1)?]));
    let extension = matches!(kind, ImageKind::Extension);
    let signature = if extension { *b"VN" } else { [0x55, 0xaa] };
    if word(0)? != u16::from_le_bytes(signature) {
        return None;
    }
    let pcir = usize::from(word(24)?);
    let magic = if extension { b"NPDS" } else { b"PCIR" };
    if pcir + 24 > available
        || word(pcir)? != u16::from_le_bytes([magic[0], magic[1]])
        || word(pcir + 2)? != u16::from_le_bytes([magic[2], magic[3]])
        || word(pcir + 4)? != 0x10de
    {
        return None;
    }
    let header_len = usize::from(word(pcir + 10)?);
    let length = usize::from(word(pcir + 16)?) * 512;
    if header_len < 24 || pcir + header_len > length || length > available || length < 26 {
        return None;
    }
    let device = word(pcir + 6)?;
    let revision = word(pcir + 12)? as u8;
    let flags = word(pcir + 20)?;
    let last = flags & 0x8000 != 0;
    let code = flags as u8;
    let valid = match kind {
        ImageKind::Legacy => device == 0x1db4 && revision == 0 && code == 0 && !last,
        ImageKind::Efi => device == 0x1db4 && revision == 3 && code == 3 && last,
        ImageKind::Extension => {
            revision == 0 && ((code == 0xe0 && device == 0x1d80) || (code == 0x70 && device == 0))
        }
    };
    valid.then_some((length, last))
}

fn chain(mut byte: impl FnMut(usize) -> Option<u8>, limit: usize) -> Option<(usize, usize, usize)> {
    let limit = limit.min(PROM_LIMIT);
    let mut image = |at, kind| {
        image_extent(
            |i| if i < limit - at { byte(at + i) } else { None },
            limit - at,
            kind,
        )
    };
    let (base, _) = image(0, ImageKind::Legacy)?;
    let (efi, _) = image(base, ImageKind::Efi)?;
    let mut at = base + efi;
    loop {
        let (size, last) = image(at, ImageKind::Extension)?;
        at += size;
        if last {
            return Some((base, efi, at));
        }
    }
}

/// Read only the image headers to determine the bounded physical PROM extent.
pub fn physical_length(byte: impl FnMut(usize) -> Option<u8>) -> Option<usize> {
    chain(byte, PROM_LIMIT).map(|(_, _, end)| end)
}

struct Images<'a> {
    rom: &'a [u8],
    base: &'a [u8],
    skip: usize,
}
impl<'a> Images<'a> {
    fn new(rom: &'a [u8]) -> Option<Self> {
        let (base, skip, end) = chain(|n| rom.get(n).copied(), rom.len())?;
        Some(Self {
            rom: rom.get(..end)?,
            base: rom.get(..base)?,
            skip,
        })
    }
    fn at(&self, logical: u32) -> Option<&'a [u8]> {
        let n = usize::try_from(logical).ok()?;
        if n == 0 {
            return None;
        }
        if n < self.base.len() {
            return self.base.get(n..);
        }
        let mut pos = self.base.len() + self.skip;
        let offset = n.checked_add(self.skip)?;
        loop {
            let remaining = self.rom.get(pos..)?;
            let (size, last) = image_extent(
                |n| remaining.get(n).copied(),
                remaining.len(),
                ImageKind::Extension,
            )?;
            let img = remaining.get(..size)?;
            if let Some(tail) = img.get(offset.checked_sub(pos)?..) {
                if !tail.is_empty() {
                    return Some(tail);
                }
            }
            if last {
                return None;
            }
            pos += img.len();
        }
    }
}

fn table(data: &[u8], version: u8, hdr: usize, stride: usize) -> Option<&[u8]> {
    if data.get(..3)? != [version, hdr as u8, stride as u8] {
        return None;
    }
    data.get(hdr..hdr + stride * usize::from(*data.get(3)?))
}

fn entry(data: &[u8], stride: usize, index: u8) -> Option<&[u8]> {
    data.get(usize::from(index) * stride..)?.get(..stride)
}

#[inline(never)]
pub fn parse(rom: &[u8]) -> Option<Board> {
    let images = Images::new(rom)?;
    let base = images.base;
    let bit = rom_bit::locate(base, 0).ok()?.offset;
    let header = rom_bit::parse_bit_header(base, bit).ok()?;
    if header.bcd_version != 0x100 || header.header_size != 12 || header.token_size != 6 {
        return None;
    }
    let token = |id, version| {
        let mut payload = None;
        for i in 0..usize::from(header.token_entries) {
            let t = rom_bit::read_bit_token(base, bit, &header, i).ok()?;
            if t.id == id as u8 {
                if payload.is_some() || t.data_version != version || t.data_ptr == 0 {
                    return None;
                }
                payload = Some(
                    base.get(t.data_ptr as usize..)?
                        .get(..usize::from(t.data_size))?,
                );
            }
        }
        payload
    };
    let perf = token(BitTokenId::Perf, 2)?;
    let clk = token(BitTokenId::Clock, 2)?;
    let clocks = images.at(dword(clk, 8)?)?;
    table(clocks, 0x10, 7, 9)?;
    let programs = images.at(dword(clk, 12)?)?;
    table(programs, 0x10, 8, 13)?;
    let dfp = token(BitTokenId::Dfp, 1)?;
    images.at(dword(dfp, 0)?)?;
    let p = |off| images.at(dword(perf, off)?);
    let volt = BitPerfTables::parse_bit_p_token(perf)?;
    let device = table(images.at(volt.volt_device_ptr)?, 0x10, 4, 24)?.get(..24)?;
    let rails = images.at(volt.volt_rail_ptr)?;
    let rail = table(rails, 0x10, 5, 12)?.get(..12)?;
    let voltage_policies = images.at(volt.volt_policy_ptr)?;
    let voltage_entries = table(voltage_policies, 0x10, 5, 17)?;
    let policy = entry(voltage_entries, 17, voltage_policies[4])?;
    if rail[0] != 0 || policy[..2] != [4, 0] || device[..2] != [2, 0] {
        return None;
    }

    let dcb = base.get(usize::from(word(base, 0x36)?)..)?;
    if dcb.get(..2)? != [0x41, 0x23] || dword(dcb, 6)? != 0x4edcbdcb {
        return None;
    }
    dcb.get(..0x23)?;
    let ccb = base.get(usize::from(word(dcb, 4)?)..)?;
    let ext = base.get(usize::from(word(dcb, 18)?)..)?;
    if ccb.get(..4)? != [0x41, 6, 15, 4] || ext.get(..4)? != [0x40, 5, 15, 4] {
        return None;
    }
    let bus = entry(ccb.get(6..66)?, 4, ccb[4] & 15)?;
    // CCB 4.1: the drive is bits 4:0, shared AUX pad bits 9:5.
    // PG500 uses a dedicated port. A hybrid pad requires separate mux ownership.
    let link = word(bus, 0)?;
    if (link >> 5) & 31 != 31 {
        return None;
    }
    let port = (link & 31) as u8;
    if port >= 10 {
        return None;
    }
    let sensors = table(p(0x28)?, 0x20, 8, 21)?;
    let monitor = |idx| {
        let sensor = entry(sensors, 21, idx)?;
        if sensor[0] != 1 || sensor[2..5] != [1, 0, 0] || sensor[17..21] != [0; 4] {
            return None;
        }
        let e = entry(ext.get(5..65)?, 4, sensor[1])?;
        if e[0] != 0x4e || e[1] & 1 != 0 || e[2..4] != [0, 0] {
            return None;
        }
        Some(Monitor {
            addr: e[1] >> 1,
            shunt_q8: [word(sensor, 5)?, word(sensor, 7)?, word(sensor, 9)?],
        })
    };
    let monitors = [monitor(0)?, monitor(1)?];
    if monitors[0].addr == monitors[1].addr {
        return None;
    }
    let policies = p(0x2c)?;
    let tgp = entry(table(policies, 0x30, 39, 54)?, 54, policies[10])?;
    if tgp[..2] != [1, 0] {
        return None;
    }
    let limits_mw = [dword(tgp, 2)?, dword(tgp, 6)?, dword(tgp, 10)?];
    if limits_mw[0] == 0
        || limits_mw[0] > limits_mw[1]
        || limits_mw[1] > limits_mw[2]
        || limits_mw[2] > i32::MAX as u32
    {
        return None;
    }

    let topo = p(0x3c)?;
    let channels = table(topo, 0x20, 6, 22)?;
    if topo[3..6] != [20, 27, 15] {
        return None;
    }
    let sum = entry(channels, 22, 0)?;
    if sum[..2] != [2, 0xf5]
        || sum[14..16] != [0, 2]
        || dword(sum, 6)? != 0x1000
        || dword(sum, 10)? != 0
    {
        return None;
    }
    let relations = topo.get(6 + channels.len()..)?.get(..27 * 15)?;
    let mut inputs = [(0, 0); 3];
    for (i, input) in inputs.iter_mut().enumerate() {
        let rel = entry(relations, 27, i as u8)?;
        if rel[0] != 1 || dword(rel, 2)? != 0x1000 || rel[6..].iter().any(|v| *v != 0) {
            return None;
        }
        let ch = entry(channels, 22, rel[1])?;
        if ch[0] != 1 || dword(ch, 6)? != 0x1000 || dword(ch, 10)? != 0 {
            return None;
        }
        let shunt = *monitors
            .get(usize::from(ch[14]))?
            .shunt_q8
            .get(usize::from(ch[15]))?;
        if shunt == 0 || shunt >= 0xff00 {
            return None;
        }
        *input = (ch[14], ch[15]);
    }
    if inputs[0] == inputs[1] || inputs[1] == inputs[2] || inputs[0] == inputs[2] {
        return None;
    }
    let therm = table(p(0x14)?, 0x10, 4, 3)?;
    let mut sites = [u8::MAX; 4];
    for (idx, dev) in therm.chunks_exact(3).enumerate() {
        if dev[0] == 0x70 {
            let site = sites.get_mut(usize::from(dev[1]))?;
            if *site != u8::MAX {
                return None;
            }
            *site = idx as u8;
        }
    }
    if sites.contains(&u8::MAX) {
        return None;
    }
    let t = p(0x48)?;
    let channels = table(t, 0x10, 9, 5)?;
    let memory_channel = t[7];
    let channel = entry(channels, 5, memory_channel)?;
    if channel[0] != 1 || channel[2] != 0 || entry(therm, 3, channel[1])?[0] != 0x71 {
        return None;
    }
    let min_uv = dword(device, 8)?;
    let max_uv = dword(device, 12)?;
    let base_uv = dword(device, 16)? & 0xff_ffff;
    let scale_uv = dword(device, 20)? as i32;
    let settle_us = word(device, 2)?;
    if min_uv == 0 || !(min_uv..=max_uv).contains(&base_uv) || scale_uv <= 0 || settle_us == 0 {
        return None;
    }
    Some(Board {
        pmu_sensor_bus: bus == [0xe2, 0x03, 0x00, 0x30]
            && monitors[0].addr == 0x40
            && monitors[1].addr == 0x41,
        port,
        monitors,
        inputs,
        limits_mw,
        hbm_sites: sites,
        hbm_device: channel[1],
        memory_channel,
        policy_delay_us: word(policy, 5)?,
        policy_up_uv: dword(policy, 9)?,
        policy_down_uv: dword(policy, 13)?,
        settle_us,
        min_uv,
        max_uv,
        base_uv,
        scale_uv,
    })
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;
    extern crate std;
    // Sparse (offset, size, bytes) records preserve table positions without shipping firmware.
    pub(in crate::gpu) fn fixture() -> std::vec::Vec<u8> {
        let mut rom = std::vec![0; 0x4f000];
        let mut rec = include_bytes!("fixtures/pg500-tables.bin").as_slice();
        while !rec.is_empty() {
            let at = dword(rec, 0).unwrap() as usize;
            let n = usize::from(word(rec, 4).unwrap());
            rom[at..at + n].copy_from_slice(&rec[6..6 + n]);
            rec = &rec[6 + n..];
        }
        rom
    }
    #[test]
    fn physical_tables_and_relocated_tgp() {
        let rom = fixture();
        let board = parse(&rom).unwrap();
        assert_eq!(
            (board.port, board.monitors[0].addr, board.monitors[1].addr),
            (2, 0x40, 0x41)
        );
        assert!(board.pmu_sensor_bus);
        assert_eq!(board.monitors[0].shunt_q8, [0x500; 3]);
        assert_eq!(board.monitors[1].shunt_q8, [0x500, 0xff00, 0xff00]);
        assert_eq!(board.inputs, [(0, 0), (0, 1), (0, 2)]);
        assert_eq!(board.limits_mw, [100000, 250000, 250000]);
        assert_eq!(
            (board.hbm_sites, board.hbm_device, board.memory_channel),
            ([11, 12, 13, 14], 15, 28)
        );
        assert_eq!(
            (
                board.settle_us,
                board.min_uv,
                board.max_uv,
                board.base_uv,
                board.scale_uv
            ),
            (128, 300000, 1300000, 300000, 1000000)
        );
        let p = &rom[0x2be..0x35e];
        let images = Images::new(&rom).unwrap();
        // Wave 3 mistook unrelated P pointers at 4c/50/54 for voltage tables.
        assert!(images
            .at(dword(p, 0x4c).unwrap())
            .and_then(|b| table(b, 0x10, 5, 12))
            .is_none());
        assert!(images.at(dword(p, 0x54).unwrap()).is_none());
        assert_eq!(dword(p, 0x54), Some(0));
        assert_eq!(dword(p, 0x4c), Some(0x21883));
        assert_eq!(
            BitPerfTables::parse_bit_p_token(p).unwrap().volt_device_ptr,
            0x4e89
        );
    }
    #[test]
    fn tgp_relation_uses_measured_lanes_and_requires_fresh_continuous_conversions() {
        use super::super::pmgr_i2c::{pg500_power, I2cError};
        let board = parse(&fixture()).unwrap();
        let read = |addr, reg| match (addr, reg) {
            (0x40 | 0x41, 0xfe) => Ok(0x5449),
            (0x40 | 0x41, 0xff) => Ok(0x3220),
            (0x40, 0x0f) => Ok(1),
            (0x40, 0) => Ok(0x7127),
            (0x40, 1 | 3 | 5) => Ok(125 << 3),
            (0x40, 2 | 4 | 6) => Ok(1500 << 3),
            other => panic!("unexpected TGP provider {other:?}"),
        };
        assert_eq!(pg500_power(&board, read), Ok(36_000));
        // Independent lane magnitudes ensure repeating a single provider
        // cannot pass the TGP test. The second monitor supplies identity only.
        let mut lane_reads = [0; 3];
        let total = pg500_power(&board, |addr, reg| {
            if addr == 0x40 && matches!(reg, 1 | 3 | 5) {
                let lane = usize::from(reg / 2);
                lane_reads[lane] += 1;
                Ok([125, 250, 500][lane] << 3)
            } else {
                read(addr, reg)
            }
        });
        assert_eq!(lane_reads, [1, 1, 1]);
        assert_eq!(total, Ok(84_000));

        for (bad_addr, bad_reg, value, error) in [
            (0x40, 0x0f, 0, I2cError::StaleConversion),
            (0x40, 0, 0x4127, I2cError::StaleConversion),
            (0x41, 0xff, 0, I2cError::IdentityMismatch),
            (0x40, 4, 0, I2cError::InvalidSample),
            (0x40, 5, 1, I2cError::InvalidSample),
        ] {
            assert_eq!(
                pg500_power(&board, |addr, reg| if (addr, reg) == (bad_addr, bad_reg) {
                    Ok(value)
                } else {
                    read(addr, reg)
                }),
                Err((bad_addr, bad_reg, error))
            );
        }
        assert_eq!(
            pg500_power(&board, |addr, reg| if reg == 5 {
                Err(I2cError::Timeout)
            } else {
                read(addr, reg)
            }),
            Err((0x40, 5, I2cError::Timeout))
        );
    }

    #[test]
    fn efi_image_length_moves_extended_logical_pointers() {
        let mut rom = fixture();
        let expected = parse(&rom);
        assert!(expected.is_some());
        let images = Images::new(&rom).unwrap();
        let base_len = images.base.len();
        let end = base_len + images.skip;
        let len_field = base_len + usize::from(word(&rom, base_len + 24).unwrap()) + 16;
        let blocks = word(&rom, len_field).unwrap() + 1;
        rom.splice(end..end, [0; 512]);
        rom[len_field..len_field + 2].copy_from_slice(&blocks.to_le_bytes());
        assert_eq!(parse(&rom), expected);
    }

    #[test]
    fn rejects_truncation_invalid_tables_and_cross_references() {
        let mut rom = fixture();
        for n in [0, 2, 24, 0x1b4, 0xe3ff, 0x1f201, 0x31e71, rom.len() - 1] {
            assert!(parse(&rom[..n]).is_none());
        }
        for off in [
            0x170 + 16,
            0x1b0 + 11,
            0x1b0 + 12 + 7 * 6 + 1,
            0x2be + 0x2f,
            0x31a83,
            0x31b1e + 446 + 1,
            0x325da + 7,
            0x4e89 + 2,
            0x7367,
            0x73c8,
            0x31b1e + 6 + 6,
            0x31a83 + 8 + 17,
            0x4e89 + 4 + 11,
        ] {
            rom[off] ^= 0xff;
            assert!(parse(&rom).is_none(), "{off:x}");
            rom[off] ^= 0xff;
        }
    }
}
