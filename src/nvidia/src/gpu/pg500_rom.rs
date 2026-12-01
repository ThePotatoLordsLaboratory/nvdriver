//! Read-only PG500 board policy. Only recognized topology and table revisions are accepted.
use super::{pmu_volt::BitPerfTables, rom_bit::{self, BitTokenId}};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Monitor {
    pub addr: u8,
    pub shunt_q8: [u16; 3],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Board {
    pub port: u8,
    pub monitors: [Monitor; 2],
    /// (device, provider) in logical TGP relation order.
    pub inputs: [(u8, u8); 3],
    pub limits_mw: [u32; 3],
    pub hbm_sites: [u8; 4],
    pub hbm_device: u8,
    pub memory_channel: u8,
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

struct Images<'a> { rom: &'a [u8], base: &'a [u8], skip: usize }
impl<'a> Images<'a> {
    fn image(rom: &'a [u8], extension: bool) -> Option<(&'a [u8],u8,bool)> {
        let (sig, magic) = if extension { (b"VN", b"NPDS") } else { (b"\x55\xaa", b"PCIR") };
        if rom.get(..2)? != sig { return None; }
        let off = usize::from(word(rom, 24)?);
        let hdr = rom.get(off..)?;
        if hdr.get(..4)? != magic || word(hdr,4)? != 0x10de || word(hdr,10)? < 24 { return None; }
        let bytes = usize::from(word(hdr,16)?) * 512;
        let img = rom.get(..bytes)?;
        img.get(off..off+usize::from(word(hdr,10)?))?;
        Some((img,*hdr.get(20)?,hdr.get(21)? & 128 != 0))
    }
    fn new(rom: &'a [u8]) -> Option<Self> {
        let (base, ty, last) = Self::image(rom,false)?;
        let pci = usize::from(word(base,24)?);
        if ty != 0 || last || word(base,pci+6)? != 0x1db4 {return None;}
        let (efi, ty, _) = Self::image(rom.get(base.len()..)?,false)?;
        if ty != 3 || word(efi,usize::from(word(efi,24)?)+6)? != 0x1db4 { return None; }
        Some(Self { rom,base,skip:efi.len() })
    }
    fn at(&self, logical: u32) -> Option<&'a [u8]> {
        let n = usize::try_from(logical).ok()?;
        if n == 0 {return None;}
        if n < self.base.len() {return self.base.get(n..);}
        let mut pos = self.base.len()+self.skip;
        let offset = n.checked_add(self.skip)?;
        loop {
            let (img, _, last) = Self::image(self.rom.get(pos..)?, true)?;
            if let Some(tail) = img.get(offset.checked_sub(pos)?..) {
                if !tail.is_empty() {return Some(tail);}
            }
            if last {return None;}
            pos += img.len();
        }
    }
}

fn table(data: &[u8], version:u8, hdr:usize, stride:usize) -> Option<&[u8]> {
    if data.get(..3)? != [version,hdr as u8,stride as u8] {return None;}
    data.get(hdr..hdr+stride*usize::from(*data.get(3)?))
}

fn entry(data: &[u8], stride:usize, index:u8) -> Option<&[u8]> {
    data.get(usize::from(index)*stride..)?.get(..stride)
}

#[inline(never)]
pub fn parse(rom: &[u8]) -> Option<Board> {
    let images = Images::new(rom)?;
    let base = images.base;
    let bit = rom_bit::locate(base,0).ok()?.offset;
    let header = rom_bit::parse_bit_header(base,bit).ok()?;
    if header.bcd_version != 0x100 || header.header_size != 12 || header.token_size != 6 {return None;}
    let token = |id, version| {
        let t = rom_bit::find_bit_token(base,bit,id).ok()??;
        if t.data_version != version {return None;}
        base.get(t.data_ptr as usize..)?.get(..usize::from(t.data_size))
    };
    let perf = token(BitTokenId::Perf,2)?;
    let clk = token(BitTokenId::Clock,2)?;
    images.at(dword(clk,8)?)?; images.at(dword(clk,12)?)?;
    token(BitTokenId::Dfp,1)?.get(..4)?;
    let p = |off| images.at(dword(perf,off)?);
    let volt = BitPerfTables::parse_bit_p_token(perf)?;
    let device = table(images.at(volt.volt_device_ptr)?,0x10,4,24)?.get(..24)?;
    let rail = table(images.at(volt.volt_rail_ptr)?,0x10,5,12)?.get(..12)?;
    let policy = table(images.at(volt.volt_policy_ptr)?,0x10,5,17)?.get(..17)?;
    if rail[0]!=0 || policy[..2]!=[4,0] || device[..2]!=[2,0] {return None;}

    let dcb = base.get(usize::from(word(base,0x36)?)..)?;
    if dcb.get(..2)? != [0x41,0x23] || dword(dcb,6)? != 0x4edcbdcb {return None;}
    let ccb = base.get(usize::from(word(dcb,4)?)..)?;
    let ext = base.get(usize::from(word(dcb,18)?)..)?;
    if ccb.get(..4)? != [0x41,6,15,4] || ext.get(..4)? != [0x40,5,15,4] {return None;}
    let port = entry(ccb.get(6..66)?,4,ccb[4]&15)?[0]&31;
    if port >= 10 {return None;}
    let sensors = table(p(0x28)?,0x20,8,21)?;
    let monitor = |idx| {
        let sensor = entry(sensors,21,idx)?;
        if sensor[0]!=1 || sensor[2..5]!=[1,0,0] {return None;}
        let e = entry(ext.get(5..65)?,4,sensor[1])?;
        if e[0]!=0x4e || e[1]&1!=0 || e[2]!=0 {return None;}
        Some(Monitor {addr:e[1]>>1,shunt_q8:[word(sensor,5)?,word(sensor,7)?,word(sensor,9)?]})
    };
    let monitors = [monitor(0)?,monitor(1)?];
    if monitors[0].addr == monitors[1].addr {return None;}
    let policies = p(0x2c)?;
    let tgp = entry(table(policies,0x30,39,54)?,54,policies[10])?;
    if tgp[..2]!=[1,0] {return None;}
    let limits_mw = [dword(tgp,2)?,dword(tgp,6)?,dword(tgp,10)?];
    if limits_mw[0]==0 || limits_mw[0]>limits_mw[1] || limits_mw[1]>limits_mw[2] {return None;}

    let topo = p(0x3c)?;
    let channels = table(topo,0x20,6,22)?;
    if topo[3..6]!=[20,27,15] {return None;}
    let sum = entry(channels,22,0)?;
    if sum[..2]!=[2,0xf5] || sum[14..16]!=[0,2] {return None;}
    let relations = topo.get(6+channels.len()..)?.get(..27*15)?;
    let mut inputs = [(0,0);3];
    for (i,input) in inputs.iter_mut().enumerate() {
        let rel = entry(relations,27,i as u8)?;
        if rel[0]!=1 || dword(rel,2)? != 0x1000 || rel[6..].iter().any(|v|*v!=0) {return None;}
        let ch = entry(channels,22,rel[1])?;
        if ch[0]!=1 || dword(ch,6)?!=0x1000 || dword(ch,10)?!=0 {return None;}
        let shunt = *monitors.get(usize::from(ch[14]))?.shunt_q8.get(usize::from(ch[15]))?;
        if shunt==0 || shunt>=0xff00 {return None;}
        *input=(ch[14],ch[15]);
    }
    if inputs[0]==inputs[1] || inputs[1]==inputs[2] || inputs[0]==inputs[2] {return None;}
    let therm = table(p(0x14)?,0x10,4,3)?;
    let mut sites = [u8::MAX;4];
    for (idx,dev) in therm.chunks_exact(3).enumerate() {
        if dev[0]==0x70 {
            let site=sites.get_mut(usize::from(dev[1]))?;
            if *site!=u8::MAX {return None;}
            *site=idx as u8;
        }
    }
    if sites.contains(&u8::MAX) {return None;}
    let t = p(0x48)?;
    let channels = table(t,0x10,9,5)?;
    let memory_channel=t[7];
    let channel=entry(channels,5,memory_channel)?;
    if channel[0]!=1 || channel[2]!=0 || entry(therm,3,channel[1])?[0]!=0x71 {return None;}
    Some(Board {port,monitors,inputs,limits_mw,hbm_sites:sites,hbm_device:channel[1],memory_channel,
        settle_us:word(device,2)?,min_uv:dword(device,8)?,max_uv:dword(device,12)?,
        base_uv:dword(device,16)? & 0xff_ffff,scale_uv:dword(device,20)? as i32})
}

#[cfg(test)]
mod tests {
    use super::*;
    extern crate std;
    // Sparse (offset, size, bytes) records preserve table positions without shipping firmware.
    fn fixture() -> std::vec::Vec<u8> {
        let mut rom = std::vec![0; 0x3d200];
        let mut rec = include_bytes!("fixtures/pg500-tables.bin").as_slice();
        while !rec.is_empty() {
            let at = dword(rec,0).unwrap() as usize;
            let n = usize::from(word(rec,4).unwrap());
            rom[at..at+n].copy_from_slice(&rec[6..6+n]);
            rec = &rec[6+n..];
        }
        rom
    }
    #[test]
    fn physical_tables_and_relocated_tgp() {
        let rom=fixture();
        let board=parse(&rom).unwrap();
        assert_eq!((board.port,board.monitors[0].addr,board.monitors[1].addr),(2,0x40,0x41));
        assert_eq!(board.monitors[1].shunt_q8,[0x500,0xff00,0xff00]);
        assert_eq!(board.inputs,[(0,0),(0,1),(0,2)]);
        assert_eq!(board.limits_mw,[100000,250000,250000]);
        assert_eq!((board.hbm_sites,board.hbm_device,board.memory_channel),([11,12,13,14],15,28));
        assert_eq!((board.settle_us,board.min_uv,board.max_uv,board.base_uv,board.scale_uv),(128,300000,1300000,300000,1000000));
        let p=&rom[0x2be..0x35e];
        assert_eq!(dword(p,0x54),Some(0));
        assert_eq!(dword(p,0x4c),Some(0x21883));
        assert_eq!(BitPerfTables::parse_bit_p_token(p).unwrap().volt_device_ptr,0x4e89);
    }
    #[test]
    fn rejects_truncation_invalid_tables_and_cross_references() {
        let mut rom=fixture();
        for n in [0,2,24,0x1b4,0xe3ff,0x1f201,0x31e71,rom.len()-1] {
            assert!(parse(&rom[..n]).is_none());
        }
        for off in [0x170+16,0x1b0+11,0x1b0+12+7*6+1,0x2be+0x2f,0x31a83,0x31b1e+446+1,0x325da+7,0x4e89+2] {
            rom[off]^=0xff;
            assert!(parse(&rom).is_none(),"{off:x}");
            rom[off]^=0xff;
        }
    }
}
