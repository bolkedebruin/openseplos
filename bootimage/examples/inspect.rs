//! What a flash file (256 KB, seplos_emu --flash-file; or a 32 KB
//! bootloader region) holds, as stage 0 and the bootloader see it:
//!
//!     cargo run -p bootimage --example inspect -- flash.bin
use bootimage::layout::*;
use bootimage::session::{app_valid, Flash};
use bootimage::slot::{self, REC_PACK_LOG};
use bootimage::{app, crc, install, pack};

struct File(Vec<u8>);

impl Flash for File {
    fn bytes(&self, addr: u32, len: usize) -> &[u8] {
        let o = (addr - FLASH_BASE) as usize;
        &self.0[o..o + len]
    }
    fn erase(&mut self, _: u32) -> bool {
        false
    }
    fn program(&mut self, _: u32, _: &[u8]) -> bool {
        false
    }
}

fn main() {
    let path = std::env::args().nth(1).expect("flash file");
    let mut b = std::fs::read(&path).expect("read");
    b.resize(FLASH_SIZE as usize, 0xFF);
    let f = File(b);
    let w = |a: u32| u16::from_le_bytes([f.bytes(a, 2)[0], f.bytes(a, 2)[1]]);
    println!("window bcc 0x{:04X}, pop 0x{:04X} ({})", w(WINDOW_BCC), w(WINDOW_POP),
        if w(WINDOW_BCC) == 0 && w(WINDOW_POP) == 0 { "installed" } else { "as the boot window" });
    let v = install::variant(&f);
    let s0 = f.bytes(STAGE0, (STAGE0_END - STAGE0) as usize);
    let s0 = &s0[..s0.iter().rposition(|&b| b != 0xFF).map_or(0, |k| (k + 2) & !1)];
    println!("Seplos bootloader: {}; install steps 0x{:02X}; window reached: {}; a start goes to {:?}",
        match v { Some(install::Variant::Window) => "with the boot window", Some(install::Variant::Stock) => "stock", None => "UNKNOWN" },
        install::done_steps(&f, v, s0), install::window_reached(&f), install::boot_path(&f, s0));
    let st: Vec<_> = Slot::ALL
        .iter()
        .map(|&s| slot::check(s, f.bytes(s.record(), 0x24), f.bytes(s.base(), SLOT_SIZE as usize), crc::crc32))
        .collect();
    for s in &st {
        let log = pack::scan(f.bytes(s.slot.record() + REC_PACK_LOG, (PAGE_SIZE - REC_PACK_LOG) as usize));
        println!("slot {:?}: seq {} fault {:?} tried {} confirmed {} pack address {:?}", s.slot, s.seq(), s.fault, s.tried, s.confirmed, log.addr);
    }
    println!("stage 0 picks: {:?}", slot::select(&st[0], &st[1]));
    let m = u32::from_le_bytes(f.bytes(MARKER, 4).try_into().unwrap());
    println!("marker word 0: 0x{m:08X} ({})", if m == MARKER_BOOT { "BOOT: the Seplos bootloader starts the app itself" } else { "not BOOT: stage 0 runs" });
    match app::AppRecord::parse(f.bytes(APP_RECORD, 32)) {
        Some(r) => println!("app record: {:?}, app {}", r, if app_valid(&f, crc::crc32).is_some() { "matches" } else { "DOES NOT match" }),
        None => println!("app record: none (download mode)"),
    }
}
