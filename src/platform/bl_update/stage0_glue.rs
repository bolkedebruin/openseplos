//! The stage-0 install over Modbus (feature `stage0-install` only;
//! `stage0`, `bootimage::install`): its own unlock "S0IN", then stage 0
//! (`stage0.bin`, at most 980 bytes) into the staging buffer, then the
//! commit, which checks the flash (`stage0::check`: a Seplos bootloader it
//! knows, the areas it writes) and the pack's preconditions and runs the
//! install's half-word programs at once (about 600 from the boot-window
//! bootloader, 900 from a stock one; ~110 us each on the clone).
//!
//! | Register | Count | What |
//! |---|---|---|
//! | FC10 0xB070 | 2 | unlock: 0x5330 0x494E ("S0IN"); only while the slot channel is idle, done or failed |
//! | FC10 0xB072 | 4 | stage 0's size and CRC32 |
//! | FC10 0xB074 | 2-121 | a chunk: offset, bytes (in order) |
//! | FC10 0xB076 | 2 | commit: the CRC32 again |
//! | FC04 0xB030 | 9 | state (0 idle, 1 unlocked, 2 receiving, 3 staged, 4 installed, 5 failed), error (`InstallError`, 1-8, or a channel-like code), size (u32), received (u32), steps done from flash (`bootimage::install::step`: bit 0 code, 1 `bcc`, 2 `pop`, 3 record, 4 marker, 5 stock data, 6 stock loop branch), programs, the bootloader found (0 unknown, 1 boot window, 2 stock) |

use bootimage::layout::APP_BASE;

use super::channel::{crc32, State};
use super::stage0::{self, InstallError, View};
use super::{Mapped, CHANNEL, STAGING};
use crate::comms::modbus::map::exception::{ILLEGAL_DATA_ADDRESS, SLAVE_FAILURE};
use crate::shared::Shared;

#[derive(Clone, Copy)]
struct Session {
    state: u16,
    error: u16,
    size: u32,
    crc: u32,
    received: u32,
    programs: u16,
}

static SESSION: Shared<Session> = Shared::new(Session { state: 0, error: 0, size: 0, crc: 0, received: 0, programs: 0 });

/// Error codes (0xB031) besides `InstallError` (1-8).
const E_STATE: u16 = 0x20;
const E_CRC: u16 = 0x21;
const E_ORDER: u16 = 0x22;
const E_PRECONDITIONS: u16 = 0x23;

fn code(e: InstallError) -> u16 {
    e as u16
}

/// An install session is open (the slot channel's unlock waits).
pub fn active() -> bool {
    SESSION.with(|s| matches!(s.state, 1..=3))
}

pub fn read(addr: u16, count: u16, out: &mut [u8]) -> Result<usize, u8> {
    let s = SESSION.get();
    let v = stage0::variant(&View(&Mapped));
    let done = if s.state >= 3 {
        STAGING.with(|b| stage0::done_steps(&View(&Mapped), v, &b[..s.size.min(stage0::MAX as u32) as usize]))
    } else {
        stage0::done_steps(&View(&Mapped), v, stage0::stage0_in_flash(&Mapped, crc32))
    };
    let w = [s.state, s.error, (s.size >> 16) as u16, s.size as u16, (s.received >> 16) as u16, s.received as u16, done, s.programs, v.map_or(0, |v| v as u16)];
    let from = (addr - super::reg::STAGE0_STATUS) as usize;
    for (k, v) in w[from..from + count as usize].iter().enumerate() {
        out[2 * k..2 * k + 2].copy_from_slice(&v.to_be_bytes());
    }
    Ok(2 * count as usize)
}

pub fn write(addr: u16, n: usize, data: &[u8], failing: u16) -> Result<(), u8> {
    let word = |i: usize| u16::from_be_bytes([data[2 * i], data[2 * i + 1]]);
    let long = |i: usize| (word(i) as u32) << 16 | word(i + 1) as u32;
    let fail = |e: u16| {
        SESSION.with(|s| {
            s.error = e;
            if s.state == 3 || e < E_STATE {
                s.state = 5;
            }
        });
        Err(SLAVE_FAILURE)
    };
    let state = SESSION.with(|s| s.state);
    match (addr, n) {
        (super::reg::STAGE0, 2) => {
            let idle = CHANNEL.with(|c| matches!(c.state, State::Idle | State::Done | State::Failed));
            if [word(0), word(1)] != stage0::KEY || !idle {
                return Err(SLAVE_FAILURE);
            }
            SESSION.set(Session { state: 1, error: 0, size: 0, crc: 0, received: 0, programs: 0 });
            Ok(())
        }
        (super::reg::STAGE0_ANNOUNCE, 4) if state == 1 => {
            let size = long(0);
            if size == 0 || size as usize > stage0::MAX || size % 2 != 0 {
                return fail(code(InstallError::Size));
            }
            SESSION.with(|s| {
                s.size = size;
                s.crc = long(2);
                s.state = 2;
            });
            Ok(())
        }
        (super::reg::STAGE0_CHUNK, 2..=121) if state == 2 => {
            let (off, part) = (word(0) as u32, &data[2..]);
            let (received, size) = SESSION.with(|s| (s.received, s.size));
            if off != received || off + part.len() as u32 > size {
                return fail(E_ORDER);
            }
            STAGING.with(|b| b[off as usize..off as usize + part.len()].copy_from_slice(part));
            SESSION.with(|s| {
                s.received += part.len() as u32;
                if s.received == s.size {
                    s.state = 3;
                }
            });
            Ok(())
        }
        (super::reg::STAGE0_COMMIT, 2) if state == 3 => {
            let (size, crc) = SESSION.with(|s| (s.size, s.crc));
            if long(0) != crc || STAGING.with(|b| crc32(&b[..size as usize])) != crc {
                return fail(E_CRC);
            }
            if failing != 0 {
                return fail(E_PRECONDITIONS);
            }
            match install(size as usize) {
                Ok(n) => {
                    SESSION.with(|s| {
                        s.state = 4;
                        s.programs = n as u16;
                    });
                    Ok(())
                }
                Err(e) => fail(code(e)),
            }
        }
        (super::reg::STAGE0..=0xB077, _) => fail(E_STATE),
        _ => Err(ILLEGAL_DATA_ADDRESS),
    }
}

/// Check, then run the install (hardware); the half-words programmed.
fn install(size: usize) -> Result<u32, InstallError> {
    #[cfg(feature = "hal")]
    {
        use super::guard::FlashView;
        let app_len = stage0::app_len(super::hal::app_end());
        let rec = stage0::app_record(Mapped.bytes(APP_BASE, app_len), crc32).encode();
        let slots = super::channel::slot_states(&Mapped);
        STAGING.with(|b| {
            let s0 = &b[..size];
            let v = stage0::check(&Mapped, s0, &rec, &slots, crc32)?;
            crate::platform::boot::feed_watchdog();
            // The second guard (`hal::InstallFlash`): armed for this
            // variant, for this run only.
            let mut f = super::hal::InstallFlash::arm(v);
            stage0::run(&mut f, v, stage0::plan(v, s0, &rec)).map_err(|_| InstallError::Program)
        })
    }
    #[cfg(not(feature = "hal"))]
    {
        let _ = (size, APP_BASE);
        Err(InstallError::Bootloader)
    }
}
