//! Flash addresses (STM32F105VC-compatible, 256 KB, 2 KB pages).

pub const FLASH_BASE: u32 = 0x0800_0000;
pub const FLASH_SIZE: u32 = 0x4_0000;
pub const PAGE_SIZE: u32 = 0x800;

/// The Seplos bootloader region (pages 0-15). Pages 0-3 hold the Seplos
/// code, the boot window and stage 0 and are never erased again.
pub const BL_REGION: u32 = FLASH_BASE;
pub const BL_REGION_SIZE: u32 = 0x8000;

/// The boot window (`tools/seplos_bl/bootwin.S`): 44 bytes, entered from the
/// Seplos `main` (0x080017AA).
pub const WINDOW: u32 = 0x0800_1C00;
pub const WINDOW_END: u32 = 0x0800_1C2C;
/// The window's `bcc` back to its loop: zeroed, the window is one pass.
pub const WINDOW_BCC: u32 = 0x0800_1C20;
/// The window's `pop {r4, pc}`: zeroed, its two exits (a caught RFL, an
/// erased marker) slide through the literal pool into stage 0.
pub const WINDOW_POP: u32 = 0x0800_1C26;

/// Stage 0: from the end of the window to the end of page 3. Entered by
/// falling through the window's literal pool (`movs r4, r5; movs r0, #0`).
pub const STAGE0: u32 = WINDOW_END;
pub const STAGE0_END: u32 = 0x0800_2000;

/// The two bootloader slots (5 pages each) and their record pages.
pub const SLOT_SIZE: u32 = 5 * PAGE_SIZE;
pub const SLOT_A: u32 = 0x0800_2000;
pub const SLOT_B: u32 = 0x0800_4800;
pub const RECORD_A: u32 = 0x0800_7000;
pub const RECORD_B: u32 = 0x0800_7800;

/// The application (OpenSeplos or the C firmware), up to the marker page.
pub const APP_BASE: u32 = 0x0800_8000;
pub const APP_END: u32 = 0x0803_D000;
pub const APP_MAX: u32 = APP_END - APP_BASE;

/// The Seplos bootloader's marker page: "BOOT" in its first word starts the
/// application from the Seplos bootloader directly; the applications erase
/// the page (Modbus 0x1519) to ask for download mode.
pub const MARKER: u32 = 0x0803_D000;
/// "BOOT" as the Seplos bootloader compares it (0x080002B4).
pub const MARKER_BOOT: u32 = 0x424F_4F54;
/// The [`crate::app::AppRecord`] in the marker page.
pub const APP_RECORD: u32 = MARKER + 0x20;

/// The configuration pages (C's and OpenSeplos's), never touched here.
pub const CONFIG: u32 = 0x0803_E000;

/// RAM (64 KB). The application's initial SP must leave 16 bytes above it
/// (the Seplos jump pops them, `memory.x`).
pub const RAM_BASE: u32 = 0x2000_0000;
pub const RAM_END: u32 = 0x2001_0000;
pub const APP_SP_MAX: u32 = RAM_END - 16;

/// A bootloader slot: A = 0, B = 1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Slot {
    A,
    B,
}

impl Slot {
    pub const ALL: [Slot; 2] = [Slot::A, Slot::B];

    pub const fn index(self) -> u8 {
        match self {
            Slot::A => 0,
            Slot::B => 1,
        }
    }

    pub const fn from_index(i: u8) -> Option<Slot> {
        match i {
            0 => Some(Slot::A),
            1 => Some(Slot::B),
            _ => None,
        }
    }

    /// Where the slot's image starts (its link address).
    pub const fn base(self) -> u32 {
        match self {
            Slot::A => SLOT_A,
            Slot::B => SLOT_B,
        }
    }

    /// Its record page (commit, trial, confirm, pack config).
    pub const fn record(self) -> u32 {
        match self {
            Slot::A => RECORD_A,
            Slot::B => RECORD_B,
        }
    }

    pub const fn other(self) -> Slot {
        match self {
            Slot::A => Slot::B,
            Slot::B => Slot::A,
        }
    }

    /// The slot an image linked at `addr` belongs to.
    pub const fn at(addr: u32) -> Option<Slot> {
        match addr {
            SLOT_A => Some(Slot::A),
            SLOT_B => Some(Slot::B),
            _ => None,
        }
    }
}

/// The pages a slot write erases: its 5 image pages and its record page.
pub fn slot_pages(slot: Slot) -> impl Iterator<Item = u32> {
    let base = slot.base();
    (0..SLOT_SIZE / PAGE_SIZE).map(move |k| base + k * PAGE_SIZE).chain(core::iter::once(slot.record()))
}

/// The page that holds `addr`.
pub const fn page_of(addr: u32) -> u32 {
    addr & !(PAGE_SIZE - 1)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn regions_tile_the_bootloader_area() {
        assert_eq!(STAGE0_END, SLOT_A);
        assert_eq!(SLOT_A + SLOT_SIZE, SLOT_B);
        assert_eq!(SLOT_B + SLOT_SIZE, RECORD_A);
        assert_eq!(RECORD_A + PAGE_SIZE, RECORD_B);
        assert_eq!(RECORD_B + PAGE_SIZE, APP_BASE);
        assert_eq!(BL_REGION + BL_REGION_SIZE, APP_BASE);
        assert_eq!(STAGE0_END - STAGE0, 980);
        assert_eq!(SLOT_A % PAGE_SIZE, 0);
        assert_eq!(SLOT_B % PAGE_SIZE, 0);
        // A vector table needs 128-byte alignment (VTOR.TBLOFF).
        assert_eq!(SLOT_A % 128, 0);
        assert_eq!(SLOT_B % 128, 0);
    }

    #[test]
    fn slot_pages_are_its_own() {
        let a: [u32; 6] = core::array::from_fn(|k| slot_pages(Slot::A).nth(k).unwrap());
        assert_eq!(a, [0x0800_2000, 0x0800_2800, 0x0800_3000, 0x0800_3800, 0x0800_4000, 0x0800_7000]);
        let b: [u32; 6] = core::array::from_fn(|k| slot_pages(Slot::B).nth(k).unwrap());
        assert_eq!(b, [0x0800_4800, 0x0800_5000, 0x0800_5800, 0x0800_6000, 0x0800_6800, 0x0800_7800]);
        assert_eq!(Slot::at(SLOT_B), Some(Slot::B));
        assert_eq!(Slot::at(APP_BASE), None);
    }
}
