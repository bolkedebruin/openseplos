//! BLE module on USART3 (full remap: PD8 TX / PD9 RX, 115200 8N1), as C
//! V1.43l does it for a standalone pack or a parallel master (rt+0x71 0 or
//! 1, C 0x08009AC4 -> 0x080093AC).
//!
//! The module is an HLK-B40 (Hi-Link) or a rebrand of it: the same AT set,
//! "XZH_B40_" for its "HLK_B40_" name, 115200 baud. Its lines on the board
//! (HLK-B40 manual, table 2 and 4.2; C's use matches):
//! - PB12: the module's RESET, active high;
//! - PC6: its function key, active low; a press of 0.5-3 s switches the
//!   module from transparent mode (where it starts) to AT command mode;
//! - PD14: its sleep input (high = hibernate, with SLEEPEN=1), low here;
//!   only C's parallel-slave sequence drives it high;
//! - PB13 / PD15: probably two of its status outputs (sleep state,
//!   connected, role); C never reads them.
//!
//! 1. Reset and key press (C counter in ms): PB12 high for 400 ms, low
//!    until 600 ms (reset); a 2 s wait for the module to start; PC6 low for
//!    1 s, high until 1.2 s (the key: AT command mode).
//! 2. Five settings, each as query, compare, set (C helper 0x080095D8):
//!    send the query; a reply equal to the wanted setting skips to the next
//!    setting; "OK" or "AT+NAME=PARA ERR" re-sends the query; any other
//!    reply sends the set command, which must be answered with "OK" or its
//!    own echo, then 500 ms pause. 500 ms without a reply re-sends.
//!    Settings: SLEEPEN=1, RFPOWER=16, NAME=<22 chars>, ROLE=1, ADVEN=1.
//! 3. AT+REBOOT=1, expecting its echo (else re-sent; 500 ms silence
//!    restarts from step 1), then the port becomes a Modbus slave at the
//!    pack address rt+0x70 (same handler as the RS485 ports).
//!
//! The name (C 0x0800991C) is the 22-character serial number from the
//! calibration page (+0x52, up to the first space/NUL/CR/LF, padded with
//! spaces), or "XZH_B40_" and 14 hex digits of the MCU unique ID when the
//! serial starts with "000".
//!
//! No PIN, pairing or bonding: C sends no such command, and whether this
//! module has one is not verified (no real module tested), so none is
//! sent. Anyone in radio range can connect; the Modbus port over BLE is
//! therefore read-only (`modbus::handler::refuse_on_port`, a deliberate
//! difference: C takes every write there).
//!
//! Not ported: the parallel-slave sequence (rt+0x71 >= 2, 0x08009758:
//! advertising off, then PD14 high: the module asleep). Rust never sets
//! rt+0x71.

pub const NAME_LEN: usize = 32;

/// C table 0x08009140 (index 9 is the name, built at run time).
pub fn command(n: u8, name: &[u8; NAME_LEN]) -> &[u8] {
    match n {
        1 => b"AT+VER=?\r\n",
        2 => b"AT+ROLE=?\r\n",
        3 => b"AT+ROLE=1\r\n",
        4 => b"AT+SLEEPEN=?\r\n",
        5 => b"AT+SLEEPEN=1\r\n",
        6 => b"AT+RFPOWER=?\r\n",
        7 => b"AT+RFPOWER=16\r\n",
        8 => b"AT+NAME=?\r\n",
        9 => cstr(name),
        10 => b"AT+ADVEN=?\r\n",
        11 => b"AT+ADVEN=1\r\n",
        12 => b"AT+TS=1\r\n",
        13 => b"AT+REBOOT=1\r\n",
        _ => b"",
    }
}

fn cstr(b: &[u8]) -> &[u8] {
    let n = b.iter().position(|&c| c == 0).unwrap_or(b.len());
    &b[..n]
}

/// C 0x0800991C: "AT+NAME=" + 22 characters + CR LF.
pub fn build_name(serial: &[u8], uid: [u32; 2]) -> [u8; NAME_LEN] {
    let mut n = [0u8; NAME_LEN];
    n[..16].copy_from_slice(b"AT+NAME=XZH_B40_");
    let hex = |v: u32| {
        let d = (v & 0xF) as u8;
        if d < 10 { b'0' + d } else { b'7' + d }
    };
    let s = |i: usize| serial.get(i).copied().unwrap_or(0);
    if s(0) == b'0' && s(1) == b'0' && s(2) == b'0' {
        for (k, i) in (0x10..0x18).enumerate() {
            n[i] = hex(uid[0] >> (4 * k));
        }
        for (k, i) in (0x18..0x1E).enumerate() {
            n[i] = hex(uid[1] >> (4 * k));
        }
    } else {
        let len = (0..0x1E).find(|&i| matches!(s(i), b' ' | 0 | b'\r' | b'\n')).unwrap_or(0x1E);
        if len != 0 {
            for i in 0..22 {
                n[8 + i] = if i < len { s(i) } else { b' ' };
            }
        }
    }
    n[0x1E] = b'\r';
    n[0x1F] = b'\n';
    n
}

/// C's line reader 0x08009BC2: the module's bytes up to CR LF (63 at
/// most), the line then held until it is taken; bytes that arrive
/// meanwhile, or past 63, are dropped.
pub struct LineReader {
    buf: [u8; 64],
    len: usize,
    ready: Option<usize>,
}

impl LineReader {
    pub const fn new() -> Self {
        Self { buf: [0; 64], len: 0, ready: None }
    }

    pub fn push(&mut self, b: u8) {
        if self.ready.is_some() || self.len >= 0x3F {
            return;
        }
        self.buf[self.len] = b;
        self.len += 1;
        if self.len >= 2 && self.buf[self.len - 2] == b'\r' && self.buf[self.len - 1] == b'\n' {
            self.ready = Some(self.len);
        }
    }

    /// The line, CR LF included, once it is complete.
    pub fn line(&self) -> Option<&[u8]> {
        self.ready.map(|n| &self.buf[..n])
    }

    /// Start a new line.
    pub fn clear(&mut self) {
        self.ready = None;
        self.len = 0;
    }
}

/// What the task must do after [`Ble::tick`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    None,
    /// The module's RESET (PB12, active high): true = held in reset.
    Reset(bool),
    /// The module's function key (PC6, active low): true = pressed (low).
    PressKey(bool),
    /// Send command `n` ([`command`]); drop any line received before.
    Send(u8),
    /// Configuration done: Modbus from now on.
    Modbus,
}

/// (first state, query, wanted reply) per setting.
/// The sequence's states, C's numbers (0x080093AC; module docs).
mod step {
    pub const START: u8 = 0;
    /// Reset: PB12 high 400 ms, low until 600 ms.
    pub const RESET_PULSE: u8 = 1;
    /// 2 s.
    pub const WAIT: u8 = 2;
    /// The key (PC6) pressed 1 s, released until 1.2 s: AT command mode.
    pub const KEY_PRESS: u8 = 3;
    /// The five settings, five states each ([`super::SETTINGS`], [`super::sub`]).
    pub const FIRST_SETTING: u8 = 4;
    pub const LAST_SETTING: u8 = 28;
    pub const REBOOT: u8 = 29;
    pub const REBOOT_ECHO: u8 = 30;
    /// AT done: the port is a Modbus slave.
    pub const MODBUS: u8 = 32;
}

/// A setting's states, from its first one; the fifth is a 500 ms pause.
mod sub {
    /// Send the query.
    pub const QUERY: u8 = 0;
    /// Its answer: the wanted setting skips to the next setting.
    pub const ANSWER: u8 = 1;
    /// Send the set command.
    pub const SET: u8 = 2;
    /// "OK" or its echo.
    pub const ECHO: u8 = 3;
}

const SETTINGS: [(u8, u8, &[u8]); 5] = [
    (4, 4, b"AT+SLEEPEN=1\r\n"),
    (9, 6, b"AT+RFPOWER=16\r\n"),
    (14, 8, b""), // the name
    (19, 2, b"AT+ROLE=1\r\n"),
    (24, 10, b"AT+ADVEN=1\r\n"),
];

pub struct Ble {
    /// C +0x8E.
    state: u8,
    /// C +0x8C: ms.
    ms: u16,
    /// C 0x2000092A.
    pub name: [u8; NAME_LEN],
    /// The last command sent (C +0x48), for the echo check.
    last: u8,
    serial: [u8; 0x1E],
    uid: [u32; 2],
}

impl Ble {
    pub fn new(serial: &[u8], uid: [u32; 2]) -> Self {
        let mut s = [0u8; 0x1E];
        let n = serial.len().min(0x1E);
        s[..n].copy_from_slice(&serial[..n]);
        Self { state: 0, ms: 0, name: [0; NAME_LEN], last: 0, serial: s, uid }
    }

    pub fn in_modbus(&self) -> bool {
        self.state == step::MODBUS
    }

    /// One 1 ms step; `line` is a complete reply (with CR LF) received
    /// since the last command was sent.
    pub fn tick(&mut self, line: Option<&[u8]>) -> Action {
        if self.state == step::MODBUS {
            return Action::None;
        }
        self.ms = self.ms.saturating_add(1);
        let st = self.state;
        match st {
            step::START => {
                self.ms = 0;
                self.state = step::RESET_PULSE;
                Action::None
            }
            step::RESET_PULSE => {
                if self.ms < 400 {
                    Action::Reset(true)
                } else if self.ms < 600 {
                    Action::Reset(false)
                } else {
                    self.ms = 0;
                    self.state = step::WAIT;
                    Action::None
                }
            }
            step::WAIT => {
                if self.ms > 2000 {
                    self.ms = 0;
                    self.state = step::KEY_PRESS;
                }
                Action::None
            }
            step::KEY_PRESS => {
                if self.ms < 1000 {
                    Action::PressKey(true)
                } else if self.ms < 1200 {
                    Action::PressKey(false)
                } else {
                    self.ms = 0;
                    self.state = step::FIRST_SETTING;
                    self.name = build_name(&self.serial, self.uid);
                    Action::None
                }
            }
            step::FIRST_SETTING..=step::LAST_SETTING => {
                let (base, query, wanted) = SETTINGS[((st - step::FIRST_SETTING) / 5) as usize];
                let wanted: &[u8] = if query == 8 { cstr(&self.name) } else { wanted };
                match st - base {
                    sub::QUERY => self.send(query, 1),
                    sub::ANSWER => {
                        if self.ms >= 500 {
                            self.ms = 0;
                            self.state -= 1;
                        } else if let Some(l) = line {
                            self.ms = 0;
                            if l == wanted {
                                self.state += 4;
                            } else if l == b"AT+NAME=PARA ERR\r\n" || l == b"OK\r\n" {
                                self.state -= 1;
                            } else {
                                self.state += 1;
                            }
                        }
                        Action::None
                    }
                    sub::SET => self.send(query + 1, 1),
                    sub::ECHO => {
                        if self.ms >= 500 {
                            self.ms = 0;
                            self.state -= 1;
                        } else if let Some(l) = line {
                            self.ms = 0;
                            let echo = command(self.last, &self.name);
                            if l == b"OK\r\n" || l == echo {
                                self.state += 1;
                            } else {
                                self.state -= 1;
                            }
                        }
                        Action::None
                    }
                    _ => {
                        if self.ms > 500 {
                            self.ms = 0;
                            self.state += 1;
                        }
                        Action::None
                    }
                }
            }
            step::REBOOT => {
                self.ms = 0;
                self.send(13, 1)
            }
            step::REBOOT_ECHO => {
                if self.ms >= 500 {
                    self.ms = 0;
                    self.state = step::START;
                } else if let Some(l) = line {
                    self.ms = 0;
                    if l == b"AT+REBOOT=1\r\n" {
                        self.state += 1;
                    } else {
                        self.state -= 1;
                    }
                }
                Action::None
            }
            _ => {
                self.ms = 0;
                self.state = step::MODBUS;
                Action::Modbus
            }
        }
    }

    fn send(&mut self, n: u8, next: u8) -> Action {
        self.last = n;
        self.state += next;
        Action::Send(n)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn line_reader_holds_one_line_and_drops_the_rest() {
        let mut r = LineReader::new();
        for &b in b"OK\r\nAT" {
            r.push(b);
        }
        assert_eq!(r.line(), Some(&b"OK\r\n"[..]));
        r.clear();
        assert_eq!(r.line(), None);
        for &b in b"AT+ROLE=1\r\n" {
            r.push(b);
        }
        assert_eq!(r.line(), Some(&b"AT+ROLE=1\r\n"[..]));
        r.clear();
        for _ in 0..70 {
            r.push(b'x');
        }
        r.push(b'\r');
        r.push(b'\n');
        assert_eq!(r.line(), None, "63 bytes at most, then nothing until a clear");
    }

    #[test]
    fn name_from_serial_or_uid() {
        let n = build_name(b"SP16S020P200A123 xyz", [0, 0]);
        assert_eq!(&n[..], b"AT+NAME=SP16S020P200A123      \r\n");
        let n = build_name(b"000", [0x89AB_CDEF, 0x0012_3456]);
        assert_eq!(&n[..], b"AT+NAME=XZH_B40_FEDCBA98654321\r\n");
        let n = build_name(b"ABCDEFGHIJKLMNOPQRSTUVWXYZ", [0, 0]);
        assert_eq!(&n[8..30], b"ABCDEFGHIJKLMNOPQRSTUV");
    }

    /// Run until the next Send, answering nothing.
    fn until_send(b: &mut Ble, max: u32) -> (u32, u8) {
        for t in 0..max {
            if let Action::Send(n) = b.tick(None) {
                return (t, n);
            }
        }
        panic!("no send");
    }

    #[test]
    fn silent_module_resends_the_first_query() {
        let mut b = Ble::new(b"000", [1, 2]);
        let (t, n) = until_send(&mut b, 10_000);
        assert_eq!(n, 4); // AT+SLEEPEN=?
        assert!((3800..3810).contains(&t), "{t}");
        let (t, n) = until_send(&mut b, 1000);
        assert_eq!((t + 1, n), (500, 4)); // re-sent 500 ms later
    }

    #[test]
    fn configured_module_goes_to_modbus() {
        let mut b = Ble::new(b"000", [1, 2]);
        let mut sent = Vec::new();
        let mut reply: Option<Vec<u8>> = None;
        for _ in 0..20_000 {
            let a = b.tick(reply.as_deref());
            reply = None;
            match a {
                Action::Send(n) => {
                    sent.push(n);
                    // Every setting already as wanted; the reboot echoes.
                    reply = Some(match n {
                        4 => b"AT+SLEEPEN=1\r\n".to_vec(),
                        6 => b"AT+RFPOWER=16\r\n".to_vec(),
                        8 => cstr(&b.name).to_vec(),
                        2 => b"AT+ROLE=1\r\n".to_vec(),
                        10 => b"AT+ADVEN=0\r\n".to_vec(), // differs: set it
                        11 => b"OK\r\n".to_vec(),
                        13 => b"AT+REBOOT=1\r\n".to_vec(),
                        _ => b"?".to_vec(),
                    });
                }
                Action::Modbus => break,
                _ => {}
            }
        }
        assert!(b.in_modbus());
        assert_eq!(sent, vec![4, 6, 8, 2, 10, 11, 13]);
    }
}
