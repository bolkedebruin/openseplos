# The OpenSeplos bootloader

A Rust bootloader for the Seplos 48200 V3 board, installed next to the
Seplos bootloader, which stays as the last-resort fallback. On the real
pack since 2026-12-02: stage 0 (948 bytes, SHA-256 5270585b...) and slot A
1.0.0; everything after that (1.1.0, the new stage 0) emulator only.

Crates: `bootimage/` (formats, CRC, the update session; no_std, host-tested)
and `bootloader/` (`openseplos-bl` for a slot, `stage0`). Tool:
`tools/osbl/osbl.py`. Inspector: `cargo run -p bootimage --example inspect
-- flash.bin`.

## Why

The Seplos bootloader (with our boot window, `tools/seplos_bl`) accepts any
valid RFL in the first second of every start, whatever its address and
whatever the reset: on a shared RS485 bus a pack that restarts during
another pack's update is caught and follows the transfer (`TODO.md`, "The
boot window on a shared bus"). It checks nothing but the "BOOT" word before
it jumps, its WFD writes anywhere (itself included), and a packet smaller
than a page wipes its neighbours. The Rust bootloader fixes these without
touching what works: UpdateBMS and `fake_updater.py` run unchanged, and the
C firmware V1.43l starts through it exactly as through the Seplos one.

## Layout

| Where | What | Written |
|---|---|---|
| 0x08000000-0x08001A2B | Seplos bootloader | never (a stock one: its download loop's `b.n` 0x080017BE and the data 0x080017C4-0x080019DB zeroed, below) |
| 0x08001A2C-0x08001A47 | stock install only: the trampoline (`bl` the window, a copy of the Seplos download loop) | install, once |
| 0x08001B24-0x08001BFD | landing pad: 106 `nop`, `bl 0x080002A8`, `b 0x08001C26` (below) | install, once |
| 0x08001C00-0x08001C2B | boot window (44 bytes); `bcc` at 0x08001C20 and `pop {r4, pc}` at 0x08001C26 zeroed | install (2 half-words to 0x0000; a stock install writes it so) |
| 0x08001C2C-0x08001FFF | stage 0 (968 of 980 bytes; the development pack's, installed 2026-12-02: 948, without the watchdog) | install, once |
| 0x08002000-0x080047FF | slot A (10 KB, pages 4-8) | slot updates |
| 0x08004800-0x08006FFF | slot B (pages 9-13) | slot updates |
| 0x08007000 / 0x08007800 | record page of slot A / B (pages 14 / 15) | slot updates; marks; pack log |
| 0x08008000-0x0803CFFF | application (OpenSeplos or C) | downloads |
| 0x0803D000 | marker page: word 0 Seplos "BOOT"; `AppRecord` at +0x20 | applications (erase), downloads |
| 0x0803E000- | configuration | never here |

Record page: `SlotCommit` (32 bytes) at +0, trial mark (u16) at +0x20,
confirm mark (u16) at +0x22, pack config log from +0x40. All written from
the erased state only.

RAM: only 0x20000000-0x2000197F, the RAM the Seplos bootloader already uses
(its data and its initial SP 0x20001980). OpenSeplos's `.uninit` (crash
record, log ring, boot record at 0x20005420-0x20006480) and V1.5D's mailbox
at 0x2000FFE0 are never touched.

## Activation: the marker word

The Seplos bootloader jumps to the application when marker word 0 is
"BOOT"; otherwise its window's exits lead into stage 0 (below; a stock
bootloader: its download loop slides into the trampoline, which calls the
window). So:

- word 0 "BOOT": the Seplos bootloader starts the application itself (the
  Rust bootloader is bypassed: before the install, after an uninstall, or
  after an update through the Seplos fallback);
- word 0 anything else: every start runs stage 0 -> the Rust bootloader.

The applications erase the marker page for an update (Modbus 0x1519): that
keeps meaning "download mode" for both bootloaders. The Rust bootloader
never writes "BOOT"; after a download it writes the `AppRecord` at +0x20 and
leaves word 0 erased. Uninstall: erase the marker page and program "BOOT".

## Stage 0

Reached by falling through the window: with its `pop {r4, pc}` zeroed, both
exits of the window (a caught RFL, an erased marker returning from the
Seplos marker check 0x080002A8) run on into the literal pool (`movs r4, r5;
movs r0, #0`, harmless) and into 0x08001C2C. The Seplos start-up has run
(clocks, SysTick, outputs and power hold, UART4); the stack holds the
window's frame {r4, lr}. Stage 0 (`src/stage0.rs`, no RAM, no panic path):

1. `slot::verdict` for both slots: commit record (magic, format, own CRC,
   slot, seq, board, length), CRC-32 of the image, header (magic, link
   address = the slot, board), vectors (SP in RAM, reset handler Thumb and
   inside the image), and no failed trial (tried and never confirmed).
2. `slot::choose`: the usable slot with the higher sequence number. After
   three bootloader faults in a row (BKP DR39, counted by the bootloader's
   fault handler) the other slot; after six none.
3. A slot never started before gets its trial mark (one half-word 0x0000
   at record +0x20) before it runs. If the mark does not read back, the slot
   is not started. Then (since 2026-12-06, new installs only; not the real
   pack's stage 0) the IWDG starts (/256, RLR at its reset value 0xFFF: 26
   s, 17-35 s over the LSI's range), so a slot that hangs anywhere in its
   trial start resets and is skipped; only on that start, so a confirmed
   slot that starts C never has a watchdog it cannot feed. MSP and reset
   vector from the slot's table, VTOR = its base.
4. No slot: the application directly, if its `AppRecord` and CRC check out,
   with the Seplos contract (the Seplos deinit 0x080002D8, 16 bytes popped).
5. Neither: `cpsie i; pop {r4, pc}`, exactly the window's original exit:
   Seplos download mode, the last resort (UpdateBMS works; its WFG writes
   "BOOT" and the Seplos bootloader starts the application directly
   afterwards).

## The Rust bootloader (a slot)

`src/main.rs`, 9.2 KB of 10 KB (1.1.0), one binary per slot (feature
`slot-b`), interrupts masked throughout, everything polled.

The watchdog (1.1.0), first thing: the IWDG (/256, 0xFFF: 26 s) when
something will feed it (`bkp::watchdog_at_start`): on the slot's trial
(record: tried, not confirmed), when the `AppRecord` says the application
confirms its starts (OpenSeplos, which reprograms it to ~4 s in
`start_core` and feeds it), and without an `AppRecord` (download mode).
Never for a C application outside a trial: the IWDG cannot be stopped and
C never feeds it. Fed for every millisecond the SysTick clock counts
(download mode, the window, the 60 s idle) and in the power-off loop. DR40
holds `0xB1xx` (`bkp::running`) while the bootloader runs; an IWDG reset
found with it at the next start is a bootloader hang and counts in DR39
like a fault.

Start-up as the Seplos bootloader: outputs (0x08000B24: every MOSFET gate
low, PE9 power hold high, start-up inputs floating), LEDs off (0x08000F9C),
the 48 MHz PLL (0x0800132C, skipped when already running; HSE missing, or
since 1.1.0 a PLL that does not lock, every wait bounded: HSI instead of
the Seplos hang), SysTick 1 kHz, UART4 19200. RCC_CSR is only read (the
applications read and clear the flags).

Decision:

| Condition | Then |
|---|---|
| no `AppRecord`, or the application's CRC or vectors do not match | download mode, open listening |
| the application confirms its starts (trailer flag) and BKP DR42 counts 6 unconfirmed starts (not after a power-on) | download mode, addressed listening |
| power-on (PORRSTF), or the reset pin alone (PINRSTF without an internal cause) | boot window: 1 s of addressed listening. Under the C firmware every restart opens it: C never clears RCC_CSR, so PORRSTF stays set from the power-on (accepted: C packs are standalone, and only an RFL for this pack is answered) |
| otherwise, or the window ends | the application |

Listening: **open** = RFL with ADR 0 or this pack's address, errors answered
as the Seplos bootloader; Modbus 0x1519 = 0x55AA to address 0 or this
pack's echoed (UpdateBMS re-entering). **Addressed** = only an RFL whose ADR
is this pack's address; everything else unanswered until then (no 'N'
replies, no echo). The pack's address: the last valid entry of the pack log
in its slot's record page (`bootimage::pack`), written by the application:
0 standalone (UpdateBMS's RFL has ADR 0), 1-253 a bank address, 0xFE in a
bank without an address (no RFL matches). No entry: standalone (address
0), so UpdateBMS reaches a single pack and a C pack as before.

Download mode: `bootimage::session` (host-tested). Differences from the
Seplos bootloader, all on the safe side: WFE erases the marker page (the
application is invalid from then on); WFD writes only into
0x08008000-0x0803CFFF, erases each page the first time a packet of this
session touches it, and leaves a packet already written in this session;
WFG checks the image before it writes the `AppRecord` and starts it:
every byte from 0x08008000 to the end of what was written came from a
packet of this session, without a gap (packets in order or repeated; a
page no packet touched would keep the old application's bytes); its
trailer's CRC end to end, required when the image claims one (vector-table
words 7-8 "OSTR" + the trailer's address, written by `tools/mkimage.py`
since 2026-12-06: a truncated OpenSeplos image is not taken for a C image
without one), or without a trailer the CRC of what was written; and the
vector table. Otherwise 'N' 2 and download mode stays. C V1.43l/V1.5D
(no gaps, words 7-10 zero) pass as before. RFD (read back, the emulator
model's command) is answered.

60 s without a frame for us: if no WFE was accepted in this session and
the application checks out, it starts again: by its record, or, when an
application's 0x1519 erased the record with the marker page, by the copy
the bootloader keeps of the last started application's record (BKP
DR34-DR38, kept over the 0x1519 reset), matched against flash byte for
byte and written back to the marker page. An accidental 0x1519 does not
switch a battery pack off and leave the inverter without it (emulator: C
V1.43l back 60 s after the 0x1519, the record restored). Otherwise (no
valid application, or a write started and not finished): power off (PE9
low), as 0x08000390.

Failed starts and the application's safe mode: DR42 counts the starts
since the application last confirmed (60 s of normal running, or a
deliberate 0x1518 reset, also from its safe mode). OpenSeplos counts its
own failed starts in RAM and runs its safe mode at the 4th (outputs off,
Modbus on UART4: the crash log stays readable and an update works); safe
mode never confirms by itself. The bootloader holds download mode only at
the 7th unconfirmed start: starts 1-3 the application, 4-6 its safe mode,
7 the hold. A power-on clears both counts. The hold's idle end starts the
application again (it checks out), so a crash loop alternates 60 s of
download mode with a start attempt, outputs off throughout.

Starting the application, the Seplos contract: UART4 and its DMA off,
PC10/PC11 pulled down, DMA clocks off, AFIO and PWR clocks on (0x080002D8);
VTOR 0x08000000; SysTick running at 1 kHz with its interrupt enabled;
PRIMASK set; MSP from the application's table and 16 bytes popped from it
(`ldmia sp!, {r4-r6, lr}`, 0x08000D00). Before it: DR39 cleared (the
start path worked), the slot's confirm mark only after a download this
session wrote and checked (1.1.0; see "Updating a slot"), BKP DR40 =
0xB0xx (hand-over: slot, window, after a download, the slot on its trial),
DR42 counted. With the watchdog running and an application without the
confirm flag (C), outside a trial: a reset first, and the next start runs
it without the watchdog (emulator: C V1.43l written through slot B, one
reset, then 105 s of C without one).

A fault or panic in the bootloader: gates low, DR39 + 1, DR40 cleared,
reset. A hang: the watchdog's reset, DR39 + 1 at the next start.

## Records and formats (`bootimage`)

All little-endian, each with its own CRC-32 (zlib's).

- `slot::SlotHeader` at slot +0x40: "OSBH", format 1, length 32, link
  address, board id, version, flags.
- `slot::SlotCommit` at record +0: "OSBC", format 1, slot, seq, len, CRC of
  the image's first len bytes, board, version, CRC.
- `app::Trailer` (32 bytes after an image, `tools/mkimage.py`, `osbl.py
  build`): "OSTR", format 1, kind (1 app, 2 bootloader), len, CRC, board,
  flags (bit 0: the application confirms its starts; set when its ELF
  defines `OSBL_CONFIRMS_BOOT`), base, CRC. The trailer claim
  (`app::claimed_trailer`, applications only): vector-table words 7 and 8
  (reserved, never read by the core) "OSTR" and the trailer's address,
  inside the CRC.
- `app::AppRecord` at 0x0803D020: "OSAP", format 1, source (trailer,
  written, installer), len, CRC, board, flags, CRC.
- `pack` log entries `[0x5A, addr, !addr, crc8]` (CRC-8/SMBUS of the
  first three bytes; two half-words: a cut leaves an entry that does not
  check). The application appends to the selected slot's page, never
  erasing it (the one write into the running slot's pages).
- `bkp`: DR39 `0xFA0n` bootloader faults and hangs, DR40 `0xB0xx`
  hand-over (bit 4 `HANDOFF_TRIAL`: the slot is on its trial, 1.1.0) or
  `0xB1xx` while the bootloader runs (1.1.0), DR42 `0xBC0n` failed starts
  (the application writes 0xBC00 after 60 s).
- Board id 0x04184820; `mcu_ok(idcode, cpuid, flash_kb)`.

## Updating a slot (the firmware's update channel, `bl-channel`)

Target: `slot::install_target` (the slot not selected now). Refused while the
selected slot is not confirmed, and (since 2026-12-06) when the image's
version is older than the selected slot's (`slot::version_ok`, error 30;
the same version is allowed). A deliberate downgrade: the unlock key "BLDN"
(0x424C 0x444E) instead of "BLUP", `blupdate.py send --allow-older`. Order:
erase the target's record page and its 5 pages; program the slot file
(image + trailer) and read it back; the first pack log entry; the
`SlotCommit` (seq = the other's + 1) last; `check` + `select` must now give
the target. A cut anywhere leaves the old slot selected (the new one has
no valid commit or no matching CRC).

The trial. Stage 0 tries a new slot once: tried and not confirmed by the
next start = failed, skipped for good, the old slot runs. Who confirms:

- 1.0.0 (the development pack's slot A): itself, as soon as it entered download
  mode or started the application (and each time it cleared DR39). A slot
  that started the application but broke on application updates was
  confirmed at once, and then could neither update the application nor be
  replaced (the channel needs the application in its normal run).
- 1.1.0: itself only after a WFG that wrote and checked what its session
  downloaded (its update path works). Otherwise it starts the application
  with `HANDOFF_TRIAL`, and the application confirms the slot once its
  start is good (60 s healthy, `boot::confirm_to_bootloader`), from the
  update task (`platform::bl_update::confirm`: exactly that slot's confirm
  half-word, only when stage 0's check fails on nothing but the pending
  trial, erased before, read back, its own armed guard; the second narrow
  exception next to the pack log). DR39 is cleared only when the
  bootloader starts the application, so a download path that faults or
  hangs every time reaches stage 0's switch after three.

A new slot whose application does not run healthy for 60 s, that hangs
(its watchdog), faults, or loses power in that first start falls back: stage
0 runs the other slot, or the application directly. During those 60 s the
channel sees it as failed (tried, not confirmed) and the other slot as
selected. Recovery: the update channel commits the slot again (its target
is then that slot). Order for the development pack: first an application with
`bl_update::confirm` (2026-12-06 or later), then the 1.1.0 slot; an older
application never confirms it and it falls back, safely. Nothing changes on
the development pack before that slot is installed: the hand-over from 1.0.0 has
no trial bit and its slot is confirmed.

## The zero-erase install

From the development pack's bootloader (`bl_win.bin`, SHA ece138ee..., the
Seplos bootloader with the boot window) to the installed state using only
half-word programs that are allowed without an erase: into erased (0xFFFF)
half-words, or 0x0000 over existing ones (RM0008: the one exception to
PGERR). `osbl.py install-ops` lists them (4904 half-words):

| Step | Writes | Boot path after it |
|---|---|---|
| s1 | the landing pad into 0x08001B24.. and stage 0 into 0x08001C2C.. (erased) | unchanged: nothing reaches either while the window's `bcc` and `pop` are intact |
| s2 | slot A image + trailer, pack log entry, `SlotCommit` (seq 1) into pages 4-8, 14 (erased) | unchanged |
| s3 | 0x08001C20 `bcc` d3f3 -> 0000 | the window is one pass (no RFL can arrive in it): the Seplos window's bank hazard is gone; marker "BOOT" -> application |
| s4 | 0x08001C26 `pop` bd10 -> 0000 | "BOOT" -> application as before; an erased marker -> stage 0 -> slot A |
| s5 | `AppRecord` into 0x0803D020 (erased) | unchanged ("BOOT" still there) |
| s6 | 0x0803D000 (low half of "BOOT") 4f54 -> 0000 | **the switch**: every start through stage 0 -> slot A |

Every state between any two half-word writes boots the application: s1, s2
and s5 write where nothing executes or reads before the switch; s3, s4 and
s6 are single half-words. A cut inside a half-word program can leave it
partly programmed (some of the bits it clears still 1):

- s6: any partial value of the low half makes word 0 not "BOOT" -> stage 0
  -> slot A with a valid `AppRecord` (s5 is done): boots.
- s4: the `pop` executes only with an erased marker (the RFL exit is dead
  after s3); with "BOOT" it is never reached: boots. A repeated 0x0000 write
  completes it.
- s3: the `bcc` is executed on every start: the one exposure, one half-word
  of about 50 us. A partial value is mostly a harmless instruction or a
  branch not taken, but a `bne`/`bcc` taken to a wrong target can land in
  the erased gap before the window, inside stage 0, or inside the window.
  The landing pad catches the first kind: every target of a backward
  branch (0x08001B24 + 2s, s a subset of 0x73's bits, up to 0x08001BEA)
  is a `nop` sliding into the window's own exit (the marker check and
  jump, then its `pop`). Every partial value was booted in the emulator
  (results below).

Repeat each zero write once if it does not read back 0x0000. Preconditions:
pages 0-3 equal `bl_win.bin` (stage 0's area may hold a prefix of the same
bytes), pages 4-15 erased, "BOOT" in word 0, slot A `check`ed usable before
s3.

The clone takes 0x0000 over programmed flash (measured 2026-12-02, TODO.md)
and refuses any other value there (PGERR). Had it refused 0x0000: s6 becomes "erase the marker page, program the `AppRecord`"
(exposure: an erased marker = download mode of the Rust bootloader, not a
brick), but s3/s4 then need page 3 erased and rewritten (0x08001800-0x08001FFF:
Seplos code and its scatter-load data, the window, stage 0): about 60 ms
(erase 20-40 ms + 750 half-words) during which a cut leaves the pack
without a working bootloader, the same exposure as the boot-window install
of 2026-11-25 (page 2).

## The install from a stock Seplos bootloader (the installer pack)

Other owners' packs run the Seplos bootloader as it leaves the factory
(SHA-256 6c90b8fa..., `firmware/seplos_bootloader.bin`): no boot window,
the Seplos `main` calls the marker check itself. The installer image (the
normal firmware with `--features stage0-install`, `mkimage.py
--installer`) takes both: `bootimage::install` holds the plan, the checks,
the guard and their tests; `src/platform/bl_update/stage0.rs` and
`stage0_glue.rs` run it (Modbus 0xB070-0xB076, status 0xB030-0xB038);
`tools/install_openseplos.py` drives the whole move.

**Only 0x0000 over programmed flash.** The clone refuses a non-zero value
over a programmed half-word (PGERR, measured 2026-12-02), as RM0008 says:
no branch can be retargeted, an instruction can only become `movs r0, r0`.
The TODO's note was right for the reset vector (0x080001F5 can never reach
0x08001A2C by clearing bits) and for every call (a `bl` would need non-zero
values). What works is a slide:

```
0x0800179C main: ... bl 0x080002A8   marker check: "BOOT" -> the app (no return)
0x080017AE loop: ldr r0, =0x2000002C; bl frames; ldr r0, ...; bl other; bl idle
0x080017BE       b.n loop             <- zeroed: falls through
0x080017C0       .word 0x2000002C     as code: movs r4, r5; movs r0, #0
0x080017C4-0x080019DB data            <- zeroed: movs r0, r0 (267 half-words)
0x080019DC       .word 48000000       as code: ldr r0, [r0, #64] (r0 = 0: reads 0x40)
0x080019E0-0x08001A2B scatter table, initial RAM values: shifts/adds on registers only
0x08001A2C trampoline (erased before): bl 0x08001C00; the Seplos loop again
```

The data zeroed is read only in Seplos download mode, or only as
values: the SysTick handler's LED patterns (0x080017C4, read from 150 ms
after the start, a value for the LED outputs: zero = LEDs off), the
template of the Modbus 0x1519 request and the CRC-16 tables (0x080017CE-
0x080019D8; used only by 0x08001714 to recognise 0x1519 in download mode).
The clock constant (0x080019DC, read by the start-up at every start), the
scatter-load table and the initial RAM values stay. Literal references
into the zeroed range: exactly those three (`the_stock_layout` test). The
slide's instructions after the zeroed range are register-only (the test
decodes them); the one load reads 0x00000040 (the boot alias of the vector
table).

Then the **trampoline** at 0x08001A2C (28 bytes, `bootimage::install::
TRAMPOLINE_CODE`): `bl 0x08001C00` (the window, written with its `bcc` and
`pop` zeroed: one pass of the frame handlers, the marker check, then the
literal pool into stage 0, with the window's frame {r4, lr = 0x08001A31} on
the stack exactly as from the boot-window bootloader), then a copy of the
Seplos download loop (the same five instructions and literal as
0x080017AE). Stage 0's last resort, `pop {r4, pc}`, returns into that loop:
the Seplos download mode, without its LEDs and without its 0x1519 echo (the
CRC tables are gone), RFL/WFE/WFD/WFG intact (byte-sum checksums).

| Step | Writes | Boot path after it |
|---|---|---|
| s1 | landing pad, trampoline 0x08001A2C, window (final: `bcc`, `pop` 0), stage 0 (all erased flash) | unchanged: nothing reaches them |
| s2 | slot A, by the update channel (before the install) | unchanged |
| s7 | the data 0x080017C4-0x080019DB to 0 (267 half-words) | "BOOT" -> app; Seplos download mode without LEDs and 0x1519 echo |
| s8 | the loop's `b.n` 0x080017BE to 0 | "BOOT" -> app; an erased marker -> one Seplos loop pass -> slide -> stage 0 -> slot A |
| s5 | `AppRecord` (erased) | unchanged |
| s6 | the marker's low half to 0 | **the switch** |

Nothing a "BOOT" start runs or reads is written before s6 (the guard
admits nothing below 0x080017BE nor at 0x080019DC-0x08001A2B; the
`stock_order_and_download_path` and `the_guard_admits_only_the_install`
tests sweep it). s7 and s8 are zero-writes, repeated by a resumed install
whatever a cut left. A partial s8 or s7 value only matters on the download
path, which no start takes while the marker is "BOOT". s6's partial values
are all "not BOOT", with every piece of stage 0's path in place: stage 0.
So the stock path's exposure is smaller than the boot-window path's (whose
`bcc` runs at every start): none on the "BOOT" path at all. Host tests
(`bootimage::install::tests`): a cut before every one of the 912 programs
(the boot path model `boot_path`: the application; the check passes; the
install resumes to the same flash), the partial values of every zero-write
over programmed flash (all subsets up to 12 bits, a spread above), refusals
(one byte changed anywhere in the Seplos code, the data zeroed before the
code is in place, foreign bytes in the gap, window or stage-0 area, slots,
marker, record).

**Fingerprints** (no Seplos bytes in the firmware or the pack): CRC-32 of
the code 0x08000000-0x080017C3 with the loop branch counted as its original
when it is that or a part of it (0xE24F41E6), of the tail 0x080019DC-
0x08001A2B (0xA3D2F1E4), and of the data (0xBF5FA50F) while untouched, or,
once the install has begun, the trampoline and the window complete in front
of it. The boot-window bootloader keeps its CRC (0xBA41231C, its `bcc` and
`pop` counted as originals when they are those or a part of them). Anything
else: refused before the first write (error 2).

**Two flash unlocks before stage 0.** On the stock path the Seplos marker
check (0x080002A8, which starts with FLASH_Unlock 0x08000900, the
StdPeriph routine: the key sequence unconditionally, never a lock) runs
twice before stage 0: from `main`, then from the window. The Seplos
download mode does the same at every update (the marker check, then WFE's
own FLASH_Unlock at 0x08000642, the controller still unlocked) and works
on the development pack's clone (the updates through the stock bootloader up to
2026-11-25, the diagnostic C build that installed the window among them):
a second key sequence on an unlocked controller is taken. Stage 0 programs
the trial mark after it (emulator: every stock run below).

**What a stock-installed pack differs in** from the developer's: the Seplos
`main` still calls the marker check at 0x080017AA (the window is reached
from the download loop, `install::window_reached`; `channel::stage0_active`
asks it); the Seplos download mode as the last resort lacks the 0x1519 echo
(UpdateBMS, which sends 0x1519 first, may not get on; the driver's
`recover` sends RFL directly).

**Not built (judged not worth the risk):** a page rewrite of page 2 to give
the stock bootloader the boot window (the 2026-11-25 method: ~20 ms erase
plus ~120 ms of programs during which a cut leaves no bootloader); not
needed now. Other Seplos bootloader versions (48100, V10 boards): refused
until their fingerprints and layouts are known.

The installer pack (`osbl.py pack`, into `target/openseplos-installer/`):
both images, the slot files, stage 0, the driver with `blupdate.py`, the
ELFs, `manifest.json`, `README.md` (`tools/osbl/pack_readme.md`) and
`SHA256SUMS`. The driver: `check` (reads only), `install` (resumes from any
state it finds), `recover` (a pack in a bootloader's download mode),
`flash` (one image, nothing else).

## Emulator results (2026-12-02, engine 1d79ef6a, emulator 384758c/756a5c8)

All runs from whole flash files (`osbl.py flash`), C V1.43l unless named.

- **Start:** Seplos start-up, stage 0 at 11 ms, slot A at 37.5 ms (CRC of
  both slots), power-on window, application at 1154 ms (C) / 1254 ms
  (OpenSeplos, its CRC over 174 KB). Through the Seplos bootloader: 1012 ms.
  Trial and confirm marks written at the first start. CAN frames, 110 s
  (C) and 300 s (OpenSeplos): the same distinct frames on both paths (one
  extra OpenSeplos start-up sample, limits 0 at +280 ms, a console
  sampling artefact).
- **Update** (unchanged `fake_updater.py`, `emu_bridge`): 0x1519 -> C
  erases the marker -> software reset (no window) -> download mode ->
  RFL/WFE/50 WFD/WFG -> V1.5D answers 0x1700. With flash timing, WFD
  replies came late and were resent: the session recognised them as
  written. A pack that confirms its starts: DR42 counted.
- **Window:** power-on + `--catch` (RFL ADR 0, standalone): caught and
  updated. Pack address 5: the same RFLs unanswered through the whole
  window, application at 1155 ms. Software reset (`--reset-csr
  0x14000000`): no window, application at 155 ms.
- **Slots and fallbacks:** A corrupt -> B; B corrupt -> A; B tried and
  never confirmed -> A; both clean -> B (seq 2); DR39 = 3 faults -> the
  other slot, 6 -> the application directly; no slots + record -> stage 0
  starts the application (291 ms, bitwise CRC); no slots + erased marker
  -> Seplos download mode; erased marker -> Rust download mode.
- **Boot counter** (with the hold at 3, before decision 3 moved it to 6):
  DR42 = 2 after a software reset -> application; DR42 = 3 -> download
  mode; DR42 = 3 after a power-on -> application.
- **Accidental 0x1519** (C V1.43l, no update follows): download mode from
  24.5 s, application again at 84.6 s (60.1 s idle), its record restored
  from the BKP copy; C ran on to the end of the run (358 s).
- **Crash loop vs. safe mode** (bl-channel's firmware, `--features
  crash-test`, 0x1519 = 0xDEA0 panicking every start): starts 1-3 the
  application, 4-6 its safe mode ("SAFE MODE: 3 failed starts", the log
  showing the previous panic), the 7th the bootloader's hold (60.4 s
  between slot A and the application), then a start attempt, the hold
  again at the 8th.
- **Install:** every step boundary and 40 random states between single
  half-word writes boot the application (the Seplos window until s3, one
  pass after s3, through slot A after s6). Half-done zero writes: s4 all
  126 patterns and s6 all 254 boot; s3 (`bcc`, 2046 patterns) with the
  landing pad: 1974 boot, 6 reach the Rust bootloader's download mode
  (recoverable with UpdateBMS), 66 do not start (56 branches into stage 0's
  code, 6 into the window, 4 `stmia`); without the pad 122 did not start.
- **Power cuts in an update** (`--flash-cut N:power:rand`, then a
  power-on; 63 cuts: page erases, program-run edges, all 16 half-words
  of the AppRecord, the new application's first writes): every run starts
  either the old application (record and CRC valid), the new one (record
  and CRC valid), or the Rust bootloader's download mode (record not
  valid). Never an application with a bad CRC, never a hang.
- **A cut in a new slot's first start** (between its trial mark and its
  confirm, about 1.1 s with the window): the slot counts as failed;
  stage 0 runs the other slot or the application directly. Recoverable by
  committing the slot again.

Possible next step for s3: landing slots inside stage 0 at the 7 groups of
targets (0x08001C44 + 0x20k, 8 bytes each), with part of stage 0 moved
below the pad; would leave 10 of 2046 patterns that do not start. Not done:
stage 0 would need restructuring for 56 patterns of a ~50 us window.

## Emulator results (2026-12-06, the hardening)

Flash files from `osbl.py region/flash`; the development pack's stage 0 (948
bytes, the e2e634b build's `stage0.bin`, kept outside the repository),
slot A 1.0.0 (the e2e634b build) unless named; the application OpenSeplos
from this branch with the trailer and its claim.

- **Update of the old pack:** slot A 1.0.0 running, `blupdate.py send`
  slot_a.bin slot_b.bin (1.1.0): slot B written, seq 2, verified.
- **Trial:** power-on: stage 0 -> slot B at 67 ms, its IWDG (26214 ms),
  window, application at 1320 ms with the trial bit; the application
  confirmed slot B at 61 s ("bootloader slot 1 confirmed"); B: trial
  0x0000, confirm 0xC0F1, selected.
- **A hanging trial slot** (a 1.1.0 build with a loop after UART4's init):
  stage 0 -> slot B, IWDG; reset at 26.28 s; stage 0 -> slot A (B: failed
  its trial) -> the application.
- **Application updates through slot B** (`fake_updater.py`, unchanged):
  OpenSeplos -> OpenSeplos; OpenSeplos -> C V1.43l (WFG, one reset without
  the watchdog, C answers 0x1700 and runs 105 s); C -> OpenSeplos (C's
  0x1519).
- **Truncated download** (an OpenSeplos image without its last 4 KB):
  WFG 'N', no record, no start, download mode stays.
- **Rollback:** slot B 1.1.0 selected, slot A file 1.0.0: refused by the
  tool and, the tool's check bypassed, by the firmware (error 30); with
  `--allow-older` written (seq 3).
- **New install:** the new stage 0 + slot A 1.1.0: stage 0 starts the IWDG
  before slot A's trial; the application confirmed slot A at 61 s.

## Emulator results (2026-12-06, the installer pack)

`tools/install_openseplos.py --tcp` against `emu_bridge` (UART4) with the
real Seplos bootloader, whole flash files (the emulator's config and
calibration pages in them), `--flash-timing typ`, the engine of
2026-12-02, emulator d531b0f, bridge (emulator/bridge) of 2026-12-06;
the pack from `osbl.py pack` (normal image 186 736 bytes, installer
193 392, slot A/B 1.1.0, stage 0 968 bytes). Wall times: the emulator runs
2-5x faster than real time.

- **(a) Stock bootloader + C V1.43l -> OpenSeplos** (`install`, one run):
  config saved; the installer through the Seplos protocol (95 packets);
  the installer found "stock"; slot A written and read back; the install
  (912 programs, all seven steps); 0x1518: Seplos bootloader -> stage 0 at
  +11 ms -> slot A at +40 ms (its trial) -> the installer at +282 ms
  ("started by the Rust bootloader in slot A, on its trial"); slot A
  confirmed by the installer after 60 s; the normal image through slot A
  (92 packets) -> "after a download"; config identical (0x1300, 0x1700);
  slot B written, restart, confirmed. CAN: 0x351/355/356/359/35A/35C/35E
  and 0x372-0x379 all the way to the end.
- **(b) Boot-window bootloader + C V1.43l**: the same sequence, variant
  "boot window", 610 programs (five steps), config identical, CAN present.
- **(c) Already installed**: (c1) the pack's own application: "installed
  already ... nothing to install", the hand-over checked, nothing written;
  (c2) another build in the pack's manifest: config saved, the
  application only, through slot B, "after a download", config identical.
- **(d) A modified bootloader** (one byte of padding in the Seplos code
  changed: boots as before, fingerprint differs): the installer flashed,
  then "the installer does not know this Seplos bootloader ... changed
  nothing"; pages 0-15 byte for byte as before.
- **(e) Cuts** (`--flash-cut N:power`, then a power-on and `install`
  again; `recover` when only a bootloader answers):
  - in the installer's download (Seplos bootloader, a page half written):
    Seplos download mode; `recover` flashed the installer, `install` went on;
  - in slot A's write: the installer runs (BOOT); slot A written again;
  - in the install, between two programs (the pad's first, stage 0, the
    record): the installer runs (BOOT) and the install resumes (`check`
    passes, the rest is written);
  - in the install, inside a zero-write (the data, the loop branch: a
    random part of the bits): the installer runs (BOOT); resumed;
  - inside the marker's zero-write: the next start went stage 0 -> slot A
    (its window, its trial) -> the installer; the driver saw it installed
    and went on;
  - inside a program into erased flash (the pad's first half-word left
    0xBF22 instead of 0xBF00; the trampoline; stage 0; one in the window
    happened to complete): the installer runs (BOOT), but the
    install refuses to go on (error 3: neither erased nor planned). The
    exposure is the ~630 programs of s1 (~70 ms on the clone); the pack
    keeps its Seplos path; OpenSeplos without the Rust bootloader:
    `install_openseplos.py flash`. Not repaired (a page-3 rewrite);
  - in the normal image's download (through slot A): the next start ran
    slot A's download mode (no application record: the installer was being
    replaced); `install` said so, `recover` (the state directory had seen
    the install) flashed the normal image through slot A, `install` checked
    the hand-over and the config;
  - in slot B's write: slot A runs (slot B has no valid commit record) and
    starts the application; `install` wrote slot B again, restart, B
    confirmed.
- **(f) The last resort**: an installed flash with both slots' commit
  records broken and the marker page erased: Seplos bootloader -> stage 0
  at +11 ms -> neither -> `pop {r4, pc}` -> the trampoline's Seplos
  download loop; `recover --normal` (RFL answered at once, 92 packets);
  the Seplos WFG wrote "BOOT" and started OpenSeplos directly. Then
  `install` again: the installer, slot A rewritten, the install with 15
  programs (the record and the marker: the rest was in place), the normal
  image through slot A.

## Open: signed images

Images are checked for integrity (CRC-32s, layout, board, MCU), not
origin: anyone on the RS485 bus (or BLE, for the slot channel) can install
any well-formed image. Signing needs an owner decision on key management
first (one key per installation or per project; where the private key
lives; how a lost or leaked key is replaced without a fixed stage 0 that
can check signatures). With that: an Ed25519 signature in the trailers
(application and slot), checked by the slot bootloader at WFG and by the
update channel before it commits a slot (the public key compiled into
both, `bootimage` verifying, ~3-5 KB of code: the slot bootloader has ~1
KB free, so a smaller verifier or a bigger slot layout is needed); stage 0
on the development pack cannot check signatures, so a slot already installed
remains trusted, and a rollback to an unsigned bootloader must be refused
by version as now.

## Before any hardware step (the clone, GD32 likely)

- Programming 0x0000 over a programmed half-word: allowed without PGERR,
  and the result reads 0x0000 (RM0008 behaviour). Test on a scratch page
  in the application area first.
- What a cut inside a half-word program leaves on this chip (GD32 flash
  behind an SRAM cache may differ: the whole half-word or nothing?).
- FLASH_SR/CR behaviour and erase time (GD32 page erase may exceed 40 ms;
  the bootloader waits up to 1 s).
- Unaligned word loads (the bootloader reads records with byte loads only,
  but `ldr` on unaligned flash must not fault if code changes).
- BKP: DR39-DR42 survive a system reset, their reset value at power-on
  (VBAT wiring), DBP needed.
- RCC_CSR flags at power-on, pin reset and software reset (PINRSTF with an
  internal cause).
- SysTick COUNTFLAG with PRIMASK set (all timing is polled from it).
- The Seplos bootloader's state when it reaches the window's exits on the
  real chip (its scatter data, the stack depth) as in the emulator.

## Proposed text for CLAUDE.md and TODO.md (not applied)

CLAUDE.md, table "Build, test, run":

| `python3 tools/osbl/osbl.py build` | The Rust bootloader for both slots and stage 0, checked, into `target/osbl/` (`slot_a.bin`/`slot_b.bin` = image + trailer: what the update channel sends); `region`/`flash`: bootloader regions and whole flash files for `seplos_emu --flash-file`; `install-ops`: the zero-erase install (`bootloader/DESIGN.md`) |
| `cargo test -p bootimage` | The bootloader's formats, slot choice and update session on a simulated F1 flash |
| `cargo run -p bootimage --example inspect -- F` | What a flash file holds as stage 0 and the bootloader see it |

CLAUDE.md, "Crate structure": a workspace: the firmware is the root
package; `bootimage/` (no_std formats, host-tested) and `bootloader/`
(`openseplos-bl`, `stage0`, release builds only, opt-level "z") are
members. The firmware's `-Tlink.x`/`-Tdefmt.x` come from the root
`build.rs` (`rustc-link-arg-bins`), not from `.cargo/config.toml`.

CLAUDE.md, "Hardware": the bootloader region 0x08000000-0x08007FFF holds,
after the install, the Seplos bootloader, its boot window (two half-words
zeroed), stage 0 at 0x08001C2C, slots A 0x08002000 and B 0x08004800 and
their record pages 0x08007000/0x08007800. Marker word 0 "BOOT" = Seplos
starts the application itself; anything else = the Rust bootloader runs.

TODO.md, "The boot window on a shared bus": replaced by the Rust
bootloader (emulator only): window only after a power-on or pin reset,
only an RFL whose ADR is the pack's address (pack log in the record page;
0 standalone). Open: verify on the clone (DESIGN.md, "Before any hardware
step"); the installer in the firmware (bl-channel); OpenSeplos's embassy
init resets the backup domain at its first start after power-on (BKP
hand-over lost then; `rcc.ls = LsConfig::off()` proposed).
