# TODO

Open work, roughly in priority order. The current scope is a **single pack**.
Finished items go into the commit history, not here.

## Bring-up on the development pack (done)

OpenSeplos runs on the development pack since the evening of 2026-11-25
(the flashed builds were kept outside the repository). What follows is how it got there and what
was found on the way; the open points are under "Single pack".

The Seplos bootloader (0x08000000-0x08007FFF) is not in our dumps. What we
know (UpdateBMS V2.2 decompiled, C V1.43l, emulated update C -> V1.5D in
the VM): the PC writes Modbus 0x1519 = 0x55AA, the *application* erases
flash page 0x0803D000 (C 0x08012858 -> page erase 0x0800C3F4), saves the
EEPROM and resets; the bootloader then waits for RFL/WFE/WFD/WFG. Page
0x0803D000 is evidently its "application valid" marker. Answered since
("Real-board facts" below): it does not listen after a reset, does not
check the application and has no watchdog fallback.

Done (2026-11-23): 0x1519 erases the marker (`src/platform/boot.rs`), Modbus also
runs on UART4 at `pack_address`, `memory.x` ends at 0x0803D000, a reset
counter (since 2026-11-25: safe mode after 3 failed starts, no longer a
marker erase), and the IWDG (~4 s) turns hangs into resets.

**Deployment review 2026-11-25** (five reviews: persistent state, Victron
CAN, failure/recovery, V1.43l vs V1.5D, emulator C V1.5D vs Rust with the
real config). V1.5D's protection/fault/FET/balancing/AFE/Modbus code is
V1.43l's; emulator: 216/217 BMS-Studio reads and the LCD cycle identical,
CAN identical with `c-limits`, protection timing within 0.2-0.8 s.
- [x] DVCC absorption from the wrong field (56.8 V, no charge end) and the
      rework (`VICTRON_CVL.md`, `dvcc_sim` on the real config).
- [x] Crash: outputs stayed on, unprotected, 3-5 s until the IWDG -> own
      panic/HardFault/DefaultHandler (`src/platform/crash.rs`): outputs off, crash
      record, reset. Emulator (`--features crash-test`, undefined opcodes
      now pend HardFault there): panic and fault recorded and reported.
- [x] RTC SRAM written without unlocking (SD2405AL WRTC protect): saves
      were dropped -> `rtc::write_sram` unlock/write/relock/read-back; the
      boot read retries 5x, checks as C 0x08009064, writes C's defaults on
      an invalid block, and no SRAM write happens without a good read. The
      emulator's RTC now models the lock (old build: writes dropped).
- [x] 3 failed starts erased the marker (bootloader: PE9 off after 60 s,
      hang) -> safe mode (outputs off, RS485-1 Modbus only).
- [x] `fwupdate --reset-first` sent 0xB002 only -> falls back to
      0x1518 = 0x55AA; packets must be 16-byte aligned; `tools/mkimage.py`.
      Emulator: Rust reset remotely, caught by a (test) boot window,
      reflashed from a mkimage image, Rust answers.
- [x] The firmware log over Modbus (FC04 0x8000/0x9000, `tools/rust_log.py`).
- [x] Total-discharge counter rt+0x08 (`discharge_counter.rs`, as V1.5D
      0x0800F48E incl. its 50 mA standby drain at rest; cycles/SOH follow
      in the SOC task).
- [x] Primary config checksum checked at boot, C factory defaults and
      rt+0xDC bit3 on a failure, as V1.5D 0x08014D24 (not written to flash,
      unlike C).
- [x] CAN start keeps checking in while it waits for an idle bus (a stuck
      bus: no CAN, not resets into safe mode); Modbus reply writes bounded
      (500 ms).
- [x] CAN starts at boot as V1.5D (was 5 s after boot as V1.43l: ~6.5 s of
      silence after a reset, past the GX's ~5 s timeout); CCL/DCL 0 until
      the start-up window is over, DVCC runs from then (it ramped from 0
      for 36 s after the zero readings). Emulator: first 0x351 at 0.11 s,
      0/0 until 2.6 s, then the full limit. (Not checkable on the virtual GX:
      the emulator's clock is not wall time.)
- [x] LED: ALM steady during a UV protection, as V1.5D (both modes).
- [x] Fuel gauge read errors: C V1.5D (0x08012100) also keeps the last
      value without an alarm; parity, unchanged.
- [x] Emulator round trip C V1.43l -> Rust -> C through the emulated
      bootloader: both updates verified by read-back. (The deploy watch list
      is under "Single pack", "DVCC on the development pack".)

- **Bootloader research** (2026-11-24): no public description of the
  Seplos one turned up. UpdateBMS frames it like YD/T 1363.3 (the
  "~...\\r" telecom battery protocol Pylontech's RS485 uses: CID1 0x46,
  RTN 0-6), with its own "::::" frames and RFL/WFE/WFD/WFG commands:
  most likely the board maker's (XZH-ElecTech) own IAP. No read command
  is known. The real update client is ready on the RS485 host
  (`fwupdate.py --serial /dev/ttyUSB0`, with the emulator).
- [x] **ST ROM bootloader** as a second way in. Closed 2026-11-27: the
  board's ROM is not ST's ("Real-board facts" below), so this way in does
  not exist here; the 0xA55A patch refuses it, as designed. The plan was
  (standard, in system memory, cannot be erased): BOOT0 high (BOOT1/PB2
  low) at reset. On the F105 it is reached over USART1 (PA9/PA10), CAN2 on PB5/PB6 (the
  inverter CAN port, ST AN3154) or USB DFU (PA11/PA12); its CAN/USB
  need HSE 8, 14.7456 or 25 MHz (the board: 8 MHz). It reads and writes
  all flash, bootloader included, unless read-out protection is set.
  To check on the board: where BOOT0 (pin 94) can be pulled high.
  **Without BOOT0** (2026-11-25, `tools/c_rombl/`, not flashed yet): a
  patched C V1.5D enters it on Modbus 0x1519 = 0xA55A (C's 0x55AA path is
  unchanged; other values still get no reply). It checks the ROM's reset
  vector against AN2606's V2.0/2.1/2.2 first (refuses a GD32 or unknown
  ROM), drives every FET pin low, stops SysTick/NVIC/DMA, resets the
  peripherals, returns the clock to HSI, and leaves C's TIM2 interrupt by
  an exception return into thread mode at the ROM's reset handler.
  Emulator (fake ROM at 0x1FFFB000): thread mode, MSP = ROM SP, FET pins
  low. `can_boot.py` (AN3154, read-only: no write/erase/unprotect) reads
  the whole flash incl. the Seplos bootloader if RDP is off; checked only
  against a simulated device. Open: the Seplos bootloader may reject a
  modified image (then flash the original back); leaving the ROM needs
  Go or a power cycle (no reset button); the GX must be off the bus.
- **Real bootloader, seen on 2026-11-24** (V1.42d -> V1.5D over RS485-1 with
  `fwupdate.py`, byte log): after the 0x1519 echo it answered RFL at
  the first poll (< 1 s), packet size **2048**; WFE, 50 x 2048-byte WFD in
  56 s, WFG. After WFG an RFL at +30 ms got no answer and the application
  answered Modbus at +0.53 s: no listening window after that reset. Not
  checked: a window after a power-on reset. Config, calibration and SOC
  survived. The BMS serial in 0x1700 carries the firmware version digit
  (byte 41: "14SP05B..." under V1.42d, "15SP05B..." under V1.5D).
  **The pack ran V1.5D (V11)** from 2026-11-24 17:45 UTC, and the
  ROM-bootloader build of it (`tools/c_rombl`, flash SHA-256 487d39e4...)
  from 2026-11-25 11:3x UTC (OpenSeplos since that evening): the Seplos
  bootloader started the modified image (so it does not check the application), Modbus at +0.78 s after
  WFG, 200/201 reads as before (config identical, SOC carried over), GX
  back on can0 with the same limits. 0x1519 = 0xA55A not sent yet. The
  original image (`48200_APP_V1.5D.ehex`) is kept outside the repository.
- [x] **Real-board facts** (2026-11-25, diagnostic C build, `tools/c_rombl/peek.py`;
      its config page is `testdata/pack_config_page.bin`):
  - chip: DEV_ID 0x418 but Cortex-M4 r0p1 and a non-ST ROM (reset vector
    0x1FFFB165): a clone, so the ST ROM bootloader over CAN is out (the
    0xA55A patch refuses, as designed). RDP off, no WRP, software watchdog.
  - Seplos bootloader (6700 bytes, SP 0x20001980: RAM below 0x20001980):
    starts the app if the 0x0803D000 word is "BOOT" (0x424F4F54) and the app
    SP lies in RAM; no checksum, no listening window. It sets up its download
    mode (48 MHz PLL, SysTick, UART4, `cpsie`) *before* that check and jumps
    with `cpsid i`, SysTick on, PLL on: fixed in Rust (`boot::reset_core_state`).
  - RAM above C's (0x20004C00-0x2000EFFF) and BKP_DR1..42 survive a reset
    through the bootloader (seed test), so Rust's boot record (0x200024D0) is
    safe from it. RCC_CSR since power-on: pin, POR, software; no IWDG resets.
  - CAN: C has filter banks 0 and 14 active (FA1R 0x4001; via movw/movt, so
    the literal search missed it); CAN2's copy of the filter block reads 0.
    C's CAN2 bit timing: 500 kbit/s, sample point 50 % (BTR 0x00320005).
  - UART5 runs at 9600 (BRR 2500 at 24 MHz) with the CAN protocol entry 5:
    V1.5D opens it with every protocol; V1.43l only with RS485 entries.
    Resolved (2026-11-25): UART5 is the inverter RS485 port, not the display
    (the LCD is the Modbus master on RS485-2 at 0xE0); Rust follows V1.43l
    (`protocol.rs`, `rs485_ascii.rs`; the ASCII protocol retired 2026-12-01).
- [x] **Clock parity** (2026-11-25): Rust runs C's 48 MHz (PLL2 40 MHz ->
      PREDIV1 /5 -> PLL x6); busy waits via `cycles_us`. Deliberate
      difference: ADC 12 MHz (C 24 MHz, beyond the 14 MHz embassy enforces).
- [x] **Emulator through the real Seplos bootloader** (2026-11-25,
      `--seplos-bootloader`, also `cargo run-fw`): RCC write rules, UART baud
      from the clock tree (the bridge drops bytes when it is off), system
      reset (re-exec keeping flash/RAM/EEPROM), hardware-like flash erase.
      Shown: Rust before `reset_core_state` is deaf (12800 baud) and stalls
      (PRIMASK); with the initial SP at 0x20010000 the bootloader faults in
      its jump (it pops 16 bytes from the app's stack): both fixed. A full
      update C -> Rust with fwupdate works (0x1519, reset, download
      mode, 64 x WFD, WFG, jump, Rust answers).
- [x] **Recovery from a crashing firmware** (done: the boot window below is
      installed and its catch tested on the pack; Rust's safe mode after 3
      failed starts backs it up): the Seplos bootloader has no
      listening window, no watchdog and no other entry than an erased
      marker (0x080002A8 checks only the "BOOT" word and the app's SP), and
      it switches the BMS off (PE9 low) after 60 s idle in download mode
      (0x08000390). Only a firmware that still answers 0x1519 (or Rust's
      3-strike fallback) can be replaced.
      **Boot window** (2026-11-25, `tools/seplos_bl/`, emulator only, NOT on
      the board): main's call to the marker check (0x080017AA) goes to 44
      bytes at 0x08001C00 that run the bootloader's own frame loop for
      1000 ms; a CRC-checked RFL (state byte 0x20000006) keeps it in download
      mode, otherwise the original check and jump. `fwupdate.py --catch`
      sends RFL from the start. Emulator (3-tick test build, the emulator's
      SysTick is far too slow): normal boot with Modbus traffic, a hanging
      firmware stays hung, the same firmware caught and replaced by Rust,
      0x1519 update unchanged, bad-CRC RFL / WFE without RFL / junk / Modbus
      do not hold the window. To flash it, page 0x08001000 must be erased
      and rewritten (~0.1 s that must not be interrupted; no SWD to recover):
      **Installer** (2026-11-25, emulator only, NOT on the board):
      `tools/c_rombl/patch.py --bl-window` builds `blwrite.S` into the
      diagnostic C build (0x1519 = 0xB001 install, 0xB003 original page
      back, 0xB002 reset; C's own FLASH_ErasePage/ProgramWord), and
      `tools/seplos_bl/install.py` drives it and reads the whole bootloader
      back to compare before any reset. Emulator, real bootloader, flash
      with program/erase rules and fault injection: install + verify + reset
      boots through the window; the bootloader as written catches a hanging
      firmware; one failed erase or one bad word -> retried and installed;
      erase never working -> original kept, safe; second install = already
      installed; 0xB003 restores; an unexpected bootloader is refused
      untouched; the production (1000 ms) image is written byte for byte.
      Not testable in the emulator: booting through the 1000 ms window (its
      SysTick is far too slow; the 3-tick test build differs only in the
      compare constant).
      **Deployed on the pack 2026-11-25 ~16:58 UTC**: installer build of
      V1.5D flashed (SHA 6f03ba8c...), `install.py install` installed on
      attempt 1, read back = bl_win.bin (SHA ece138ee...), reset through
      it: C up, config identical, GX on can0 with the same limits. The pack
      ran that C build until OpenSeplos; the window stays in the
      bootloader. `install.py restore` puts the original page back (it
      needs the installer build running). To use the window: stop batlog, run
      `fwupdate.py <image> --serial /dev/ttyUSB0 --catch 60`, then
      power-cycle the BMS; while the installer build runs, `--reset-first`
      resets it remotely instead. **Catch tested on the pack** (2026-11-25
      ~17:05 UTC): remote reset, caught after 0.2 s, the same build
      reflashed, C at +0.78 s, bootloader unchanged. Emulator gap: after an
      update through the real bootloader, C does not answer there (the
      RCC peripheral resets are not wired to the emulator's UART/DMA
      models); on the pack that path works. (The emulator's `cargo run-fw` keeps the original
      bootloader: the 1000 ms window never ends at its SysTick rate.)
- [x] **SWD backup** of the real board: dropped 2026-11-27, there is no
      SWD or pin access to the pack. `tools/swd_backup.sh` (stops if
      read-out protection is set) stays for a board that has it.
- [x] UpdateBMS (Windows VM) flashes C V1.43l onto the running Rust
      firmware: echo within its 200 ms, marker erased, image identical,
      C answers Modbus on COM4 afterwards (2026-11-23).
- Known gap, not a task: the boot-failure fallback (safe mode after 3
      failed starts) has never run on hardware; that would take three
      deliberate crashes. The start counter itself works on the pack (the
      boot log counts the starts). The emulator has no reset, so the
      counter logic is only unit-tested (`boot.rs`). The task watchdog
      (`watchdog.rs`) is checked in the emulator: emu_bridge watches the IWDG
      and reports when hardware would reset (`--features wd-stall-test`).
- [x] **RS485 #2 (PA2/PA3) like C**: config+0xDC bit1 "LCD display" set ->
      USART2 Modbus at 0xE0 only; clear -> no UART, aerosol contact input
      (PA2 high, PA3 pull-down). Applied at start-up only (C also re-runs it
      on config changes; in Rust a change takes effect after the next
      restart, see "Flash-backed Modbus writes").
- [x] **AFE chip**: Sinowealth SH367309 (register map; I2C 0x1A). C writes
      only SCONF1/2, the reset command, CONF = 0x00 and the balance
      registers: CONF = 0 keeps the AFE's own CHG/DSG outputs off, so the
      MCU switches the FETs and nothing in the firmware opens them when the
      MCU hangs (the IWDG reset then opens them: pins reset to inputs).
      Rust now runs the C init once (`afe::init`); it used to send the reset
      before every read and wrote without the CRC byte.
- [x] **Power button and start-up window** (`power/key.rs`): C 0x0800ED54
      and 0x0800F2D4, 1 ms task; emergency_shutdown_check consumes the
      long-press request and Modbus 0x1517 like C. runtime+0x67 bit6 is now
      set after the 2.5 s start-up window, so the full MOSFET fault
      evaluation runs (before, nothing set it). LED animation not ported.
- [x] **CAN2 pins**: PB5/PB6 remapped, as C (Rust used PB12/PB13).
- [x] **MOSFET pins** (`mosfet_drive.rs`, C 0x0801058C): PA10 discharge,
      PA11 charge, PD0 precharge, PB11, PE12 heater, PE13 current limiter.
      Before, Rust drove no FET pin at all, and its 0x67 bit model differed
      from C. Emulator: same levels as C after start-up.
- [x] **Protection batch** (what is not ported is under "Single pack").
      Done: the 40-sample temperature average 0x0800F338 and the NTC
      bitmap rt+0x75 0x0800D9C0 (`temp_filter.rs`, emulator values
      identical to C); since then the 1 ms over-current routine 0x0801189C
      with its limiter request, the PA9 ISR 0x0800B8DC, the cell chain 0x0800C510,
      balancing 0x08016008 / 0x0800D878 / 0x0800D910 with the AFE writes
      (`balance.rs`, 2026-11-24; emulator: same start tick, mask, rt+0x68
      and AFE register writes as C; `cargo balance-replay` on the real
      pack's batlog of 24-25 Nov, C V1.5D: rt+0x68 equal at 100 % of
      77839 polls, mask at 99.96 %, the rest neighbouring cells a few mV
      apart, sampled a moment apart. V1.5D's balancing code is V1.43l's.)
- [x] Other pin differences (emulator, C vs Rust), all as C now
      (`main.rs`, `protocol.rs`): PD3/PD4 pull-ups (parallel link EXTI), PB5
      CAN RX pull-up, PD2/PC12 pull-down when the protocol is CAN (UART5
      only for RS485 protocols, C 0x080116E6), USART3 full remap. I2C
      bit-bang PC2/PC7/PE3: C push-pull, Rust open-drain (kept).

- [x] **CAN task and a silent bus**: TX uses `try_write` and skips a frame
      when the mailboxes are full (no ACK); ABOM recovers bus-off. CAN is
      now supervised by the watchdog.

- [x] **Emulator: faster, one clock and one hardware model for C and Rust**
      (2026-11-29). Before, the emulator's timing and its C-specific hooks
      treated the two firmwares differently, so C-vs-Rust comparisons were
      skewed.
      - Engine: the unicorn fork (`emulator/`), branch `arm-cortex-m-nvic-port`, head
        `ecbd7fdf`. The work was done on `openseplos-perf`, fast-forwarded,
        and the branch was then deleted.
        - `build/` is Release, ARM only (the old Debug build was deleted;
          rebuild it from `1bdf5cbc` if needed). `.cargo/config.toml` sets
          `LIBUNICORN_PATH`.
        - Still to check at the next virtual-GX run: `emu_bridge.py`'s
          CAN keepalive thread. It exists because the emulator ran slower
          than real time (the GX's 5 s battery timeout); it is now 2-6x
          faster.
        - The runner now uses the emulator's venv (`uv run --project`).
          Before, `cargo run-fw` could not import unicorn.
      - Clocks: TIM4, SysTick, the WFE/WFI fast-forward and the guest
        clock (`ctl_guest_cycles`) all count the instructions actually
        executed.
        - Rust's TIM4 ran 1.5-1.8x fast and C's SysTick 1.23x slow.
        - WFE ignored the event register, so every embassy `yield_now()`
          jumped to the next timer event.
        - Interrupts waited for the end of a TB chain.
        - SysTick reloaded every RVR ticks, not RVR+1.
        - Adding or deleting a hook no longer moves the timeline.
      - Emulator: `emulator/` (then master `8d651d7`).
        - C-only hooks act only on the C image, found by its hash: the boot
          milestones and the delay patches.
        - The EEPROM function hooks are deleted. `I2CEEPROM` is a 24C512:
          64 KB, 128-byte pages, the write cycle.
        - C runs its own I2C delays. C's CAN head start (`can_state+4`) is
          gone.
        - Scenarios, the recorder and `emu_ms` use the guest clock at
          48 MHz. The RTC chip runs on it.
        - The spin-wait breaker had written into RAM by chance. That
          caused the `alarms/mod.rs:58` panic (on the Rust stack) and
          "task one_ms stopped checking in" on Rust, and rt+0x04 = 1 on C.
      - `tools/app_parity.py` waits in guest time on a fixed request
        schedule and survives resets.
        - C and Rust differ only by design: the serial prefix, the 0x1800
          names, and the Parameter Reset SOC. Plus 1 s of clock offset
          from boot.
        - Results (same/different): read 197/4, write 21/1, control 54/1.
          The control phase had 24/31 before.
      - Speed: C's 0x351 cycle went from about 9 s to 0.8 s of wall time.
        Rust runs about 10 firmware-s per wall-s, against 0.5 before.
        A full app_parity takes about 5 min (70 s + 15 s + 200 s).
- [ ] **Emulator limits left** (from the engine work, 2026-11-29):
      - Fixed 2026-11-30 (engine `a33987ea`, emulator `dbf6cb0`):
        - TIM2/TIM3 run on the engine's exact clock like TIM4. C's 1 ms
          tick was 1.25 ms and its CAN slot 62.5 ms; now 1.000 ms and
          50 ms, with the same frames in the same order. New C baselines:
          880 / 769 frames per 60 s (SMA / Pylon). Rust bit-identical.
        - WFI/WFE with a host deadline sleeps until it. The deadline also
          stops a busy CPU.
      - Fixed 2026-12-02 (engine `f40bcdcf`, `1d79ef6a`; emulator
        `0d83a48`):
        - A timer's EGR applies at the write (a UG after URS was cleared
          set a UIF the chip does not set: embassy's TIM4 counted one
          half-period too many, the 1 ms task stalled 65 ms every few
          seconds), and a WFE/WFI wakes for an interrupt its own catch-up
          raised (12-35 ms stalls). No 1 ms gap over 10 ms since.
        - Peripheral interrupts are levels (TIMx, DMA, USART in the engine;
          bxCAN, EXTI with SWIER, the WWDG early wake in the emulator): an
          enable written over a set flag pends, a line still high re-runs
          its handler. C gets one more TIM2 tick at boot, as on the chip
          (its frames 1 ms earlier); baselines 880 / 769 frames per 60 s,
          0x351 every 1000.000 ms; OpenSeplos 1192 / 853 (35d996c).
          app_parity byte-identical.
        - The clone's timer quirk as an option (`UC_CTL_TIMER_UG_SETS_UIF`,
          emulator `--clone-timer-ug`): a UG sets UIF even with URS, as on
          the development pack.
        - CPUID settable (`UC_CTL_NVIC_CPUID`, emulator `--cpuid
          clone|f105|HEX`), default the board's 0x410FC241; DBGMCU_IDCODE
          0x21040418; BKP and PWR modelled (DBP, BKPEN; BKP survives a
          system reset, power-on only with `--vbat`).
      - Still not modelled (neither firmware uses them today): the ADC
        raises no interrupt; DMA never sets HTIF, nor TCIF in circular
        mode (embassy's ring-buffered UART would need both); USART TXE/TC
        read 1 at once (the hubs time the bytes on the host side).
      - An exit at a TB start with a code hook keeps the previous TB's
        last PC.
      - The count hook cancels a pending stop inside an IT block,
        SYSRESETREQ included.
      - WFI with no timer and no deadline still halts with no time passing.
        Only C's unused STOP mode reaches it.
      - One timer advance handles at most 256 events.
      - Not cycle-accurate: 2 cycles per instruction at 48 MHz, no flash
        wait states, oscillators and the PLL ready at once. The same for C
        and Rust.
      - Speed: about 30 % (C) and 60 % (Rust) of the run goes to Python
        peripheral callbacks, mostly the bit-banged I2C pins (AFE, fuel
        gauge, RTC, EEPROM). Next step: GPIO and those chips in C in the
        engine.
      - Faster control phase: boot once, then start each button from a
        snapshot at 10 s.
- [x] **Emulator: no shortcuts in boot or hardware** (2026-11-29, emulator
      master `367a682`, bridge `9dd35d5`).
      - Hardware models:
        - The display is a byte-level Modbus master on USART2 / 0xE0,
          gated by cfg+0xDC bit1. In the emulator Rust counts "594
          requests, 594 replies, 5199 B" per 60 s, as on the pack.
        - `usart3_kick` is gone.
        - The UART5 ASCII LCD is opt-in (`--uart5-lcd`).
        - The BLE module keeps its settings, as in its own flash, in
          `<eeprom>.ble.json`. On a new board it starts as configured, the
          way the pack's module is: both firmwares query, find every
          setting right and send no set commands. Rust's "BLE configured"
          comes at 3.82 s, against 3.84 s on the pack (6.33 s with a
          factory-fresh module, `--ble-fresh`).
      - Boot:
        - Every peripheral runs from reset: no 220k-instruction wait.
        - `tools/app_parity.py` starts both firmwares through the real
          Seplos bootloader, after resets too.
      - Watchdogs:
        - The IWDG resets the chip and sets RCC_CSR IWDGRSTF. A Rust hang
          (crash-test 0xDEA2) comes back with "reset cause: independent
          watchdog".
        - The WWDG is modelled.
      - **C V1.43l runs no watchdog at all.** It never enables the WWDG
        clock or WDGA, and never touches the IWDG. Rust's IWDG (4 s) is an
        addition.
      - app_parity, 82b7d4f: read 198/3, write 21/1, control 54/1, in 5
        min. The differences left are by design.

## GPIO / drive audit (2026-11-24, C V1.43l vs Rust; static, drive, V11 board, emulator)

Pin map is right for the V11 board (V1.42d/V1.5D use the same pins, ADC
channels, bit-bang buses and current scale /5000 as V1.43l; the 48200 V10
builds divide by 10000, the "double current", and so does every 48100
build, see "Board variants"). The 100 ms MOSFET driver matches
C line by line, and the FET/PE9/PC4/PC5/PD11 init matches. Open, by risk:

- [x] **Current calibration** (2026-11-24, `current::calibrate_current`):
      rt+0x9A raw, rt+0x98 = (raw - offset) x gain / 5000 + rt+0x9C as C
      0x080119EC, with the board's calibration from the secondary config;
      gauge register 0 = 0x0725 at start. Not ported: the producer of
      rt+0xD4 (0x0800E340) for the cfg+0xDC bit7 correction (off on the
      development pack).
- [x] **PA9 short-circuit interrupt** (2026-11-24, `mosfet_drive`
      `ShortCircuitIrq`, EXTI9_5 at the highest priority): debounce from
      cfg+0x44 / cfg+0x56, PA10/PD0 switched in the handler, the runtime
      bytes applied at the start of the next BMS tick. Emulator (PA9 high +
      IRQ 23 injected): C and Rust end in the same pins and 0x64 = 0x40,
      0x67 = 0x62 inside the window, and both re-precharge outside it.
      Not ported: the PE8 (EXTI8) wake part of the handler (sleep only).
- [x] **1 ms secondary over-current** (2026-11-24, `fast_oc.rs`, from the
      1 ms power-key task once `afe::READY`): cuts PA10 / PA11+PE13 and
      sets 0x64 bits 5/2, limiter switch at half the delay. Emulator, 260 A
      discharge: C and Rust cut PA10 ~300 ms after the step, 0x64 = 0x20.
      Runs in a cooperative 1 ms task, not an interrupt as C (TIM2).
      rt+0x98 is clamped to +-320 A, so the development pack's -350 A discharge
      threshold never trips (as in C).
- [x] **AFE loss** (2026-11-24, `afe::AfeWatch`, `afe_read_task`,
      `I2cBitBang::bus_check`): C 0x08008700 (2 s without a good read ->
      restart at CONF; bus re-check on retries 3/6/9; tenth -> rt+0xDC
      bit4, never cleared after the first read -> 0x69 bit1 via
      `alarms::current` -> FETs off); before the first read the third
      fault powers off (0x08019ED8); boot bus check 0x080198D4 fails ->
      0x69 bit1, PE9 low after 6 s. The BMS task (and so the FET driver)
      and the 1 ms check start only after the first good read, as C.
      Not ported: the LED blink during the boot failure and while waiting
      for the AFE with the button pressed (0x08019E8C). Emulator, AFE
      detached at ~5 s: C and Rust set the fault after the tenth restart,
      0x69 = 0x02 and both FETs cut ~5 s later, 0x67 = 0x70.
- [x] **Cell measurement chain** (2026-11-24, `cell_filter.rs`, C
      0x0800C510): 20-sample average, per-cell gains, the two
      compensation sites, the current-direction step limiter, clamps,
      rt+0x00/0x10/0x79. C's quirks there: IMPROVEMENTS.md 17 (fixed since).
- [x] **OV protection timing** (emulator, cell stepped to 3750 mV): the
      1.5 s between alarm and protection in C was the 20-sample cell
      average; with `cell_filter` C and Rust give the same cell values
      every tick and the protection in the same tick.
- [x] **0x66 bit5 flicker** (2026-11-25): the EKF now syncs to 100 % when
      the cells-full latch sets (`SocSystem::cells_full`), as C forces its
      SOC (0x08014B4A), so `SOC < cfg+0xA6` no longer clears the bit while
      latched. Emulator OV scenario: 0x66 changes twice, as C (was 1967).
      The EKF taper anchor now needs 10 s (Victron/OpenBMS-style hold).
      Backtest (120 days HA + batlog 23-25 Nov): SOC errors unchanged; the
      latch sync moved SOC once (+0.7 %). rt+0x68 is the balancing state.
- [x] **Precharge input age** (2026-11-24): rt+0x22 is computed by the
      BMS task at the start of its tick from the ADC task's averaged PB1
      count (`mosfet_drive::PB1_RAW`), as C 0x08008B98 in the batch. The
      NTCs still come from the ADC task's own timer (C also averages them
      over 40 samples in 0x0800F338, not ported).
- [x] **Order** (2026-11-24): the BMS tick follows C's batch 0x08014BB4:
      alarms/protections, fault evaluation + MOSFET batch,
      `update_charge_state` (0x0800AB64), current direction (0x0800A9FC),
      failure checks + aerosol (0x0800D0E0), power state (0x08014900).
      Emulator, AFE loss: 0x69 bit1 one tick before the FETs go off, as C.
      rt+0x8D now from `current::Direction` in the batch, as C 0x0800AAAC
      (10th tick, -0.21 A, cleared on a failure or when off).
- [x] **PC4, PC5, PD11** (2026-11-24, `outputs/alarm_outputs.rs`, C 0x080153A8 after
      once a second): PD11 = 0x69 != 0, PC4 = 0x67 & 0x30, PC5 2 s beep on
      the cell-difference alarm (0x66 bit4), repeated every 24.5 h, and on
      rt+0xDE bit3 (Modbus 0xAA55 command at C 0x08012982, register not
      identified, no Rust setter). Emulator, AFE loss: PC4 and PD11 rise
      with the fault in C and Rust.
- [x] **1 s branch** (C rt+0xDC bit7, 0x08014870): the limit function
      0x08014AC8 (rt+0x1E/0x20, cells-full set) and the outputs run once a
      second, as C; Rust ran the limits every 100 ms. Not ported from that
      branch: 0x0800E340 (rt+0xD4) and 0x0800D544 (coulomb state).
- [x] **LED bar** (2026-11-24, `led.rs`): active low, off at init; mode A
      display 0x080192D8 and mode B 0x08019470 (cfg+0xD7 bit2), 100 ms
      batch; the 250 ms blinker 0x08019B3C (1 ms task after the first AFE
      read); start-up animation; the AFE boot-failure and pre-read blinks.
      Emulator: same animation and idle RUN flash as C. Not ported: the
      parallel-pack display, the shutdown-sequence pattern 0x08010580.
- [x] **Pin modes** (2026-11-24): ADC pins analog; SCL PC2/PC7/PE3
      push-pull; PB5 pull-up; PD3/PD4 pull-up inputs (no EXTI: multi-pack);
      SWD only (JTAG off); power-off switches the FETs, PB11, PE13 and the
      LEDs off with interrupts masked before PE9 (0x08009D40). Emulator
      dump: same modes as C on these pins.
- [x] **Pin differences left**: (CAN2 now starts 5 s after boot and only
      for rt+0x70 < 2, as C's scheduler 0x0801172C); PC12/PD2 now as C with a CAN protocol
      (pull-down inputs, UART5 off; `protocol.rs`). The RS485-protocol part
      is open under "Single pack", "CAN with an RS485 protocol".
- [x] **BLE** (2026-11-24, `ble.rs`, `ble_task`): USART3 on PD8/PD9 (full
      remap) at 115200, PB12/PC6/PD14 outputs, PB13/PD15 inputs (C
      0x08009A0C); the reset pulse (PB12), the key press (PC6: AT mode) and
      the AT configuration of the module, an HLK-B40 type (C 0x080093AC /
      0x080095D8, name from the serial number or the MCU ID), then Modbus
      at the pack address with the RS485 handler.
      Not ported: the parallel-slave sequence (rt+0x71 >= 2, 0x08009758).
      Not tested with a real module.
      Emulator (2026-11-27, `ble_module.py` in the emulator, USART3 on the
      fork's C UART model; since a43e3b7 modelled as the HLK-B40: starts
      in transparent mode, PB12 reset, PC6 key to AT mode): the reset and
      key press, the AT sequence (also with
      `--ble-quirks`: a missed reply, "AT+NAME=PARA ERR", a refused set) and
      then Modbus over BLE (the app's FC04 0x1000 / 0x1100 at the pack
      address) all work. Still not tested with a real module.
      Open (parity): after the missed reply (`--ble-quirks`, the first
      AT+RFPOWER=? unanswered) C V1.43l sends the query twice more before
      the set, Rust once (the answer "AT+RFPOWER=4" leads straight to the
      set, as `ble.rs` describes C 0x080095D8). Same result; why C asks
      again is not traced in Ghidra yet.
- [x] `src/gpio.rs` removed (dead code); cfg+0x44 / 0x56 renamed to the PA9
      debounces they are in C (`short_debounce_us`,
      `short_debounce_after_precharge_us`).
- [x] Config names (2026-11-24): 0x24..0x54, 0xB8..0xC4 and 0xD2 renamed
      to what C V1.43l does with them (current limits in A, ticks/ms,
      compensation cells, UV override), table in TYPES_AUDIT.md. 0x42 and
      0x54 are not read by C; 0xBA's unit is unchecked.

## Single pack

- [x] **Bootloader 1.1.0 on the development pack** (2026-12-06): app 8df316c
      flashed through slot A 1.0.0 (emulator pre-flight first, all passed),
      then `blupdate.py send` (slot B, sequence 2, verified), a 0x1518
      restart: stage 0 tried B, the app confirmed it at 61 s; both slots
      confirmed, stage 0 starts B. A power-on start through B worked the same
      day (power cycle, reset cause power-on, no crash).
- [x] **A flaky host test** (2026-12-06): one `cargo test-host` run had 1
      failure, 45 reruns none. Tests racing on process-wide statics across
      the harness's threads; found by running groups of tests 1500 times at
      16 threads: `handler::lcd_protocol_query` 60/1500 (the unlocked
      `safe_mode_refuses_flash_writes` writes 0x1800 = 5, `pcs::select` ends
      the LCD's query), `discharge_counter::clears_on_request` 12/1500 (a BMS
      pass in the bms_task tests takes `CLEAR_REQ`); by reading: dvcc_log vs
      openseplos (PHASE), settings::set vs the 0xA000 readbacks,
      balance_learn::REPORT, REST_CELL_MV, rtc::TIME, and `Shared::with`
      from two test threads on one static panicking as a re-entry. Fixed
      with one lock, `shared::test_statics()`, in every test that sets or
      checks such a static, and a `Shared::with` that waits for other test
      threads (cfg(test) only): 0/1500 both; shuffled order at one thread
      0/100 (no order dependence). A new test on a static takes the lock.

- [ ] **SOC accuracy** (review 2026-12-02 from batlog 23 Nov-2 Dec and the HA
      export 26 Jul-23 Nov; replays of `SocSystem`): full syncs, restarts
      (within 0.2 %) and the 15-day full-charge request work; protection
      near empty is by cell voltage (DCL from the lowest cell, 2950 mV down
      to UVP + 50 mV), so a wrong SOC costs the grid-failure reserve, not
      the pack. Pack capacity 290 Ah (0x1003). Not working:
      1. **Drift high, ~1.2 Ah/day** (41 clean full-to-full cycles; fit
         0.60 Ah/day + 0.41 % of discharge throughput): the BMS's own
         drain is not counted (rt+0x02 is 0 outside charge/discharge) and
         the current reads +43 mA while it flows (0.988-0.992 x the
         MultiPlus). **Done on branch `soc-learn`** (2026-12-02,
         `src/soc/learn.rs`, IMPROVEMENTS.md 26): a drain counted all the
         time (the error follows time, not time at rest: LOO RMS 1.01 vs
         1.57 Ah; no throughput term, not separable from time), 50 mA at
         first, learned at each clean full-to-full interval (0-300 mA, at
         most 25 mA per estimate), EEPROM 976, Modbus 0xA040; the count
         in exact steps (f32 lost a 50 mA step and biased 1-10 A by up to
         16 %). Replay at 200 ms, HA Jul-Nov (37 clean cycles): error at
         full +0.54 % -> -0.03 % (p95 |e| 1.04 -> 0.60), 58.8 -> 11.3 Ah
         charged while SOC showed 100 %, drain learned 46 mA; batlog 24-28
         Nov: +1.84 % -> +0.11 %, 56 mA. Not yet on the pack.
      2. **Rest corrections at 60-70 % jump 1-4.5 %**: one 30-min reading
         takes over (the EKF's uncertainty is ~3 % after a day) while the
         voltage is still relaxing (3285 -> 3301 mV over 2 h). Proposal:
         wait for a relaxed voltage (2 h, or dV/dt < ~1 mV/15 min), cap the
         step, fit or drop the -0.7 mV/K term (`ekf.rs:37`).
      3. **Capacity learning never ran on the pack**: its anchors are RAM
         only (every restart drops them), rest anchors use the raw OCV
         table (`capacity.rs:59, :129`). **Done on `soc-learn`**: the last
         anchor saved before a deliberate reset and restored (a clean
         record at most 1 h old), rest anchors from the EKF's corrected
         open-circuit voltage once its hysteresis is settled. Replay with
         the pack's restart pattern (23 in 7 days): HA 0 -> 3 estimates
         (295.7-297.8 Ah raw), batlog 0 -> 1. Rest anchors below 35 %
         only (2026-12-02: the 60-70 % ones were noisy, one raw estimate
         311.9 Ah): HA unchanged (its estimates come from the low end),
         batlog 0 (the pack stays above 50 % in winter); the full anchor
         is unchanged.
      4. The 0.998 charge efficiency applies in both directions
         (`ekf.rs:383`): charge only. 0.1-0.2 Ah/day. **Done on
         `soc-learn`.**
      5. Log the filtered current at rest (rt+0x8B) over Modbus/batlog to
         measure the zero offset before any zero calibration (0x150D taken
         while the GX draws current would hide that load).
      6. **The EKF's hysteresis never built at 200 ms** (i32 truncation:
         0 mV at 5-10 A on 290 Ah, -2 mV at 20 A): fixed on `soc-learn` in
         its own commit (bfbb42a), which changes the rest corrections (up
         to ~2 % after a rest in the 60-70 % band).
      7. **SOC does reach a protection** (resolved 2026-12-02: the maintainer chose
         voltage only; cfg+0xDA written 0xBF -> 0x9F over FC0F 0x1430, saved,
         config otherwise identical; the SOC low alarm bit0 stays, a status
         bit): the development pack's cfg+0xDA was 0xBF
         (`testdata/pack_config_page.bin`): "Under SOC protect" (bit5) opens the
         discharge FET below 2 % SOC (release 5 %, C parity,
         `alarms::current::soc`, `faults.rs`); the SOC low alarm (bit0) at
         10 %; OV releases below 96 %. The learned drain moves SOC lower
         (toward the truth): the 2 % protection comes earlier in Ah than
         before.

- [x] **External switch** (cfg+0xDA bit2, PE10; `power/key.rs`, C
      0x0800E7E0): ported 2026-11-26 (7eecac8); the development pack's toggle
      switch did nothing before. Tested on the pack: off -> outputs, LEDs
      and the display's screen off after 1.5 s; back on -> standby after
      27 s (C's sequence waits for PE11 high 2 s in total, or 60 s; the
      maintainer remembers C being slow too).
- [x] **CAN with an RS485 protocol** (decided 2026-12-01): C stops CAN for
      an RS485 entry (0x08011654) and runs that entry's protocol at its
      baud. OpenSeplos has no RS485 inverter protocol any more: the Seplos
      ASCII one was retired to `attic/rs485_ascii.rs` for flash space (4.9 KB
      of image). An RS485 entry runs as Pylon CAN on purpose, UART5 stays
      off, and the boot log warns.
- [x] **Clock set (FC10 0x1500) applied up to 1 s late**: C writes the RTC
      in the Modbus handler (0x08012426 -> 0x08012A92 -> rtc_write_time);
      Rust queues it (`rtc::request_set`) and the persist task, owner of the
      PE2/PE3 bus, writes it on its next once-a-second pass, which also
      refreshes the 0x1500 read cache. A readback straight after the set
      (`app_parity --phase write`, "readback 0x1500") gets the old time in
      some runs, depending on where in the second the write lands (seen
      2026-11-27). Apply the set at once (wake the persist task) or answer
      0x1500 from the requested time until it is written.
      The race (2026-11-29): `Second::run` reads the chip after its EEPROM
      steps. A set that lands in between is overwritten in `rtc::TIME` by
      the chip's old time until the next pass. Skipping the chip read while
      `SET_PENDING` is set closes it. On the fixed emulator engine it stays
      inside app_parity's 500 ms slot, so it no longer shows there.
      Fixed 2026-12-06: the race was still there (the 100 ms SET_PENDING
      check writes the chip within a tick, but `Second::run`'s read could
      still put the old time back in `rtc::TIME` until the next pass).
      `rtc::chip_read` stores the chip's time only with no set pending, so
      0x1500 reads the requested time from the set on (host test
      `chip_read_does_not_undo_a_pending_set`).
- [x] **First CAN frames before the first cell reading**: CAN starts at
      boot (as V1.5D), about 0.37 s before the AFE's first reading, so the
      first 0x373 (min/max cell voltage and temperature) can go out as all
      zeros: 0 mV cells, 0 K. Seen in the emulator's Pylon run on 2026-11-28
      (f5d3e11, one frame; the start-up order had shifted by ~17 ms; the
      flashed 7921410 sent values there). Hold 0x373 (and the other
      cell-derived frames) until the first good AFE read (`afe::READY`), or
      check what C V1.5D sends in that window first.
      2026-11-29: on the fixed engine (the WFE event register) the first
      0x373 carries real readings, at 0.58 s. The zero frame came from the
      emulator's WFE fast-forward, which stretched Rust's start-up. Confirm
      it on the pack's first frames after the next flash, then close.
      2026-12-06 (emulator, current engine, guest time from reset): Rust's
      first frames still went out at 0.12 s, before the first AFE read
      (0.43 s) and the first BMS pass: 0x356 with 0 V and -273.1 °C (0 K),
      0x35A/0x359 "no alarm" before any evaluation (0x351 limits 0). C
      V1.43l and V1.5D (Pylon and Victron entry 5 alike) send their first
      frame at 5.1 s, 4.7 s after their first cell read (0.40 s): never one
      without readings (the "V1.5D at 0.42 s" in `can::task::start` was an
      older engine). Decision: hold every frame until the first BMS pass
      (`bms_task::FIRST_PASS_DONE`); first frame now 0.60 s, 0x356 53.09 V /
      25.1 °C, still far inside the GX's 5 s battery timeout. Bank mode
      unchanged (its inverter frames come from the elected master).
- [ ] **Not ported from the protection batch**: the parallel-pack
      shutdown command (multi-pack). The Stop-mode sleep with RTC wake that
      C 0x08014238 uses instead of a power-off in a UV protection with
      cfg+0xDC bit3 is dead in C too (2026-12-06): C's apply_config_changes
      clears the bit unconditionally (0x08014530), and a FC0F 0x1400 write
      of coil 67 (whole block or one coil) reads back cleared in V1.43l and
      V1.5D in the emulator. Nothing to port (`power/shutdown.rs`).
- [ ] **PE11 (activation input) on the development pack**: what drives it in
      hardware. C (traced 2026-11-27): no EXTI; PE11 low at start-up is a
      power-on source like the button (0x0800ED9A), and the power-off waits
      for 20 ticks of PE11 high (0x080149D6 -> 0x08014238). The Seplos 3.0
      spec names a "charging activation" next to the key. batlog (decoded
      again from fwraw, ~23 h of input logging): low throughout with the
      outputs on (-58..+36 A, bus 51.7-54.5 V) and with the FETs open while
      the MultiPlus held its DC bus at pack voltage (29 s); high only
      twice, both on 2026-11-26 23:07 with the FETs open: 1.18 s starting
      0.33 s after they opened (bus 52.6 -> 42.6 V), and 0.97 s 32.6 s
      later when the MultiPlus let its bus drop (52.9 -> 46.3 V); that
      second pulse ended the sequence with the switch back on (standby).
      Reading: low while something holds voltage on the output terminals
      (a comparator on the output side, threshold ~3-5 V below the pack;
      level or edge not known), medium confidence (n = 2). To settle it:
      (1) a test build that samples PE11 at 1 ms without the 50 ms filter
      and logs `ACROSS_FET_RAW` (PB1) every 100 ms while the outputs are
      off (rt+0x22 is forced to 1000 then); (2) a switch-off with the
      MultiPlus off (a level sense stays high: power-off after ~2 s; an
      edge sense pulses once: no power-off); (3) a switch-off longer than
      35 s with the MultiPlus on (power-off at the second pulse; restart
      then needs the button). Analysis scripts: not kept in the repo.
- [ ] **Current temperature coefficient**: the compensation is in
      (`current::temp_comp_ppm`, IMPROVEMENTS.md 23) but off, and cfg+0xD2
      holds no measured value. Before switching it on, measure the drift:
      BMS current against a reference (or the inverter's DC current in the
      batlogs) over the power-board temperature range.
- [x] **Modbus 0x1600 history** (`history.rs`): C record, trigger, ring
      and reader, timed recording (0x1504); parity 201/201. 0x1516 clears
      the history but not yet the cycle count (C does both).
- [x] **Flash-backed Modbus writes** (`src/config/write.rs`, `store.rs`,
      `runtime.rs`): FC10 0x1300 (C 0x0801235A), FC0F 0x1400 (0x080121D0),
      0x1700 (0x0801299A), 0x1800 (0x080130C4), calibrations 0x150D-0x150F
      (0x0800A714 / 0x0800A6C4 / 0x0800A774), parameter reset 0x151B
      (0x08014614), each saved like C's 0x08014690 / 0x0800A634 and applied.
      Emulator: same replies, page 0x0803E000 byte-identical to C V1.43l,
      survives 0x1518; C reads Rust's pages. Backup pages 0x0803E800 /
      0x0803F800 against power loss. Open: the cycle count on 0x151B (and
      0x1516), RS485-2 mode and an RS485 protocol switch take effect only
      after a restart.
- [x] **Alarm and protection evaluation** (`src/alarms`, C 0x08015F94 /
      0x0801B718 / 0x0800D0E0): before, nothing set runtime+0x61..0x66 or the
      failure bits. Also ported: the fault evaluation 0x08014720 as C (both
      FETs off until start-up is complete), 0x6F current direction, the off
      checks and shutdown sequence (`power/shutdown.rs`), apply_config_changes.
      BMS-Studio read parity 199/201 (only the 0x1600 history differs).
- [x] **C cells-full latch** (`cells_full.rs`, C 0x08014B46 / 0x0800CEE6 /
      0x0800D03C), as V1.43l. The development pack (V1.42d) works differently,
      see `VICTRON_CVL.md`.
- [ ] **DVCC on the development pack**: watch the first charges with batlog and on
      the GX: MaxChargeVoltage (CVL 56.0 → 54.0 V float, lowered by the
      top-cell regulation), the top cell settling ~3.52 V, every charge
      ending in float (and the float reason), no grid dump at the float
      ramp, cell spread, /Soc against C's, product name. The closed loop was
      checked only in `examples/dvcc_sim.rs`, whose inverter is an ideal
      voltage source. Status 2026-11-27: no full charge yet under OpenSeplos
      (since 25 Nov CVL 56.0 V throughout, top cell at most 3.41 V, SOC at
      most 94 %).
- [x] **Full-charge request** (2026-11-28): the BMS asks the inverter for a
      full charge when the last one is N days ago, N a setting (Modbus
      0xA000, `src/storage/settings.rs`, `tools/osettings.py`; default 15,
      0 = never); it also makes the full charge due. What a Victron ESS does
      with it is hub4control's (most likely a grid charge, `VICTRON_CVL.md`):
      to be watched the first time it goes out on the development pack. Since
      2026-11-28 also as a manual trigger (0xA003, `osettings.py --request-now`), and
      without a saved full charge the first start is saved, so restarts no
      longer begin the count again. 2026-11-28: a regulated tail no longer
      ends a due full charge (it counted as full before); DVCC's phase
      changes are in the log and at 0xA004/0xA005. The first request
      (2026-11-28, grid charge) showed the top-cell regulation cycling
      with a MultiPlus (fixed the same day: hold while the cell falls,
      slower rise, `dvcc_sim` TOP scenarios) and a cell stop stepping CVL
      to float (now from the pack voltage). The midday PV top (f93ca7f)
      still cycled (70 s, 0 <-> 19 A): proportional steps since. To watch:
      the next top.
- [ ] **"AFE cell read failed"** now and then (3 on 11-26, 2 on 11-28, both
      right after a cell stop with the balancer switching): a single missed
      read, the next one fine. Checked 2026-12-06: the mask write cannot
      interleave with a read (one task owns PC1/PC2 and writes the mask
      after its read, then waits 490 ms). But the read was not C's: C
      (0x08008790, disassembled) polls BFLAG 2 ms apart, 10 ms while
      rt+0x5E holds a mask, up to 100 polls (~0.3 s / ~1.1 s), and retries a
      NACK or CRC error the next millisecond until its 2 s watch; Rust
      polled 100 times back to back (~75 ms) and failed the read at the
      first bad transfer. Fixed to C's timing and retries (`afe::read_cells`,
      CONF again after a timeout as C's state 4). To close: no more "AFE
      cell read failed" in the pack's log over a few cell stops after the
      next flash (each line names its kind: Nack, CrcError, AdcTimeout).
      2026-12-13 (C's timing in place): none in 7 days, then 3 AdcTimeout
      in 30 min (18:10, 18:16, 18:38) during a 6 h full-charge absorption:
      the pack at the top, the evening load (~1 A) switching the balancer
      on and off, the written mask 0000 at each. The reread and the CONF
      after it worked every time. Compare with C's log over such an
      evening before calling it hardware.
- [ ] **DVCC limits from the cell model** (state of power): allowed current
      from the fitted R0/RC and the temperature factor instead of fixed curves.
- [ ] **Cold charging** from the cell datasheet instead of the generic
      0 °C → 10 °C ramp.
- [x] **CCL ramp / which firmware the pack runs** (2026-11-24): V1.42d.
      Its CCL moves 1 A/s toward a target (180 / 10 / 0 A) and its "full"
      flag is set by OV protection, released at SOC < cfg+0xA6. V1.43l and
      V1.5D use the voltage curve and the 0xDE latch instead; V1.5D only
      changed the release (top cell < cfg+0x18 and SOC < cfg+0xA6) and
      added CAN protocols (DEYE, DIDU, Voltronic, INVT LV). Table in
      `src/comms/can/VICTRON_CVL.md`. Open: which behaviour `c-limits` should
      follow (now V1.43l).
- [x] **CCL/DCL at start-up**: C keeps both FETs forced off until the
      2.5 s start-up window is over (0x08014720), so CCL/DCL are 0 at first;
      Rust now does the same. Not re-checked: the switching between 0 and
      80 A that C showed afterwards in the emulator.
- [x] **Victron extras** (2026-11-26, `src/comms/can/VICTRON_GX.md`): 0x380/0x381
      serial; 0x35A with every protection as an alarm and every BMS alarm
      as a warning (C: one alarm, eight warnings). Checked on the virtual GX.
- [ ] **Balancing by charge, learned per pack** (open-source goal: no
      constants fitted to one pack). Findings 2026-11-26
      (`tools/balance_analysis.py`, batlog 24-26 Nov + GX export Jul-Nov):
      - under C the top cell hit 3.60 V (OVP) on 48 of ~120 days, spread at
        the top 30-120 mV, median 50-70 mV Jul-Oct, 100 mV in Nov;
      - one clean knee crossing (24 Nov, C): first to last cell 1.16 Ah
        (0.4 % of 290 Ah), cells 9 and 8 first;
      - resistance relative to the cell average: spread 0.28 mOhm (cells 8
        and 9 highest), 28 mV at 100 A, ~4 mV at a typical 15 A charge;
      - rest on the plateau: cells within 0.4-0.8 mV stdev, so voltage at
        rest says nothing there;
      - C balanced ~0.2 h that day on a few cells.
      Plan: (1) collect DVCC charges (knee leads per charge, balance time
      between them -> balance current, drift per day); (2) firmware learns
      and reports only (per-cell relative R, lead in Ah, balance current,
      leakage; EEPROM, versioned, defaults = C behaviour), compared with
      the offline tool; (3) then balance by the learned lead. Bottom knee
      leads (deep discharge) would separate SOC offset from capacity
      difference.
      **Step 2 done** (2026-11-28, `src/outputs/balance_learn.rs`, report
      only): relative resistance, knee lag per charge, bleed minutes, and
      from charge pairs the balance current and relative leakage; EEPROM
      (slot tails 1-4), Modbus FC04 0xA100, `tools/osettings.py --learned`.
      `cargo learn-replay` on batlog 23-27 Nov: the same 136 resistance
      windows as the offline tool (per cell within 0.015 mΩ), the same two
      knee charges; the lags identical (0.00 Ah) when the offline tool also
      uses only the resistance known before the charge. Emulator: a knee
      scenario saved to the EEPROM, restored after a restart. Open: (1) the
      data (none of the pairs yet: no DVCC full charge so far); then (3).
      Fixed 2026-11-28 (`cargo learn-replay` on 23-28 Nov): a run whose
      charge took only a few cells across the knee gave nonsense leakage
      (only cells 8 and 9 crossed: +-7652 µA); a run is now a knee charge
      only when at least 3/4 of the cells crossed, else it is ignored.
- [ ] **Charge limit that allows for the cell's resistance** (the C curve on
      the raw highest cell, `dvcc::compute_target_ccl`, cuts the current at
      the top partly for the voltage the current itself adds: ~45 mV at
      50 A). (1) **Done** 2026-11-28, report-only: the average cell's
      resistance per 5 °C band (`outputs::balance_learn`, Modbus 0xA108..,
      0xA150..). batlog 24-28 Nov, all 147 windows the same in Python and
      `cargo learn-replay` (per window within 14 µΩ, median 959 µΩ):
      0.92 mΩ at 10-15 °C, 0.64 mΩ at 15-20 °C. A plain slope fits better
      than a model with a lag (whose total depends on the lag chosen: 1.2
      mΩ at 10 s, 1.8 mΩ at 80 s). Steady-to-steady steps (60 s) give 1.1-
      1.4 mΩ but come only ~once a day. At the top the hottest cell's fit
      gives ~1.0 mΩ (17 windows, 0.7-2.1): the plateau value under-corrects
      there, the safe side. (2) The curve on cell - I x (average + relative
      R of that cell), switched on by itself when the band for the
      temperature now has at least 9 windows, the correction capped (e.g.
      30 mV) and only while charging; the cell stop, OVP and the top-cell
      regulation stay on the raw voltage; a register auto/off and a log
      line when it switches; defaults (no correction) without a record.
      **(2) done** 2026-12-06 (`src/charge/ccl.rs`, `VICTRON_CVL.md`,
      `src/charge/CCL_TESTPLAN.md`): the compensated curve (also for
      DVCC's OVP taper), a state-of-power limit per cell, a cold C-rate
      limit, the resistance used only when believed (states per band and
      cell, range / spread / neighbour / change checks, rising-resistance
      diagnostic), Modbus 0xA009-0xA00B and 0xA060, HA. Open: run it on
      the pack (the replay is open-loop), a summer knee charge at high
      current with the bands Active.
- [ ] **SOC: winter validation** of the EKF against the batlog recordings
      (the pack rarely reaches full in winter, so the coulomb reference is
      weak). The EKF is untested below 10 % SOC and below ~10 °C.
- [x] **batlog Modbus** (2026-11-24): USB adapter on RS485-1, `devices:`
      enabled; `tools/batlog/ftdi-serial.sh` in `/usr/local/etc/rc.d` loads
      the FTDI driver at boot (DSM doesn't) and starts batlog. Logs 0x1000,
      0x1100 and 0x1200 every second.

## Board variants: 48100 (100 A) next to 48200 (200 A)

Found 2026-11-29 by comparing Seplos's own builds for the two boards
(V1.43l of 2025-04-19 and V1.5D of 2025-11-18, Seplos's download "BMS 3.0 48100
48200 Firmware"). For each version they are the same source with about
ten constants changed, all about the current. The same spots differ at
other addresses in both versions. Logic, protocols, pins and peripherals
are identical, and so are all the factory protection thresholds. So the
boards differ only in the power path: the current-sense element and the
rated current.

| What (V1.43l address) | 48100 | 48200 |
|---|---|---|
| Current: raw × gain ÷ … (0x08011A12) | ÷ 10000 | ÷ 5000 |
| Calibration page default current gain (secondary +0x22, 0x0801E540 table) | 10000 | 20000 |
| Rated current in C-rate maths: cell filter step limit (0x0800AE34), coulomb rate table (0x0800FCDA) | 100000 | 200000 |
| Charge-current curve top: factor × … ÷ 1000 (0x0801515E) | 100 A | 200 A |
| Gain calibration window (0x0800A6C0) | −70…−30 A, ±20 A | −140…−60 A, ±40 A |
| Zero-current window (0x0800A714, Modbus 0x150D) | ±20 A | ±40 A |
| Current temperature compensation (0x0800E340; off by default; the thresholds compare the filtered current in whole amps) | 1103 / 5934, 15 / 10 A | 979 / 4124, 30 / 20 A |
| cfg+0xD2 default (that compensation's coefficient) | 6 | 8 |
| Default capacities (cfg+0xB0/B2/B4, capacity record) | 100 / 100 / 50 Ah | 200 / 200 / 100 Ah |

- [x] **One build per board** (2.2.0, 2026-12-12; named after the board
      everywhere since 2.2.1; the 48100 V10 its own since 2.2.2):
      `src/board.rs`, its constants generated by `build.rs` from the
      `boards/*.json` whose "openseplos_build" names the build:
      `board-48200-v11` (also without a board feature), `board-48200-v10`,
      `board-48100-v11`, `board-48100-v10` (default gain 6250: reads true
      without a calibration page, where the 48100-v11 build reads 1.6x).
      Board-dependent:
      the divisor and default gain, CCL / DCL and the configured request
      currents' bounds, C's curve top, the cell filter's C-rate, the gain
      calibration window and bounds, the factory capacities and cfg+0xD2.
      Not ported, so not per board: C's coulomb rate table and its current
      temperature correction (OpenSeplos has its own, IMPROVEMENTS 23);
      the 0x150D zero window is OpenSeplos's own +-2 A. Checked in the
      emulator against Seplos's builds (`emulator/ci/board_fixtures.py`);
      the 48100 and 48200 V10 builds have not run on a real board.
- [ ] **Automatic board detection in the firmware** (the build decides
      until then; a wrong build reads 2x or 0.5x).
  - **Profile** (done, see above; the list as it was):
    - `measure/current.rs:33` (÷ 5000);
    - `measure/cell_filter.rs:71` (÷ 200_000);
    - `charge/derating.rs:146` (× 200);
    - the 0x150D zero-current window (`config/secondary.rs`, ±39.99 A);
    - the calibration-page and capacity defaults;
    - any rated-current assumption in `charge/dvcc.rs`.

    Grep for the other spots: 200, 200_000, 5000, 20000.
  - **Detection at boot** from the calibration page (0x0803F000), which
    the factory writes and OpenSeplos keeps. In order:
    1. The model string (secondary +0x3C, `secondary::MODEL`). **The
       factory writes the real model there:** the development pack's 0x1700
       identity reads "BMS16S200A-SP05B" (2026-11-30). **C's own built-in
       default is "XZH16S100A-TEST01" in the 48100 and the 48200 builds
       alike**. "ZXH16S100A-TEST01" is a typo in every 2024-03 build (V10
       and V11), fixed in V11's V1.42d and kept in 48200 V10 V1.18c: not a
       V10 marker. So only a factory string counts, not the default. The
       model string doesn't say V10 or V11.
    2. Else the calibrated current gain: 48100 near 10000 (V11) or 6250
       (V10), both ÷ 10000; 48200 V11 near 20000 (÷ 5000; the development
       pack has 25364). Accept only clear ranges. **It cannot tell a 48200
       V10 from a V11:** V10's default is 23800 (÷ 10000), inside V11's
       range. V10 needs another marker or the manual setting.
    3. A hint, not proof: the serial prefix (secondary +0x50, the first two
       characters of 0x1700's serial) is the version of the last Seplos
       build that ran, written at every start ("07"/"08" by the 48200 V10
       builds V1.18b/V1.18c, "13"/"14"/"15" by the V11 lineage, "15" by
       every V1.5D/V1.50D). Seplos's own rule "0.x = V10, 1.x = V11" reads
       this prefix, so it names the last build, not the board. Read it once
       at the first start, before `fix_serial_prefix` overwrites it.
  - **Gain bounds per profile:** `secondary::bounds::CURRENT_GAIN`
    (10000..=40000) refuses every gain calibration on a 48100 V10 (about
    6250). The bounds come from the profile.
  - **When detection is unsure: don't guess.** Either wrong profile is
    unsafe one way or the other:
    - a 48200 run as a 48100 reads half the current, so the protections
      act at 2× the real current;
    - a 48100 run as a 48200 lets the inverter charge at up to 200 A.

    So keep the MOSFETs off with a "board unknown" failure, until the
    profile is set by hand.
  - **Override:** a Modbus setting next to 0xA000 (auto / 48100 / 48200,
    saved in the EEPROM settings).
  - **Reporting:** log the profile and how it was found at boot
    ("board: 48200 (model string)"). Report it over Modbus and in HA.
  - **Test:**
    - The emulator runs Seplos's 48100 V1.43l image as it runs 48200.
      Compare it with OpenSeplos's 48100 profile in app_parity, with a
      48100 calibration page in the emulator (gain 10000, ÷ 10000).
    - Host tests for detection: model strings, gain ranges, ambiguous
      pages.
- [x] **48200 V10 is a third profile** (checked 2026-11-29; a build since
      2026-12-12: `--features board-48200-v10`, `src/board.rs`, release
      assets `-48200-v10`; checked in the emulator, `emulator/ci/board_fixtures.py`).
      Automatic detection stays open with the board profile above.
  - **Older V10 builds are V11 code with the current constants changed:**
    V1.18b ↔ V1.30g (2024-03) and V1.18c ↔ V1.42d (2024-12), 4 bytes apart.

    | | V10 | V11 |
    |---|---|---|
    | Current divisor | ÷ 10000 | ÷ 5000 |
    | Default gain | 23800 | 20000 |
    | cfg+0xDC bit 7, current temperature compensation, default | on | off |
    | Model / serial default | "ZXH…", "08" | "XZH…", "14" |

    A V10 board calibrated for ÷ 10000 shows double the current under V11
    firmware: Seplos's "current displayed as double".
  - **Hardware:** in the emulator, V10 and V11 builds set up GPIO, RCC,
    timers, CAN, I2C and the AFE and current-sense chips (config 0x0725)
    identically. So, as for the 48100, only the current-sense element
    differs.
  - **The newest "V1.50D V10" (2025-11-18) carries V11's constants
    everywhere:** ÷ 5000 (the emulator shows V11's current for the same
    reading), gain 20000, factory table, identity. It is a separate build,
    closer to V1.43l than to V1.5D. It lacks V1.5D's new protocols and its
    CAN receive and UART5 set-up, which only V1.5D V11 has. On a V10 board
    calibrated for the old V10 builds it would read double. Either Seplos
    changed the V10 calibration, or that package is wrong. Ask Seplos
    before trusting it.
  - **Profile:** ÷ 10000 with the rated current 200 A (the other 48200
    constants), default gain 23800. Detection needs a marker other than
    the gain, see above; until then the build decides.
  - **Emulator, a 48200 V10 board on a ÷ 5000 build (2026-12-12):** 50 A
    reads 100 A and the charge path goes to the current limiter in 2.9 s;
    120 A trips discharge over-current at 11 s (as 240 A); 250 A trips the
    fast over-current in 0.3 s; the SOC counts 2× fast.
- [x] **The 48100 V10 needs no profile of its own** (checked 2026-12-12,
      static and emulator).
  - 48100 V10 V1.18b and V11 V1.30g (2024-03) are the same code: 5 bytes
    apart, all defaults (gain 6250 against 10000, cfg+0xDC bit 7 on
    against off, serial prefix "07" against "13"). Every 48100 build
    divides by 10000, V10 and V11 alike.
  - Seplos's single 48100 build (V1.42d on) reads a 48100 V10 right: the
    factory gain stays on the calibration page (a factory reset doesn't
    touch it). In the emulator, V1.5D on a V10 board gives the same
    readings, trips and SOC rate as V1.18b. With the calibration page
    lost it reads 1.6× high (default gain 10000), until a 0x150E
    calibration. A factory reset under V1.42d on turns the temperature
    compensation off (V10's default was on).
  - So the 48100 profile covers both revisions, with the gain bounds
    wide enough for 6250. Not seen yet: a real 48100 calibration page.
  - Raw counts per amp at the default gains: 48100 V10 160, V11 100;
    48200 V10 42, V11 25 (the development pack 19.7). V10's sense element
    gives 1.6-1.7× V11's counts; the 100 A board's about 4× the 200 A's.
  - Seplos: V10 boards are those made before October 2023, 8 shunts
    beside the terminals; V11 has 2 between them. The firmware has no way
    to tell them apart.

- [ ] **Wake-up and restart after a switch-off: measure** (on the real
      pack, with the user there; grid present, the pack well above empty).
      Part A, the wake-up: switch the pack off with a long press and see
      whether it powers off at all (the power-off waits for the activation
      input PE11 to be released; with the Multi holding its DC bus it may
      return to standby after 60 s instead), and whether the Multi on its
      terminals brings it back within 10 minutes. Expected: no. With the
      battery gone the GX stops the Multi and the solar chargers from
      charging, so no charger voltage reaches the terminals. Part B, the
      restart: the GX on "Keep batteries charged", press the button, and
      from batlog's timestamps the times to the first Modbus reply, the
      GX's battery service, the charge limit and the first charge current;
      twice more for a spread. Compare with the 60 s a pack under an
      under-voltage protection allows after a button press before it
      switches off again (`power::shutdown`, FAULT_OFF_TICKS). 2026-12-17:
      the pack answered and the GX had its limits within 1 s of the
      restart; no charge came (no sun), so the time to charge current is
      not known. Optional: the PE11 test build (the item on PE11 above).
- [ ] **Switch-off and wake-up: design** (after the measurement above;
      research first: Victron, Pylontech, BYD, foxBMS, industrial BMSs).
      Seplos switches off on time alone (the standby time, now held while
      an inverter is connected) or on a protection after 60 s; afterwards
      only the button brings the pack back. Options: (1) switch off by how
      long the remaining charge can carry the BMS's own drain (the SOC and
      the learned standby drain, `soc::learn`) instead of after a fixed
      time; (2) instead of the power-off, the Stop-mode sleep with an RTC
      wake that Seplos has but never uses (`power::shutdown` module docs):
      the pack wakes periodically, measures, and comes back when a charge
      source shows; (3) a longer window after a button press under an
      under-voltage protection, so the GX and the inverter have time to
      start charging. Each as a documented difference
      (`src/IMPROVEMENTS.md`), with host and emulator tests.
- [ ] **Standby time in a bank.** The standby time waits while the pack
      hears an inverter's CAN keepalive (IMPROVEMENTS.md 54). In a bank on
      RS485 a pack whose CAN2 is not on the inverter's bus does not hear it
      and still switches off after the standby time while the master
      stays on. Carry "inverter present" in the bank status, or let the
      master's state hold the others.

## Multi-pack (later)

C supports up to 16 packs in parallel. The pack in master mode polls the
others with Modbus RTU over UART4 (RS485 #1: the internal link jacks, the
PC's bus too) at 19200 (`0x08012F24`), not RS485 #2, and combines them into the CAN snapshot
(`0x0800BA70`); a standalone pack uses `0x0800C16C`. The "Pack-%02x" IDs in
0x374–0x377 come from that: the cell index runs across all packs, 16 per pack.
The Rust port has none of this.

Decision: **our own pack-to-pack protocol**, not the C master–slave scheme.
All packs in a system run the Rust firmware.

Open questions:
1. **Transport.** Can the packs share one CAN bus? On the Seplos 3.0 the
   inverter jack ("CAN/485", left) has CAN-H on 4, CAN-L on 5, the inverter
   RS485 (UART5) on 1/8 and 2/7, ground on 3/6. The two internal jacks
   ("Internal 485": RS485A in the middle, RS485B on the right) carry UART4's
   RS485 on 1/8 (B) and 2/7 (A), one bus; pin 4 of each is the address
   pulse line (PD3 on the middle jack toward the pack above, PD4 on the
   right one to the next), pin 5 ground; pins 3/6 the presence flags (the
   right jack's pin 3 is ground, read by the next pack on its middle jack:
   PD6, "a pack above"; the middle jack's pin 6 is ground, read by the pack
   above on its right jack: PD5, "a pack below"; C 0x08010A18). Packs chain
   right jack to the next pack's middle jack, the PC on the top pack's
   middle jack. So the link cable carries no CAN. The MCU's CAN1 is unused
   by C and very likely has no transceiver, so CAN means the shared CAN2
   bus over the inverter jacks.
   - CAN (preferred): 29-bit private IDs next to the inverter's 11-bit
     frames. The Victron GX reads only 11-bit frames; still check Pylon-style
     inverters for tolerance. Multi-master with arbitration and CRC: each pack
     broadcasts its status, no polling.
   - RS485 otherwise: the internal bus (UART4), shared with the PC tools;
     built (`bank::link::rs485`, branch `bank-rs485`).
2. **No DIP switches.** Use the STM32 96-bit unique ID (0x1FFFF7E8) for
   identity. Each pack claims the lowest free address, with collisions
   settled by ID, and keeps it in flash. The BMS-Studio Modbus address
   becomes that address, or is set over Modbus. DIP positions that switch
   termination resistors stay hardware.
3. **Master.** Automatic: the pack that hears the inverter (0x305/0x307)
   wins, ties go to the lowest ID, and the next pack takes over when the
   master goes silent. Only the master sends 11-bit inverter frames.

To design:
- **Aggregation:**
  - capacity-weighted SOC/SOH, summed current;
  - min/max cell values and their pack IDs;
  - CCL/DCL = online packs × the most limited pack (current does not split
    evenly);
  - CVL = the lowest of all packs;
  - module counts in 0x372;
  - per-pack 0x37A–0x37F for the GX.
- **Degraded mode:** what happens when a pack drops off. It counts as offline
  in 0x372 and the limits are scaled down; never report more current than
  the online packs can carry.
- **Pack status message:** contents, rate and timeout.

### Research (2026-11-30)

The full report and its notes are not in the repository (they hold
local paths); what matters from them is below and in `src/bank/DESIGN.md`.

**State of the art:**
- Every 48 V product dropped DIP switches for addressing, but none elects a
  master or fails over. The products: Victron, Pylontech, BYD, Dyness, EG4,
  JK, Fogstar (Seplos/PACE boards) and Seplos.
- Seplos's 3.0 spec calls its DIP switches "only a decoration": it
  addresses by chain position.
- Only EMUS G1 elects: lowest serial wins, the next takes over, and a quorum
  rule stops two masters.
- Only ThingSet claims CAN addresses with no master.
- Nobody versions its configuration.

**Design direction:**
- **Addressing:** a J1939-style address claim, with a NAME from the UID and
  the serial.
- **Master:** a sticky "flying master". The pack that hears the inverter is
  preferred, takeover is staggered, and a rejoining pack never takes over.
- **Failover:** every pack holds the whole bank's data.
- **Limits:** CCL/DCL = packs with that FET on × the most limited pack; CVL
  = the minimum.
- **Settings:**
  - the system block is replicated by the master with an epoch and a CRC,
    and is writable from any pack;
  - protection limits stay local;
  - a joining pack never reconfigures a running bank.
- **GX constraints:** the GX takes one battery. It drops it after about 5 s
  of silence, then ignores CAN for up to 20 s. Its 0x37A–0x37F per-module
  frames cover only modules 0–2.
- **Code that must change:**
  - the CAN task holds CAN2 until `pack_address < 2`;
  - 0x35E is treated as an inverter keepalive, but on a shared bus it would
    be the master's own frame.

**Transport:** PD3/PD4 are on pin 4 of each internal jack (pin 5 ground), so
the link cable carries no CAN. The options:
- A: the link cable carries CAN (it does not);
- A′: an installer-built CAN harness over the inverter jacks;
- B: the internal RS485 bus (UART4), shared with the PC tools (batlog,
  BMS-Studio, UpdateBMS). No inverter failover: only the GX-wired pack
  reaches the inverter (DESIGN.md, "The RS485 link").

### Test plan

Each layer gates the next.

0. **Hardware facts** (a meter, packs off):
   - continuity from the link jack's pins 4/5 to the inverter jack's pins
     4/5 (expected none: pin 4 is the address line, pin 5 ground);
   - the number of CAN jacks;
   - CAN2 termination: present and switchable?
   - RS485 termination on the internal jacks: measure A-B (pins 2/7 to
     1/8) with the pack off: about 120 Ω means a terminator on the board;
     none documented. A chain needs one at each end (the PC's adapter end
     and the last pack), none in between;
   - the presence flags (pins 3/6, PD5/PD6) with a cable to a second pack:
     only hints, nothing depends on them;
   - log the 96-bit UID at boot on every board, to check it is unique on the
     clone MCU. Since be8f7f6 the boot log has "MCU unique ID: …". Pack 1
     (the development pack): its bytes look like
     STM32-style wafer position and lot ASCII, not random. Uniqueness
     needs a second board.

   This picks the transport.
1. **Host:** the protocol as pure state machines (claim, election,
   aggregation, config epoch), with no hardware. A simulated bus runs them
   with seeded faults: drop, delay, duplicate, bus-off, reboot, partition
   and heal, random power-on order. Millions of seeds, the
   `cargo regs-equiv` way: a failure reports its seed. Invariants after
   every step:
   - **Addressing:** unique, settled within a bound, no oscillation.
   - **Election:**
     - never two masters for more than a few frames;
     - a new master within 3 s (hard limit 5 s) after a loss;
     - a rejoining better pack never takes over a healthy master;
     - one master again after a partition heals.
   - **Aggregation:**
     - CVL = the minimum;
     - CCL/DCL ≤ online packs × the most limited pack;
     - a stale pack counts as offline within its timeout;
     - alarms ORed;
     - the min pack SOC ≤ bank SOC ≤ the max pack SOC.
   - **Settings:**
     - writes from any pack converge to one (epoch, CRC) on every pack;
     - concurrent writes resolve deterministically;
     - a joining pack with a higher epoch never overwrites a running bank;
     - protection limits are never replicated;
     - a power loss during an update leaves a consistent state.
2. **Emulator:** several instances with the real firmware through the real
   bootloader, on one virtual CAN bus, feeding the virtual Venus GX.
   - **New piece:** a CAN hub that orders frames by ID, as arbitration
     does, and steps the instances in lock-step on the guest clock, so runs
     repeat.
   - **Scenarios:**
     - 2/3/4/8 packs;
     - the GX cable on each pack in turn;
     - kill the master: measure the GX gap; no "battery lost", no #67;
     - reboots and partitions;
     - a Modbus settings write on a non-master pack;
     - a pack joining with stale settings;
     - bus load at 16 packs;
     - the GX ignores our private frames.
   - **Regression:** a single pack sends the same CAN frames as today, and
     app_parity against C is unchanged.
3. **Bench:** 2–3 spare BMS 3.0 boards, not the development pack.
   - Power from a resistor-ladder cell simulator.
   - Flash over RS485 (`fwupdate`).
   - A USB-CAN adapter with `candump` logging everything, CAN error counters
     included.
   - A separate Venus OS device, not the production GX.

   The same scenarios as the emulator, plus real timing, termination and
   cable faults: pull the link cable, short CAN-H/L.
4. **Real installation, staged** (needs a second pack):
   1. **Report-only:** the packs exchange status and compute the bank; the
      pack on the GX keeps sending its own frames. The computed values are
      compared in HA, as with the learner.
   2. **Election with a manual override:** the first failover test switches
      the master pack off, in daylight at low load, with someone present.
   3. **Settings from any pack.**
   4. **A 72 h soak** with planned reboots.

   **Abort criteria:** go back to the last good build on any GX battery-lost
   alarm, any limit above the most limited pack × packs, or master flapping.

**Pass metrics, measured at every layer:**
- address settle time;
- election time;
- the failover gap;
- the longest dual-master window;
- config convergence time;
- bus load;
- no GX-visible change.

Layers 1 and 2 don't depend on the transport and can start before step 0.

- [x] **Layer 1 done** (2026-11-30): `src/bank/` (spec: `src/bank/DESIGN.md`,
      with "Algorithms in brief" and "Split brain").
      - `cargo bank-sim`: 100k seeds of 2–16 packs and 20 runs of 48
        simulated hours, zero violations. The first 100k run found 91, the
        second 4; the fixes are listed in DESIGN.md.
      - Measured, p50 / p99.9 / max:

        | | p50 | p99.9 | max |
        |---|---|---|---|
        | Election after a master loss | 1.11 s | 1.66 s | 2.7 s |
        | Failover gap at the GX (limit 5 s) | 1.47 s | 2.36 s | 3.24 s |
        | Two-master windows | 70 ms | 390 ms | 1.01 s |
        | Config convergence | 240 ms | 3.0 s | 5.3 s |

      - Bus load at 16 packs: 4.8 % mean.
      - The firmware does not use it yet. Its code is identical to be8f7f6
        apart from the build id; only `pub mod bank;` changes the crate's
        codegen-unit split.
      - Decisions taken:
        - a settled master beats a new one, except for INV pre-emption;
        - an unknown 0x351 makes a master yield only when it repeats with
          no heartbeat naming the sender;
        - one pack at 0 A stops the bank, not (n−1) × min;
        - the system block includes the inverter protocol and the bank
          CCL/DCL caps.
- [x] **Layer 2's emulator side done** (2026-11-30: emulator `4d689dc`,
      `15f7710`, `dbf6cb0`; bridge `4f38d4d`, `e1f8fa7`, `8f1c500`).
      - **CAN receive:** bxCAN with a receive path (`bxcan.py`, 46 RM0008
        tests): FIFOs, CAN1-owned filters, IRQs, error counters.
        OpenSeplos takes the GX's 0x305/0x307. C V1.43l takes none, as it
        never clocks CAN1.
      - **The hub:** `can_hub.py` in the bridge, a lock-step bus.
        - 1 ms quanta, bitwise arbitration and ACK. Same-ID collisions
          give error frames and bus-off.
        - Kill, restart, reset, partition and heal.
        - Fast and real-time modes; deterministic bus logs.
        - Per-board crystal skew and power-on phase from a seed.
        - Interrupt latency ≤ about 1 ms.
      - **Runner:** `can_scenario.py`.
      - **The virtual GX** on the hub ignores 29-bit frames.
      - **Two of today's single-pack boards:** 0x355/0x356/0x373 come from
        both packs with different data every second. A same-ID collision
        is rare with realistic clocks (about 1 per 4 h, estimated).
      - **Default runs** without the hub are unchanged for Rust.
        app_parity: 273 same / 5 different, the known set.
- [x] **Integration** (2026-11-30, branch `bank-integration`): bank mode,
      off by default (settings record byte 5, Modbus 0xA006, `osettings.py
      --bank on`, from the next start); the CAN task in bank mode drives
      `bank::Node` (`comms::can::bank_task`, `bank_link`; DESIGN.md,
      "Integration"); status 0xA010, the system block 0xA030
      (REGISTERS.md); address and block in two EEPROM slots
      (`storage::bank_store`).
      - **Flash:** it does not fit at opt-level 3 (220.7 of 212 KB; .text
        204 KB). The release profile is opt-level 2 since then ("Flash
        budget" below: 12 300 bytes free).
      - **Bank off** (opt-level 2, main before the bank code against the
        branch; rerun after the decisions below): the emulator's CAN TX
        logs (-p sma 1191/1192 frames, pylon 852/852 in 60 s) carry the
        same frames in the same order; their times move (the boot read
        of the bank bit, 5.7 ms, and code-size changes shift the slots; not
        cycle-exact: any new caller of shared code changes LLVM's inlining
        of the single pack's path). app_parity `--phase all`: the same JSON
        as main built the same way (272 same, 6 different: the known 5, and
        the clock read 0x1500 landing one second later, a timing edge:
        main at opt-level 3 gives the same JSON; an earlier build of the
        branch gave 273/5).
      - **Emulator (layer 2)**, `emulator/bridge/bank_scenarios.py` (fast
        mode, 1 ms quanta, seeds 1-5; the virtual inverter on the bus):

        | | emulator | simulator (layer 1) |
        |---|---|---|
        | Election after a master loss | p50 1.17 s, max 1.50 s (n=32) | p50 1.11 s, max 2.7 s |
        | GX keepalive gap (0x351/355/356/35A) | p50 1.46 s, max 1.87 s | p50 1.47 s, max 3.24 s |
        | Two-master windows, by heartbeat | p50 150 ms, max 260 ms (n=13); inverter frames from both 0-1.5 ms | p50 70 ms, max 1.01 s |
        | Settings write -> broadcast done | 19-22 ms; every CONFIG page within 1.6 s | convergence p50 240 ms |
        | Bus load, 16 packs | 4.88 % | 4.8 % |
        | Cold-start master | 2.6-3.3 s after power-on (1 s bootloader window, power-on phases up to 1 s) | p50 1.29 s (all at once) |

        2-16 packs: unique addresses, one master, no same-ID collision, no
        inverter frame from a follower. The inverter heard by one pack in
        turn: the master follows it 6.6 s after each move (INV lost 2.5 s,
        then PREEMPT 5 s). Split and heal: one master per segment, one
        after the heal (130-260 ms). A write on a follower reaches every
        pack (epoch/CRC equal in 0xA010); a pack back with its old block
        takes the bank's silently, one from another bank takes it and sets
        the flag. The 16-pack RX overruns (0-4 per pack) are the hub's:
        exactly the quanta that delivered more than 3 frames at once.
        With the virtual GX in real time: one pack in bank mode is a
        correct battery (as bank mode off, the cell IDs give its address,
        "Pack-0e#"); three packs show 3 online, CCL/DCL 240 A (3 x 80 A),
        600 Ah, the current summed; the master killed: /Connected stays 1,
        1 s later 2 online, 1 offline, CCL 160 A; no alarm, can-bus-bms
        logs no timeout; the GX ignores the private frames.
      - **Found:** a takeover race the stagger does not prevent: the better
        candidate is held up to `WITNESS` (250 ms) by a follower heartbeat
        sent just before the master timeout, the worse one waits only
        `STAGGER` (150 ms); both take over, the worse yields at the better
        one's first heartbeat (kill-3 seed 1: 190 ms by heartbeat, no
        inverter frame from both). Tried in the simulator (2000 seeds):
        waiting p x 150 + 250 ms for p > 0 leaves the two-master windows
        as they were (1546 -> 1531, p50 70 ms) and slows the tail (election
        p99.9 1.65 -> 1.90 s): not changed.
      - **Decisions applied** (2026-11-30), with emulator runs:
        - The block's DVCC fields (3-8, 11) apply in bank mode; a new
          bank's block starts from the founding pack's derived DVCC config
          (test: the development pack's page gives absorption 3500). One pack
          charging at 100 A, bank mode on and off: the same 0x351 values
          (55.2 V / 80 A, the taper to 40 A, 55.1 V) apart from the
          sampling phase during the 2 s taper. This found a bug: a pack
          charging through its current limiter (charge FET off) counted as
          blocking charge and the bank sent CCL 0. The first fix (a
          limited pack as a full one) was unsafe; now a limited pack adds
          min(limiter current, its CCL, its measured current), the limiter
          current a block field, 0 by default (DESIGN.md, "A pack on its
          current limiter"). Three packs, one charging at 100 A on its
          limiter: bank CCL 160 A = 2 x 80 A; with 10 A set, 169.5 A,
          following its measured current back to 160 A as its charge
          ends. Absorption 3400 written on a follower: every pack's own
          CVL 55.2 -> 54.4 V.
        - cfg+0xD0 mirrors the block's protocol: 0x1800 = 0 on a follower
          gave protocol 0 in every pack's block and cfg+0xD0; the master
          kept Victron until it was killed, the next master sent Pylon.
        - Settings record unreadable at start-up (`--eeprom-dead-ms`):
          with a bank on the bus, heartbeats heard within 0.1 s, a member
          for the run (0xA025 bit 2, no bank record written); alone, no
          bank in 2 s, the single pack's frames.
        - 0x372 counts and the "Pack-xx" IDs stay.
      - Decided (2026-11-30): a 17th pack (cannot claim) stays silent and
        keeps its FETs on; its current, capacity and SOC are not counted
        (the limits err low, the safe direction), and it raises an alarm:
        0xA025 bit 0, logged, for Home Assistant to show. Emulator: 17
        packs, the 17th has no address, 0xA025 = 1, the master counts 16.
      - **0x356 above ±3276.7 A:** the bank's summed current is clamped
        to 0x356's s16 (0.1 A); 16 packs at 200 A each reach 3200 A. When a
        bank can pass it, send 0x357 (s32 current, `VICTRON_GX.md`: once
        one arrives the GX ignores 0x356). Later, with the per-module
        0x37A-0x37F.
- [x] **RS485 link** (2026-12-01, branch `bank-rs485`, on `bank-modbus`):
      the bank on UART4 shared with the PC tools (bank byte link 1,
      `osettings.py --bank rs485 [--bank-slots N]`, at the UART4 baud);
      DESIGN.md, "The RS485 link". Frames begin with a reserved Modbus
      address (0xFA); a pack listens 5 s after its start (fwupdate's
      retry pause); an update pauses the link (the updated pack leaves and
      rejoins; the master's own values stay fresh, the others' frozen up
      to 5 min); two packs on one address separate within a round or two;
      the master's heartbeat and timeout go by the round.
      `cargo bank-sim --rs485 BAUD [--pc] [--cold] [--gx-all]`, 3000 seeds
      (2000 with the PC tools; main 0b7a3ef's batlog, 0.05 s): 0 violations
      at both bauds without the PC tools (with and without echo); 16 packs
      started within 1 ms: 0, a full bank after p50 9.8 s / max 15.6 s
      (19200), 6.5 s / 8.0 s (115200); every pack on the GX: GX gap p50
      3.2 s / p99 4.4 s at 19200 with 16 slots (1 battery lost in 3000, a
      run of master kills seconds apart), 1.5 s / 3.2 s at 115200; with
      the PC tools, faults and updates: 1-4 at 19200, 7-13 at 115200
      (known limits below, rare dual masters and duplicate addresses at a
      bank's start). Takeover p50 2.9 s / max 4.2 s at 19200 with 16
      slots, 1.1 s / 1.6 s at 115200. batlog (0.05 s) failures: 19200
      0.3 / 1.4 / 9.9 % for 4 / 8 / 16 packs, 115200 0.1 / 0.0 / 0.1 %.
      **Banks at 115200; at 19200 slots = the pack count** (DESIGN.md).
      Done: the "~" sign (bank-modbus 34d8d98), batlog with a bank
      (4ed6bfa, 35863a5), the frame mark, the listen, the paused link,
      duplicate addresses, the takeover at 19200.
      - The "config" violations after an update were no merge bug: a
        master still in its cold-start wait when the link paused completes
        its choice (the newest block it hears) after the pause; the
        simulator now allows for it.
      - Known limits (DESIGN.md): a pack that missed the 0x1519 and its
        echo holds 20 s after the last bootloader frame instead of
        resuming with the bank (as the master: a takeover and a short
        two-master window); after a failed 0x1519 a pack starting in the
        20 s hold may take the named pack's address (the NAMEs decide when
        the bank talks again).
      - The emulator runs (rs485-hub) on the final build.
- [x] **The chain in the bank** (2026-12-02, branch `chain-wire`;
      DESIGN.md, "The chain position"; `CHAIN.md`'s proposal): the chain in
      the SYSTEM page, the check over the online packs (logged once per
      change), the position as the preferred address (first after a
      power-on, second after any other start), TOP in the candidate rank
      from the top's own LEAD flag. `cargo bank-sim --chain`: 0 violations
      in 3000 CAN seeds and 2000 per RS485 baud; 16 packs started at once
      on a whole chain: every address its position, the master the top
      (CAN) or the inverter's pack (RS485, the GX on another pack), a full
      bank at p50 4.0 s on CAN (the wait for Ready), 6.0 / 9.1 s at
      115200 / 19200; with the PC tools and updates as many violations as
      without the chain (10 000 seeds: 43 / 48 at 115200, 16 / 16 at
      19200), the mix shifted (a pack joining during an update can take a
      still-paused pack's address, as before). Without the chain the
      simulator is identical to main. Image +1 824 bytes.
      bank-chain's review (branch `chain-hold`): the flags must fit the
      position; off fast, on slow (a consistent chain that failed counts
      again only after 5 s unchanged; the first one at once, for a cold
      start's hint); a check logged only once it held 5 s; the simulator's
      unpowered packs in its three cases. 2000 seeds with the PC tools: 6
      / 4 violations (main: 9 / 6), none of them the chain's; +248 bytes.
      The first election waits for the top's LEAD (branch `top-hold`;
      DESIGN.md, "The first election waits for the top"): a chained pack
      with no master heard and no INV holds its first takeover until LEAD
      (at most 22 periods after its claim, 6 while its chain's packs are
      not all online), and a chain change goes out in three SYSTEM pages.
      `cargo bank-sim --cold --chain --no-inv` (`chain-cold-top`): the top
      the first master in 3000 of 3000 at each baud (16 packs; 8 packs:
      2999).
      - [ ] On the real board: that PORRSTF survives the Seplos bootloader
            (`rust_log.py`'s reset cause after a power cycle says
            "power-on"); without it only fresh packs follow the cabling.
      - [ ] The GX's module numbering (0x374-0x377, 0x37A-0x37F) by
            position while the chain is consistent.
- [ ] **The Rust bootloader on the development pack** (built and emulator-tested
      2026-12-02, `bootloader/`, `bootimage/`, `src/platform/bl_update/`;
      the maintainer's decision, one step at a time). It replaces the boot
      window's fix below: the window only after a power-on or pin reset,
      only an RFL addressed to the pack (its pack log; no entry =
      standalone), the app's CRC checked, A/B slots updated through the
      running firmware (a cut at any flash operation leaves the old slot;
      68+63 cuts in the emulator), the zero-erase install (every state
      between two half-word writes boots; one half-word on the live path,
      ~50 µs, 66 of 2,046 half-done patterns hang). Shared-bus hazard test
      (3 packs, 19200): a pack power-cycled 0.5 s after the 0x1519 echo
      and one mid-transfer both ignore the update and boot their app; a
      standalone UpdateBMS-style update works. Steps on the pack:
      1. Flash an app with the channel (the next main); it writes nothing
         to the bootloader region unless told to (no valid slot: no pack
         log).
      2. [x] The clone checks (2026-12-02, build 8962848, `tools/flashprobe.py`
         on the scratch page 0x0803C800, left erased): page erase 16.0 /
         20.7 ms (EOP); a half-word program 110-124 us (EOP); **0x0000 over
         a programmed half-word: no PGERR, reads 0x0000** (the zero-erase
         install works, no page rewrite needed); a non-zero value over a
         programmed half-word: PGERR, unchanged (as RM0008); SysTick
         COUNTFLAG polled with PRIMASK set: seen; BKP DR1 survives a 0x1518
         software reset (RCC_CSR 0x10000000). Not checked: BKP over a power
         cycle (skipped), a cut inside a program (not testable safely).
      3. [x] Slot A through the channel (2026-12-02, `blupdate.py send`,
         build 8962848): 9132 bytes, written in 419 ms, read back = the
         file, commit sequence 1.
      4. [x] The stage-0 install (2026-12-02, build e2e634b with
         `--features stage0-install`, `blupdate.py install`): 600 programs,
         all five steps; after a 0x1518 restart "started by the Rust
         bootloader in slot 0", slot A confirmed; config identical, the GX
         normal. One AFE read CRC error during the install (flash stalls
         stretch the bit-banged I2C), the next read fine.
      5. [x] Flash the normal build (2026-12-02, main 703b6d2 with the SOC
         learning): the first application download through the Rust
         bootloader on the pack. `fwupdate.py --enter-bootloader
         --verify` unchanged: RFL answered at once, 98 WFD in 110.7 s, WFG,
         "started by the Rust bootloader in slot 0 (window 0, after a
         download 1)"; config identical (cfg+0xDA 0x9F kept); the GX normal.
      6. [ ] A power-on start: the window, BKP over a power cycle.
- [ ] **The boot window on a shared bus** (before any bank on real hardware;
      the maintainer's decision: it means reflashing the development pack's bootloader).
      `tools/seplos_bl/bootwin.S` keeps the bootloader in download mode on
      any CRC-valid RFL in the first 1000 ms of every start, whatever its
      address. On a bus shared by several packs (emulator, bridge README
      "Bank updates: known hazards"):
      (a) a pack restarting during another pack's transfer answers a WFD
      in its window and garbles the target's reply; `fwupdate.py`
      retries the packet (bridge 9f7a91c), and the update completes;
      (b) a pack restarting within 2 s of the 0x1519 echo (the tool sends
      RFL only then, never after the target answered) is caught: both
      bootloaders answer identically, so no tool can see it, and the second
      pack erases its application and follows the transfer (harmless with
      the same image, a brick with a different one).
      Fix in the bootloader: open the window only after a power-on or pin
      reset (RCC_CSR PORRSTF/PINRSTF), so crash, watchdog and 0x1518
      restarts skip it (a crash loop stays recoverable by a power cycle and
      safe mode); and in the window answer only an RFL whose address is
      this pack's, silent on everything else. UpdateBMS talks to address 0,
      which bank mode ignores: a pack in a bank is updated with
      `fwupdate.py --addr N --quiet-bank`, or with bank mode off.
- [ ] **The 1 ms check from a timer interrupt** (considered 2026-12-02, not
      now): C runs it from TIM2's interrupt; Rust's `one_ms_task` is a
      Ticker, up to about 3 ms late behind other tasks' bit-bang I2C waits
      (emulator, engine f40bcdcf). The Ticker makes up missed ticks, so a
      300 ms trip moves by at most 3 ms, and the current changes every
      100 ms. Moving it needs its inputs as atomics, its cuts as a mask
      that `mosfet_drive` applies with the interrupt masked, and TIM6/7;
      about 0.6-1.2 KiB.
- [x] **The clock stepped back on the pack** (2026-12-02/03): a panic in
      embassy-time's `Instant::duration_since` after 693 s (703b6d2), then
      with ba6d7ab's detector 9 backward steps in 7 h, each 65 536 ticks
      minus the ~1 ms since the last check, each at TIM4 CNT 0x0003 or
      0x8003 (just after a half-period boundary). Cause: the clone's UG
      sets UIF, so embassy's half-period count starts ONE ahead (parity
      wrong; the boot offset 65 536 looks like two halves but is one with
      the parity flipped). `now()` then reads 65 536 ahead, and in the
      microseconds after each boundary, before the interrupt counts it,
      65 536 back. Fixed without vendoring (main.rs `check_time_driver`):
      at the start a boundary test (interrupts masked for at most 256
      ticks) measures the parity, and if wrong CC1G makes the timer count
      one more half-period (CNT untouched, the reading does not move).
      Emulator `--clone-timer-ug`: boundary step -65280 -> corrected ->
      +256; without the switch +256, untouched. The saturating
      subtractions and the detector stay.
- [x] **The time driver on the clone MCU** (2026-12-02, build f13615c on
      the pack): the clone's UG sets UIF despite CR1.URS ("now - TIM4 CNT =
      65537 ticks"), so embassy's half-period count starts two ahead and
      `now()` runs 65.5 ms ahead from the start. Harmless: an even number
      of half-periods keeps the count's parity, and every timer fires on
      time (emulator `--clone-timer-ug`, which reproduces the pack's line:
      no 1 ms task gap over 3.3 ms in 60 s, as without it). Not fixed (a
      vendored embassy-stm32 for a constant offset was not worth it); the
      boot line says "harmless" for an even count and warns only for an
      odd one. The 65 ms stalls seen in the emulator on 2026-12-02 came
      from its own WFE bug, fixed in the engine (f40bcdcf).
- [ ] **Distributing the Rust bootloader** (2026-12-02; the development pack is
      done, these are for other packs):
      - [x] **An installer pack** (2026-12-06, emulator only): `osbl.py
        pack` -> `target/openseplos-installer/` (the normal image, the
        installer image `--features stage0-install` made with `mkimage.py
        --installer`, slot_a/b.bin, stage0.bin, the driver
        `tools/install_openseplos.py` with blupdate.py, the ELFs,
        manifest.json, README.md for owners, SHA256SUMS; no Seplos bytes).
        The driver: `check` (reads only), `install` (resumes from whatever
        it finds: C or OpenSeplos, installer, installed), `recover` (a pack
        in a bootloader's download mode). Bootloader updates afterwards need
        no feature: the channel is in every build.
      - [x] **Install from a stock Seplos bootloader** (2026-12-06,
        `bootimage::install`, DESIGN.md "The install from a stock Seplos
        bootloader"): only 0x0000 over programmed flash (the clone refuses
        anything else), so no branch is retargeted: the download loop's
        closing `b.n` and the data behind it (LED patterns, the 0x1519
        template, the CRC-16 tables) are zeroed and the loop slides into a
        trampoline at 0x08001A2C that calls the window (written whole) ->
        stage 0. Nothing a "BOOT" start runs is written before the marker
        switch. Fingerprints by CRC only. Emulator: stock + C V1.43l ->
        OpenSeplos through slot A, boot-window start, already installed,
        a modified bootloader refused, cuts at every step (DESIGN.md).
      - [ ] On a real stock pack (someone else's, with their consent): the
        same run with `check` first; watch the AFE CRC errors during the
        install and the first start through stage 0 (power-on window).
      - [ ] Stock install's last resort: its Seplos download mode no longer
        echoes 0x1519 (the CRC tables are zeroed): UpdateBMS may not get on
        there (the driver's `recover` does). Only reached with no slot and
        no application.
      - **Other Seplos bootloader versions** (48100, V10 boards; "Board
        variants"): their fingerprints and install points; until then the
        install refuses them (safe, nothing written).
      - The AFE read during the install's ~600-900 flash programs: one CRC
        error on the pack (flash stalls stretch the bit-banged I2C).
        Pause the AFE task during the install, or accept the one retry.
- [ ] **UART4 at 115200 on the development pack** (bank-modbus's setting, 0xA008;
      by hand, not automated): `osettings.py --uart4-baud 115200` at
      19200, restart, then batlog and BMS-Studio at 115200 (`--baud
      115200`). Fallbacks: BLE Modbus is unaffected (set it back from
      there); safe mode answers at 19200; the Seplos bootloader stays at
      19200 (UpdateBMS's bootloader phase), so an update works from either
      baud. Check the GX keeps its battery throughout (CAN is untouched).
- **Flash budget** (2026-12-02, release profile opt-level "s" + fat LTO +
  codegen-units 1, `Cargo.toml`): main 4ed6bfa is 160 596 of 217 088 bytes
  (memory.x: 212 KiB): **56 492 bytes (55.2 KiB) free**; the RS485 bank
  branch at 7d81786 was 169 516 (46.5 KiB free). RAM: .bss about 21.8 KiB,
  .data 892; the rest is stack (high water 3.2 KB of 41 KB).
  2026-12-06: 209 456 (text + data, 7.5 KiB free) with both bank links; one
  link per build since (Cargo feature `bank-can`): RS485 (default) 206 504
  (10.3 KiB free), CAN 199 236 (17.4 KiB free). With the learner in f32
  202 512 (14.2 KiB free); with the model-based CCL (`charge::ccl`)
  210 364 (6.6 KiB free).
  **Owner's decision (2026-12-06): bank mode stays in the default image**
  (switched off at run time by default, 0xA006 = 0; no opt-in `bank`
  feature), although it is the largest single part (~30 KB with one link).
  Find flash elsewhere: C's curve out of normal builds (backstop), the
  CCL diagnostic block 0xA060.. trimmed to what HA needs, `core::fmt`
  (3.4 KB, panic/expect messages).
  History: at opt-level 2 main was 203 092 bytes (13.7 KiB free) and the
  RS485 branch 214 192 (2.8 KiB free), too little for the chain and the
  link's remaining items; opt-level 3 did not fit the bank protocol; opt 2
  with fat LTO is larger, not smaller; "z" outlines and makes the bank pass
  70-100 % slower. The switch was measured in the emulator (instruction
  counts, so ratios, not real-hardware times): CPU load 27.5 % instead of
  28.1 % (19.8 % of it in `cycles_us` busy waits in both), the 1 ms step
  10.3 instead of 13.8 µs, the 100 ms pass 0.65 instead of 0.59 ms p99,
  Modbus and the CAN slot within a few µs; CAN frames identical (one extra
  frame at a run's cutoff), app_parity identical but the RTC seconds edge;
  crash record, log decoding, bootloader start and mkimage checked.
- [x] **`codegen-units = 1`** (2026-12-02, with the profile above): binaries
      are stable across unrelated module changes.
