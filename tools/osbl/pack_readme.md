# OpenSeplos installer

This folder moves a Seplos BMS 3.0 16S from the Seplos firmware to
OpenSeplos, together with the OpenSeplos bootloader. You need only the RS485
port of the BMS and a USB-RS485 adapter. No debugger, no Windows program.

**This pack is for one board, named above** (and in its file names and
`manifest.json`, "board"). There are three packs: `48200-v11` (200 A, made
from October 2023, 2 shunts between the terminals), `48200-v10` (200 A, made
before October 2023, 8 shunts beside the terminals) and `48100` (100 A, V10
or V11: one pack for both). The firmware cannot tell them apart. The wrong pack reads the current
2x or 0.5x, so the protections and the SOC are wrong, and can ask the
inverter for more current than the board takes. If you are not sure which
board you have, look at the board or ask your seller before you start.

Read all of this before you start. You change the software of the device
that protects your battery. Do it with the battery idle (no charge, no
discharge), with time to spare, and with the inverter switched off or told
to expect the battery to go away for a few minutes.

## What is in this folder

| File | What it is |
|---|---|
| `install_openseplos.py` | The program that does the work. Python 3, nothing else to install. |
| `blupdate.py` | Used by the program (the bootloader update channel). |
| `openseplos-installer-*.ehex` | The installer firmware: OpenSeplos plus the one-time bootloader install. It runs on your BMS only for a few minutes. |
| `openseplos-*.ehex` | The normal OpenSeplos firmware. |
| `slot_a.bin`, `slot_b.bin` | The OpenSeplos bootloader, twice (two copies: one is the fallback for the other). |
| `stage0.bin` | The small piece that chooses which bootloader copy starts. |
| `elf/` | The same programs with their symbols, for reading the firmware's log later. |
| `manifest.json` | Versions and checksums. |
| `SHA256SUMS` | Check the files: `shasum -a 256 -c SHA256SUMS` (Linux: `sha256sum -c SHA256SUMS`). |

## Before you start

- A computer with Python 3 (Linux or macOS; the program uses the serial
  port directly).
- A USB-RS485 adapter on one of the BMS's "Internal 485" (RS485 #1) jacks:
  A, B and ground. **Only this one BMS on that bus.** If several packs are
  linked on their RS485 ports, unplug the link first.
- Nothing else may use the serial port while the program runs (stop any
  monitoring program that polls the BMS).
- If the BMS runs OpenSeplos already with bank mode on, switch bank mode off
  first (`osettings.py --bank off`, then restart the BMS).
- Know your settings. The program saves them before it starts and compares
  them at the end, but write down the important ones too (cell limits,
  capacity, inverter protocol).
- The cell voltages must be well above the low limit: the bootloader install
  refuses to start on a nearly empty pack.

## The steps

1. Check the files:

       shasum -a 256 -c SHA256SUMS

2. Look at the BMS without changing anything:

       python3 install_openseplos.py --serial /dev/ttyUSB0 check

   It tells you what runs on the BMS and what `install` would do. Use your
   adapter's port name (Linux `/dev/ttyUSB0`, macOS `/dev/cu.usbserial-...`).

3. Install:

       python3 install_openseplos.py --serial /dev/ttyUSB0 install

   It asks once before it changes anything. Then, without your help:

   - saves the configuration to `openseplos-install-state/backup.json`;
   - flashes the installer firmware (about 2 minutes; the BMS switches its
     outputs off during the download and on again when the firmware runs);
   - the installer checks the Seplos bootloader. It knows exactly two: the
     one Seplos ships and one with a "boot window" made for OpenSeplos.
     **Anything else and it stops without writing anything.** Your BMS then
     runs the installer as a normal OpenSeplos firmware; see "If it stops";
   - writes the first bootloader copy, then installs the small start piece
     next to the Seplos bootloader (no part of the Seplos bootloader is
     erased; a few hundred small writes, under a second);
   - restarts the BMS and waits about a minute until the new bootloader is
     confirmed;
   - flashes the normal OpenSeplos firmware (about 2 minutes, outputs off
     again), checks that the BMS reports the start through the new
     bootloader, and compares the configuration with the backup;
   - writes the second bootloader copy, restarts, waits until it is
     confirmed.

   Total: about 10 minutes.

4. Check your inverter sees the battery again (CAN). A Victron GX may need a
   battery rescan before it shows the manufacturer and serial again.

## If it stops

Every step leaves a BMS that starts. Read what the program printed, fix the
cause (cable, port, a busy program), and run `install` again: it finds out
where it is and goes on from there. It never repeats a finished step.

- "nothing answers": wiring (A and B swapped?), port name, BMS switched off.
- "the pack is not ready": the BMS has just started, or a cell is too low.
  Wait, or charge first.
- "the installer does not know this Seplos bootloader": your board has
  another Seplos bootloader version. Nothing was written to it. The BMS runs
  the OpenSeplos installer, which works as a normal BMS firmware; flash the
  normal image or go back to the Seplos firmware (UpdateBMS, or the
  `recover` command with an image of your choice). Please report the board
  and the bootloader version.
- "an earlier install was cut inside a write": a power cut hit the
  fraction of a second in which the start piece is written, in the middle
  of one write. The BMS starts as before and works; the OpenSeplos
  bootloader cannot be added to it any more without tools this pack does
  not have. Run OpenSeplos without it:

      python3 install_openseplos.py --serial /dev/ttyUSB0 flash

- "only a bootloader answers": a download was interrupted. Run

      python3 install_openseplos.py --serial /dev/ttyUSB0 recover

  It flashes the right firmware through whichever bootloader answers.

## A power cut during the install

- During a firmware download: the BMS stays in its bootloader. Run `recover`.
- During the bootloader install (under a second): the BMS starts the
  firmware it ran (it keeps the Seplos path until the very last write). Run
  `install` again; it goes on where it stopped. (A cut in the middle of
  one of the first writes can stop it for good; see "If it stops".)
- A cut inside the very last write leaves the BMS starting through the new
  bootloader: also fine, `install` goes on.

## Undo

- **Back to the Seplos firmware:** flash the Seplos firmware file (.ehex)
  with UpdateBMS as before: the OpenSeplos bootloader speaks the same
  protocol (19200 baud) and starts the Seplos firmware too. Or
  `install_openseplos.py --serial ... flash --image <Seplos firmware
  .ehex>`. Your configuration stays: OpenSeplos keeps the
  Seplos format.
- **The OpenSeplos bootloader itself stays.** It is small, it starts any
  firmware the Seplos bootloader would start, and it is what keeps a failed
  update recoverable. This pack has no command to take it out again (that
  would need its own small firmware step; the design notes say how: the
  marker word back to "BOOT").
- **Last resort:** if neither bootloader copy nor the firmware can start,
  the start piece falls back to the Seplos bootloader's download mode: run
  `recover` (UpdateBMS may not see it: that mode no longer answers the
  first request UpdateBMS sends).

## What the install changes in the Seplos bootloader

Nothing is erased. The OpenSeplos parts go into flash the Seplos bootloader
leaves empty. In a stock Seplos bootloader the install then sets to zero the
closing jump of its download loop and the data right behind it (LED
patterns, a request template and the CRC tables of its Modbus check), so
that its download mode passes on to the OpenSeplos bootloader. The path a
normal start takes is not touched until the very last write. The details:
`bootloader/DESIGN.md` in the OpenSeplos sources.

This folder contains no Seplos code: the installer recognises the Seplos
bootloader by checksums and changes it in place on your BMS.
