# firmware/: files from your own board

This folder is for the stock bootloader and C images of your own board (or
from the firmware download for it), and files derived from them.
`.gitignore` ignores everything here except this README.

The firmware, the bootloader and the host tests build and run without any of
them. A few tests, tools and the emulator need them. On a local run the
emulator tests (`emulator/ci/boot_scenarios.py`, `board_fixtures.py`) fail
without them; only CI, which has none, skips those parts. Other tools skip
or stop with a message.

| File | What | Used by |
|---|---|---|
| `seplos_bootloader.bin` | The stock Seplos bootloader: flash 0x08000000-0x08007FFF, exactly 32768 bytes, SHA-256 `6c90b8fa4a3366f29891f61cace1be68eebedb490a21182f71e2f1c3f21650d3` | the emulator (`cargo run-fw`, `--seplos-bootloader`), the `bootimage::install` tests (`cargo test -p bootimage`), `tools/osbl/osbl.py region/flash/install-ops/states`, `tools/seplos_bl/patch.py` and `install.py`, `tools/c_rombl/patch.py --bl-window`, `tools/app_parity.py`, `tools/bl_sweep.py` |
| `48200_APP_V1.43l.hex` (and other C images, e.g. `48200_APP_V1.5D[20251118].ehex`) | Seplos's C application images, from Seplos's "BMS 3.0 48100 48200 Firmware" download | `tools/decompress_data.py`, `tools/c_rombl/patch.py`, C-vs-Rust parity runs in the emulator |
| `48100_APP_V1.18b_V10.ehex`, `48100_APP_V1.30g_V11.ehex`, `48100_APP_V1.5D.ehex`, `48200_APP_V1.18b_V10.ehex`, `48200_APP_V1.30g_V11.ehex`, `48200_APP_V1.43l.hex`, `48200_APP_V1.50D_V10.ehex`, `48200_APP_V1.5D.ehex` | Seplos's builds for the four boards under these names: the 2024-03 "V10 V11" download (V1.18b, V1.30g), V1.43l, the 2025-11-18 download (V1.5D, "V1.50D V10"). The emulator checks each by its SHA-256 (`FW_IMAGES`) | `emulator/ci/board_fixtures.py` (required on a local run) |
| `data_section.bin`, `data_section.hex`, `dispatch_table.json` | The C image's `.data` section and its protocol dispatch table | written by `python3 tools/decompress_data.py firmware/48200_APP_V1.43l.hex` |
| a flash dump of your board | e.g. from `tools/swd_backup.sh` or `tools/c_rombl/peek.py dump` | your own reference and restore. It holds your pack's serial number, calibration and config: keep it private |

## Getting the stock bootloader from your own board

The board has no read-out protection (check first: `tools/swd_backup.sh`
stops if it is set; unlocking it would mass-erase the bootloader).

1. Back up the whole flash over SWD with a probe-rs probe (ST-Link etc.) on
   the board's SWD pads, the pack disconnected from charger and loads:

       tools/swd_backup.sh my-backup

2. Cut the first 32 KB out of the dump and check it:

       head -c 32768 my-backup/flash.bin > firmware/seplos_bootloader.bin
       shasum -a 256 firmware/seplos_bootloader.bin   # 6c90b8fa...

   A different hash means a different bootloader build: the install tools
   and tests are written for this one only and refuse others. A bootloader
   that already has the 1 s boot window (`tools/seplos_bl/patch.py`, SHA-256
   `ece138ee...`) is not the stock file either.

Keep the full backup: it is the only way back to the original state.

## Testdata

The tests that need a real config page use `testdata/pack_config_page.bin`
(in the repository): the 228-byte primary config page (0x0803E000, 56 data
words and the checksum) of the development pack, a 16S 290 Ah pack with 180 A
charge and discharge limits. It holds thresholds, capacities and switch
bytes only: no serial number, name or calibration (those are in the
secondary page at 0x0803F000, which is not included).
