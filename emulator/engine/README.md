# The emulator's engine: Unicorn with a Cortex-M / STM32 patch series

`seplos_emu.py` runs on [Unicorn](https://github.com/unicorn-engine/unicorn)
with 45 patches on top of a pinned upstream commit. They are not in
upstream Unicorn; this directory holds them as a `git format-patch` series,
not a copy of Unicorn's source.

| | |
|---|---|
| Upstream | `https://github.com/unicorn-engine/unicorn`, commit `7c5db94191defc1e04a4f66f4eb1220903cba837` (master, 2026-02-17) |
| Series | `patches/0001-*.patch` .. `patches/0045-*.patch` |
| Build | `build.sh [OUT]`: clone the commit (shallow), `git am` the series, CMake Release, ARM only |
| Output | `OUT/lib` (default `emulator/engine/build/lib`): `libunicorn.so` / `libunicorn.dylib`, the value for `LIBUNICORN_PATH`; `OUT/src`: the patched source, whose `bindings/python` the emulator's venv installs |

```sh
emulator/engine/build.sh                       # prints .../emulator/engine/build/lib
cd emulator && LIBUNICORN_PATH=$PWD/engine/build/lib uv sync
```

Needs git, CMake 3.x, a C compiler, pkg-config, Python 3. Tested on macOS
(arm64, Apple clang, ~20 s) and Ubuntu 24.04 (arm64 container, GCC 13, ~25 s
on 4 cores; ubuntu-latest x86_64: `build-essential cmake pkg-config`). On
Linux without pkg-config QEMU's configure step fails and the build stops at
a missing `config-host.h`. A rerun with the same series only rebuilds; a changed series starts
from a fresh clone (`OUT/series.sha256`).

## What the series adds

- Cortex-M: PRIMASK, the NVIC, full exception entry and return, SysTick
  on an exact instruction clock, WFI/WFE with the event register and SEV,
  LDREX/STREX across interrupts, AIRCR.SYSRESETREQ (stops the run, flagged
  for the emulator's reset), a settable CPUID (default 0x410FC241, the
  Cortex-M4 r0p1 of the Seplos board's clone MCU); an interrupt pended
  inside a translation block taken at the next one.
- STM32F1 peripheral models in C, at JIT speed: DMA1/DMA2, USART/UART
  (RX ring, IDLE, TC, DMA requests), ADC1 with DMA, the TIM2-4 counters on
  the engine's instruction clock (with the clone MCU's UG quirk as an
  option), peripheral interrupts as levels.
- A guest clock (executed instructions, plus the WFI/WFE fast-forward) and
  a host wake deadline, so the emulator and the lock-step CAN/RS485 hub run
  in guest time.
- Fixes found on the way (an ARM IT-block condexec leak, DMA/UART edge
  cases), unit tests in `tests/unit/`, the Python binding's `ctl_*` calls.

## Licence

The patches modify Unicorn and are licensed like Unicorn: **GPL-2.0**
(see Unicorn's `COPYING`). The rest of this repository is MIT. The
engine is a separate program the emulator loads at run time; nothing of it
is linked into the firmware.

## Updating the series

`export_series.sh UNICORN_DIR [BRANCH]` rewrites `patches/` from a Unicorn
checkout whose branch (default `arm-cortex-m-nvic-port`) is based on the
pinned commit: one patch per commit, without `install/` (copies of upstream
headers), the author written as the project, session trailers dropped.
Three commit texts were reworded by hand when the series was first exported
(0009, 0023, 0026: local paths and the private repository's name); reword
them on the branch, or again after an export. Then `build.sh` into a fresh
directory and compare a run (emulator/README.md, "Engine parity").
