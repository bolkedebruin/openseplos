# Emulator bridge and multi-board tools

PC-side tools around the emulator (`../seplos_emu.py`): a UART of the
emulated board bridged to a TCP socket, the update tools that talk to it,
and the lock-step CAN / RS485 hub that runs several boards on one bus.
Run them from `emulator/` (the emulator's relative paths, its venv; see
`../README.md` for the engine and `LIBUNICORN_PATH`).

```
PC tool (fake_updater.py, tools/blupdate.py --tcp, a virtual COM port)
   └─ tcp 127.0.0.1:PORT ◄── emu_bridge.py ─ UART4 (or USART2) ─ firmware
```

## Run

```sh
cd emulator
export LIBUNICORN_PATH=$PWD/engine/build/lib
# the PC side listens first, e.g. fake_updater.py (see below) on port 9600
uv run --no-sync bridge/emu_bridge.py ../target/thumbv7m-none-eabi/release/openseplos \
  --bridge 127.0.0.1:9600                 # UART4 (PC port) for every image
#    Override the port with --uart uart4|usart2.
```

The far end can also be a virtual serial port (e.g. a QEMU `usb-serial`
chardev in a VM that runs the Seplos PC tools, BMS-Studio or UpdateBMS):
point `--bridge` at that socket. Baud rate doesn't matter on a socket.

## Notes

- The bridge replaces the emulator's built-in Modbus master, so the TUI's
  Modbus panel stays idle. Traffic is logged as `[bridge] PC->BMS` and
  `BMS->PC` hex lines.
- Ports (C V1.43l and Rust): the PC tool's Modbus is on **UART4 (RS485 #1)**
  at the pack address (0 in the emulator). USART2 (RS485 #2) only runs with
  config+0xDC bit1 "LCD display" and then only accepts address 0xE0 (byte
  parser 0x080136C8). The bridge defaults to `uart4`.
- The Seplos PC tool scans addresses 0x00..0x09 with FC04 `0x1700` x 0x33
  (product identity: manufacturer/model/serial ASCII from flash
  0x0803F000+0x28).

## Virtual Victron GX (`venus/`)

Venus OS (Cerbo GX image; not included, download it from Victron) running
in a podman machine, so the CAN frames of the emulated firmware can be
checked against the real `can-bus-bms` and `dbus-systemcalc-py` (DVCC)
without a real GX.

    venus/venus_gx.sh up venus-image-einstein.ext4.gz   # first run imports the rootfs
    venus/venus_gx.sh up                                # later runs
    cd emulator
    uv run --no-sync bridge/emu_bridge.py <firmware> -p sma --can 127.0.0.1:2900
    venus/venus_gx.sh dump                              # battery/512 as the GX sees it
    venus/venus_gx.sh log can-bus-bms
    venus/gx_capture.sh <firmware> out.txt 150 -p sma   # fresh GX + run + dump

How it fits together:
- Venus is 32-bit ARM and Apple silicon cannot run AArch32, so binaries run
  under Fedora's qemu-arm-static (binfmt, flag F). A linux/arm/v7 container
  segfaults there, so the rootfs runs in a chroot inside an arm64 Fedora
  container (`venus-gx`, privileged, port 2900 published to the host).
- CAN is a `vxcan` pair inside that container: `can0` for can-bus-bms,
  `vxcan0` for `can_tcp.py`, which speaks "ID#HEX" lines over TCP 2900.
  The Fedora CoreOS kernel has vxcan but no vcan.
- `can_tcp.py` speaks cansend lines both ways: 3 hex digits = standard id,
  8 = extended (sent with CAN_EFF_FLAG), `ID#R[dlc]` = remote frame.
- `emu_bridge.py --can` sends every CAN2 frame, re-sends the latest frame of
  each ID once per real second, and puts the GX's frames (0x305/0x307) into
  CAN2's receive path. It has no bus: frames count as sent at once. For a bus
  with acknowledge, arbitration and real-time pacing use the CAN hub below
  (`can_scenario.py --mode realtime --gx 127.0.0.1:2900`).
- `get-unique-id` is replaced by a fixed fake portal id (systemcalc needs one).
- After a podman machine restart, `up` re-registers binfmt and loads vxcan.

## Firmware update (UpdateBMS "Online Upgrade")

`bootloader_emu.py` plays the BMS side of a Seplos firmware update when no
bootloader code runs at 0x08000000 (no `--seplos-bootloader`). The bridge switches to it when the
PC writes 0x1519 = 0x55AA and the *application* firmware echoes it (C V1.43l
does: it erases the flash page 0x0803D000, the bootloader's marker, and
resets). On WFG the image is written to `--boot-out` and the emulator
restarts into it.

- `python3 bridge/fake_updater.py file.ehex --readback --verify` replays
  UpdateBMS's sequence and the bridge runs with `--bridge 127.0.0.1:9600`.
  UpdateBMS itself works too, through a virtual COM port on the bridge's
  socket.

Protocol: Modbus 0x1519 = 0x55AA, then frames
`"::::" CID1 CID2 CID3 LEN ADR DATA CHK "\r\r\r\r"`: RFL (packet size),
WFE (erase), WFD x N (ADR = (addr & 0xFFFFF) >> 4), WFG (run). `.ehex` is
plain Intel HEX. UpdateBMS waits only 200 ms for the 0x1519 echo (its
timing settings are hidden in V2.2). Its packing restarts at an odd-sized
record, so a packet can be sent twice (same data).

## Watchdog

The emulator has no independent watchdog (IWDG) and cannot reset. The
bridge hooks writes to the IWDG registers, works out the timeout from PR/RLR
and logs `IWDG TIMEOUT ... real hardware resets now` (emulated time) when
the firmware stops feeding it. The Rust firmware feeds it only while its
protection tasks keep checking in; build with `--features wd-stall-test` to
make the BMS task stop after 11 s and see the timeout.

## CAN hub: several boards on one bus (`can_hub.py`, `can_scenario.py`)

Layer 2 of the multi-pack test plan (TODO.md): emulated boards with the
real firmware, through a bootloader image when given, on one virtual CAN bus, in
lock-step on the guest clock. The board side is in the emulator
(`bxcan.py`: the bxCAN controllers with filters, FIFOs, interrupts, error
counters; `can_hub_client.py`: `seplos_emu --can-hub HOST:PORT --can-node
NAME`); the bus is here, with the GX.

    cd emulator/bridge
    python3 can_scenario.py --nodes 2 --virtual inverter --duration-ms 60000 --out runs/two
    python3 can_scenario.py --nodes 3 --kill A@20000 --restart A@25000 --reset B@28000 \
        --partition "30000 A B,C" --heal 40000 --out runs/three
    python3 can_scenario.py --nodes 1 --virtual gxsim \
        --every "5000:30000:1000 gxsim:305#0000000000000000" --peek "A@31000:0x20000000:16"
    venus/venus_gx.sh up && python3 can_scenario.py --nodes 1 --mode realtime --gx 127.0.0.1:2900
    python3 -m unittest test_can_hub          # the bus without emulators

- **Stepping:** quanta of 1 ms bus time (`--quantum-us`). Every board runs its
  firmware to the boundary and reports its transmit requests with their
  guest times; the hub puts them on the bus (bit-stuffed length at 500
  kbit/s, bitwise arbitration, a standard id beats an extended one with the
  same base) and returns what happened at the next boundary: a board sees
  outcomes up to one quantum late, never early. With an engine that has the
  wake deadline (the engine in `../engine`) a
  sleeping board stops at every boundary, so a frame's interrupt is pended
  at most one quantum after its end (the report's "interrupt latency", end
  of frame to the firmware's CAN handler). With the older engine a sleep
  fast-forwards to the next TIM4 event, up to ~33 ms past the boundary.
- **Acknowledge:** a frame completes only if another active node took it.
  Alone, a board retries for ever, error passive at TEC 128. Two boards
  sending the same frame are one frame and do not acknowledge each other.
- **Same id, different data, same slot:** bit error, error frame, TEC + 8 on
  both, retransmission; bus-off above 255 (recovery after 128 x 11 recessive
  bits). Every attempt is in the bus log.
- **Modes:** `fast` (as fast as the slowest board; same inputs, byte-identical
  bus log) and `realtime` (paced to wall time; needed for the GX, whose
  battery timeout is wall time).
- **Clocks:** each board gets a crystal error (±50 ppm) and a power-on phase,
  drawn from `--seed` and its name (`seplos_emu --can-seed`, can_hub_client
  `BoardClock`); `--seed 0` gives ideal clocks, every board in phase (the
  determinism tests). `--phase-max-ms 5` models a bank on one breaker.
  The runner also reports same-id near misses: requests of two boards for
  the same id within 1, 10, 100 bits (within one bit they start together,
  and collide if the data differ).
- **Boards:** own `--uid`, EEPROM and BLE state. A firmware reset re-executes
  the emulator; the hub maps its new guest time 0 to the bus time of the
  reset. `kill`, `restart` (power cycle), `reset` (NRST), `partition`,
  `heal`, `inject` act at quantum boundaries (`--script` lines
  `<bus ms> <command>`, or the control port).
- **Virtual nodes:** `inject` and `--virtual NAME` add scripted nodes that
  acknowledge like an inverter would; the GX is one more node.
- **Without the hub** the emulator is as before: a frame is sent the moment
  the firmware requests it, CAN logs are bit-identical.
- **Modbus on a board:** `uart NAME HEX` (script or control port) puts
  bytes into the board's PC port (UART4) at the next boundary; its answer
  is logged as `{"ev": "uart"}` (can_hub_client reports UART4's output
  while an exchange is open). `can_scenario.py --modbus-write "MS NAME REG
  VALUE"` / `--modbus-read "MS NAME REG COUNT"` build FC10 / FC04 requests
  for the pack address 0 and decode the answers into the report.
- **One receiver deaf to one sender:** `mute SRC A,B` / `unmute SRC`: A's
  and B's firmware no longer get SRC's frames; their controllers still
  acknowledge them, as a filter would.
- **Limits:** the outcomes of a quantum reach a board at its end, all at
  once. With 16 boards a quantum can deliver 4 frames, one more than a
  bxCAN FIFO holds: the controller counts an overrun the firmware would not
  see on a real bus (with `--quantum-us 250` a quantum holds at most one
  frame, at about 4x the run time).

### Bank mode (`src/bank`, the pack-to-pack protocol)

    python3 bank_scenarios.py --fw openseplos.elf --out runs/bank --jobs 2 [--only kill-4] [--seeds 1,2,3]
    python3 can_scenario.py --nodes 4 --bank --inverter 0:60000 --kill-master 20000 --out runs/k4
    python3 bank_report.py runs/k4/bus.jsonl --kill A@20000

- `can_scenario.py --bank` writes the OpenSeplos settings record with the
  bank bit into every board's EEPROM before it starts (EEPROM 88);
  `--bank-record NAME=SYSID:EPOCH[:ADDR][:F=V,..]` adds a saved bank
  record (address and system block) to one board, e.g. a pack from another
  bank.
- `--inverter START:STOP` is a virtual inverter ("inv": 0x305 and 0x307
  once a second), `--hear "MS NAME[,NAME]"` lets only those packs hear it
  (`mute`; "all" undoes it), `--kill-master MS` / `--reset-master MS` act
  on the node whose last heartbeat said master, `--restart-killed MS`
  powers it on again that much later, `--gx-dump MS` (with `--gx`) dumps
  the GX's battery and system services to OUT/gx_MS.txt.
- `bank_report.py` reads the bank from the bus log alone: addresses and
  claims, master intervals from the heartbeats, two-master and no-master
  windows per segment (and how long inverter frames came from both),
  takeover and the gap in the frames the GX counts after each kill, inverter
  frames from a non-master, each write's broadcast and when every pack's
  CONFIG page showed it, bus load.
- `bank_scenarios.py`: sizes 2-16, the inverter heard by each pack in
  turn, master kills, reboots and a split with heal, settings writes on a
  follower, packs joining with a stale or foreign block, one pack.

### An RS485 bank (`bank::link::rs485`)

    python3 bank_scenarios.py --fw openseplos.elf --rs485 19200 --out runs/rs485 --jobs 2
    python3 can_scenario.py --nodes 4 --bank --rs485 115200 --inverter 0:60000 \
        --inverter-on A --inverter-on B@30000 --at "40000 rs485_noise 2000" --out runs/r4

- The hub's RS485 bus (`rs485_bus.py`, `--rs485-baud`, `--rs485-echo`):
  boards started with `seplos_emu --uart-bus USART2|UART4` share a
  half-duplex line; the board stamps its UART's bytes (the engine sends
  instantly), the hub times them at the baud, garbles overlaps for every
  receiver (the senders' echo included), finds the idle lines and sends
  each board what its receiver got with the next quantum. Faults:
  `rs485_partition`, `rs485_heal`, `rs485_cut`, `rs485_reconnect`,
  `rs485_noise`, `rs485_stuck`. The bus log gets one line per burst.
- `can_scenario.py --rs485 BAUD [--rs485-port usart2|uart4] [--slots N]
  [--rs485-echo off] [--inverter-on NAME[@MS]]...` seeds the settings
  record's bank byte and slots, starts the boards on the bus, puts every
  pack's CAN2 on its own CAN segment and the inverter (and the GX) on one
  pack's, moved by later `--inverter-on`; `--at "MS COMMAND"` runs any hub
  command. Modbus stays on UART4 (address 0), or USART2 (0xE0) when the
  bank has UART4. The quantum defaults to at most a byte time: a board
  hears another's first byte up to a quantum late, and a turn's
  listen-before-talk has two bytes of margin.
- **The GX gap in RS485 scenarios**: every pack's CAN2 is its own segment
  and the inverter (or the GX) sits on one pack's (`--inverter-on`; in
  `rs485-kill-N` A's, moved to B at 40.0 s, A killed at 40.5 s). Only
  keepalives (0x351, 0x355, 0x356, 0x357, 0x359, 0x35A) that reached the
  inverter's segment count: the gap runs from the last one before the kill
  (here A's, before the cable moved) to the first from another pack after
  it, so it includes the 0.5 s between the move and the kill. Killing the
  inverter's own pack leaves nobody who can reach it ("None": the GX loses
  the battery), inherent to a bank with separate CAN2s.
- `bank_report.py` decodes the bursts (COBS, CRC) into the same metrics;
  inverter frames count only when they reached the inverter, the bus load
  is the RS485 line's, and it adds bursts, garbled ones (collisions, jams)
  and the frames lost.


### The PC port on a shared RS485 bus: PC tools, mixed bauds, the pack chain

    python3 can_scenario.py --nodes 3 --pc-bus --pc batlog@3000 --pc studio:addrs=0@14000 \
        --duration-ms 20000 --out runs/pc3
    python3 can_scenario.py --nodes 2 --fw mb/openseplos.elf --pc-bus --uart4-baud A=115200 \
        --pc "updater:app_baud=115200@12000" --duration-ms 200000 --out runs/upd
    python3 can_scenario.py --nodes 3 --fw chain/openseplos.elf --bank --chain \
        --chain-break "25000 B-C" --chain-plug "35000 B-C" --kill B@45000 --out runs/ch
    python3 -m unittest test_rs485_wire test_pc_nodes test_pack_chain

Packs chained on their internal RJ45 ports share one RS485 bus on UART4
(RS485 #1) with the PC on the top pack: batlog, BMS-Studio, UpdateBMS and
the Seplos bootloader all talk there, and not all at one baud.

- **The engine's UARTs have no timing.** TXE and TC always read 1; a DR
  write or a memory-to-peripheral DMA transfer lands in a TX FIFO at once;
  pushed bytes land at once (a 4096-byte FIFO, or straight into the RX
  DMA's memory: never an overrun); FE, NE and ORE never set; IDLE only
  when the host sets it. All timing is the hub's: the board stamps its
  bytes (can_hub_client `UartBus`), the hub puts them on the wire at the
  baud and hands each receiver what it decoded, up to a quantum late.
  What the firmware cannot see: its own TC comes early (a frame "sent"
  before its bytes are on the wire), and a slow ISR never overruns.
- **The wire model** (`--rs485-model wire`, `uart_line.py`; the default
  with `--pc-bus`): every node at its own baud (a board's from its BRR,
  reported as `ubaud`; a PC tool's from its link), the line bit by bit.
  The boards' transceivers switch direction by themselves, which in the
  common circuit means they drive only the 0 bits: the line is a wired
  AND. Every receiver decodes it with a UART at its own baud (start bit at
  half a bit, data at the centres, the stop bit at 9.5 bits; framing
  errors counted): a collision gives what the bits make of it, a node at
  another baud hears garbage (a 19200 bootloader on 115200 bytes: a few
  bytes with framing errors). Echo off: a transceiver's receiver is off
  while its own driver sends a 0, so a sender hears only the others' 0s
  inside its own 1s. The cluster model stays the default for bank runs.
- **PC tools** (`pc_nodes.py`, `--pc SPEC[@MS]`, `can_hub.py --pc`): each
  is the real tool's blocking code (send, read with a timeout, sleep) in a
  thread of its own, strictly alternating with the hub on bus time, so
  runs repeat. `batlog` (tools/batlog: FC04 0x1000/0x1100 and
  FC01 0x1200 every second, slow and OpenSeplos reads at start,
  reset_input_buffer, 0.05 s reads up to 0.5 s, 20 ms gaps, the FT232R's
  16 ms latency timer), `studio` (tools/app_parity's read burst; `scan=1`
  scans addresses 0-9 first, `period=S` repeats it), `updater`
  (`fake_updater.session`: 0x1519 at `app_baud`, the bootloader at 19200,
  WFE, WFD, WFG, then 0x1700 at `app_baud`; `addr=N` for a pack in bank
  mode, which answers only its bank address; `quiet=1` first broadcasts
  FC10 0x1518 = 0 to address 0, which keeps an OpenSeplos bank's frames off
  the bus during the update; `fake_updater.py --addr N --quiet-bank` on a
  serial port). The report has each tool's
  requests by outcome (ok, exception, timeout, short, bad), success rate
  and latency percentiles, its first failures, or the update's phases.
- `--pc-bus [BAUD]`: every board's UART4 on the bus (bank off: each
  answers at its pack address, 0 today), echo off. **The quantum** is at
  most a byte time of the fastest node on the bus (`rs485_bus.quantum_us`:
  500 us at 19200, 80 us at 115200), derived from the bus baud, the boards'
  UART4 settings and the PC tools' bauds unless `--quantum-us` is given; a
  longer one delivers a byte too late for a listen-before-talk with two
  bytes of margin (collisions the hardware would not have), and the hub
  logs `rs485_quantum` for each node that needs a shorter one. CAN-only
  runs keep 1 ms. `--uart4-baud [NAME=]BAUD` seeds the settings record's UART4
  baud (bank-modbus builds: byte 6 bits 6-7). `fake_updater.py --app-baud
  N` does the same session on a serial port (emu_bridge's TCP link has one
  baud for the whole run, `--host-baud`).
- **The pack chain** (`--chain`, `pack_chain.py`; boards with `seplos_emu
  --chain`, emulator `gpio_chain.py`): between neighbours, pin 3 grounds
  the lower pack's PD6 ("a pack above me"), pin 6 the upper pack's PD5 ("a
  pack below me"), pin 4 joins the upper PD4 and the lower PD3 (open
  drain: low if either end pulls low). A board's pin changes reach its
  neighbour one quantum later (pulse widths kept); the board's port D IDR
  reads its wires, and a level change raises EXTI3/4/9_5 when armed for
  port D. `--chain-order`, `--chain-break` / `--chain-plug "MS A-B"`,
  `--chain-noise "MS A-B DUR_MS [RATE [LO HI]]"` (random lows on the pin-4
  line, 1-3 ms at 20/s by default; a real change ends a glitch early); a
  killed board is unpowered: its flags stay (common ground), its pin 4 is
  clamped low (`--chain-unpowered float`, or `isolated`: its grounds go
  too). The bus log gets `chain` events (a board's own drive), the report
  counts them.
- `bank_scenarios.py`: `--pc SPEC` and `--chain` add PC tools or the chain
  to every scenario (with `--rs485 B --rs485-port uart4` the tools share
  the bank's bus; the summary shows their success and latencies),
  `rs485-pc` (batlog and a BMS-Studio scan on a UART4 bank), and
  `--chain-set` (`chain-2/3/8`, `chain-break`, `chain-unpowered`).

- **Defaults for bank runs** (2026-12-01): the wire model and echo off
  (`--rs485-model cluster`, `--rs485-echo on` remain). `--rs485-layout
  shared` (default) is bank-rs485's ea1a98a and later: the bank on UART4
  with Modbus at the UART4 baud (settings byte 5 = 0x03, byte 6 = slots |
  baud code << 6); `old` is 031bc60's. `--bootloader` takes another
  bootloader image, e.g. the boot-window build of
  `tools/seplos_bl/patch.py` (SHA ece138ee..., as on the real pack).
- **`pc_report.py`** (with `--bank` and PC tools; `bank_report`'s RS485
  collision count then includes PC/PC and PC/Modbus collisions, this one
  splits them): per tool the failures
  with the gap since its previous request, late answers, bank bursts
  colliding with PC frames, the line share of bank and PC traffic, an
  update's bank bursts and the updated pack back after WFG.
- **The updater on a shared bus** (`fake_updater.py`, the hub's updater
  node). The boot window stays in download mode on any valid RFL, whatever
  its address, so every RFL can catch a pack that restarts at that moment.
  RFL goes out only within 2 s of the 0x1519 echo (`--rfl-window`) and
  never after an answer; `--probe`, `--catch`, `--watch-boot` and the
  probe for a pack already in the bootloader need `--single-pack`. Replies
  are checked (checksum, end), stale input is dropped before each request,
  and a data packet is retried after a garbled, missing or `N` answer (3
  tries, 1.5 s apart: another pack's bootloader answers our frames with
  errors during its 1 s window). What the tool cannot do: a pack that
  restarts inside the 2 s window is caught, and its bootloader answers RFL
  with the same bytes at the same moment as the target's, which come
  through a wired AND clean; it takes WFE and follows the transfer. Only
  the bootloader can close that (the window only after power-on or a pin
  reset, or an address check): a decision for the user.

Measured (fast mode, 2026-12-01):
- Today's firmware (82b7d4f, bank off) at 19200: one board, batlog alone
  42/42 ok (p50 42 ms), the BMS-Studio burst alone 12/12; both masters at
  once disturb each other (two masters on one bus, as with the real pack:
  stop batlog first); three boards all at address 0: batlog 9/51 ok,
  BMS-Studio 3/12 (what comes through: equal frames in phase). A run
  repeats byte for byte.
- The UpdateBMS session at two bauds through the real Seplos bootloader
  (bank-modbus's fc5db3d, UART4 at 115200 from the settings record):
  0x1519 at 115200 at 12.000 s, echo 12.022 s, RFL answered at 19200 at
  13.048 s, WFE, 100 WFD frames (203 KB) by 121.7 s, WFG, and the new
  firmware answers 0x1700 at 115200 at 146.8 s. The same on a shared bus
  with a second board at 19200: it takes the 200 KB of bootloader frames
  as noise (about 980 bad chunks, no answer) and does not disturb it.
  With batlog polling the other pack at 19200 meanwhile, the pack enters
  the bootloader (echo, RFL, WFE) but the first WFD frame collides with a
  poll and gets no reply: the updater stops and the pack stays in the
  bootloader until an update completes. A second master on the bus during
  an update is fatal to it (stop batlog first; the bank's own frames keep
  out of the way, bank-modbus's bus watch).
- The wire model against the cluster model (bank-rs485 031bc60, 19200,
  wire + echo off against the earlier cluster + echo on runs; sizes 2/4/8,
  kill-4, split, noise): the same first master (A at 3742 vs 3741 ms),
  no collisions in either, line load equal within 0.05 %, the split's
  two-master window 403 vs 373 ms, takeovers 2240 vs 2193 ms and 2313 vs
  2567 ms. Wall time, the same scenario one after the other on an idle
  machine: size-4 30 s in both, kill-4 78 vs 73 s.
- Updates on a shared bus (bank-rs485 ea1a98a, 3 packs at 19200, 4 slots,
  addresses pinned 1-3, the boot-window bootloader; B updated after the
  bank-quiet broadcast): with C power-cycled during B's transfer, C boots
  its application, its bootloader's error answer in its window garbles one
  packet, which is retried, and the update completes (105 packets, 1
  retried; B back in the bank, A master). Without the retry the update
  stopped there and left B in its bootloader. With C power-cycled 0.5 s
  after the 0x1519 echo, inside the RFL window, C is caught and follows
  B's transfer (identical answers, undetectable): the bootloader case above.
- bank-chain's firmware (38cd9ce) on `--chain`, three boards: positions
  1/2/3 and count 3 within 5 s; the B-C cable pulled: C "LostAbove", A and
  B count 2; plugged again: C back at 3 within 5 s; B powered off (pin 4
  clamped): C "Silent", A's count unknown. Eight boards: positions 1-8 and
  count 8 within 10 s; four with B off and back: C and D silent, then back
  at 3 and 4 within 6 s of B's start. No wrong position.

### Bank updates: known hazards

Found in the hub (2026-12-01) with bank-rs485 ea1a98a (it reports build
002d0cd+), three packs on UART4 at 19200, 4 slots, addresses pinned 1-3
by bank records, the boot-window bootloader as on the real pack
`tools/seplos_bl/patch.py`, SHA ece138ee...), and an update of pack B
(`updater:addr=2,quiet=1`: the bank-quiet broadcast, 0x1519 to address 2,
RFL within 2 s of the echo, the bootloader at 19200). The boot window
stays in download mode on any valid RFL, whatever its address, and while
it lasts (1 s after every start) its frame handlers answer every
bootloader frame on the bus.

- **(a) A pack restarting during a transfer** (C power-cycled at 45 s, B
  at packet 28): C's bootloader, in its window, answers B's next WFD with
  WFN (error 4, a command it was not prepared for); its answer collides
  with B's, and the tool gets a garbled reply. Without a retry the update
  stops and B stays in its bootloader. `fake_updater` now retries a packet
  after a garbled, missing or `N` answer, 1.5 s later (past the window), up
  to three times: the update completes (105 packets, 1 retried, WFG at
  135.3 s, 0x1700 at 160.3 s), C boots its application, B rejoins the bank.
  C's application, started after the update began, does not know of it and
  sends bank bursts until it hears a bootloader frame (here inside the
  retry pause, so nothing collided).
- **(b) A pack restarting inside the RFL window** (C power-cycled 0.5 s
  after the 0x1519 echo): C's window catches the tool's RFL. Both
  bootloaders answer RFL, WFE and every WFD with the same bytes at the same
  moment; on the wired-AND line those come through clean, so no check in
  the tool can see a second bootloader. C's WFE erases its application and
  C follows B's transfer. With the same image that is harmless (C ends up
  updated too); with a different image, or if C joins after the first
  packets, C is left with a broken application: bricked until updated.
  The tool narrows this to the 2 s after the echo; only the bootloader can
  close it (the window only after power-on or a pin reset, or an address
  check). Input for the user's decision on the bootloader fix; `bootwin.S`
  is unchanged.
- **Two masters during an update are fatal** (batlog polling another pack
  at 19200 while pack A is updated): the first WFD collides with a poll and
  the target stays in its bootloader. Stop batlog first (the flash
  checklist says so); the bank's packs keep quiet by the update flag.

## Flash: timing, power cuts, the sweep (bootloader tests)

The emulator's flash (`seplos_emu.py` `FlashInterface`, emulator 6aa5da4+)
completes every erase and program at once by default, as before. Options
for bootloader and update tests (all off by default; pass them to a board
with `can_scenario --node-args 'A=...'`):

| Option | What |
|---|---|
| `--flash-file F` | The whole 256 KB flash in F: loaded at power-on when F exists, else written from the image as loaded; memory-mapped and updated at every erase and program, so the next power-on (a new process: a hub restart, `--power-back`) starts from what the flash holds, even after a kill |
| `--flash-timing typ\|max` | Page erase 20 / 40 ms, half-word program 52.5 / 70 µs (STM32F105 datasheet): `FLASH_SR.BSY` on the guest clock, EOP at the end. The CPU keeps running (on the chip a fetch from flash stalls; a BSY poll sees the same) |
| `--flash-zero-overwrite off` | 0x0000 over a non-erased half-word gets PGERR too (RM0008 allows it; a clone may not) |
| `--flash-log F` | One line per operation: n since power-on (system resets carry it on), guest ns since power-on, erase/program, address, value |
| `--flash-cut N[:power\|reset][:start\|mid\|end\|rand]`, `--flash-cut-seed S` | At operation N: the power ends (exit code 3; a partial erase leaves a random subset of the page's half-words erased, a partial program some of the bits it clears still at 1) or the chip resets (SFTRSTF). The firmware's last log lines are printed first. With a flash file the cut happens once (`F.cut`) |
| `--vbat F` | A battery on VBAT: the backup registers (BKP, 0x40006C00) kept in F over power cycles. Without it they are cleared at power-on; a system reset always keeps them; `RCC_BDCR.BDRST` clears them. A BKP write needs `PWR_CR.DBP` and `RCC_APB1ENR.BKPEN` (else ignored, logged once); a read without BKPEN gives 0; the DRs are 16 bits |
| `--trace-boot` | The first entry into each flash region per start, with the time since power-on and the PC: Seplos bootloader 0x08000000-0x08001C2B, stage 0 0x08001C2C-0x08001FFF, slot A 0x08002000-0x080047FF, slot B 0x08004800-0x08006FFF, the record pages, the app 0x08008000-0x0803CFFF (the boot alias of the low ones too) |
| `--cpuid clone\|f105\|HEX` | SCB CPUID (engine 1d79ef6a's ctl): clone 0x410FC241 (the real board, Cortex-M4 r0p1; the default), f105 0x412FC231 (a genuine STM32F105, Cortex-M3 r2p1). DBGMCU_IDCODE always reads 0x21040418 |
| `--reset-csr HEX` | The first start as after a reset with these RCC_CSR flags (0x14000000: a software reset) instead of a power-on |
| `--seplos-bootloader BIN` (`can_scenario --bootloader BIN`) | Any image for 0x08000000-0x08007FFF (pages 0-15) |

With any flash option every write to `SCB->VTOR` is printed with its time
(`VTOR <- 0x08008000 at 11.125 ms`): which image a bootloader started. With
any of these options the backup registers that are not 0 are printed at a
cut and at the end (`BKP at the end (T ms): DR40=0xB001`).
A power-on (a new process) starts with `RCC_CSR` PORRSTF | PINRSTF; a
system reset keeps the flags and adds its cause and PINRSTF.

The hub tells a cut from any other end of a board: the event is `cut`, and
`can_scenario --power-back MS` powers it on again MS later (same command
line, same flash file; the cut is not repeated).

`flash_sweep.py` runs a scenario once as the reference (flash file and
log), then once per selected operation with a cut there, the board powered
on again, until `--after-ms` past the cut. The runs are deterministic, so a
cut run is the reference up to its cut. The verdict comes from the log after
the cut (the boot regions, every run having `--trace-boot`; VTOR writes;
the backup registers at the end; OpenSeplos's build line; safe mode;
crashes; `--expect REGEX`), the hash of each `--region` in the flash as
left against the reference's, and the PC tools' results; the summary
groups the runs by outcome. `--flash-init F` starts the reference and every
cut run from a whole 256 KB flash file.

The update of the Rust bootloader's slot through OpenSeplos (bl-channel's
`tools/blupdate.py`) is a PC tool: `--pc-bus BAUD --pc
blupdate:images=F1+F2,addr=0,chunk=240,delay=S,baud=BAUD` with
`BLUPDATE_TOOLS` naming the `tools/` directory that holds it.

```sh
python3 flash_sweep.py --out /tmp/sweep --select edges --max 50 -j 4 \
    --flash-args "--flash-timing typ" --region cfg=0x0803E000-0x0803FFFF \
    --expect "Config from flash" -- --nodes 1 --duration-ms 12000
```

Selection (`--select`, several allowed): `all`, `erase`, `program`, `N`,
`A-B`, `addr:LO-HI`, `stride:K`, `edges` (every erase, and the first and
last program of each run of consecutive programs), `last:K`.

### The Rust bootloader on a shared bus (2026-12-02)

The shared-bus hazards above, with the OpenSeplos Rust bootloader
`bootloader/`, merged in main ed813d8) instead of the boot-window Seplos
bootloader. Its window opens only after a power-on or a reset-pin start, and
then answers only an RFL addressed to the pack. The pack's address is the
last entry of the pack log in the active slot's record page, which the
application appends (bl-channel 230cfb0+).

Setup (engine 1d79ef6a, emulator 1c0f305, 19200, bank on UART4, the shared
layout, addresses pinned by bank records):

```sh
# stage 0, slots, the region, the flash file
python3 tools/osbl/osbl.py build --out OSBL
python3 tools/mkimage.py app.elf app.ehex           # the app with its trailer
python3 tools/osbl/osbl.py region --out region.bin --dir OSBL --slots a --pack-addr 0
python3 tools/osbl/osbl.py flash --region region.bin --app app.ehex --out flash.bin --marker osbl
# each pack starts from its own copy of flash.bin
python3 can_scenario.py --nodes 3 --fw app.elf --duration-ms 200000 --inverter 0:200000 \
    --bank --rs485 19200 --rs485-layout shared \
    --bank-record A=0x5eed:1:1 --bank-record B=0x5eed:1:2 --bank-record C=0x5eed:1:3 \
    --pc "updater:addr=2,quiet=1,app_baud=19200@30000" --restart C@30627 \
    --node-args "A=--flash-file A.flash --trace-boot --flash-timing typ --flash-log A.oplog" ...
```

The image fake_updater sends is the app's .ehex next to the ELF (with the
trailer: the bootloader checks it at WFG). The `--flash-log` shows each app
appending its pack-log entry (`0x5A, addr, ~addr, CRC-8` at 0x08007044):
A 1, B 2, C 3 at 9.4 s, long before the power cycle. Results (app bl-channel
230cfb0, the update of B with the same image):

| Case | Result |
|---|---|
| C power-cycled 0.5 s after the 0x1519 echo (old hazard (b)) | B: RFL answered 31.153 s, WFE, 93 WFD, WFG 139.733 s, its app at 139.835 s guest, 0x1700 answered at 164.7 s. C: Seplos > stage 0 > slot A > app at 1274.8 ms after its power-on. No bootloader frame from C, its app area and marker page untouched |
| C power-cycled mid-transfer (60 s; old hazard (a)) | the same: no retry (93 WFD, no WFN), C back in its app 1274.8 ms after the power-on |
| a standalone pack (address 0), plain fake_updater at 20 s | 0x1519 echo 20.027 s, RFL answered 21.053 s, 93 WFD, WFG 129.633 s, 0x1700 at 154.7 s |

After the updates B and the standalone pack end with BKP DR40 = 0xB008 (the
hand-over: slot A, after a download) and DR42 = 0xBC01. A, and C after its
power cycle, end with DR40 = 0xB004 (slot A, the window was open). bl-channel
no longer resets the backup domain at a power-on (main's embassy RCC init did:
BDRST, which wiped the hand-over).
