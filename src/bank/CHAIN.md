# Chain position: the parallel-link pins PD3-PD6

Packs linked port to port can tell where they sit in the chain, and how
many packs it has, from four pins. OpenSeplos uses this as **hints** for
the bank protocol (`DESIGN.md`): a preferred address, a master hint, a
sanity check. The bank never needs it: packs linked by CAN only, or a chain
that does not settle, simply give no hints.

Code: `bank::chain` (pure, host-tested), `bank::chain_task` (hal: the
pins, TIM2's 1 ms interrupt). Bank mode only.

## Wiring

Seplos 3.0 (16S 200A/150A/100A) has two internal RS485 ports. The top
pack's RS485A ("middle") port goes to the PC; each pack's RS485B ("right")
port goes to the next pack's RS485A port with a straight cable.

| Pin | Pack side | Meaning |
|---|---|---|
| PD6, RS485A pin 3 | input, floating (the board pulls it up) | low: **a pack above** (its RS485B pin 3 is GND; Seplos: "master flag enable") |
| PD5, RS485B pin 6 | input, floating | low: **a pack below** (its RS485A pin 6 is GND; "slave flag enable") |
| PD3, RS485A pin 4 | open drain | the line to the pack above |
| PD4, RS485B pin 4 | open drain | the line to the pack below |

**Verified in C V1.43l** (the binary, not the connector):
- `0x08010A18` (every 1 ms) reads GPIOD_IDR (0x40011408) bits 5 and 6: low
  for 100 ms sets rt+0x6D bit 1 (PD5) or bit 0 (PD6), high clears it at
  once. Neither = standalone (rt+0x70 address 0, rt+0x71 role 0, rt+0x73
  count 1); PD5 only = master (address 1, role 1); both = middle slave (role
  2); PD6 only = end slave (role 3). So PD5 low = a pack below, PD6 low = a
  pack above, as the table says.
- The master pulses PD4, slaves listen on PD3: PD4 goes down the chain,
  PD3 up.
- `0x0801A1E8`: PD3/PD4 inputs with pull-up (`GPIO_Mode_IPU`), PD5/PD6
  floating inputs. `0x08010910`: a line is pulled as an open-drain output
  low (`GPIO_Mode_Out_OD`) and released as an input with pull-up.

**Not verified:** the RJ45 pin numbers and port names come from Seplos'
manual, not from the binary. Doubts, each handled without a wrong
position:
- The PC cable on the top's RS485A port could ground pin 3: the top would
  read "a pack above", wait for pulses and stay unknown (`Silent`). Or it
  could put a signal on pin 4: only a valid code counts as a pulse from
  above (`Conflict`), not any low.
- An unpowered pack's ground may or may not still pull the flags (common
  ground through the battery negative). Both cases are tested; they differ
  (`Silent` below an unpowered pack, or `LostAbove`), neither is wrong.

## C's scheme (reference only)

Not ported; the two schemes do not understand each other (a C master
above an OpenSeplos pack reads as `Silent`). Decoded from V1.43l:
- Every 500 ms the master pulls PD4 low for 5 ms, then listens on PD4
  (EXTI4); no answer by 99 ms: count 1.
- A slave's EXTI3 (PD3 falling) pulls PD4 low at once and starts TIM4 (100
  us ticks). PD3 rising: address = round(width / 5 ms) + 1 (valid 2-20,
  rt+0x6D bit 2), then it pulls PD3 low (the answer) and arms TIM4 for 5
  ms. TIM4: a middle slave releases PD4 (its pulse = the incoming one + 5
  ms) and listens on PD4; the end slave releases PD3 (a 5 ms answer). A
  middle slave holds PD3 until the answer from below ends, so the answer
  grows 5 ms per pack; the master's count = round(answer / 5 ms) + 1,
  taken once stable (5 cycles to grow, 2 to shrink; rt+0x73).
- Handlers: EXTI3 `0x0800B4D4`, EXTI4 `0x0800B6DC`, TIM4 `0x08014C28`; a
  slave idle for 1 s re-arms. Timing in interrupts, so mirroring an edge
  per hop costs microseconds.

## Our scheme

**The code.** A value v (1-16) is a low pulse `v × Q` wide, Q = 12 ms,
decoded within ±4 ms; anything else is bad.

**A cycle** (every 1 s, from the top):
1. The top sends 1 down.
2. A pack that receives v from above has position v + 1 and sends v + 1
   down. It starts its pulse 3 ms after the incoming one starts and times
   the width itself, from its own start (pipelined: 16 packs in about
   250 ms; no width error adds up along the chain).
3. The end pack (no pack below) answers 1 up, 6 ms after the pulse from
   above ended. A middle pack relays the answer + 1 up: the **tail**, the
   packs from it to the end.
4. So every pack learns the **count**: the top 1 + tail, a middle pack its
   position + tail, the end its position.

**Confirmation** (`Confirm`): a value is taken after 4 equal pulses in a
row on one grid, the top's 1 s cycle for pulses from above (±20 ms), the
answer's delay after our own pulse for the tail. On the grid another value
clears it at once; off the grid a pulse alone changes nothing (noise
between cycles), and only a second one agreeing on a new grid clears it
and starts over there (a new top; packs added or removed below). No valid
pulse for 2.5 s clears everything.

**Bad stays bad.** A relayed bad or stuck pulse is held for 240 ms (beyond
every code), so the packs below see a bad pulse, never a wrong value. A
sample more than 3 ms late (a flash erase stops the CPU, interrupts too)
taints the pulse being measured; a pulse released more than 3 ms late is
held to 240 ms; a top cycle that late is skipped.

| What | Value | Why |
|---|---|---|
| Sample | 1 ms, TIM2 interrupt | as C's 1 ms tick; a busy executor never delays it |
| Q, tolerance | 12 ms, ±4 ms | errors within the 3 ms stall limit (-3 to +6 ms) never reach the next code (+8 ms) |
| Glitch filter | 3 ms | shorter lows are ignored and never relayed |
| Poison, stuck | 240 ms, 320 ms | beyond 16 Q + 4 ms |
| Cycle | 1 s | a 16-pack round trip takes about 0.5 s |
| Grid tolerance | ±20 ms | 16 hops of ±1 ms jitter, clock error |
| Answer window | 600 ms after our pulse | the longest round trip below |
| Confirm | 4 pulses | a change is cleared by its 2nd pulse (3rd if one is lost, or by HOLD) before anyone can confirm it |
| Hold | 2.5 s | 2 lost cycles tolerated |
| Flag debounce | 100 ms both ways | C's (set only) |
| Top sends, claims | 0.5 s, 2 s after becoming top | longer than an old top takes to see a pack added above, and than the first pulses take to reach a pack with a broken flag |
| Ready after power-on | about 3.7 s | flags, top start, 4 cycles |

## Faults

| Fault | What happens |
|---|---|
| Floating or chattering flag | 100 ms debounce both ways |
| Glitches (< 3 ms) | ignored (test: one every 20 ms, always `Ready`) |
| Noise (3-40 ms lows) | off the grid ignored; rarely unknown (one every 2 s: under 1 % unknown, never wrong) |
| Stalls (flash erase) | taint and poison: costs a cycle, never a wrong value (heavy stalls tested) |
| Cable cut mid-chain while running | above the cut: positions kept, count follows; below: `LostAbove` (not the top), then `Silent` |
| Cable cut at boot | two chains, two tops: what the pins cannot tell. Each is right in itself; the bank sees two tops and counts below its online count |
| Middle pack unpowered | common ground: packs below `Silent`, packs above keep positions, no count; else as a cut |
| Top unpowered | all unknown; back with it. A quick reboot (< 2.5 s): the others follow its new grid without dropping |
| Pack added (end, middle, above the top) | new positions after 4 cycles (+ HOLD when the grid or the delay moved); old ones cleared first |
| Pack removed | as a cut, then the new chain |
| Broken pack-above flag (reads high) | it would look like a top: the first valid pulse from above makes it `Conflict` for 2.5 s, and a top claims 1 only after 2 s without one |
| 17th pack | no position (codes end at 16); no count anywhere |
| C master above | its 5 ms pulses are not a code: `Silent` |

**Never two packs on one position silently.** Within one chain, every
pack relays every pulse, so a change reaches all packs below in the same
cycle: the old holder of a position drops it at the first or second
pulse of the change (the third if one is lost, or by HOLD), and the new
one takes it at the fourth. Checked every millisecond in every host test.
What the pins cannot tell (a chain cut at boot) gives two chains, each
right in itself, and two tops: the bank's sanity check (below) catches it.

**Residual risk.** Four pulses on the grid in a row, each stretched by
noise to the same wrong code. Measured with a 3-40 ms low on every link
every 200 ms (far beyond a real line, `survey_heavy_noise`): a wrong
position in 2 of 200 one-minute runs, a wrong count in 20. None under
realistic noise or stalls.

## Interface

```rust
pub struct ChainInfo {
    pub above: bool,            // PD6, debounced
    pub below: bool,            // PD5, debounced
    pub position: Option<u8>,   // 1 = top
    pub count: Option<u8>,      // packs in the chain (every pack, once the tail came)
    pub top: bool,              // position == Some(1)
    pub status: Status,         // Off, Alone, Settling, Ready, Silent, LostAbove, Conflict
}
bank::chain::info() -> ChainInfo   // any task, any time (an AtomicU32)
```

`Status::Off` (all zero) while the driver does not run: bank mode off, or
the bank mode unreadable at boot (the probe case). `Alone`: no pack above
or below (packs linked by CAN only). The log has a line per change, at
most every 5 s: `Chain: Ready pos 2 count 3 flags 0b011` (flags bit 0
above, 1 below, 2 top).

**Bank mode off:** the driver does not run and TIM2 stays off. PD3/PD4 stay
inputs with pull-up as before, PD5/PD6 untouched: a single pack is
unchanged (same CAN frames, same Modbus answers), and nothing pulses into
a chain of C packs.

## Proposal: how the bank should use it

Built (2026-12-02, branch `chain-wire`), with two changes found in the
bank simulator: the position goes first only after a power-on (any other
start keeps the address it had, which an update's paused packs and the
PC tools expect), and TOP is the top's own flag (LEAD) in its SYSTEM page,
not each pack's judgement. After a review here (branch `chain-hold`):
the flags must fit the position (1: top, below, nothing above; n: above,
nothing below; between: both), and a consistent chain that failed counts
again only after 5 s unchanged (a pack's own info is up to HOLD stale
after a change, a SYSTEM page up to 2 s old); checks are logged only once
they held 5 s. DESIGN.md, "The chain position", is the reference; the
proposal as written:

1. **Preferred address = position.** At a claim, when `status == Ready`,
   prefer `position` over the persisted address and over `1 + NAME mod
   16`: addresses then follow the physical order (pack 1 is the top, as
   the user counts). If `above || below` and the chain is still
   `Settling`, wait for it up to 5 s after power-on before the first claim
   (Ready comes at about 3.7 s); otherwise claim as today. Duplicates (a
   chain cut at boot: two packs at position 1) are what the claim already
   settles by NAME.
2. **Master hint = top.** The top has the PC and, normally, the inverter
   cable. Candidate rank `(not INV, UNSYNCED, not TOP, NAME)`: INV still
   decides; TOP breaks ties when no pack hears the inverter yet (a cold
   start before INV is stable, 3 s). Use TOP only while the chain is
   consistent (3.), and never to depose a settled master (sticky rule).
3. **Sanity check.** The chain is consistent when, over the online packs:
   exactly one reports `top`; every one reports `Ready` with a position and
   a count; all counts equal the online count; the positions are distinct
   (1..n). Then the positions are true and can also number the packs for
   the GX (0x374-0x377 module, 0x37A-0x37F). Otherwise ignore every
   position and log why: a count above the online count means a pack in
   the chain is not on the bank link; two tops, a cut chain or an
   unpowered pack without common ground.
4. **Carrying it.** Each pack needs the others' chain info: three bytes,
   for instance the SYSTEM page's reserved bytes 5-7 (position, count,
   flags: above, below, top, status).

## Tests

Host (`cargo test-host bank::chain`): a wiring simulator in 0.1 ms steps,
each pack sampling every 1 ms on its own phase and clock, links as
wired-AND lines, flags per link, unpowered packs (flags and lines both
ways), noise, stalls. 26 tests; no duplicate position checked every
millisecond. `survey_heavy_noise` (ignored) measures the residual risk.

Emulator (2026-12-01, `emulator/bridge/can_scenario.py --bank --chain`:
the hub's wires between boards, `pack_chain.py`; boards with `seplos_emu
--chain`; `CHAIN` peeked every 250 ms; no duplicate position at any peek
in any run):

| Scenario | Result |
|---|---|
| 3 and 5 boards in order | top claims at 2.25 s; all `Ready` at 3.75 s, counts at 4.0 s |
| Cable B-C of 4 cut at 8 s, plugged at 16 s | B the end at once (2/2), C `LostAbove`, D `Silent` at 10.25 s, the top's count 2 at 12.75 s; after the plug all `Ready` 4/4 by 21 s |
| B of 4 off at 8-16 s, common ground (pin 4 clamped) | C, D `Silent` at 10.25 s, the top keeps 1 without a count; `Ready` again at 19.75 s |
| The same, grounds isolated | the top `Alone`, C `LostAbove`, D `Silent`; `Ready` again at 19.75 s |
| Pack powered on at the end (8 s) | 4/4 at 11.75 s, counts everywhere at 13 s |
| Pack powered on in the middle (8 s) | 3/4 and 4/4 at 11.75 s, counts at 12 s |
| Pack powered on above the top (8 s) | the old top drops 1 at 8.25 s, the old 2 drops at 8.75 s; the new top claims 1 at 10.25 s, 2 and 3 at 11.75 s |
| Fresh cable at the end (unplugged from 0 ms, plugged at 8 s) | the new pack `Alone` until the plug; 4/4 at 11.75 s, counts everywhere at 13 s |
| Fresh cable above the top (unplugged from 0 ms, plugged at 8 s) | the old top drops 1 at 8.25 s, the old 2 drops at 9.75 s; the new top claims 1 at 10.25 s, 2 at 11.75 s, 3 at 12.75 s |
| Bank mode on, one board | `Alone`; the driver and TIM2 run |
| Bank mode off, one board, SMA and Pylon, 60 s | the same CAN frames in the same order as main (220948 and 220862) |

The hub's `--chain-break` at 0 ms first left the flags and cut only pin 4;
fixed in bridge 3fce8ab. The two fresh-cable rows were run with that fix
(on the image with the clock-wrap latch, a079f71); a break at 0 ms now
gives `Alone` on both boards.

Image (release): text +2264 bytes with data unchanged, about 2.9 KB of
chain code (`Chain::step` 1 KB, the interrupt 0.7 KB).
