# The bank protocol: packs in parallel on one CAN bus or RS485 bus

This is the pack-to-pack protocol of OpenSeplos for 2–16 packs in parallel
(a "bank"). It is new: C's multi-pack mode (a fixed master polling slaves
over UART4, RS485 #1, at 19200: `0x08012F24`) is not ported. The research behind it is in
`TODO.md` ("Multi-pack (later)"; the full research report is not in
the repository).

Layer 1 of the test plan: the protocol as pure state machines in
`src/bank/` (no_std, no alloc, host-tested), driven by a simulated bus with
seeded faults (`examples/bank_sim.rs`, `cargo bank-sim`). The firmware
runs it in bank mode, off by default ("Integration" below); layer 2 runs
it on emulated boards (`emulator/bridge/bank_scenarios.py`).

**Assumptions.** All packs and the inverter share one CAN bus at 500 kbit/s
(topology A or A′ of the report). Every pack runs OpenSeplos. The CAN
controller does not receive its own frames (bxCAN), so every frame a pack
receives came from another node. Or (since 2026-12-01) the packs share
the RS485 bus of their link jacks (UART4, the bus the PC tools use too)
and only one pack's CAN2 reaches the inverter: "Links" and "The RS485
link" below; everything else in this file holds for both, with the RS485
link's times.

## Algorithms in brief

- **Identity and address claim (J1939-81 style).** Each pack has a 64-bit
  NAME from its MCU UID and serial. It listens, claims its persisted
  address (else the next free one), and a contested address stays with the
  lower NAME. No DIP switches, no master needed. "Identity and address
  claim", `bank::claim::AddressClaim`.
- **The sticky flying master.** When the master goes silent, the best
  survivor (hears the inverter, then synced, then the lowest NAME) takes
  over after a staggered wait; a healthy master is never deposed by a
  better pack that joins. Only the master sends the inverter frames.
  "Election" and "Split brain", `bank::election::Election`.
- **Aggregation as one pure function.** Every pack keeps the whole bank
  table from the heartbeats and status pages and computes the inverter
  values from it the same way (CVL the minimum, CCL/DCL n × the most
  limited pack), so a new master has them at once. "Aggregation",
  `bank::aggregate::aggregate`.
- **System-block replication through the master.** The bank-wide settings
  are one block with an epoch and a CRC-32. Any pack forwards a write to
  the master, which applies it, bumps the epoch and broadcasts; followers
  always take the master's block. Protection limits stay local and are
  never sent. "Configuration replication", `bank::sysconfig::Replica`.

## Summary of the numbers

| What | Value | Why |
|---|---|---|
| Bit rate | 500 kbit/s | the inverter's (Victron and Pylon, `can::task::BITRATE`) |
| Private ID range | 29-bit, base 0x400–0x7FF | above every inverter ID (GX reads up to 0x385), so inverter frames always win arbitration |
| Addresses | 1–16 | one per pack; C's limit of 16 packs; the table is indexed by address |
| Heartbeat | every 200 ms | liveness at 5 Hz; 5 lost in a row before a timeout |
| Status pages | one per heartbeat, limits every 400 ms, the rest every 2 s | the inverter cycle is 1 s; limits fresher than one cycle |
| Pack timeout (stale = offline) | 1000 ms | 5 heartbeats: tolerates 4 lost frames in a row |
| Limits too old | 2000 ms | an online pack's CCL/DCL count as 0 after 5 lost LIMITS pages |
| Master timeout | 1000 ms | the same; well inside the GX's 5 s |
| No 0x351 before a takeover | 1500 ms | the master sends 0x351 once a second (Victron 20 × 50 ms, Pylon 14 × 71 ms) |
| Witness window | 250 ms | a follower's heartbeat that still names a master is at most one period old |
| Takeover stagger | 150 ms per better candidate | more than a heartbeat's trip (< 20 ms) and the tick (10 ms), less than the timeout |
| Takeover burst | 3 heartbeats, 50 ms apart | a lost heartbeat does not leave a second candidate unaware |
| Settled master | after 3 s | between two masters a settled one beats a new one (after the inverter) |
| Unknown 0x351 | yield at a second one 0.3–1.5 s later | a foreign BMS repeats its 0x351 every second; a stray last frame of a master that just yielded does not; a heartbeat (200 ms) names a master of ours first |
| Listen before claiming | 600 ms | 3 heartbeats of every live pack |
| Claim refresh (CAN) | every 25 heartbeats (5 s), in place of a page | a pack counts in the bank's n only once its claim was heard; a pack started later hears the others' |
| Claim wait | 250 ms, the claim sent at 0 and 125 ms | J1939-81's contention window; two contenders must each lose two frames to miss each other |
| Loser's wait | 20 ms | the other contenders' claims arrive within a few frame times |
| Election listen after the claim | 400 ms | 2 heartbeats: the others see this pack before it ranks itself |
| Address stale (free for others) | 2000 ms | longer than a quick reboot (silence ≤ 1.4 s), so a rebooting pack finds its address free |
| Inverter heard | 0x305/0x307 with no gap > 2.5 s, for 3 s | the GX sends them about once a second; stable, not one frame |
| Pre-emption | master without the inverter for 5 s | a follower that hears it takes over; slow enough not to flap |
| Grace of a stale pack's limits | 10 s | its last CVL/CCL/DCL stay in the minimum: losing a pack never raises the bank's limits; past it, a pack lost with its charge path open stops the bank's charging until heard again |
| Block request retry | 500 ms | about two frame bursts of every pack |
| Block push | at most every 1 s | while a follower's CONFIG page shows another block |
| Write retry, give-up | 300 ms, 3 s (6 s once acked) | the tool's Modbus timeout is longer |
| Cold start: wait for status | ≤ 2500 ms | every pack's config pages come within 2 s |
| Failover gap at the GX | measured p50 1.5 s, p99.9 2.4 s, max 3.2 s | GX limit 5 s |
| Bus load at 16 packs | measured 4.9 % (peak 5.4 %), worst case 5.7 % | see "Bus load" |

## CAN identifiers

Every private frame is a 29-bit extended data frame:

```
bit 28      1           the private range: the 11-bit base is 0x400-0x7FF
bits 27..24 type        lower = more urgent (below)
bits 23..16 aux         per type: NAME bits 8..15; page or frame index + NAME bits 8..12; destination
bits 15..8  tag         NAME bits 0..7 of the sender
bits  7..0  source      the sender's address (0xFE: none yet, cannot claim)
```

- **Inverter frames always win.** In arbitration an extended frame's first
  11 ID bits are compared with a standard ID; ours are all ≥ 0x400 and every
  inverter frame is < 0x400 (Victron reads up to 0x385; Pylon uses 0x305 and
  0x35x). When the bases are equal a standard frame wins anyway (its RTR bit
  meets our recessive SRR).
- **One sender per ID.** The source address is in every ID and addresses
  are unique, so two packs never send the same ID with different data,
  which on CAN would be a bit error, not a delivery. During an address
  conflict (before the claim settles it) the frames still differ: claims
  and heartbeats carry 16 NAME bits in the ID, status pages and block frames
  13 (the tag and NAME bits 8..12 in the aux byte), so contenders for one
  address arbitrate instead of colliding (1 in 65536 pairs collide; the
  simulator models that) and receivers keep their pages apart (`table`).
- **Filters.** A pack accepts extended IDs with bit 28 set, and the standard
  IDs 0x305, 0x307 and 0x351.

| Type | Name | aux | Data | When |
|---|---|---|---|---|
| 0 | CLAIM | NAME bits 8..15 | the NAME, u64 LE | claiming (twice), defending, and on CAN every 25 heartbeats (the refresh); from 0xFE: cannot claim |
| 1 | HEARTBEAT | NAME bits 8..15 | flags, followed master, NAME bits 16..63 | every 200 ms; 3 at a takeover |
| 2 | WRITE | destination (master) | request id, field, value | a settings write, until acknowledged |
| 3 | ACK | destination (writer) | request id, result, epoch | the master's answer to a write |
| 4 | BLOCK_REQ | destination | the requester's epoch and CRC | a follower out of date; the cold-start fetch |
| 5 | STATUS | page 0–5 (bits 0–2), NAME bits 8..12 (bits 3–7) | see below | one page per heartbeat |
| 6 | BLOCK | frame 0–4 (bits 0–2), NAME bits 8..12 (bits 3–7) | the system block | after a change, on request, as a push |

Priorities follow urgency: address claims and heartbeats carry the
protocol's own state, writes and acks are rare and short, status is
periodic, the block is bulk.

### Heartbeat (type 1)

| Byte | Content |
|---|---|
| 0 | bits 0–1 role (0 none/candidate, 1 follower, 2 master, 3 settled master); bit 2 INV (hears the inverter, stable); bit 3 ELIGIBLE; bit 4 charge FET on; bit 5 discharge FET on; bit 6 UNSYNCED (block ≠ the master's, or never synced since boot); bit 7 CONFIG_FLAG (a block was replaced: foreign, older or conflicting) |
| 1 | the master this pack follows (its own address when master, 0xFF none) |
| 2–7 | NAME bits 16..63 (the rank's NAME part) |

Carrying the rank in every heartbeat makes every election decision local
to one frame: no table of NAMEs is needed to resolve two masters.

### Status pages (type 5, aux = page | NAME bits 8..12 << 3)

| Page | Content (LE) |
|---|---|
| 0 LIMITS | CVL u16 10 mV, CCL u16 0.1 A, DCL u16 0.1 A, alarms u16 (bit 14: the charge path is the current limiter, bit 15: a full charge asked for) |
| 1 MEAS | pack voltage u16 10 mV, current i16 0.1 A (+ = charge), SOC u16 0.1 %, SOH u16 0.1 % |
| 2 CELLS | lowest cell u16 mV, highest cell u16 mV, their indexes u8 u8, capacity u16 0.1 Ah |
| 3 TEMPS | lowest temperature i16 0.1 °C, highest i16, their indexes u8 u8, protections u16 |
| 4 CONFIG | block epoch u32, block CRC32 u32 |
| 5 SYSTEM | block system id u32, layout version u8, the pack's chain: position u8, count u8 (0: none), bits 0 above, 1 below, 2 top, 3 LEAD, 4–7 status ("The chain position") |

The pages go in a 10-heartbeat rotation, LIMITS every other one:
`L C L S L M L E L T` (C = CONFIG, S = SYSTEM, M = MEAS, E = CELLS,
T = TEMPS). The limits are 400 ms old at most, the rest 2 s, and the
config pages come first after a claim so a cold start learns every
pack's block within 800 ms. On CAN every 25th heartbeat (5 s) carries
the pack's CLAIM instead of its page when that page is not LIMITS (the
rotation then sends that page with the next heartbeat): the claim
refresh ("Aggregation"). A pack without valid measurements (at boot)
sends only CONFIG and SYSTEM. A change of the pack's chain bits sends
SYSTEM with the next three heartbeats instead of the rotation's page (the
rotation does not advance).

Alarm and protection bits are the bank's own (`bank::status::alarm`); the
firmware maps its flags to them, and the master maps the OR back to 0x35A.

## Identity and address claim (J1939-81 style)

**NAME.** A 64-bit hash of the MCU's 96-bit unique ID (0x1FFFF7E8) and the
calibration-page serial (`bank::name::name_from`). The serial is mixed in
because the UID's uniqueness on the clone MCU is unverified (TODO.md, layer
0). 0 and all ones are reserved. The lower NAME ranks better everywhere.
Two packs with the same NAME cannot be told apart (as in J1939); a pack that
hears its own NAME from another address reports it (`Event::DuplicateName`).

**Preferred address.** The one the caller persisted; a fresh pack prefers
`1 + NAME mod 16`, which spreads fresh packs. In a chain the position
comes first or second ("The chain position").

**States.** `Listen → Claiming → Claimed`, and `CannotClaim`.
1. **Listen** 600 ms. Every private frame marks its source address as
   occupied for 2 s; claims heard mark theirs too.
2. Claim the preferred address if it is free, else the next free one
   (cyclic). Send CLAIM, again after 125 ms, and wait 250 ms. Meanwhile the
   pack sends nothing else.
3. **Contention.** A CLAIM for the same address with a lower NAME wins. The
   loser waits 20 ms for the other contenders' claims, then takes the k-th
   free address after it, k = the number of contenders with a lower NAME
   (losers of one round spread instead of colliding again). A CLAIM with a
   higher NAME is answered by the pack's own CLAIM. The same holds after the
   claim settled: a claimed address is defended, and lost to a lower NAME.
4. **Conflict detection.** A private frame from the pack's own address
   (which it did not send) means another holder: the pack re-sends its claim
   (at most every 100 ms) and the NAMEs decide. This is how two holders meet
   after a bus split heals.
5. **CannotClaim** when no address is free (a 17th pack): a CLAIM from 0xFE,
   silence otherwise, and a retry every 5 s.

On an address change the pack aborts its queued frames of the old address
(`Outputs::abort_tx`) and reports the new one for persisting. The master
role does not depend on the address: a master that re-claims keeps sending
the inverter frames, and its heartbeats pause for 250 ms, less than the
1000 ms timeout. After a bus-off shorter than 2 s a pack re-claims its
address at once; after a longer one it listens first.

## Election: a sticky flying master

**Candidate rank** (lower is better): `(not INV, UNSYNCED, not TOP, NAME
bits 16..63)`.
- INV: the pack has heard 0x305 or 0x307 with no gap over 2.5 s for at
  least 3 s. Not 0x35E: on a shared bus that is the master's own frame
  (the single-pack code counts the same two IDs since 2026-12-06).
- UNSYNCED: a pack whose block differs from the master's (a joining pack
  not yet synced) ranks after every synced pack, so it becomes master only
  when no synced pack is left.
- **Eligible** to take over: claimed for 400 ms, CAN error-active, own
  measurements valid. The heartbeat's ELIGIBLE bit leaves out the 400 ms,
  so the others count a pack that will be eligible in a moment and the
  first pack past its listen does not race a better one at a cold start.
- TOP: the pack leads a consistent chain ("The chain position"). Off
  without a chain, for every pack alike.

**Master rank**, between two masters: `(not INV, not settled, NAME bits
16..63)`. A master is settled 3 s after it took over (role code 3). A
settled master therefore beats a new one unless only the new one hears the
inverter; two settled masters (a healed split) or two new ones (a race)
are decided by the NAME.

**Roles.** `Listen` (after boot, a bus-off or a yield, or while no master is
alive and this pack may not take over), `Follower`, `Candidate`, `Master`:

- **Follower** while a master heartbeat arrived within 1000 ms.
- **Takeover.** An eligible pack becomes Candidate when all hold:
  1. no master heartbeat for 1000 ms (since boot if none was ever heard);
  2. no 0x351 for 1500 ms (a master, ours or a foreign BMS, is still
     talking to the inverter);
  3. no heartbeat within the last 250 ms from a pack that still follows a
     master (the witness rule: a pack with a bad receiver must not depose a
     master the others still hear).

  It then waits `p × 150 ms`, p = the online packs with the ELIGIBLE bit and
  a better candidate rank, recounted every tick, and becomes Master unless
  a master heartbeat or a 0x351 arrives first. Normally p = 0 for the best
  survivor.
- **A new master** sends a heartbeat at once and two more 50 ms apart, and
  its inverter cycle starts at the next tick with 0x351 and 0x35A (the GX's
  keepalives, and DVCC's limits at once).
- **Sticky.** Nothing makes a healthy master give way to a better pack that
  joins: the newcomer listens, hears the master, follows. If it takes over
  by mistake anyway (its receiver lost the master's frames), it is new and
  the master is settled: it yields. The one exception is the inverter
  (pre-emption): a follower with INV takes over (with the stagger among
  such followers) when the master's heartbeats have shown no INV for 5 s;
  the old master then meets a master with INV and yields.
- **Two masters** (a race, a healed split, a mistake). A master that
  receives a heartbeat from another master compares master ranks: the worse
  one yields at once (Follower); the better one sends an extra heartbeat so
  the other learns sooner. Both decide from the two heartbeats they
  exchanged, so one yields.
- **A 0x351** (it never receives its own). From a master it knows (a
  heartbeat within 1000 ms) the master rank decides. From no master it
  knows it yields when a second such 0x351 follows 0.3–1.5 s later with no
  heartbeat naming a master in between: that is a foreign BMS (it repeats
  every second). A single one is not enough: it may be the last frame of a
  master that just yielded to this one, or a master of ours whose heartbeat
  is still on its way (two halves of a split meeting). Rule 2 then keeps
  every pack from taking over while a foreign BMS talks.
- A master **yields** also on a bus-off, or when it can no longer claim
  an address. **Not when error-passive** (red team, 2026-12-06): a noisy
  node that drives every pack error-passive made the master yield, and no
  pack was eligible to take over (eligibility needs error-active), so the
  GX lost the battery. A node whose own frames keep failing goes bus-off
  within a few frames (TEC + 8 each, retried at once); error-passive and
  not bus-off, its frames get through, so a master keeps its role then
  (`bank_sim --attack noise`: 2586 yields while error-passive in 1000
  seeds, none since). Eligibility still needs error-active: a master lost
  while the whole bus is error-passive is not replaced until the noise
  ends (two faults at once).

## The chain position (`bank::chain`)

The packs' RS485 cables carry a pulse chain (`CHAIN.md`): each pack learns
its position from the top (1), the chain's count, and whether it is the
top, from PD3-PD6, in bank mode only (`bank::chain_task`, TIM2). The bank
uses it three ways, on either link (`Inputs::chain`; `ChainInfo::OFF`
without the driver, which changes nothing below).

**Carried.** Each pack's chain goes out in its SYSTEM page (bytes 5-7):
position, count, the flags and the status (Off, Alone, Settling, Ready,
Silent, LostAbove, Conflict), and LEAD (below). A change goes out with
the next three heartbeats.

**The check** (`Node::chain_check`, `ChainCheck`), over the online packs,
ours included, each tick: `None` when every one is Off or Alone (no
chain); `Consistent { top, count }` when every one is Ready with a
position and a count, every count equals the online packs, the positions
are distinct in 1..n, the flags fit them (1: the top, a pack below and
none above; n: one above and none below; between: both), and exactly one
is the top. Otherwise the reason: `Unknown` (a SYSTEM page not yet
heard), `NotReady { addr }` (a pack still settling, cut off, after an
unpowered pack, or not in the chain; one pack linked by CAN only,
`Alone`, disables the positions for the whole bank), `Count { count,
online }` (above: a chain pack not on the bank link; below: a cut or an
unpowered pack), `Positions`, `Tops { n }` (a chain cut at boot: two
tops). **Off fast, on slow** (`Node::chain_consistent`): the positions
count while the check is `Consistent`, at once the first time since the
start (a cold start's master hint), and after one in use failed only
once the check held 5 s unchanged (`CHAIN_HOLD_MS`: a pack's own chain
stays up to the chain's HOLD, 2.5 s, stale after a change, and a SYSTEM
page is up to 2 s old). A check goes to the log once it held 5 s
(settling is no fault; `bank_task`, one line: info for None, Consistent
and Unknown, warn for the rest).

**Preferred address.** At a claim, a Ready position goes first after a
power-on (RCC_CSR PORRSTF, `Node::after_power_on`): a bank switched on
takes the cabling's order, pack 1 at the top, over the persisted
addresses. Any other start (an update's bootloader, a crash, the
watchdog, a Modbus reset), a listen an update paused, and a re-listen
after a bus-off put the address the pack had first and the position
second: a pack rejoining a running bank keeps its address, which the PC
tools address it by and the packs an update paused wait for (they resume
when they hear its address; the simulator found two masters and dropped
packs when an updated pack came back at its position instead). The
first free of the two, else the next free one after the first. A pack
without a persisted address puts the position first always. A pack in a
chain (`above || below`) still Settling waits for its position before
such a claim, up to 5 s after its start (`claim::CHAIN_WAIT_MS`; Ready
comes at about 3.7 s); never Ready, it claims as without a chain. Two
packs at position 1 (a chain cut at boot) are what the claim settles by
NAME.

**Master hint.** A pack whose consistent chain in use has itself the top
sets LEAD; TOP (candidate rank) is the one online pack with LEAD.
Every pack ranks by that one flag, carried like INV: computed by each
from its own table, the tables' differences while packs came and went
put several candidates first (the simulator found four masters at once).
INV still decides first; TOP breaks the tie when no pack hears the
inverter (a cold start before INV is stable, a GX off). The master rank
has no TOP: the top never deposes a master, and a master need not be the
top.

**The first election waits for the top** (`Node::takeover_hold`). At a
cold start of a whole bank the election would come before the top's LEAD:
eligibility is two periods after the claims, LEAD about three (the top
needs every pack's SYSTEM page, then one heartbeat of its own; emulator, 8
packs at 115200 without an inverter, main 35d996c: the claims at 5.7 s, a
master at 6.1 s, the chain consistent at about 6.4 s, its log line 5 s
later). So a chained pack (a pack above or below) that has heard no
master yet and does not hear the inverter holds its first takeover while
the LEAD may still come:
- its own check `Consistent` with no LEAD heard, or `Unknown` (a SYSTEM
  page not heard yet) with every pack of its chain online: at most 22
  heartbeat periods after its claim (`CHAIN_LEAD_WAIT_PERIODS`, 4.4 s at
  200 ms; LEAD normally comes within three, the rest covers lost pages
  until the rotation's next SYSTEM page);
- `Unknown`, or counting more chain packs than are online (their first
  heartbeats a turn or two late): at most 6 periods
  (`CHAIN_JOIN_WAIT_PERIODS`), so a bank whose packs start seconds apart
  is not held past the no-master bound (the simulator found 5 s without
  a master when this wait was the long one).

LEAD heard (or its own: the top) ends the hold, and so does a master
heard. A change of a pack's chain goes out in three SYSTEM pages in a row
(`CHAIN_PAGE_REPEATS`): an RS485 page waits one period for its turn, and
a missed turn loses it. Never without a chain, never a pack with INV (it
ranks first anyway), never a pre-emption, and only the first takeover: no
hand-over to the top later (decided 2026-12-02). Simulator, 16 packs on a
whole chain started at once without an inverter: the top the first master
in all 3000 cold starts at each baud (with a 1 s wait and one SYSTEM page:
966 of 1000 at 115200); 8 packs: 2999 of 3000 (the top's receiver lost
all five SYSTEM pages of one pack in the 4.4 s; the simulator's receivers
lose up to 30 %).

**Assumes** the Seplos bootloader leaves RCC_CSR's PORRSTF (the boot
record's count assumes it too); without it the position comes second
after every start, and only fresh packs follow the cabling.

**Limits.** The check sees the online packs only: the two parts of a cut
chain whose online packs happen to fit (a part's other packs not yet in
the bank) look consistent; TOP then goes to a real top of one part. A
chain cut at a bank's start gives two packs position 1, which the claim
settles by NAME (on RS485 two holders for up to 0.3 s at 115200, 1.3 s at
19200 in the simulator's cold starts). On CAN a chained bank's cold start
takes about 2.7 s longer (the wait for Ready: a full bank of 16 at p50
4.0 s instead of 1.3 s). Results: TODO.md, "The chain in the bank".

## Split brain

Two different things go by this name. The protocol treats them apart.

### Two masters on one bus segment: prevented, then bounded

Causes: a takeover race (two candidates decide within one heartbeat trip),
a pack whose receiver lost the master's frames, two halves of a split that
meet again (a heal).

- **Rare.** The staggered takeover (`STAGGER`, 150 ms per better candidate)
  lets the best candidate's heartbeat reach the others before their turn;
  the takeover burst (3 heartbeats, 50 ms apart) covers a lost one; the
  witness rule and the 0x351 silence (`Election::tick`) keep a pack with a
  bad receiver from taking over while others still hear the master.
- **Visible to everyone.** On CAN every node receives every frame but its
  own: a master hears the other's heartbeat within 200 ms and its 0x351
  within a second.
- **Resolved at once.** Both masters compare master ranks `(not INV, not
  settled, NAME)` from the heartbeats they exchanged
  (`Election::on_heartbeat`, `MasterRank`); the worse yields on the spot,
  the better sends an extra heartbeat. A settled master (3 s, `SETTLED`)
  beats a new one, so a pack that took over by mistake gives the role back;
  only a new master that hears the inverter beats a settled one that does
  not (pre-emption).
- **No double yield.** A 0x351 from no master it knows makes a master
  yield only when a second one follows 0.3–1.5 s later without a heartbeat
  naming a master (`FOREIGN_CONFIRM`, `on_limits_frame`). When two halves
  of a split meet, the 0x351 often arrives before the heartbeat; yielding
  at once made both yield and left the bank without a master for 2 s (the
  simulator found it).
- **Bound.** The simulator fails a run when two masters share a segment
  for more than 1 s. Measured over 100,000 seeds (2–16 packs, faults as in
  "The simulator"): 77,854 windows with two masters, p50 70 ms, p99 200 ms,
  p99.9 390 ms, the longest 1.01 s (at the simulator's 10 ms step); none
  needed the receiver-outage excuse.
- **Cost while it lasts.** Both masters send the inverter frames, with the
  same IDs. In one arbitration with different data that is a bit error,
  not a delivery: error frames, both TECs climb by 8, and a master that
  keeps losing can go error-passive and, in the end, bus-off. The CAN hub
  of the emulator showed this with two current single-pack boards on one
  bus (error frames, TEC climbing). With identical data (the same table)
  the frames merge into one. The bound keeps this to a few frames; a
  master that goes bus-off yields (`YieldReason::Lost`; error-passive
  alone no longer, see "Election").

### A physical bus split (partition): one master per segment, by design

A broken cable or connector splits the bus into segments that cannot hear
each other. **Each segment elects its own master. There is no quorum.**

- **A quorum would turn the bank off.** With two packs, a majority rule
  leaves no master on either side; the GX loses the battery after 5 s and
  then ignores CAN for up to 20 s (`can::VICTRON_GX.md`).
- **There is nothing shared to fight over.** Unlike EMUS, the master here
  drives no shared contactor or charger relay. It only reports to the
  inverter.
- **Protection never depends on the bus.** Every pack keeps its own
  protection and its own FETs.
- **Only one segment reaches the GX.** The GX is wired to one segment, so
  only that segment's master talks to it; the other master talks to
  nobody. The GX's segment reports `n_segment × min`, while all packs still
  share the DC current: the error is in the safe direction (it reports
  less than the bank can carry).
- **The cost.** SOC, capacity and the cell extremes cover that segment
  only, until the heal.

**At the heal** the two masters meet as above: the lower-ranked one yields
(the side that kept hearing the inverter wins; between two settled masters
that both hear it, the NAME). Its side then adopts the winner's block
(`Replica::adopt`). Writes made on the losing side are lost, not merged
field by field. A writer still waiting reports `Superseded` (or
`Timeout`); a write already reported `Done` shows through the flag: every
pack whose block was replaced raises `ConfigReplaced` (Newer or Conflict)
and the heartbeat's CONFIG_FLAG.

**This can never weaken protection:** the pack block (cell and pack
limits, calibration) is never replicated (`sysconfig::PackBlock`), so no
heal, no block and no master can change a pack's protection.

**A whole-bank power cut** leaves no master at all. The first master after
it chooses the bank's newest block among the packs' CONFIG/SYSTEM pages
(the system id most packs hold, in it the highest epoch;
`Replica::choose`). A write is reported `Done` only when the writer holds
the new block, so at least two packs have it, and the cut never rolls it
back.

### What is not guaranteed

- **This is not consensus.** There is no Raft or Paxos: dual masters are
  bounded and resolved, not impossible, and a write during a split can be
  lost at the heal (reported, never silent).
- **A foreign BMS** (another vendor's master, or C firmware) on the bus:
  our master yields at its second 0x351, and no pack takes over while it
  keeps sending 0x351 (no 0x351 for 1.5 s is a takeover condition). The
  bank then stays a set of followers.
- **Duplicate NAMEs** (two packs with the same UID and serial) cannot be
  told apart, as in J1939: they drop each other's heartbeats, their pages
  mix in every table, third packs' entries for them flap between the two
  addresses. A pack that hears its own NAME (a claim or a heartbeat from
  another address) raises `Event::DuplicateName` (logged once per
  detection, 0xA025 bit 1); a third pack sees one rank come back to the
  address it had just left (`BankTable::take_duplicate`: a pack moves
  only after losing its address to a lower NAME). Either way, until it
  has not seen it for the grace (10 s), the pack's bank CCL is 0
  (`BankValues::duplicate`, 0xA025 bit 1, logged) and its LIMITS page
  says CCL 0, so the bank stops charging whoever is master (red team, 2026-12-06; `bank_sim --attack dup`: a
  master let the bank charge in 999 of 1000 seeds before, none since).
  Discharge goes on. Nothing else is promised (addresses, election and
  the block may misbehave while it lasts).
- **A pack in single-pack mode on the bus** (bank mode off, or C
  firmware) sends 0x351 every second: to the bank it is a foreign BMS
  (above; red team 2026-12-06: left as designed), so the master yields and no pack takes over while it talks;
  the bank stays a set of followers and the inverter hears only that
  pack. By design: two BMSes answering one inverter is worse. Every pack
  of a bank needs bank mode on (`osettings.py --bank on`).

### Alternatives considered

**An EMUS-style quorum** (the bank runs while more than half of the known
packs are present, a tie going to the original master) would stop two
segments from both reporting to an inverter. Here only one segment can
reach the GX anyway, and the price is the bank going dark during a split
(a two-pack bank always, larger banks for any split without a majority).
It could become an option for banks of three or more. Not built.

## Aggregation (`bank::aggregate`)

Every pack keeps the whole table (16 entries, about 1 KB) and computes the
bank values every tick, so a new master has them at once. One pure
function, from the table, maps it to the inverter values:

| Value | Rule |
|---|---|
| online | packs with a heartbeat within 1000 ms (this pack always) |
| offline | packs seen since boot and stale now |
| n (the CCL's and DCL's) | online packs whose claim of their address was heard (`Entry::claimed`), at most this pack's chain count while its chain is Ready with one; every online pack's limits count in the minimums |
| blocking charge | online packs whose charge path is blocked (charge FET and limiter off) |
| blocking discharge | online packs with the discharge FET off |
| CVL | minimum over the online packs' last LIMITS page, over stale packs within their 10 s grace, and over packs lost with the charge path open |
| lost | claimed packs past their grace whose last heartbeat had the charge path open: the CCL is 0 while there is one (0xA025 bit 5) |
| CCL | `n_full × min(CCL of the full packs) + Σ over the limited packs min(I_lim, its CCL, its measured charge current)`, the measured current only while a full pack charges too. Full: the charge FET on; limited: its current limiter on, the charge FET off (LIMITS page bit `CHARGE_LIMITED`); the minimum over the full packs and over stale full packs within grace. Any pack at 0 with its path open stops the bank. An online pack with its path open and no LIMITS page within 2 s counts as a full pack at 0. Capped by the block's bank cap |
| DCL | `n × min(DCL)` over the packs with the discharge FET on (the limiter is on the charge path only, `outputs::mosfet_drive`) |
| SOC, SOH | weighted by capacity, rounded; plain mean without capacities; online packs with MEAS and CELLS |
| current | sum (i32, 0.1 A) |
| voltage | mean |
| capacity | sum (0.1 Ah) |
| lowest/highest cell, temperature | over online packs, with the pack address and index |
| alarms, protections | OR over online packs |

**Only claimed packs multiply** (red team, 2026-12-06). A pack counts in
n once its CLAIM of the address was heard (`table::Entry::claimed`): at
its join, or in the refresh every 25 heartbeats on CAN (a pack that
started after the others' claims hears them within 5 s; until then it
counts fewer packs, the safe side). On RS485 a heartbeat is its sender's
claim (`Timing::hb_is_claim`; a separate claim waits 0-2 rounds for its
turn and would hold the heartbeat back), and frames from beyond the
link's addresses (the slots) are ignored. A pack that never claims (a
fake, a device gone wrong) still takes part in every minimum (CVL, the
CCL and DCL per pack; at 0 with its FET on it stops the bank) but never
multiplies it: before, three fake heartbeats with LIMITS pages of 300 A
made a bank of two report five packs' CCL (`bank_sim --attack fake`:
7.7 M violating checks in 1000 seeds, none since). **A forger that
claims as well** is a pack to the protocol: the bound then is this pack's
own chain count (`Caps::max_packs`, while its chain is Ready with a
count: the wires, which no frame can raise; `--attack fake-claim
--chain`: n never above it in 3.7 M checks) and the block's bank CCL cap
(field 9). Without a chain nothing bounds such a forger; the cost of the
chain bound, a chain cut (two tops, each counting its part) or a pack
off the chain counts fewer packs than the bank has, is on the safe side.

**Two senders on one address.** Until the claim settles a conflict, two
packs can send from one address. Their frames differ in the 13-bit identity
(tag and NAME bits 8..12), so a page is never filed under the wrong pack,
except when that identity is equal too (1 in 8192 pairs): then a heartbeat
with another rank from a live sender marks the entry conflicted, and no
page counts for 1 s after the last switch (its FETs still do, as 0 A).

**A pack on its current limiter.** With cfg+0xDA bit6 (or bit7 after a
charge over-current) a pack charges through its current limiter, the charge
FET off: it takes at most what the limiter circuit passes, a current the
firmware does not know and `gate_limits` does not lower its CCL for. It
does not block (only a pack with both off does), and it does not add its
CCL: it adds `I_lim`, the block's limiter current per pack (field 12, A, 0
by default: nothing until someone sets the real hardware value), at most
its own CCL and, while full packs charge too, at most the charge current it
measures (its MEAS page, up to 2 s old). The full packs then carry at most
their minimum each as long as every limited pack takes what it is counted
for; the measured cap keeps that true when a limited pack takes less than
`I_lim` (its cells nearly full, its limiter weaker than the field says),
except for the 2 s the MEAS page can lag a drop. **`I_lim` must be at most
the measured limiter current**: above it, and for that lag, the full packs
can carry more than their own CCL. If every pack whose path is open is
limited and `I_lim` is 0, the CCL is 0: logged once, and 0xA025 bit 3 on
every pack. Before 2026-11-30 a limited pack counted as blocking (CCL 0 for
the bank, safe but wrong), and for one commit (0560357) as a full pack with
its own CCL (unsafe: with three packs at 80 A the bank sent 240 A and the
two full ones took about 115 A each).

**Never a sum of unequal limits.** Parallel packs do not share current
evenly (the report: a 20 % resistance mismatch costs about 40 % of cycle
life), so the bank may carry n × the most limited pack, never Σ CCLᵢ.
**One pack at 0 stops the bank** (policy): a pack that asks for 0 A with its
FET on gets 0 for the bank. The alternative, (n−1) × min, would push
current back through the full pack once its FET reopens; it would need its
own `.md` note as `VICTRON_CVL.md` has for one pack.
**Losing a pack never raises the limits**: its last limits stay in the
minimum for 10 s; only n drops at once. **A pack lost with its charge
path open stops the bank's charging** (red team, 2026-12-06): past the
10 s it left the calculation for good, while it may still be on the DC
bus (its link cut, its CAN transceiver dead) taking its share in a state
nobody knows: colder, fuller, at a lower CVL. Now, past the grace, a
claimed pack whose last heartbeat had its charge path open makes the CCL
0 (`BankValues::lost`, logged, 0xA025 bit 5), its last CVL and (with the
discharge FET on) DCL stay in the minimums, until it is heard again, an
update or a reset goes to it (`on_pack_left`), another pack claims its
address, or the bank restarts. Discharge goes on (its last DCL bounds
it): stopping it would black out the site for a lost link. A pack
switched off opens its FETs in its off state seconds before its power
goes (`power::shutdown`), so its last heartbeats say so and it drops out
after the grace as before; a pack never heard claiming (a fake) too. The
cost: a pack that dies with its FETs on (a crash into safe mode, its BMS
supply lost), and a bus split, stop the charging of the bank (each
segment) until that pack or the link is back. The lost pack itself is
still protected by its own FETs. Not built: a follower protecting itself
when it hears no master (its own DVCC CCL through its charge FET or
limiter): that is `outputs::mosfet_drive`'s, outside the bank code. A pack that comes back after a
silence (a reboot) starts without its old pages, so values from before
are never counted as current. A single pack's bank values are its own
values exactly (unit test).

## Configuration replication (`bank::sysconfig`)

**Two blocks.**
- The **system block** is the bank's: replicated, writable from any pack.
  Fields (u16 each; field 0 is the layout version, 2):

  | # | Field | Range | Today |
  |---|---|---|---|
  | 1 | inverter protocol (C table index) | 0–20 | config page; must be one per bank, since any pack may become master |
  | 2 | full-charge request days | 0–365 | Modbus 0xA000 (`storage::settings`) |
  | 3 | absorption cell voltage, mV | 3400–3650 | `DvccConfig::max_cell_voltage_mv` |
  | 4 | float cell voltage, mV | 3300–3450, < field 3 | `float_cell_voltage_mv` |
  | 5 | longest absorption, min | 10–360 (DVCC's long absorption, 6 h; 1440 before 2026-12-06) | `max_absorption_secs` |
  | 6 | float after balanced, s | 0–3600 | `float_transition_secs` |
  | 7 | tail current, 0.1 A per pack | 0–500 | `tail_current_da` |
  | 8 | top-cell target, mV | 0 or 3400–3650 | `top_cell_target_mv` |
  | 9 | bank CCL cap, 0.1 A (0 none) | 0–60000 | new: the inverter's or the cabling's limit |
  | 10 | bank DCL cap, 0.1 A (0 none) | 0–60000 | new |
  | 11 | flags (bit 0 SOC taper) | bit 0 | `soc_taper` |
  | 12 | limiter current per pack, A (0 not known) | 0–100 | new (layout 2): a limited pack's share, at most the measured limiter current |

  The block is `{system id u32, epoch u32, 13 fields}` and a CRC-32 (IEEE)
  over all of it. `(epoch, CRC)` names a block version; the system id names
  its lineage (a hash of the NAME of the pack that created it), so a block
  from another bank always counts as foreign.
- The **pack block** (cell and pack protection, temperature limits,
  calibration, capacity, serial; `bank::sysconfig::PackBlock`) is never
  sent. The node holds it read-only; no frame can change it. Each pack
  protects itself with its own FETs whatever the network does.

**Writes from any pack.** A write (Modbus or BLE) enters the node with
`Inputs::write`. A follower sends WRITE to the master every 300 ms until an
ACK; the master validates the field and the whole block, applies it, bumps
the epoch (not for an unchanged value), persists, broadcasts and acks. The
writer reports `Done` when its own block has the acked epoch and the value
(so a write it reports is held by two packs at least), `Superseded` when
its block has the epoch but another value (a later write, or the other
side's block after a split healed), `Rejected`, or `Timeout` after 3 s
without an ack (6 s with one). A second write while one is pending gives
`Busy` (its own event: both can come in one tick). The master drops a duplicate (same writer,
id, field and value) and re-acks it; it forgets a writer that goes offline
(a rebooted writer starts anew). Writes are applied in the order they
reach the master; CAN arbitration orders writes queued at the same instant
(lower writer address first). Every pack ends with the master's block, so
concurrent writes resolve to the master's serial order on every pack.
The master takes a WRITE only from a pack of the bank: online, its claim
of the address heard (`Entry::claimed`) and the frame's tag its identity
(red team, 2026-12-06: any source address 1-16 was taken, a pack nobody
had heard of included; `bank_sim --attack write` changed the master's
block 117 k times in 1000 seeds, none since). A writer the master has not
heard claim yet (the master started after its claim, before its refresh)
waits up to 5 s for that, so a write right then can time out.

**Transfer.** BLOCK frames 0–4: frame 0 epoch and CRC, frame 1 system id
and fields 0–1, frames 2–4 fields 2–13 (room for 14; 13 used). A broadcast sends frame 0 twice
(6 frames): the others add up across broadcasts, but frame 0 is needed to
check them. A follower assembles in RAM and
applies only a complete block whose CRC matches, from its current master;
a mixed or partial set is dropped, and frames of one block add up across
broadcasts. Frame 0 alone tells a follower the master's `(epoch, CRC)`. A
follower whose block differs from the master's CONFIG page (or frame 0), or
that has none of its master's yet, sends BLOCK_REQ every 500 ms; the master
ignores a request from a pack that holds its block, and broadcasts at most
every 250 ms, so one broadcast serves every follower. The master also
pushes its block (at most every second) while a follower's CONFIG page,
newer than its last broadcast, shows another block: a follower that missed
the broadcast and the master's pages still gets it.

**Forged blocks** (red team, 2026-12-06). The CRC is no signature: a
device that sends BLOCK frames with the master's address and identity
sets any block within the bounds on the followers (absorption up to 6 h,
tail current 0, request days 1, another protocol for the packs that are
not master). What holds: the master never takes a BLOCK frame (it ignores
them, and a frame from its own address makes it defend its claim), so it
pushes its own block again within a second to every follower whose
CONFIG page shows another; a block that does not hold 3 s is never saved
(`Saves`, "Integration"); the pack block (protection) is never in it; a
master keeps its inverter protocol; the DVCC fields stay within each
pack's own limits (`limits::apply_dvcc_block`). Not added: rejecting an
older epoch from the same master. A forged block with a higher epoch
would then stick against the master's own pushes, where today a forged
block of any epoch lasts until the next push; the always-adopt rule is
what heals it. Writes need a pack of the bank (see "Writes from any
pack"); a forger that claims an address and heartbeats is one, and can
write within the bounds like any pack (the saves stay rate-limited).

**Following the master, always.** A follower adopts the master's block
whatever its own epoch: a joining pack never changes a running bank. When
the block it replaces is foreign (other system id), newer (same system,
higher epoch: written during a split, or elsewhere) or conflicting (same
epoch, other CRC) it raises `Event::ConfigReplaced` and the heartbeat's
CONFIG_FLAG; a block never written (epoch 0) raises nothing. Pushing that
pack's block to the bank would be an explicit command (not built).

**Cold start.** A master that has not been synced with any master since its
boot (a cold start: the whole bank was off) chooses the bank's block before
it broadcasts: among the online packs' CONFIG/SYSTEM pages (waiting up to
2.5 s for all of them), the system id held by most packs (a tie: its own,
else the lowest), and in it the highest epoch (then the most holders, then
the lowest CRC). If that is not its own block it fetches it with BLOCK_REQ
from the lowest holder (600 ms, 3 tries; then it keeps its own) and adopts
it unchanged. It does not answer BLOCK_REQ or writes while it chooses. A
failover master keeps its block: it was synced.

**Power loss part-way.**
- A follower that loses power while receiving keeps its old block (the new
  one existed only in RAM) and syncs again after its restart.
- A master persists the new block before it broadcasts. If it dies before
  any other pack has the block, the write was never acked (the writer acks
  only with the block in hand); the new master has the old block, the
  restarted master joins with a newer one and adopts the bank's (flagged).
- If the whole bank loses power part-way, some packs hold epoch E+1 and some
  E; the cold-start rule picks E+1, so an acked write is never rolled back
  by a power cut once its block is saved: 3 s after it settles, the next
  10 s window for a burst of writes (`Saves`, "Integration").
- Persisting itself must be atomic (two slots and the CRC, as
  `config::store`); a torn record fails its CRC and the older slot stays.

## The node (`bank::node::Node`)

`Node::new(now, name, persisted, pack_block, seed)`, then `on_frame(now,
&frame)` for every received frame and `tick(now, &inputs) -> Outputs` every
10–50 ms. Time is a wrapping `u32` in ms: every timer works across the wrap
(the simulator starts clocks near it), and every tick drops or latches the
times past their use, so after months of uptime no old time looks recent
again when the clock wraps (49.7 days; unit tests). Outputs: the frames to send (in
order), the role, the address, the bank values, `abort_tx`, and events: the
address and the block to persist, a write's result, the config and
duplicate-name flags, master changes.

The firmware's CAN task owns the inverter frames: it sends them while
`role == Master`, starts its cycle with 0x35A and 0x351, and aborts its
queued inverter frames as soon as the role ends, checking `Node::role`
after every `on_frame` (a master yields inside `on_frame`; a 0x351 queued
after that is what the other master must not take for a foreign BMS). It aborts queued private frames
on `abort_tx`, and drops private frames that wait longer than their period
(a stale heartbeat is worse than none).

## Links

The node is transport-free: frames in (`on_frame`), frames out
(`Outputs::frames`), a time base (`Timing`) and a state (`LinkState`). A
link carries the private frames between packs and gives those two; the
inverter's frames (0x305/0x307 heard, 0x351 heard, the master's frames
sent) are always the pack's own CAN2.

**A build carries one link** (2026-12-06, for flash): RS485 by default,
CAN with the Cargo feature `bank-can` (`comms::can::bank_rs485::Link`,
`comms::can::bank_can::Link`, one interface; the bank task takes the
build's). The pure modules and the simulator keep both.

| | CAN (`comms::can::bank_can`, feature `bank-can`) | RS485 (`link::rs485`, `comms::can::bank_rs485`, the default) |
|---|---|---|
| Medium | CAN2, shared with the inverter | UART4's RS485 pair (both link jacks), shared with the PC tools; CAN2 only to the inverter |
| Order of frames | arbitration: lowest ID first | the sender's turn; in a turn by type, then first queued first |
| A frame of ours received | never (bxCAN) | most likely never (the transceiver does not hear itself); an exact copy, if it comes, is the echo and dropped |
| Delivery | ACK, retried until it expires | no ACK; a collision seen (bytes heard while sending, a UART error, an echo that differs) is sent again; otherwise the heartbeats and pages repeat every period |
| `LinkState` | ESR: error-active, error-passive (a master keeps its role), bus-off | the `Mac`'s counter (+8 a collision, -1 a good echo): passive at 128, bus-off at 256; `Blocked` (RS485 only) when frames find no turn for two periods (a jam, the PC tools' hold) |
| `Timing` | `Timing::CAN` (the constants) | `Params::timing`, scaled to the heartbeat period |
| Two holders of one address | their frames differ in the tag, arbitrate, both heard | they send in the same turn and collide: `Timing::hb_is_claim` (a heartbeat from our address is its sender's claim) and `Node::on_link_collision` (a claim that collided is not settled) |
| 0x351 of another master | heard by every pack (the takeover's "no 0x351" rule, a foreign BMS) | heard only by the pack wired to the inverter; for the others the rule is always met |
| The inverter | heard by every pack; any master reaches it | heard by one pack; only that pack, as master, reaches it ("The inverter link"); no failover to another pack |

What the node relied on from CAN, and what stands in for it:
- **Arbitration** (a heartbeat before a block, writes in address order):
  the turn order; frames of one sender go out by type.
- **ACK and error confinement:** the error counter, from what a collision
  leaves (`LinkState::Passive`, `BusOff` as CAN's); a jammed bus (noise, a
  pack stuck sending) or a bus the PC tools hold gives no errors, so the
  `Mac` reports `Blocked` (not eligible: nobody takes over a master it
  cannot hear; a master keeps its role, its inverter frames go on, from a
  table that ages out).
- **Hearing 0x351 on the same bus:** only on the inverter's pack. A follower
  never hears the master's 0x351; the master's heartbeat is the only sign
  of it, as the takeover's first rule already requires.
- **Different IDs for two senders of one address:** on RS485 the turn is the
  address; see the table.

## The RS485 link (`bank::link::rs485`)

**Where.** UART4 (RS485 #1). Both internal link jacks of a Seplos 3.0
(RS485A, the middle one, and RS485B, the right one) carry its pair (pins
1/8 B, 2/7 A): packs chain right jack to the next pack's middle jack, the
PC sits on the top pack's middle jack, and every pack and the PC are on one
bus. So the bank shares the wire with batlog, BMS-Studio, UpdateBMS and the
Seplos bootloader ("Sharing UART4 with the PC"), at the UART4 baud (19200,
the default, or 115200: `storage::settings`, Modbus 0xA008). RS485 #2
(USART2, the LCD's bus) is not used: bank byte link 2 is reserved (a split
from the PC tools for boards with separate transceivers; not built, for
flash).

**Frame.** The mark 0xFA, COBS(ID u32 LE ‖ 8 data bytes ‖ CRC-16 LE) and a
0x00: 17 bytes on the wire (8N1: 170 bits). The mark is a Modbus address no
slave takes (248-255 are reserved), so no Modbus slave on the wire (a pack
with bank mode off, a C pack, anything else) ever answers or acts on a bank
frame, even one whose bytes happen to pass a Modbus CRC; it is no pattern a
slower baud or a break leaves (0xF8, 0xFC, 0xFE, 0xFF). The CRC is
Modbus's (0xA001, start 0xFFFF) over the 12 bytes, the firmware's table
already. Only private frames (the 29-bit IDs of "CAN identifiers"); a
burst is up to six frames of one sender back to back, each starting with
the mark after the previous one's 0x00, so a receiver resynchronises at
every 0x00. The Modbus task tells a burst from a Modbus frame by its first
byte and shape (`rs485::burst_len`: 17-byte blocks, the mark, no zero, a
0x00) and hands it to the bank task (`comms::modbus::bus::share`). A host
test checks that no frame of any type and no burst of any length begins
with a byte in 0..=247.

**Media access: turns keyed to the last burst.** Position p is address
p + 1; the last position (`slots`) is for packs without an address (a pack
that cannot claim). After a burst from position q ends (the receivers'
idle line), position p may start `gap + d × mini` later, d = `(p − q − 1)
mod (slots + 1)`, and only within `mini − 2 bytes` of that (the next
position hears its first byte before its own window opens). Every burst
resynchronises every pack: there is no clock, phase or master to keep, and
an unused turn costs one `mini`. A pack that could not decode the last
burst (or heard nothing yet) waits for a round of silence: then every pack
starts again at position 0, so all agree. Before it sends, a pack listens
(the receive DMA has taken no byte, the UART holds none) and asks the PC
tools' side ("Sharing UART4 with the PC"): a turn that came late (the
executor busy), or that the PC holds, is passed.
- **Collisions** (packs that disagree on the turn, two claiming one
  address, two segments meeting). The transceivers switch direction by
  themselves (C drives no DE pin: UART4 init 0x0800FF38, send 0x08013A60)
  and most likely do not hear themselves; the link is built for that. A
  collision shows as bytes heard while we send, or a UART error then, or
  nothing at all (the other sender's frames go missing, the claim rules
  and the heartbeat-as-claim settle it). An exact copy of our burst handed
  over, however late, is our echo: dropped, never counted as an error; an
  echo that differs is a collision. A collision sends the frames again
  after 0-3 of the pack's turns (random) and raises the error counter by
  8 (a good echo lowers it by 1).
- **Every burst starts at a random point** of its window's first part
  (`mini` less 4 bytes): of two packs on one address the later one hears
  the other start, keeps out, and decodes its heartbeat, which is a claim
  of the address (`Timing::hb_is_claim`): the NAMEs decide at once.
- **Claims** go in the turn of the address they claim (two packs claiming
  one address meet there), without back-off, after 0-2 rounds at random:
  two packs whose NAMEs prefer one address (a bank's first start) mostly
  claim in different rounds, and the later hears the earlier's claim. A
  burst lasts longer than the window's random part, so two claims in one
  turn always overlap, and deaf transceivers would not notice. A claim
  that collided is not settled by its wait. Simulator, 16 packs started
  within 1 ms, 3000 runs: an address held twice in 1 run in 13, for p50
  0.3 s, at most 2.7 s at 19200 (0.5 s at 115200); it was ~4 s, in every
  such run, before. UART4's Modbus answers the bank address only once it
  has been held for 5 periods (`bank_link::Status::modbus_address`), so
  two packs never answer the PC together.
- **The queue** (24 frames): a newer heartbeat or page replaces the one
  waiting; a frame already waiting is not queued twice; each kind expires
  as in the CAN task.
- **The listen after a start.** A pack sends nothing, no claim, no
  heartbeat, for 5 s after it starts (`rs485::LISTEN_MS`; its address
  listen is at least as long): longer than the bootloader's pause between
  two data packets (about 1 s) and fwupdate's retry pause (a 3 s
  timeout and 1.5 s; rs485-hub saw a claim after a 2.5 s listen land in
  it), so a pack that starts during another's update hears it before its
  first burst could garble it.
- **Jams.** Noise or a pack stuck sending: frames that find no turn for
  2 P make the link `Blocked`. A jam longer than the master timeout (1 s
  at 115200, 2.15 s at 19200 with 16 slots) makes the followers drop
  the master; `Blocked` keeps them from taking over, and they follow again
  on its first heartbeat after the jam. The master keeps its role and its
  inverter frames, from a table that ages out (the limits after 10 P).

**Numbers** (`Params::new(baud, slots)`; slots = the bank's most packs,
2-16, a setting): byte 10 bits; `gap` = 2 bytes + 1 ms; `mini` = 4 ms + 2
bytes (the executor's latency: measured in the emulator, a 1 ms timer
wakes within 0.5 ms 78 % of the time, within 2 ms 99.98 %, with a 12-25 ms
stall about twice a minute). The heartbeat period P is the longest of:
200 ms; a round of every slot with a two-frame turn started 1 ms late, plus
25 %; and the period that keeps the bank's share of the line at most 35 %
with every slot sending a heartbeat and a page (`rs485::LOAD_PERCENT`), so
the PC tools keep most of it.

| | 19200 baud | 115200 baud |
|---|---|---|
| byte / frame | 521 µs / 8.3 ms (120 frames/s at most) | 87 µs / 1.4 ms |
| gap / mini | 2.0 ms / 5.0 ms | 1.2 ms / 4.2 ms |
| P, 16 slots | 810 ms (the load bound) | 200 ms (CAN's) |
| P, 8 slots / 4 | 410 ms / 210 ms | 200 ms |
| master's heartbeat / master timeout, 16 slots | 430 ms / 2.15 s | 200 ms / 1 s |
| bank's line share, 16 packs, no faults (sim) | 33 % (busiest second 48 %) | 23 % (29 %) |
| takeover after a master loss (sim, 16 slots) | p50 2.8 s, max 4.2 s | p50 1.1 s, max 1.6 s |
| the GX's gap after a master loss, every pack on the GX (sim, `--gx-all`) | p50 3.1 s, p99 4.3 s | p50 1.5 s, p99 3.1 s |
| 16 packs started within 1 ms to a full bank (sim; the 5 s listen in it) | p50 9.8 s, max 15.6 s | p50 6.5 s, max 8.0 s |

CAN's 16 packs need 160 frames/s (a heartbeat and a page every 200 ms
each): 25.6 kbit/s of frames, more than 19200 baud carries. So P scales;
the times CAN ties to a heartbeat period scale with it (the pack and
master timeouts 5 P, the listen 3 P, the limits' age 10 P, the grace
50 P ...), the times it ties to a frame's trip are at least a period here
(a frame waits up to a round for its turn: the stagger 1.5 P, the claim
wait 3 P, the loser's wait P, a broadcast at most every 2.5 P), the
inverter's stay (it is on the pack's own CAN2) except INV and pre-emption,
both 2 s ("The inverter link"). `Params::timing` has every value.

**The takeover goes by the round, not the load bound.** Where the load
bound makes the period longer than a round needs (19200 with many slots:
810 ms against 430 ms), the master and a candidate send a heartbeat in
between their periodic ones (`Params::master_hb_ms`, `Timing::master_hb`),
and the master timeout, the witness and the stagger are 5, 1.25 and 1.5
of that: a takeover within the GX's 5 s where more than one pack reaches
the inverter (rs485-hub measured 5.19-5.24 s with 4.05 s before). The
bank's share grows by one heartbeat per period.

**Which baud and how many slots:**
- **Banks should run at 115200** (`osettings.py --uart4-baud 115200`): a
  master timeout of 1 s whatever the slots, a takeover in about 1 s,
  batlog's failures near 0 (BMS-Studio works at 115200; the bootloader
  stays at 19200, "Updating one pack").
- **At 19200, set the slots to the development pack count**
  (`osettings.py --bank-slots N`): the period and the master timeout
  follow the slots, not the packs present. 16 slots: period 810 ms,
  master timeout 2.15 s, a takeover p50 2.8 s / p99 3.9 s, the GX's gap
  p99 4.3 s with every pack on it (only just under its 5 s), batlog 10 %
  failed with 16 packs; 8 slots: 410 ms, 1.1 s; 4 slots: 210 ms, 1.0 s.
- A fast takeover matters only where more than one pack reaches the
  inverter (an installer's CAN harness). With the inverter on one pack's
  CAN2 there is no failover of the inverter link anyway ("The inverter
  link").

**Sharing UART4 with the PC** (`rs485::Coexist`, `bank_rs485::pc_quiet`,
the bus watch `comms::modbus::bus`). The PC tools are Modbus masters that
do not listen before they talk; the bank keeps out of their way. A bank
burst never starts:
- while an update or a reset is under way: an FC10 0x1518 or 0x1519 to
  any address, a bootloader frame, and then any foreign bytes, until 20 s
  after the last;
- while a request waits for its reply (at most 120 ms: a pack in bank mode
  drops a read reply it cannot start within 90 ms), and while this pack
  owes one;
- for 100 ms after any frame that is not the bank's (a request, a reply,
  noise): longer than a tool's gap between its requests (batlog: 20 ms),
  so a tool's poll runs undisturbed once it has started;
- from `lead` before a periodic poller's next start (the longest burst and
  30 ms: 80 ms at 19200, 38 ms at 115200) until it starts or 200 ms after.
  The bank learns the poller from the starts of its sessions (traffic after
  300 ms of none): three intervals within 5 %. A start within 10 % of its
  due time sets the next; one in between (a retry after a lost reply,
  another tool) leaves the period alone, and becomes the phase when the
  due start does not come (batlog after a poll that overran its second);
  three misses in a row forget it. (A tool's pause between two packs
  under the hold, as batlog's 0.05 s, keeps its whole round one session
  the bank stays out of.)

What it costs the PC: a request into silence that the bank did not expect
(a tool's first, a retry, a tool not learned yet) can meet a burst; the
tool times out and asks again (batlog: 500 ms). In the simulator no
transaction within the hold was garbled and no poll start the bank
expected was. **The expected rate**, batlog as main polls (35863a5: the
first pack and one other each second, 0.05 s apart, under the bank's
hold), no faults, five runs of 60 s each (batlog's transactions failed;
in brackets rs485-hub's on 63c7289 with the 0.2 s pause, 4ed6bfa):

| packs | 19200 | 115200 |
|---|---|---|
| 4 | 0.3 % (6.1 %) | 0.1 % (8.6 %) |
| 8 | 1.4 % (17.9 %) | 0.0 % (6.1 %) |
| 16 | 9.9 % | 0.1 % |

With 16 packs at 19200 the bank needs a third of the line; every failure
costs batlog a 500 ms timeout, which shifts its period, and the bank
learns it again. (Learning batlog's second pack as a start of its own,
tried for the 0.2 s pause, adds nothing at 0.05 s and was dropped.)
batlog polling every pack each second (before 4ed6bfa) starves the bank
from 8 packs at 19200 and 16 at 115200. The bank's line share stays at
most 35 % (34 % at 19200, 16 packs), without violations.

What the bank needs from the PC: line time in gaps longer than the hold.
A tool that polls without pause leaves none: batlog polling every pack
every second does so from 8 packs at 19200 and 16 at 115200, and the
bank then starves (`Blocked`: the masters stay, the tables age out, the
inverter gets the master's own limits).

Modbus addresses in bank mode (`comms::modbus::bus`): each pack answers
its bank address (1-16), none answers 0; BLE keeps rt+0x70.

**Updating one pack inside a bank** (UpdateBMS, `fwupdate.py --addr`):
1. The PC may hush the banks first (FC10 0x1518 = 0 to address 0), then
   writes FC10 0x1519 to the pack's bank address, at the bus baud. Every
   pack's bus watch sees it (or the pack's echo): the whole bank goes
   quiet, and **the link is paused, not lost**: the node's clock stands
   still (`rs485::PauseClock`), so nothing ages: no pack goes offline, no
   master times out, no address goes stale, no takeover.
2. The pack the 0x1519 (or its echo) named **leaves** at once: every pack
   forgets its entry (`Node::on_pack_left`), so the bank's limits drop it
   as for any pack lost; its FETs are off in the bootloader.
3. It restarts into the Seplos bootloader; the PC talks to it at 19200,
   the bootloader's baud. On a 19200 bus every pack sees its "::::"
   frames; on a 115200 bus UART errors and foreign bytes, which keep the
   hold going. The master's view of the other packs stays as it was when
   the pause began (their limits included): at most `PauseClock::MAX_MS`
   (5 min), after which time runs again and the tables age out. Its own
   entry is written every tick, so its own values take part in every
   minimum (CVL, the per-pack CCL and DCL) fresh: a fall in its own limits
   reaches the inverter at once (a host test). **The trade-off,
   accepted:** a pack that opens its FETs or lowers its limits during the
   pause is not seen until the pause ends, so for up to the pause the
   bank's limits may count a pack that no longer carries current; that
   pack's own protection still acts on its own FETs. The alternative,
   letting the others age out, would cut the inverter to the master's own
   limits for every update.
4. The updated pack starts the new firmware, listens 5 s, claims its
   persisted address: its first frame ends the hold everywhere
   (`bus::update_over`), the bank goes on where it stood, and the pack
   follows within a few P (a normal leave and rejoin). Without it (the
   update failed) the hold ends 20 s after the last sign. The packs
   resume a frame or two apart (a pack that missed the first claim
   resumes at the next), so at the resume the master and every pack
   online get a whole timeout to be heard again (`Node::on_link_resumed`):
   no follower takes over from a master that resumes a moment later, and
   no two-master window; a pack that was a candidate when the pause began
   (an update during an election) waits its stagger again. A pack still
   in its address listen (it started during the pause) listens a whole
   listen more, hears every pack, and joins like a new pack.
- A pack that **restarts during the update** listens 5 s before its
  first burst: on a 19200 bus it hears the bootloader's frames; on a
  115200 bus the fresh-pack rule takes three unreadable pieces within
  500 ms before anything readable as an update (bank-modbus, 34d8d98). A
  hold that only this rule started ends at the first bank burst (the
  bank's packs would hold if an update ran; not at the PC's frames), and
  noise is no update sign once a pack has sent: a whole bank's cold start
  collides only after every pack has sent (simulator, 16 packs within 1 ms:
  no full bank later than 16 s).
- A pack that starts during a hold whose signs it does not hear (a 0x1519
  that failed: no bootloader traffic follows; a reset) hears the PC's
  polls answered by the bank's packs and no bank burst. The silent-bank
  rule (`bus::SILENT_BANK_MS`): a pack that has not sent yet and hears
  other packs reply to the PC, but no bank burst, 2.5 s after its first
  readable piece holds as for an update, until the first bank burst; only
  within 20 s of that piece, so it holds 40 s at most on a bus whose other
  packs never send one. Before it, such a pack claimed, heard no master
  and became one beside the paused master (simulator `--rs485 115200
  --pc`, seed 108). Without PC traffic it hears nothing at all and still
  founds a bank of its own (the next item).
- The simulator checks it (`--pc`): updates with and without the hush,
  with another pack restarting meanwhile, in 2000 seeds per baud: no
  takeover from a master still there, no pack lost while paused, the
  updated pack dropped and back; a few bursts of restarted packs into the
  update (2-16 in 2000 seeds) remain.
- Updating **the pack wired to the inverter** costs the inverter its
  battery (the GX: after 5 s) until that pack is master again, about 5 s
  after it starts: no other pack reaches the inverter. Move the GX cable to
  another pack first (it becomes master after INV, 2 s, and the
  pre-emption) if the inverter must keep running.
- The bank's packs run mixed firmware during an update of the others one
  by one; the protocol is the same in both, or the bank must be updated
  with bank mode off.

**The inverter link.** Only the pack wired to the inverter reaches it.
- The election makes it master: INV ranks first, and a follower with INV
  pre-empts a master without it after 2 s (`Params::timing`; CAN waits 5 s,
  any master reaches the inverter there). INV itself needs 2 s of the
  GX's frames (three), so the pre-empting master's heartbeat shows INV and
  the old master yields to it.
- A master sends inverter frames only while it hears the inverter on its
  own CAN2 (0x305/0x307 within 2.5 s, `Node::inv_heard`): a pack whose CAN2
  hangs free, or on something else, never sends any. The Victron GX sends
  0x305/0x307 once a second with no battery present (checked on the
  virtual GX), so the GX pack hears it from the start. An inverter that
  waits for a battery first would never be heard: a Pylon-protocol
  inverter must be checked before an RS485 bank uses it.
- **No failover of the inverter link.** When the inverter's pack dies (or
  is updated), the inverter loses the battery (the GX after 5 s of
  silence), by design: no other pack reaches it. The bank keeps one master
  internally. When the pack comes back it is master again about 4.7 s
  after power-on at 200 ms (boot, listen, claim, INV, pre-emption). With
  an installer's CAN harness that puts every pack's CAN2 on the inverter
  (the emulator hub's wiring), any master reaches it and a master's loss
  is a takeover: the GX's gap p50 1.5 s at 115200, p50 3.1 s / p99 4.3 s
  at 19200 with 16 slots (simulator, `--gx-all`).

**Known limits** (simulator, 2000 runs per baud with the PC tools, faults
and updates; accepted for now):
- A pack that misses the 0x1519 and its echo (heavy loss in the
  simulator) does not know which pack left: it holds on the bootloader's
  frames (19200) or not at all (115200: it may send into the update), and
  resumes only 20 s after the last of them, not at the updated pack's
  return. If it is the master, the others take over after their timeout
  and it yields when it talks again (a takeover and a two-master window of
  a few hundred ms, 1-5 per 2000 runs). Likewise a pack that misses the
  updated pack's first frames resumes a frame later, which the timeout at
  the resume covers.
- After a 0x1519 that fails (the pack does not restart), the tables drop
  the pack it named, which is silent for the 20 s hold like the others: a
  pack that starts in those seconds without the PC polling (so without
  the silent-bank rule) may claim its address and become master, and the
  NAMEs and the election decide when the bank talks again (a re-claim, a
  yield).
- Not a merge bug, but worth knowing: a master still in its cold-start
  wait (it picks the newest block of the packs it hears) when an update
  pauses the link completes that choice after the pause, so a pack that
  held a newer block before it can still set the bank's block then.

**Hints for later (not wired).** Where a pack's place in the chain could
enter, if a board ever reports it reliably (PD5/PD6: a pack below / above,
read by C at 0x08010A18; the PD3/PD4 address pulses): a **preferred
address** is `Persisted::address`, the address a pack claims first (today
the persisted one, or one from its NAME); a **master hint** would be one
more rank term after INV ("Election"), e.g. the pack the PC hangs on
(nothing above it). Neither is needed: claim and election work without
them.

**Bus shapes.** The link assumes one bus through every pack (shared,
multi-drop), as the jacks are wired. Termination: none documented on any
port; a long chain may need 120 Ω at both ends (TODO.md, hardware checks).

**Settings** (`storage::settings`). The bank byte (Modbus 0xA006): bit 0
on, bits 1-2 the link (0 CAN, 1 RS485 on UART4; 2 reserved), bits 3-7
reserved; byte 6 bits 0-5 (0xA007) the slots (0 = 16, 2-16); the baud is
UART4's (byte 6 bits 6-7, 0xA008). Every pack of a bank needs the same
link, slots and baud. In force at the next start. A build takes only its
own link (3, or 1 in a `bank-can` build); a record with the other one
(written by the other build) runs no bank, reads 0 and is logged. A pack
whose settings record cannot be read at start-up runs as a single pack in
the RS485 build until the record reads again (the probe, "Integration",
only ever heard CAN banks, so the RS485 build has none).

## Integration (the firmware)

**Bank mode** is a setting, off by default: bit 0 of byte 5 of the
OpenSeplos settings record in the EEPROM (`storage::settings`, Modbus
0xA006, `osettings.py --bank on`). It takes effect at the next start:
`main` reads the record before the CAN task starts
(`persist_task::bank_at_boot`, about 6 ms of I2C), so a pack in a bank
never sends a single pack's inverter frames, and spawns either the single
pack's CAN task (`comms::can::task`, unchanged) or the bank's
(`comms::can::bank_task`). When the record cannot be read (5 tries), a
`bank-can` build's CAN task first listens 2 s on CAN2, sending nothing
(`bank_can::bank_probe_task`; the RS485 build starts a single pack): bank heartbeats heard, it runs as a bank
member for this run with nothing saved (no bank record, the bank's
settings and cfg+0xD0 not written; 0xA025 bit 2); none, the single pack.
Logged either way, the read error too. With it off the firmware sends the same frames
as before (the emulator's CAN TX logs, -p sma and pylon, 60 s: the same
frames in the same order; only their times move, by the boot read and
the changed code size).

**The CAN task in bank mode** (`bank_task.rs`, the glue in
`bank_link.rs`):
- **Filters:** CAN2 bank 15 takes the standard IDs 0x305, 0x307 and
  0x351; with the CAN link bank 14 extended data frames with ID bit 28
  (the private range).
  Received frames are buffered by the RX interrupt (32 frames), so 16
  packs' traffic never overruns the 3-frame FIFO between two polls.
- **Inputs** every 10 ms: the pack's own values (`bank_link::pack_status`:
  voltage, current, SOC/SOH, rated capacity, the cell and temperature
  extremes with their index, FET states, alarms and protections mapped to
  `status::alarm`), its own CVL/CCL/DCL (DVCC and the hard stops, the
  single pack's 0x351, computed once a second whatever the role), the CAN
  error state (ESR), and a settings write from Modbus/BLE
  (`bank_link::WRITE`). Data valid: the start-up window is over and the
  AFE works. The NAME: `name_from(MCU UID, the serial as 0x380/0x381
  send it)`. The inverter heard: 0x305/0x307 (they also feed DVCC's
  keepalive); not 0x35E.
- **Private frames** (the CAN link) go to a queue, lowest ID first (a heartbeat before
  a block), into at most two of the three mailboxes, so an inverter frame
  always finds one; a frame older than its period is dropped in the queue
  or aborted in its mailbox, and `abort_tx` aborts them all.
- **As master** the inverter frames, one per slot as the single pack
  (Victron 20 x 50 ms, Pylon 14 x 71 ms), from the bank's values
  (`bank_link::BankFrames`): CVL/CCL/DCL, SOC/SOH, voltage, current (sum),
  the extremes, capacity (sum), the packs online and offline (0x372; the
  blocking counts stay 0 as C's: any count above 0 is a GX alarm,
  ChargeBlocked or DischargeBlocked, false for one full pack while the
  others charge), the module of each extreme (0x374-0x377: the pack's
  address), the alarms ORed
  (mapped back to runtime flags, one per bank bit, ORed into the master's
  own), the full-charge request (0x360 / 0x35C bit 3) while any pack's
  DVCC asks for one (`alarm::FULL_CHARGE_REQUEST`). The master's own:
  the average temperature (0x356), the energy counter (0x378), name and
  serial. The cycle starts one tick after the takeover, so the new
  master's heartbeat goes out before its first inverter frame. A
  follower sends no 11-bit frame at all. A single pack in bank mode sends
  its single-pack frames apart from 0x374-0x377 (its address); a unit
  test checks the rest byte for byte.
- **Persisted** (`storage::bank_store`): the address and the block, in
  two EEPROM slots with a sequence number and a CRC-32 (the tails of
  history slots 5 and 6), written by the persist task after a claim (at
  once) or a new block. **A block is saved rate-limited** (`bank_task::
  Saves`, `sysconfig::SaveGate`): once it held 3 s unchanged and at most
  every 10 s (the bank record, the request days in the settings record,
  each only when it differs from what was saved), and cfg+0xD0 in flash
  at most once an hour (two page erases, the CPU stalled meanwhile: the
  1 ms over-current check runs late); the RAM takes every block at once.
  Before (red team, 2026-12-06), every new block saved at once, so blocks
  toggled at the broadcast rate (4 a second: forged writes or forged
  blocks) erased the config page twice per change on every pack. A block
  the master's push replaces within 3 s (a forged one) is never saved.
  The cost: a write is in the EEPROM 3-13 s after it is acked instead of
  a few ms, so a power cut of the whole bank in that time can roll back
  its last writes ("Power loss part-way"). A new system's block starts from the founding pack's own
  settings: its inverter protocol (cfg+0xD0), full-charge request days and
  the DVCC targets it derives today (`limits::dvcc_block_fields`), never
  the built-in `DEFAULTS` (absorption 3650 mV; the development pack derives
  3500), so turning bank mode on does not change how that pack charges.
- **The system block applied:** field 2 (full-charge request days) to
  `storage::settings` (saved there too), the DVCC fields 3-8 and 11 over
  the targets DVCC derives from the pack's config (`limits::apply_dvcc_block`,
  kept inside the pack's own limits: absorption 35 mV and the top-cell target
  15 mV below its cell stop, float at most absorption; at the start, after every config reload, on every new block), the bank
  caps (9, 10) in `aggregate`, field 1 (the inverter protocol) whenever
  the pack is not master (a master keeps its protocol until it stops being
  master or restarts: no protocol change under a running inverter). The
  pack's current limits and curve, its cell stop below its own alarm, its
  temperature windows and its protection stay its own.
- **cfg+0xD0** (the inverter protocol in the config page) mirrors the
  block's field 1: a BMS-Studio write of it (Modbus 0x1800 or the config
  page) on any pack becomes a block write, and cfg+0xD0 goes back to the
  bank's value when that write fails. A new bank's block takes the
  founding pack's cfg+0xD0.
- **Writes** to the block from any pack: Modbus/BLE FC10 0xA030 + field,
  and 0xA000 (the full-charge request days) in bank mode, through
  `Inputs::write`; the result in 0xA020. Status in 0xA010
  (`comms::modbus` REGISTERS.md).
- **Logged:** address claims, master and follower changes, yields, new
  blocks, write results, replaced blocks.
- **Unchanged:** the pack's protection, FETs, calibration and config page;
  `pack_address` (rt+0x70, C's parallel slave gate) plays no part.

**Emulator scenarios** (layer 2, `emulator/bridge/bank_scenarios.py`,
OpenSeplos at opt-level 2, fast mode, the hub's 1 ms quantum; measured from
the bus log by `bank_report.py`): see TODO.md, "Multi-pack".

## The simulator (`cargo bank-sim`)

```
cargo bank-sim [seeds] [first-seed] [--threads N] [--nodes N] [--chain]
cargo bank-sim --seed S [--verbose]      one seed, with its event log
cargo bank-sim --long HOURS [--nodes N]  long runs (one per thread)
cargo bank-sim --load                    16 packs, no faults: the bus load
cargo bank-sim [seeds] --rs485 BAUD [--slots N] [--no-echo] [--pc|--pc-all]
```

With `--rs485` the packs share UART4 instead (the `Mac`, the firmware's
piece cutting, each pack's bus watch and `Coexist`); `--pc` puts the PC
tools on it (`examples/bank_sim.rs` has the model). `--chain` wires the
packs in a random order with `bank::chain`'s own logic, lockstep at 1 ms
(a fifth of the seeds with a link cut at boot, for good or 10-40 s;
unpowered packs in bank-chain's three cases: flags kept and line
released, flags kept and line clamped low, no wires; as a fault, a
cable cut for 2-15 s); with `--cold`, a cold start with the chain. The bounds below
scale with the heartbeat period (P / 200 ms), the no-master bound by 10 P
(the takeover's phases), and the checks wait out jams and every pack's
update hold.

A seed is 60 s: power-on, faults until 45 s, then 15 s quiet (packs come
back, a split heals, one more write). 2–16 packs; the bus is modelled down
to arbitration, bit stuffing, ACK, same-ID collisions with error counters
and bus-off (`bus_self_test` checks the model first). Faults: per-receiver
drops (0–15 %, one pack in ten twice that, bursts of 30–80 %), RX delays up
to 30 ms, duplicates; reboots, long power-offs, the master killed;
splits into two segments and heals; bus-off; the GX off and on, heard by
some packs only; writes, concurrent writes, invalid writes; packs joining
with duplicate addresses, newer or foreign blocks; per-node clock skew
±300 ppm, tick jitter, clocks near the u32 wrap.

## Invariants (checked by the simulator)

Every 10 ms, per bus segment:
1. **Addresses:** no two live packs on one address for more than 1 s;
   claimed within 5 s of power-on (or the end of a bus-off); at most 3
   changes of a pack's address in 30 s.
2. **Masters:** never two for more than 1 s (the longest window is
   reported; a window during a drop burst on a master's receiver, an
   outage of up to 2 s, is counted apart); a master within 5 s whenever an
   eligible pack is there; the GX never loses the battery (5.05 s) while an
   eligible pack has been on its segment; one master 2 s after a heal
   (when a pack was eligible at the heal and no other fault came).
3. **No takeover by a pack that rejoined:** a master of 3.5 s or more
   (settled, and one heartbeat), CAN error-active, never yields to a pack
   that became master after its own power-on, bus-off or segment change of
   less than 15 s before; except a pre-emption (the old master lost INV
   within the last 6 s and a pack has it).
4. **Bank values** (every master tick, every pack at random 10 %): every
   online table entry is a distinct real pack whose heartbeat went out
   within the pack timeout, with limits it really sent; `n_chg` at most the
   online packs with the FET on; `CCL ≤ n_chg × min CCL` with each pack's
   CCL its highest of the last 8 s; CVL at most the minimum; the lowest
   pack SOC ≤ bank SOC ≤ the highest.
5. **The chain** (`--chain`): the consistent chain in use names the packs with
   an address on the pack's segment, in their physical order, at the
   positions and count the wires give them, the first at `top`, within 7 s
   and 6 periods (the chain's own settling, a page) outside a pause;
   outside a pause, no master without INV for longer than the
   pre-emption's bounds while an eligible pack has it. A duplicate address
   is the addresses' check (1.).
6. **Configuration:** every pack of a segment with one settled master holds
   its block within 5 s (packs stable for 3 s); the master's block changes
   only by writes (or its cold-start choice); a write reported `Done` is
   valid and in the writer's block; a valid write is never `Rejected`;
   protection (the pack block) never changes.

## Bus load

Worst case with bit stuffing at 500 kbit/s: an 8-byte extended frame is
160 bits with the interframe space (131 without stuffing), a standard one
135 (111).

| Traffic | Frames/s | Bits/s | Load |
|---|---|---|---|
| 16 packs × (5 heartbeats + 5 pages) | 160 | 25,600 | 5.12 % |
| Master's inverter frames (Victron 20 × 50 ms) | 20 | 2,700 | 0.54 % |
| GX 0x305 + 0x307 | 2 | 270 | 0.05 % |
| **Total, steady state** | 182 | 28,570 | **5.71 %** |
| A block broadcast (6 frames), per change | – | 960 per change | – |
| Address claims at a cold start | 16 once | – | – |

Measured by the simulator with exact stuffing (16 packs, 60 s): 4.9 % mean,
5.4 % in the busiest second.

RS485 (UART4, 16 packs, 60 s, no faults; bank bursts only, 17-byte
frames): 33.1 % at 19200 (P 810 ms, the load bound; 47.5 % in the busiest
second), 22.6 % at 115200 (P 200 ms; 29.3 %). batlog (the first pack and
one other each second) adds 9 % at 19200, 2 % at 115200.

## Changes made after simulation

What the simulator found, and the fix:

1. **A timer that started at 0 never fired past 2^31 ms.** The block
   request's next time was 0, and `reached(now, 0)` is false for half the
   clock range: a follower never asked for the block. Now an `Option`.
2. **A cold start raced.** The first pack past its listen did not count a
   better pack still in its listen and took over; the better one then took
   the role back. The ELIGIBLE bit now leaves out the 400 ms listen.
3. **A rebooted pack's old limits were counted.** A pack that came back to
   its address with the same NAME kept its pages from before the reboot.
   An entry back after a silence now starts without pages, and an online
   pack's LIMITS older than 2 s count as none (CVL and alarms keep the last
   page).
4. **Both masters yielded when a split healed.** Each heard the other's
   0x351 before its heartbeat, took it for a foreign BMS and yielded; the
   bank then had no master for over 2 s. An unknown 0x351 now waits 300 ms
   for a heartbeat to name its sender.
5. **A pack with a lossy receiver, or one that took over just before a
   heal, deposed a healthy master** (its NAME was better). Masters now
   compare `(not INV, not settled, NAME)`: a settled master keeps the role.
6. **A write could be reported done without its value.** After a heal the
   writer took the other side's block with a higher epoch. `Done` now
   needs the value; otherwise `Superseded`.
7. **A follower that missed the broadcast and the master's CONFIG pages
   stayed on its old block** until the next change. Frame 0 of a broadcast
   now names the master's block, a follower without any page of its master
   asks, and the master pushes its block while a follower's page shows
   another one (it ignores requests from packs that hold its block).

8. **Pages of two packs mixed.** Two packs claimed one address at a cold
   start (each lost the other's claim), with the same 8-bit tag; with a
   heartbeat lost, one's LIMITS page was filed under the other (5 seeds in
   100k). The claim now goes out twice, status and block frames carry 13
   identity bits, and a switch between two live ranks on one address holds
   the entry's pages for 1 s.
9. **A stray 0x351 made the new master yield.** The old master's last
   inverter frame (queued before it yielded) reached the new master before
   any heartbeat of the old one as master; 300 ms later the new master
   yielded too, and the bank had no master for 2 s (7 seeds in 100k). A
   foreign BMS is now confirmed by its next 0x351, and the CAN task must
   abort the inverter frames at once on a yield.
10. **A write result was lost.** A `Busy` and the pending write's `Done` in
   one tick overwrote each other. `Busy` is now its own event.
11. **A follower missed frame 0 of 8 broadcasts in a row** (a lossy
   receiver, 1 seed in 100k) and could not check the frames it had. Frame 0
   now goes twice per broadcast.
12. **Old times would look recent after 49.7 days.** A pack silent for good,
   an inverter gone, a block request: their timestamps alias when the
   clock wraps, and a deadline compared with `reached` inverts after 24.8
   days. Every tick now drops or latches them (found by review; the
   simulator's runs are shorter).

The simulator's own bugs found on the way (fixed there): the bank check
ran on a table that had moved on since the tick; a stalled bus (no ACK)
was not released when a bus-off ended; late joiners and long-run power
events were spread over the whole run; the rejoin check counted heal
merges, masters that were not settled yet and pre-emptions decided a
heartbeat earlier.
