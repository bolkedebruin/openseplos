# Charge limits in 0x351: C firmware vs DVCC

0x351 tells the inverter four limits: the charge voltage limit (CVL), the
charge current limit (CCL), the discharge current limit (DCL) and the
discharge voltage limit (DVL). Both CAN protocols send it once per cycle.

| Build | 0x351 comes from | Code |
|---|---|---|
| default | **DVCC**: CVL follows the cells (absorption, then float), CCL and DCL taper near full, near empty and at the temperature limits | `src/charge/dvcc.rs`, `src/comms/can/limits.rs` |
| `--features c-limits` | the C firmware's values, for parity runs against C | `frames::build_limits_frame` |

In both builds the BMS's hard stops apply on top (`limits::gate_limits`, as
C 0x08014AC8):
- **No current at all** until the start-up window is over (0x67 bit6, about
  2.6 s; V1.5D also sends 0 / 0 then).
- **No charging** while the charge MOSFET is forced off, the cells-full
  latch is set, or an AFE or cell-difference failure is active.
- **No discharging** while the discharge MOSFET is forced off.

The DVCC build stops tighter than C (limits only, the MOSFETs are C's):
no charging during any failure (rt+0x69) but the discharge-MOSFET one, no
discharging during any failure but the charge-MOSFET one, whatever the pack
state (C freezes the state during a failure, so one that starts while
discharging leaves the charge MOSFET on and C's CCL up to 60 s), and
neither while the AFE has had no good cell read for 2 s
(`measure::afe::STALE`; C's AFE failure comes after about 25 s).

CAN starts at boot, as V1.5D. DVCC itself starts at the end of the start-up
window, so it begins from real readings.

## The C firmware's limits

C sends a **fixed CVL** at the pack over-voltage protection and relies on
the CCL curve to keep the cells below it.

| Limit | Source | Real pack / factory |
|---|---|---|
| CVL | cfg+0xCA, copied to runtime+0xDA at boot, sent as (value + 5) / 10 | 57.6 V (3600 mV per cell) |
| CCL | curve on the highest cell (below), capped at cfg+0xCC | |
| DCL | cfg+0xCE (stored negative) | |
| DVL | cfg+0x0E, the pack low-voltage alarm | 46.4 V (2900 mV per cell) |

CCL curve for LFP (table at 0x0801DC2E, interpolation 0x0801515E):

| Highest cell | CCL |
|---|---|
| < 3420 mV | 100 % |
| 3420 – 3450 mV | 100 % → 50 % |
| 3450 – 3500 mV | 50 % → 20 % |
| 3500 – 3550 mV | 20 % → 0 % |
| ≥ 3550 mV | **0**: charging stops |

At 3550 mV × 16 = 56.8 V the CCL is 0, so the inverter stops 0.8 V below
the 57.6 V CVL. The CVL is never reached in normal operation.

### The cells-full latch

When charging stops at the top, C latches it (runtime+0xDE bit4,
`src/charge/cells_full.rs`): CCL stays 0 and CVL is frozen at the pack voltage of
that moment. Without the latch, the stateless curve would give the full
current again as soon as the cells relax.

- **Set** when the curve itself gives 0 A (C 0x08014B46), or after 30 min
  at rest above the full voltage (C 0x0800CEE6).
- **Released as V1.5D, not V1.43l** (deliberate): when the top cell is
  below cfg+0x18 **and** SOC is below cfg+0xA6 (3500 mV and 96 % on the real
  pack). V1.43l (0x0800D03C) also released after 2 min of discharge above
  3 A, or with the lowest cell below 3320 mV, so a house load made it charge
  back to the top again and again.
- Not ported: C's SOC jumps to 98 / 100 % that go with the latch (Rust has
  its own SOC estimator).

Both builds run the latch. In the DVCC build it acts through `gate_limits`
(CCL 0), and in `dvcc_sim` it never sets: the top-cell regulation keeps the
highest cell below 3550 mV.

## DVCC

DVCC computes CVL, CCL and DCL every second from the same BMS config fields
BMS-Studio edits (`limits::dvcc_config`), so a changed setting also changes
DVCC, and DVCC never asks for more than the BMS's own limits.

### Where the voltages come from

Everything stays below what C would flag: the cell high-voltage alarm
cfg+0x16 (which reaches the GX in 0x35A) and the curve's 0 A point (3550 mV
for LFP, where C's cells-full latch sets).

| | Rule | Real pack | C factory |
|---|---|---|---|
| ceiling | min(cfg+0x16, curve 0 A point) − 15 mV | 3535 | 3485 |
| absorption | min(3500, ceiling − 35), at least float + 50 | 3500 (56.0 V) | 3450 (55.2 V) |
| SOC full anchor (mean cell) | absorption − 50, within 3375..3450 (`soc::system::full_anchor_mv`; `c-limits`: cfg+0xCA / cells − 50) | 3450 | 3400 |
| top-cell target | ceiling − 15 | 3520 | 3470 |
| cell stop (float at once) | ceiling | 3535 | 3485 |
| float | 3375 | 54.0 V | 54.0 V |
| DCL 0 at / taper from | cfg+0x22 + 50 / + 250 | 2750 / 2950 | 2750 / 2950 |
| CCL 0 at (temperature) | charge alarms cfg+0x68 / cfg+0x60, within 0..55 °C | 2.0 / 50.0 °C | 2.0 / 50.0 °C |
| DCL 0 at (temperature) | discharge alarms cfg+0x78 / cfg+0x70, within −20..65 °C | −10.0 / 55.0 °C | |

### CVL: absorption, top-cell regulation, float

| State | CVL | When |
|---|---|---|
| Absorption | 56.0 V | normal charging |
| Top-cell regulation | lowered | in absorption **and float**, while the highest cell is above the target (3520 mV) |
| Float | 54.0 V (or lower, regulated) | the charge is done, by the first rule below |
| Back to absorption | 56.0 V | SOC < 90 % (98 % while a full charge is due), after at least 10 min of float, with no cell at absorption |

The charge is done (float), by the first of:

| Reason | Condition | Counts as a full charge? |
|---|---|---|
| cell stop | highest cell ≥ ceiling (3535), or within 10 mV of it for 10 min: the regulation did not hold it | no; CVL drops at once |
| balanced | highest cell within 5 mV of absorption and spread ≤ cfg+0xA4 for **15 min** (the timer holds up to +5 mV; dbus-serialbattery: 10 mV, restart at 13) | yes |
| tail current | in the CV phase (pack within 0.2 V of the CVL sent), 0 < I < C/20 (14.5 A) for 2 min, with DVCC's own CCL above C/20 | yes |
| top-cell tail | the same, while the top cell is regulated: one cell limits the charge | no |
| absorption time | 2 h in the CV phase; **6 h while a full charge is due** (Victron: 4-8 h a month on a cycled ESS) | no |

Absorption time counts in the CV phase: the pack at the CVL sent, the
highest cell at absorption, or the regulation active. (Counting only "highest
cell at absorption" never started while the regulation held the pack below
it.) It counts over one charge: a charge that stops before float (sunset, a
PV-limited day) ends after 30 min discharging above 2 A outside the CVL
(`CHARGE_END_DISCHARGE_SECS`), and the next one starts from 0. Before
2026-12-06 the time was kept until a float, so the next day's absorption
ended early, and a due full charge could add up its 6 h over several days.

**Top-cell regulation.** An integrator on the highest cell. Above the
target and not falling, CVL goes down in proportion to the overshoot (0.1 V
per 50 mV·s: 10 mV over, 0.1 V per 5 s), or fast (the pack-level overshoot
per second, at least 0.2 V) when the charger does not follow CVL: the pack
0.2 V above the CVL sent, the cell rising more than 5 mV per 3 s for 3 s in
a row, or more than 10 mV over the target. Falling (more than 2 mV in 3 s):
hold. 10 mV below the target: up 0.1 V per 5 s, after 60 s without a step
down (dbus-serialbattery's hold after a cut), never above the phase's CVL.
The fast steps need the pack 0.4 V above CVL (an ESS solar charger runs at
CVL + 0.4 V; on the development pack the BMS's reading sat up to 0.21 V above CVL
in normal MultiPlus charging, and a 0.2 V margin set off fast steps).

History (2026-11-28, the first full-charge request on the development pack):
- Down at least 0.1 V every second for any overshoot, up 0.1 V/s: with a
  MultiPlus a few seconds late and the cells relaxing ~30 mV within ~10 s,
  it cycled every ~20 s (CVL 56.0 V / 28-50 A <-> 55.3 V / 0-4 A) and ended
  the grid charge on a cell stop after 8 min of absorption (b1eb1aa).
- Hold while falling and up 0.1 V per 5 s (f93ca7f): settled with the
  grid charge in `dvcc_sim`, but on the pack at midday, PV-limited at
  ~19 A, it still went down 0.8 V before the cell turned: a 70 s cycle
  0 <-> 19 A and a cell stop after 5 min.
- Now: in `dvcc_sim`, with the MultiPlus as measured (down in ~1.5 s, up
  at 8 A/s after 3 s), from the grid or PV-limited, and with a charger
  twice as slow, CVL settles (0-4 cycles/h, no current swing, the full
  absorption). The cost: an ESS DC solar charger at CVL + 0.4 V ends 2 of
  6 summer tops on a cell stop (before: 1 and 0 of 6), the fast-rise test
  needing 3 s; at 2 s those were back to 1 and 0, but a PV-limited
  MultiPlus with a cell 2 % ahead cycled again.

Against other projects (their code, read 2026-11-28): Victron's own loop
(dbus-systemcalc-py `delegates/dvcc.py`, `control_voltage`) sets
`Vpack + (N+1)(target - Vmax)` and filters it (0.95 / 0.05 every 3 s, about
0.28 V/(V·s)); it runs only for a Pylontech-identified pack ("PN" in 0x359)
or with the user setting `/Settings/SystemSetup/CellVoltageControl` (off on
the real GX: the GX's `/Dc/Battery/ChargeVoltage` follows our CVL ~3 s
late). dbus-serialbattery's integrator is ~0.2 V/(V·s) aiming at 3.45 V,
with a 60 s hold before a rise and 1 mV/s up. Ours is faster (~2 V/(V·s)):
with the target at 3.520 V and the cell stop 15 mV above it, the slower
gains let the top cell sit ~5 mV higher in `dvcc_sim` and ended PV-limited
tops within minutes; the 60 s hold is taken over. None of them has a fast
path for a charger that does not follow, nor IR compensation of the cell
voltage behind the CCL curve.

The MultiPlus, measured from the batlog recording of the grid charge:
its current falls within 1-2 s of a lower CVL or CCL and rises at ~8 A/s
after 2-4 s. The CCL is part of the loop: the C curve on the highest cell
goes from ~60 A at 3.48 V to ~12 A at 3.53 V, and at 50 A the cell's IR
drop alone is ~45 mV, so the CCL fell and rose with the current it
allowed (the CCL hold, below, breaks that). Four details, each
found in `dvcc_sim`:

- **It runs in float too.** With one cell a few % ahead, the others are
  still on the flat part of the curve when it reaches the knee: 15 × 3.354 V
  + 3.69 V = 54.0 V. So even float voltage pushed it towards OVP, and only
  the C curve (CCL) stopped it, on and off (170-430 CCL cycles in 6 days,
  plus C latches).
- **It starts from the pack voltage**, not from the phase CVL, when CVL is
  more than 0.5 V above the pack. A charger far below CVL (PV-limited) only
  reacts once CVL comes down to it, 10-20 s from 56.0 V. Not when CVL is
  near the pack: a MultiPlus there follows the normal steps, and the jump
  cut its current to a few A.
- **Holding while the cell falls** keeps a charger that follows late from
  being cut off; a charger that does not follow (PV-limited, an ESS solar
  charger at CVL + 0.4 V) keeps the cell rising, so CVL keeps going down.
- **Anti-windup.** It stops going down at cells × lowest cell − 0.4 V (the
  ESS offset; dbus-serialbattery clamps at cells × lowest cell) and at
  3.2 V per cell. That floor only stops a decrease; it never raises CVL.

**Cell stop.** At the stop voltage CVL is set to the pack voltage and then
follows the float ramp (since 2026-11-28; before, it went straight to the
float CVL, and the ESS discharged the pack at ~8 A for minutes to reach
54.0 V).

**Float ramp.** From absorption to float CVL goes down 1 mV/s at pack level
(56.0 → 54.0 V in about 33 min), as dbus-serialbattery; only a cell stop
drops at once. A CVL far below the pack can make an ESS discharge the
battery into the grid to reach it (diyBMS never sends one). CVL output rate
limit: 1 V/s.

**Full-charge interval.** After 14 days without a full charge (balanced or
tail current), a full charge is due: float re-bulks at 98 %, absorption may
last 6 h, and a top-cell tail does not end it (before 2026-11-28 it did: the
regulated tail fell through to "tail current" and counted as a full
charge, so a due charge ended a few minutes into the regulation, without
the long absorption). Any charge end clears the due
state. The time since the last full charge survives a restart
(`src/storage/full_charge.rs`, EEPROM); without a saved one, the first start
is saved instead, so restarts do not begin the count again (not with a clock
before 2026: that clock was reset). When the last full charge is a set
number of days ago (Modbus 0xA000, `src/storage/settings.rs`; 15 by default,
0 = never) the BMS also asks the inverter for one (Victron 0x360 byte 0 =
0xFF → /Info/ChargeRequest; Pylon 0x35C bit 3), until a charge ends; that
also makes the full charge due if the interval has not passed yet. A
request can also be started manually (Modbus 0xA003 = 1, `osettings.py
--request-now`): it goes out at once (in float, after the re-bulk), makes
the full charge due, and ends with the charge, or with 0xA003 = 0; a
restart drops it. Each phase change is in the firmware log ("DVCC:
absorption", "top-cell regulation", "float, <reason> after N min
absorption ... , full charge", "re-bulk", "full charge due", "Full-charge
request sent / ended"; `src/charge/dvcc_log.rs`) and the phase and the last
float reason are Modbus 0xA004 / 0xA005. What a GX does with it:
dbus-systemcalc-py (master 2026-11-24) only shows the system state
"Recharge" for /Info/ChargeRequest (`delegates/systemstate.py`) and never
reads /Info/FullChargeRequest; the charging itself is up to hub4control
(closed source), most likely from the grid on an ESS. Not verified on a GX.
ESS BatteryLife, for comparison (`delegates/batterylife.py`): the dynamic SOC
limit goes down 5 % once a day at 85 % SOC and 5 % more at 95 % (not 100 %),
up 5 % each day the SOC falls to the limit, and after 24 h at the limit it
charges from the grid at 5 A.

### CCL: the lowest of

1. Cell voltage: linear 100 % → 0 % over the 200 mV below the cell OVP
   (cfg+0x1A); on the highest cell less I x R when that is in force
   (below).
2. Temperature: 0 at the charge low/high temperature alarms (cfg+0x68 /
   cfg+0x60), full current 10 °C inside them.
3. SOC taper 90-100 %: off (`soc_taper = false`; near full, the cell curve
   and float limit the current).
4. Inverter keepalive lost: 50 %, 600 s after the last 0x305 or 0x307. Only
   after one was seen, so inverters that never send them are not derated.
   (C reads no inverter frame at all: its CAN RX handlers are empty, and
   V1.43l never even enables reception; emulator 2026-12-06.) 0x35E no
   longer counts: it is a BMS's frame, and another BMS's kept a lost GX
   looking alive (emulator, 720 s).
5. The backstop on the highest cell (since 2026-12-06, below; before, C's
   curve, so DVCC never allowed more than C; the `c-limits` build keeps
   C's); on the cells less I x R while the resistance is known (below), at
   most 30 mV less.
6. The state-of-power limit (below).
7. The cold limit: a C-rate cap by the lowest cell temperature (below).
8. The top-cell curve (since 2026-12-13, `dvcc::top_cell_ccl`): the charge
   current by the highest cell's distance below the top-cell target (less
   I x R when known, as 1.), in fractions of the configured current: 100 %
   75 mV below, 25 % 50 mV below, 5 % 25 mV below, 0.5 % at the target, 0
   50 mV above, linear between. These are dbus-serialbattery's defaults
   (`CELL_VOLTAGES_WHILE_CHARGING` 3.375-3.500 V around its 3.450 V
   `MAX_CELL_VOLTAGE`), measured from our target: 45 A at 3.470 V, 9 A at
   3.495 V, ~1 A at 3.520 V on the development pack (180 A). Pylontech's
   and Victron's BMSs also lower the CCL near full but publish no curve.
   Why: with the backstop alone (0.2C 30 mV below the cell stop) a cell 60
   mV ahead went from 3.476 to 3.532 V in 80 s at 60 A (the development
   pack, 2026-12-13, a full-charge request) and the charge ended on the
   cell stop a minute into absorption; earlier that day the regulation and
   the charger cycled 0 <-> 30 A every ~90 s until a cell stop after 16
   min, and the SOC's full sync never came. While the curve binds, the tail
   is the current below half its CCL; with the curve below the tail current
   and the highest cell above absorption, a tail is a regulated one
   (`TopCellTail`: ends an everyday charge, not a due one). `dvcc_sim`: the
   highest cell 3.520-3.522 V (up to 3.531 V before), the 22 A PV swing 6.4
   A -> 0; imbalanced packs absorb longer at low current (first float up
   to ~1.5 h later).

CCL drops at once and rises at 5 A/s, but only after 30 s without another
drop (`can::limits::CCL_RISE_HOLD_SECS`, since 2026-11-28). Near the top the
curve (C's then) follows the highest cell, which moves a few mV every few seconds
(also with the balancer's rotation): the target jumped between 50 and 72 A
within half a minute, a MultiPlus followed it seconds late and the charge
current hunted between 52 and 61 A. With the hold, CCL follows the lows of
the last 30 s: lower by a few A, and steady.

### The backstop (2026-12-06)

**A deliberate difference from C.** C's charge curve is fixed: 100 % of 200
A (the 48200 board's rating, whatever the pack) up to 3420 mV, 50 % at
3450, 20 % at 3500, 0 at 3550, on voltages that ignore the config. Only the
`c-limits` build keeps it for the CCL (and C's own limit and cells-full
latch in the 100 ms pass stay in every build: `charge::cells_full`). The
default build's DVCC caps CCL with a backstop derived from the pack
(`src/charge/derating.rs` `ChargeCurve`, `BACKSTOP_POINTS`): a C-rate of the
rated capacity (cfg+0xB0) by the room below the cell stop (the ceiling
above, 3535 mV on the development pack): 1C from 100 mV below the stop down, 0.3C
at 50 mV, 0.1C at 10 mV, 0 at the stop, linear between; with no capacity
configured, of the configured current. On the development pack (290 Ah) 290 A to
3435 mV, 229 A at 3450 (C 100 A), 87 A at 3485 (C 58 A), 36 A at the
top-cell target 3520 (C 24 A), 14.5 A at 3530, 0 at 3535 (C 12 A).

It is a ceiling, not a working limiter: the configured current, the OVP
taper, the top-cell regulation and the state-of-power limit set the current
in a normal charge; the backstop binds when they misbehave near the top, or
as the fallback with no resistance believed. Why this shape (details in
`derating.rs`): 0 at the cell stop (the CCL alone never takes a cell past
it); a C-rate, because I x R per cell scales with the current per Ah (C's
percentages of 200 A gave a 100 Ah pack twice the C-rate of a 200 Ah one,
and mean nothing on a 48100 board); 1C at most (large LFP cells' maximum);
0.005C per mV where the top-cell regulation works (50 to 10 mV below the
stop): with 1C per 100 mV a MultiPlus with 3 s dead time regulating a cell
2 % ahead cycled 33 times an hour and the cell reached the stop (`dvcc_sim`
"TOP MultiPlus, +2 %"), 2 an hour with these points; and above C/20 (the
tail current) up to the state-of-power target (5 mV below the stop),
because the tail current counts only while DVCC's CCL is above it: 0.2C at
50 mV linear to 0 ended a charge with a cell 3 % ahead by the absorption
time, 1.4 h later than C's curve (`dvcc_sim` "CCL bulk 180 A, cell +3 %").

### Charge limits that allow for the cell's resistance (2026-12-06)

`src/charge/ccl.rs`; test plan and results `src/charge/CCL_TESTPLAN.md`;
Modbus 0xA009-0xA00B, 0xA060 (`REGISTERS.md`). **A deliberate difference
from C**: a curve on the raw highest cell (C's, or the backstop) cuts the
current by a voltage that under current reads high by I x R (about 1.2 mΩ per cell with its connections at
10-15 °C on the development pack: ~120 mV at 100 A), so it cut the current with the
cells far from full, and the cut current then let the cell fall back (the
hunting the 30 s rise hold damps). The voltage that matters for full is the
open-circuit one.

**The resistance and when it is believed.** The balancing learner
(`outputs::balance_learn`) measures, in 600 s windows on the plateau, the
average cell's resistance per 5 °C band and each cell's relative one;
windows during a failure, a protection, a stale AFE, a lost current reading
or an uncalibrated zero are dropped and counted, and so is a window in which
any cell bled: the whole window, for every cell (the bleed current moves
the bleeding cell's reading, and the window's sums are shared). The last
band holds everything from 35 °C up: R learned near 35 °C is used for
hotter cells, an overestimate (LFP R falls with temperature) within the
30 mV cap; the first band, from 5 °C down, an underestimate in the cold
(the correction is smaller, the safe side).
`ccl::RModel` gives each band and cell a state, and only Active data
changes a limit:

| Check | Rule | Basis |
|---|---|---|
| enough data | 9 windows in the band in this run (the learner's median of 9): after a restart the stored median counts only once 9 new windows replaced it (the backstop on the raw voltage meanwhile) | review 2026-12-06: one new window could move it 20 % |
| range | R x rated Ah within 30-1500 mΩ·Ah | EVE LF280 (AC ≤ 0.25 mΩ, 280 Ah) and LF304 (AC 0.16 ± 0.05, DC 10 s ≤ 1.2 mΩ at 25 °C, 304 Ah) datasheets: a fresh cell's AC resistance at the low end; 4 x the 25 °C DC limit (cold, busbars) at the high end |
| consistent | half the interquartile range of the kept windows ≤ 25 % of the median | real pack: 4-8 % typical |
| neighbours | not more than 15 % above the next colder band | LFP resistance falls with temperature |
| change | a median > 20 % from the value in use is used after 3 windows (the old one meanwhile, flagged); new windows are told by a wrapping per-band counter, so this works past the 255 the stored count saturates at | |
| cells | relative R within ±50 % of the average cell's (a stuck or broken reading gives -100 %) | |
| diagnostic | a cell's relative R more than max(50 µΩ, 10 % of the average) above where it was first believed: "resistance rising" (a loosening connection); no limit changes | baselines kept in the EEPROM |

The correction uses the low side (median - spread), the state of power the
high side (median + spread): each errs toward less current. A reset
(0xA00B, after a busbar repair) forgets both, and the cells' baselines, in
one step of the BMS task (the Modbus write only asks).

**The compensated curve** (mode 0 auto or 2): the backstop on max over the
cells of (cell - min(I x R_c, 30 mV, top-cell target - cell)), R_c the
band's low value plus the cell's relative R, only while charging. The
correction fades to 0 at the top-cell target (3520 mV on the development pack), so
from there up the curve is the backstop on the raw voltage. DVCC's own
taper to the cell OVP (1. above) takes the same voltage. On the raw
voltage (before 2026-12-06, and with mode 1) it starts at 3400 mV on the
development pack (OVP 3600 mV) and held the charge at ~144 A of the configured
180 A on the plateau in `dvcc_sim`; on the compensated voltage it starts
up to 30 mV of cell voltage later. The cell stop (3535 mV), the OVP and the cell high-voltage
alarm, C's cells-full latch (C's curve at 0 A, raw, 3550 mV) and the
top-cell CVL regulation stay on the raw voltage.

**The state-of-power limit** (mode 0 or 3): per cell the current that brings
it to the cell stop - 5 mV (3530 mV) once the polarization has settled:
OCV_c = cell - I x R_c (low R while charging, high while discharging: the
higher OCV), then I_max = (3530 mV - OCV_c - pending) / R_c,high, where
pending = R1(T) x I - V_rc is what the EKF's RC branch has still to add at
this current (`soc::system::POLARIZATION`, clamped 0-50 mV; the learned R
already covers the minutes after a step, so V_rc itself would count twice).
The lowest over the cells, never above the configured current, never above
the backstop at the raw voltage less the cap (from the top-cell target up:
the backstop on the raw voltage). Above the top-cell target (3520 mV), so the CVL regulation stays
the first to act; at the near-stop threshold (3525 mV), so a cell it holds
still floats after 10 min. While it binds, the tail-current rule still
counts (the cell voltage limits the current, as in CV). A change of up to
2 A is not passed on (replay: without it CCL dropped twice as often as with
C's curve, each drop holding it 30 s). It is a terminal-voltage limit: on
the plateau at 12 °C it allows ~160 A (180 A would put a 1.2 mΩ cell at
3.55 V, the alarm), so with little current it reads below the configured
current, which the old limits did not.

**The cold limit** (0xA00A, on by default): 0 below 0 °C, 0.1C at 0 °C,
0.2C at 5, 0.5C at 10, 1C from 15 °C (linear between), of the rated
capacity, by the lowest cell temperature. Generic and conservative: EVE
LF280 allows 0-55 °C and 1C from 0 to 45 °C; battery makers recommend less in
the cold (S12-300LFP: 0.2C at 0-10 °C, 0.5C at 10-35 °C). On the development pack
(alarm 2 °C, 180 A, 290 Ah) the temperature window (2. above) is lower at
every temperature, so it changes nothing there.

**Fallbacks.** Mode 1 (off), no Active band for the temperature now, a
protection or failure, a stale AFE: the backstop on the raw voltage (C's
curve before the backstop). Integer arithmetic: no input gives NaN; a
corrupt one gives the backstop on the raw voltage or 0.

### DCL: the lowest of

1. Cell voltage: linear from 2950 mV to 0 at 2750 mV (cell UV protection
   cfg+0x22 + 50 mV), so the inverter stops before the discharge MOSFET
   opens. **Held at 0** once reached, until the lowest cell is back at
   2950 mV or the pack charges (> 2 A): without the hold, the cells
   recovered as soon as the load stopped and DCL switched on and off about
   30 times at the bottom of a discharge.
2. Temperature: 0 at the discharge low/high temperature alarms (cfg+0x78 /
   cfg+0x70), full current 10 °C inside.
3. SOC taper 0-10 %: off.
4. Inverter keepalive lost: 50 %.
5. With "Under SOC protect" on (the development pack: the SOC low
   protection at 2 %): linear from 4 % above the protection plus 1 % to 0
   at the protection plus 1 % (7 % to 3 % on the development pack),
   held at 0 until the SOC is 2 % above that or the pack charges. On the
   LFP curve 2 % rests near 2.98 V, above item 1's zero point, so without
   it an inverter that followed DCL ran into the SOC protection, which
   opens the discharge MOSFET under load (pack_sim F1,
   `src/IMPROVEMENTS.md` 51). Off with the switch off (Seplos's defaults).

### DVL

cfg+0x0E (`pack_uv_alarm_mv`, 46.4 V), as C.

## Verification: `dvcc_sim`

    cargo run --release --example dvcc_sim

The simulation closes the loop. On the BMS side it uses the development pack's
config page (board dump) and C's factory defaults, and the firmware's whole
chain: the C limit function and cells-full latch (with the at-rest latch
and the V1.5D release), DVCC, `gate_limits`, the cell OV/UV protections
opening the MOSFETs, and C's balancing at 0.15 A. The cells have the fitted
R0/RC, LFP knees at both ends and ±2 mV measurement noise. The charger has a
3 s lag and cable drop; PV by day, a load at night.

Pass: no OV/UV protection, no cell high-voltage alarm, every summer day
ends, absorption ≤ 3 h, no CCL/DCL on/off cycling, < 1 Ah/day dumped by an
ESS.

| Scenario (6 days unless noted) | Highest cell | Charge ends |
|---|---|---|
| balanced | 3.500 V | tail current |
| one cell +1 % | 3.520 V | top-cell tail, then tail current (spread 146 → 10 mV) |
| one cell +3 % / +6 % (10 d) | 3.521 V | absorption time / top-cell tail (balancing at 0.15 A cannot close 3 %) |
| weak cell (−5 % capacity) | 3.520 V | absorption time, top-cell tail |
| 180 A PV, charger +0.2 V, SOC estimate −8 / +8 % | 3.520-3.521 V | as +1 % |
| factory config, +1 % | 3.472 V (alarm 3500) | top-cell tail |
| ESS solar chargers at CVL + 0.4 V, CCL ignored (+1 %, +3 %) | 3.528-3.529 V | as without |
| ESS holding the pack at CVL (discharges into the grid) | 3.521 V, 0 Ah dumped | |
| discharge to empty, 60 / 150 A | lowest 2.752 V, no UV protection, DCL to 0 once | |
| winter 20 d, weak PV / with grid on the request | 3.355 / 3.521 V | request after 14 d |

Before the fixes below, the same simulation gave, on the real config: no
charge end in 6 days for every scenario with a small imbalance, and cell
stop + C latch + 170-430 CCL on/off cycles with a cell 3-6 % ahead; on the
factory config, 6 cell high-voltage alarms.

## Background

### Victron facts this design relies on

From the GX manual (DVCC 12.4.1 / 12.6) and dbus-systemcalc-py
`delegates/dvcc.py`:

- With ESS "DC-coupled PV feed-in excess", the GX does **not** apply CCL to
  the solar chargers and runs them at CVL + 0.4 V. CVL is then the only
  control, so the top-cell regulation is the primary loop and the
  backstop in CCL the backup.
- The GX acts on BMS values every 3 s; CVL has 0.1 V resolution (rounded
  down here).
- DCL = 0 switches an inverting Multi off until DCL > 0 or the grid
  returns.
- Venus has its own GX-side top-cell control (Settings, min 3.35 V), capped
  at the BMS CVL: it can only lower ours.

### The 2026-11-25 fix

DVCC took its absorption voltage from cfg+0x16, under a field name that
said "cell OV alarm release". cfg+0x16 is the cell high-voltage **alarm**
(the names of cfg+0x04..0x22 had alarm and release swapped; renamed to C's
compares, `TYPES_AUDIT.md`). With the factory 3500 mV that happened to be
the intended absorption; on the development pack (alarm 3550 mV) it gave 56.8 V,
where none of the float rules could fire: in the closed-loop simulation the
top cell sat at 3.53 V with about 16 A for days. The old `dvcc_sim` did not
show it: it used made-up thresholds and left out the C latch and the gates.
The rework was checked against dbus-serialbattery, diyBMS v4, REC Q, Venus
OS's own `dvcc.py` and the GX DVCC manual (details in the commit message).

### What the development pack ran before

The pack did not behave like V1.43l: until 2026-11-24 it ran **V1.42d**
(2024-12-11, V11 board), an older charge logic. Identified from its Modbus
status bytes on 2026-11-24 against all seven 48200 images (V1.18b/c,
V1.30g, V1.42d, V1.43l, V1.50D V10, V1.5D):

| | V1.42d (the pack) | V1.43l (this port) | V1.5D (2025-11-18) |
|---|---|---|---|
| CCL | target 180 A (cfg+0xCC); 10 A while a charge alarm is on (0x61 & 0x11 high voltage, 0x62 & 0x05, 0x63 & 0x15, 0x64 & 0x01) or in the timed limiter; 0 A when full; runtime+0x20 moves 1 A per second toward it | stateless voltage curve: 200 A ≤ 3.42 V, 100 A at 3.45, 40 A at 3.50, 0 A ≥ 3.55 V, capped at cfg+0xCC | as V1.43l |
| "full" | runtime+0x66 bit5, set by a cell or pack OV protection (0x61 & 0x22), or SOC = 100.0 % | runtime+0xDE bit4 (the cells-full latch) | as V1.43l |
| release | SOC < cfg+0xA6 | 2 min discharge > 3 A, lowest cell < 3320 mV, or SOC < cfg+0xA6 | top cell < cfg+0x18 **and** SOC < cfg+0xA6 |

From 2026-11-24 17:45 UTC the pack ran V1.5D (V11), and OpenSeplos since.
What it did under V1.42d earlier that day: the cell high-voltage alarm
(3550 mV) at 13:46:57 started the ramp toward 10 A; the cell OV protection
(3600 mV) at 13:48:43 set 0x66 bit5 (CCL 0, charge MOSFET briefly off);
0x66 bit5 cleared at 15:43:17 at SOC 96 %. On 23 Nov it held through 54 min
of discharge above 3 A, which V1.43l would have ended after 2 min.

### Not adopted (from the comparison)

- dbus-serialbattery also re-bulks at a cell spread ≥ 80 mV: with an
  unbalanced pack (spread about 170 mV at the top) that means absorption all
  day. The 14-day long absorption covers balancing instead.
- A non-zero CCL floor near the top (REC: 1.1 A per charger): the top-cell
  regulation keeps the highest cell at 3520 mV, where the backstop still
  gives 0.125C (36 A on 290 Ah; C's curve 24 A).
