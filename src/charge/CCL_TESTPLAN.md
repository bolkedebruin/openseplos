# Charge current limit: test plan and results

What is tested: the backstop that replaced C's fixed charge curve in the
default build (`src/charge/derating.rs` `ChargeCurve`, design in
`src/comms/can/VICTRON_CVL.md` "The backstop"), and the charge limits that
allow for the cell's resistance (`src/charge/ccl.rs`, "Charge limits that
allow for the cell's resistance"): the compensated backstop (and DVCC's
OVP taper on the same voltage), the state-of-power limit, the cold C-rate
limit, and the checks that decide when the learned resistance is believed
(`ccl::RModel`, the learner `outputs::balance_learn`). Replayable: every
step below is a command in this repo; the data stays outside it.

## Data

- **batlog recordings** (`tools/batlog`): one JSON-lines file per UTC day,
  `batlog-YYYY-MM-DD.jsonl` (earlier days gzipped), on the Home Assistant
  host in the batlog container's `DATA_DIR` (`/data`, mapped to `./data` next
  to `compose.yaml`). Raw Modbus frames: FC04 0x1000 / 0x1100 and FC01
  0x1200 every second, the OpenSeplos blocks every minute (0xA060 every
  10 s since 2026-12-06).
- Copy them to a **local cache outside the repo** (e.g. `~/batlog-cache/`, or
  a scratch directory). **Never commit recordings** or anything from the
  pack beyond aggregate numbers.
- The run below used batlog 2026-11-23 .. 2026-12-02 (201 h, 719 261
  samples, 641 Ah charged, two knee charges: 24 Nov under C, 28 Nov under
  DVCC; cells 10.7-17 °C).
- The config is the development pack's page
  (`testdata/pack_config_page.bin`, 0x0803E000 as dumped): 16S, 290 Ah, 180 A, cell OVP
  3600 mV, alarm 3550, cell stop 3535, top-cell target 3520 mV; the
  backstop 290 A to 3435 mV, 87 A at 3485, 36 A at 3520, 0 at 3535.

## Commands

```sh
# 1. Unit and scenario tests (every limiter, corrupt inputs, the learner's
#    faulty inputs, the chain with DVCC and the hard stops):
cargo test-host charge::            # ccl, ccl_scenarios, dvcc, derating
cargo test-host                     # everything
cargo test-host --features c-limits # the parity build: DVCC on C's curve

# 2. Closed loop (the charger follows the CCL, the cells react):
cargo run --release --example dvcc_sim [-- -v]
#    "CCL ..." lines: C's curve on the raw voltage, the backstop on the raw
#    voltage (the fallback) and ccl (auto), same pack and supply; the other
#    scenarios run DVCC on the backstop alone.

# 3. Replay (open loop) on the recordings:
cd ~/batlog-cache && (gzcat batlog-*.jsonl.gz; cat batlog-*.jsonl) > /tmp/all.jsonl   # zcat on Linux
cargo ccl-replay --json /tmp/causal.json < /tmp/all.jsonl          # the learner starts empty
cargo ccl-replay --prime --json /tmp/primed.json < /tmp/all.jsonl  # as a pack that has learned (not restarted)
cargo ccl-replay -v < /tmp/all.jsonl | grep -v '^ '                # the learning state changes

# 4. The firmware: sizes and the other builds
env -u DEFMT_LOG cargo build-fw --release && arm-none-eabi-size target/thumbv7m-none-eabi/release/openseplos
cargo check-fw; cargo check-fw --features c-limits; cargo check-fw --features bank-can
cargo regs-equiv /tmp/new.txt       # compare with the same on the commit before: DVCC is not in it

# 5. Emulator (release ELF, the UART4 bridge): FC04 0xA060 x 0x48, FC10
#    0xA009 / 0xA00A / 0xA00B, as tools/osettings.py --ccl / --ir-mode /
#    --cold-limit / --reset-resistance do over --tcp.

# 6. Home Assistant decode, dry (no MQTT): feed ha_bms.BmsHa.on_reply a
#    synthetic 0xA060 reply, an exception reply and a version-0 block.
python3 -m py_compile tools/batlog/batlog.py tools/batlog/ha_bms.py
```

`ccl-replay` runs, once a second as the firmware: the balancing learner,
the SOC EKF (for the polarization), `ccl::Runner`, DVCC and the hard stops
(`gate_limits`), for six variants: `C` (C's curve in place of the
backstop, IR mode off, cold off: the firmware before 2026-12-06), `raw` (the
backstop on the raw voltage: IR mode off, cold off), `comp` (the compensated
backstop only), `sop` (the state of power only), `cold` (the cold limit
only), `all` (auto + cold: the default). Per charge (current above 5 A until
30 min below 2 A, at least 5 Ah) it prints the Ah each variant would have
allowed (the CCL integrated), the extra Ah where C's limit held the recorded
current (an upper bound), the Ah a variant would have cut from the recorded
current, the samples with the highest cell at or above the top-cell target
where a variant sent more than `raw` ("over@top") and more than `C`
(">C@top"), what bound `all`, the highest cell and the minutes at or above
3450 / 3500 mV. `--json`: the
charges and a row every 10 s (current, highest cell, each variant's CCL,
the limiters, the mode, R, the polarization still to come) for plots. At
the end, per sample, `all` against `raw` and `C` by the highest cell
(below 3350 / 3380 / 3400 mV): the lowest ratio and the 5th percentile,
over every sample and while charging above 2 A; the least room above the
recorded charge current below 3400 mV; and the lowest highest cell at
which `all` was below the recorded current where `raw` and `C` were not.
`--prime` runs the learner over the whole recording first and goes on
with it (an hour's gap), as a pack that learned for days without a
restart: a restored record is not believed until 9 new windows (finding
2 below), so priming by restoring it, as before 2026-12-06, would replay
a pack just restarted.

**What a replay can and cannot show.** It is open loop: the recorded
current followed the limits of the firmware that ran then. It shows what
each variant would have *sent* for the same cells and current, where it
would have allowed more or cut, and that nothing exceeds the backstop on
the raw voltage at the top. It cannot show how the cells would have moved under a higher
current, nor whether the charger had more to give (winter: the current was
mostly PV- or load-limited, C's limit held it only 24 min in 201 h). The
closed loop is `dvcc_sim` (a model pack) and, finally, the pack itself.

## Acceptance criteria

1. **Nothing above the backstop on the raw voltage near the top**:
   `over@top` = 0 for every variant but `C` and every charge (by
   construction: the correction fades to 0 at the top-cell target, the state
   of power is capped there by the backstop on the raw voltage).
2. **No CCL during a protection**: CCL 0 with any protection or failure,
   the cells-full latch, a stale AFE (`ccl_scenarios::protection_gives_zero`,
   `can::limits` tests); no correction then (mode raw).
3. **High current on the plateau**: the compensated limit >= the raw one
   (`ccl::tests`, `ccl_scenarios::high_current_bulk`: 100 A 153 -> 180 A,
   150 A 107 -> 135 A); in `dvcc_sim` the time the CCL held the charge
   below what the supply, CVL and the configured current allowed (highest
   OCV below 3.40 V) no longer than with C's curve, and the first float no
   later. The state of power may be below the raw limit on the plateau where
   the predicted settled terminal voltage at the raw limit is above its
   target (3530 mV): that is its purpose.
4. **Cold**: 0 below 0 °C, 0.1C / 0.2C / 0.5C / none at 0 / 5 / 10 / 15 °C of
   the rated capacity (`ccl::tests::cold_limit`, `ccl_scenarios::cold_pack`).
5. **Corrupt inputs never raise the limit**: any polarization, zero, tiny or
   huge resistance, no cells, NaN from the EKF: the backstop on the raw
   voltage or less, never above the configured current, never above the
   backstop 30 mV lower, 0 from the cell stop up (`ccl::tests::corrupt_inputs`
   sweeps 0-3700 mV x -200..200 A; from 0 since a highest cell of 1-29 mV
   underflowed the cap's envelope, finding 3). The randomized property
   (`ccl_scenarios::random_never_above_the_backstop`, 200 000 cases, a
   fixed seed: cells 3300-3660 mV, -100..300 A, any learned R, spread and
   relative R per cell, any polarization word, through the runner and
   DVCC): from the top-cell target up DVCC's target never above the one on
   the raw voltage (the backstop; C's curve in `c-limits`), below it never
   above the one on the cells 30 mV lower.
6. **Learner faults** (`ccl_scenarios`): a 20 mV cell offset is not
   resistance; a 10 % current gain error scales R by 1/1.1 and stays
   believed (the correction stays within 30 mV); a stuck cell is Rejected
   (relative R -100 %); windows split between 0.5 and 1.5 mΩ make the band
   Rejected (inconsistent) and the limit the backstop on the raw voltage; a
   band that jumps
   1.0 -> 1.6 mΩ keeps the old value 2 windows after the learner's median
   moved, flagged "changed fast"; windows during a protection, and windows
   in which any cell bled (the whole window, every cell), are dropped and
   counted.
7. **No more CCL drops near the current** than with C's curve (each drop
   holds DVCC's CCL 30 s).
8. The `c-limits` and `bank-can` builds compile; `regs-equiv` identical
   (DVCC and `ccl` are not in the 100 ms pass); flash well inside 212 KB.
9. **The backstop** (`derating::tests::backstop_shape`,
   `dvcc::tests::test_dvcc_never_above_the_backstop`,
   `can::limits::tests::dvcc_backstop_from_the_pack`): DVCC's CCL never above
   it on the raw highest cell and 0 from the cell stop up; never rising with
   the voltage; a C-rate of the rated capacity (100 / 200 / 290 Ah: 30 / 60 /
   87 A 50 mV below the stop), whatever the configured current (a 48100
   board's 100 A changes only the configured maximum); the configured
   current with no capacity; `c-limits` keeps C's curve
   (`dvcc_c_curve_in_the_parity_build`, `test_dvcc_never_above_c_curve`).
   In `dvcc_sim` on the backstop alone (every scenario but the "CCL" ones):
   no OVP, no alarm, every day ends, the top-cell regulation settles (fewer
   than 20 CVL cycles an hour, a median swing below 10 A, no cell stop) as
   with C's curve.
10. **The review of 2026-12-06** (each a host test that failed before the
    fix):
    - *Window counts* (finding 1): a band past 255 windows (the stored u8
      count saturates; the development pack's 10-15 °C band in ~2 weeks) still
      takes each new window: a jump is held and flagged, then followed
      (`ccl_scenarios::a_saturated_band_still_follows`).
    - *Restart* (finding 2): after a restore the band and the cells stay
      Learning (the backstop on the raw voltage) until 9 windows of this
      run are in, also for a record without the spread
      (`a_restart_relearns_before_it_is_believed`).
    - *Tiny cells* (finding 3): criterion 5.
    - *Reset race* (finding 4): a CAN step between the Modbus write 0xA00B
      and the BMS task's pass takes no old relative R as a baseline
      (`a_reset_forgets_the_baselines_too`).
    - *EEPROM write failure* (finding 5): tried again at the next pass
      (`ccl::tests::a_failed_save_is_tried_again`).
    - *Current/voltage skew* (finding 6, `current_and_voltage_skew`; no
      fix, see the results): the BMS's own filters every 100 ms (the 2 s
      current mean, the pack state, the cell chain's step limits), the
      runner every second, over steps from rest, down, and from discharge
      to charge, at OCV 3400 mV and 1 mΩ.

## Results (2026-12-06: the backstop, then the review's fixes)

The first run (C's curve as the cap, commit 49573fd) is in git history;
its numbers are the "C" column / variant here. The whole plan was run
again after the review's fixes (criterion 10) but for the emulator: the
host tests, the builds, `regs-equiv`, `dvcc_sim` (unchanged: its model
pack's learner report has its 9 windows), the causal replay (unchanged,
line for line), the primed replay (changed: see below) and the `ha_bms`
dry decode (a 0xA060 block, an exception reply with a bad CRC, now kept,
and with a good one, a version-0 block, a block with a bad CRC).

### Host tests and builds

| Check | Result |
|---|---|
| `cargo test-host` | 760 passed (754 with the backstop; the review: `a_saturated_band_still_follows`, `a_restart_relearns_before_it_is_believed`, `a_reset_forgets_the_baselines_too`, `a_failed_save_is_tried_again`, `current_and_voltage_skew`, `random_never_above_the_backstop`; `corrupt_inputs` from 0 mV) |
| `cargo test-host --features c-limits` | 758 passed (the default build's backstop tests and `high_current_bulk` off, `dvcc_c_curve_in_the_parity_build` on) |
| `check-fw`, `--features c-limits`, `--features bank-can` | clean |
| `regs-equiv` (default passes) | identical to 49573fd and to 5b9dd9b (the backstop) |
| release size | text 209 684 + data 1 328 = 211 012 of 217 088 B (5.9 KB free); with the backstop 210 612 (248 B more than with C's curve); the review's fixes 400 B (the window counters 608, the cells' range once a step -208) |
| `random_never_above_the_backstop` | 200 000 cases, 0.1 s (`test-host`), default and `c-limits` |
| `current_and_voltage_skew` | state of power above the true OCV's: rt+0x02 at most 18.1 A for 1 s (where the current turns from discharge to charge; the cell chain holds the voltage back while the pack state is idle), the correction never beyond the I x R in the cell seen; rt+0x8B (the review's proposal) 49.7 A and the full 30 mV. The runner keeps rt+0x02 |

### `dvcc_sim` (closed loop, 3 days from 30 % SOC, model pack 0.58 mΩ)

| Scenario | C's curve raw: first float / held | backstop raw: first float / held | ccl (auto): first float / held | max cell (C / backstop / ccl) | pass |
|---|---|---|---|---|---|
| 180 A PV, cell +1 % | 11.36 h / 7721 s | 11.14 h / 7687 s | 11.15 h / 5378 s | 3.525 / 3.526 / 3.527 V | ok |
| 120 A PV | 11.79 h / 103 s | 11.81 h / 44 s | 11.73 h / 0 s | 3.525 / 3.525 / 3.526 V | ok |
| 180 A, cell +3 % | 10.20 h / 7727 s | 10.18 h / 7708 s | 10.12 h / 5332 s | 3.526 / 3.528 / 3.528 V | ok |
| 180 A, measured MultiPlus, +2 % (R1 1.3 mΩ) | 13.32 h / 33289 s | 12.88 h / 30275 s | 10.67 h / 5581 s | 3.528 / 3.537 / 3.530 V | ok |
| 180 A at 12 °C | 11.36 h / 7721 s | 11.14 h / 7687 s | 11.15 h / 5378 s | 3.525 / 3.526 / 3.527 V | ok |
| 180 A at 6 °C (the temperature window binds) | 13.54 h / 37974 s | 12.70 h / 37981 s | 13.54 h / 37974 s | 3.526 / 3.527 / 3.526 V | ok |

What held the charge below 3.40 V OCV (s; ccl): 180 A PV OVP taper 2918,
ramp 2460, the curve 0 (with C's curve as the cap: 2886 / 2470 / 25);
measured MultiPlus OVP taper 921, the curve 43, SoP 136, ramp 4481 (C's:
143 / 3599 / 2098 / 23488). On the backstop alone the OVP taper replaces
C's curve as the working limiter (measured MultiPlus: OVP taper 2606, the
curve 2446; C's curve 5128). The ccl first float is 0 to 2.65 h earlier
than with C's curve, never later.

No OVP, no alarm, every day ends in float in every scenario, the other 23
(summer, factory config, ESS, TOP regulation, discharge, winter) on the
backstop alone included. Differences from C's curve there: the highest
cell 0-5 mV higher (TOP MultiPlus +1 % 3.530 V, measured MP +2 % 3.531 V;
the backstop allows 36 A at the 3520 mV target against C's 24 A), the TOP
scenarios 1-2 CVL cycles an hour (C 1-2), "TOP PV 22 A, +1 %" ends in 0.1 h
of absorption instead of 0.6 h (median swing 6.4 A over those minutes),
and the ESS MPPT scenarios count 4 and 6 CCL on/off (C 0): the MPPTs ignore
CCL there, so the cells reach the stop, where the backstop is 0 and C's
curve still 12 A.

The shape was chosen on these scenarios. A single linear taper (1C at 100
mV below the stop to 0 at it) failed two: "TOP MultiPlus, +2 %" (33 CVL
cycles an hour, 12.7 A swing, the cell to the stop: its 2.9 A/mV at the
target against C's 0.8 A/mV fights the inverter's voltage loop) and "CCL
bulk 180 A, cell +3 %" with ccl (first float 1.4 h later: below C/20 at the
regulated cell, so the tail current did not count). 1C / 0.2C at 50 mV / 0
passed the first, failed the second; 1C / 0.3C at 50 mV / 0.1C at 10 mV / 0
passes all.

### Replay, batlog 23 Nov - 2 Dec 2026

The learner as in the first run (10-15 °C 1.189 mΩ ± 0.085, 15-20 °C
0.896 mΩ ± 0.083, both Active). Columns: Ah charged, highest cell, minutes
at or above 3450 / 3500 mV, minutes C's limit held the recorded current, Ah
allowed (C / raw / comp / sop / cold / all), extra Ah where C held (raw /
comp / sop / all), Ah cut from the recorded current (raw / comp / sop /
all), over@top (max over the variants but C), >C@top (raw / all).

**Primed** (the learner as after these days, and running on). Since the
review's fixes the primed learner goes on instead of being restored from
its record: the restored one ran into findings 1 and 2 (after the
restore, medians of 1-8 windows with the stored spread; at the end, the
10-15 °C band past 255 windows, frozen). With the full window history
the band's spread is wider early on (R 1045-1249 µΩ against 1033-1203 at
the first charge) and the state of power lower: `all` 33 404 Ah allowed
against 34 453, the state of power binding 3712 min against 1233
(mostly at rest and in discharge on the plateau, where it reads below
the configured 180 A). Against the recorded current nothing changes:
the same extra and cut Ah, over@top 0.

| Charge | Ah | Highest mV | >=3450/3500 min | C held min | allowed Ah | extra Ah | cut Ah | over@top | >C@top |
|---|---|---|---|---|---|---|---|---|---|
| 1 (24 Nov, C, OVP) | 95 | 3601 | 27 / 10 | 5 | 675 / 691 / 731 / 426 / 691 / 426 | 0 / 0 / 0 / 0 | 0.1 / 0.1 / 0.1 / 0.1 | 0 | 50 / 0 |
| 2 | 104 | 3410 | 0 / 0 | 0 | 1088 / 1088 / 1092 / 872 / 1088 / 872 | 0 | 0 | 0 | 0 |
| 3 | 69 | 3404 | 0 / 0 | 0 | 924 / 924 / 925 / 774 / 924 / 774 | 0 | 0 | 0 | 0 |
| 4 | 112 | 3412 | 0 / 0 | 0 | 1052 / 1052 / 1058 / 858 / 1052 / 858 | 0 | 0 | 0 | 0 |
| 5 (28 Nov, DVCC, knee) | 137 | 3535 | 39 / 8 | 19 | 447 / 474 / 531 / 438 / 474 / 439 | 7.4 / 16.8 / 7.9 / 7.9 | 0.1 / 0.1 / 0.1 / 0.1 | 0 | 25 / 25 |
| 6 | 15 | 3538 | 25 / 6 | 1 | 288 / 300 / 302 / 283 / 300 / 283 | 0.1 / 0.1 / 0 / 0 | 0 | 0 | 42 / 32 |
| 7 | 25 | 3332 | 0 / 0 | 0 | 1125 (all) | 0 | 0 | 0 | 0 |
| 8 | 7 | 3366 | 0 / 0 | 0 | 340 / 340 / 340 / 326 / 340 / 326 | 0 | 0 | 0 | 0 |
| 9 | 45 | 3398 | 0 / 0 | 0 | 766 / 766 / 766 / 648 / 766 / 648 | 0 | 0 | 0 | 0 |
| 10 | 12 | 3440 | 0 / 0 | 0 | 118 / 119 / 124 / 109 / 119 / 109 | 0 | 0 | 0 | 0 |
| 11 | 11 | 3359 | 0 / 0 | 0 | 479 / 479 / 479 / 424 / 479 / 424 | 0 | 0 | 0 | 0 |
| all 201 h | 641 | 3601 | 123 / 29 | 24 | 35436 / 35512 / 35625 / 33404 / 35512 / 33404 | 7.5 / 16.8 / 8.0 / 8.0 | 0.3 (each) | 0 | 180 / 68 |

**Causal** (the learner starts empty): the same where a band was Active;
charge 1 and 6 on the backstop on the raw voltage throughout (`all` = `raw`:
691 and 300 Ah), charge 5 0.5 h with the correction (474 Ah); all 201 h:
allowed 35436 / 35512 / 35535 / 33826 / 35512 / 33826 Ah, extra 7.5 Ah
each, cut 0.3 Ah each, over@top 0, >C@top 180.

**What bound `all`** (minutes; C's curve as the cap / the backstop; the
primed rows then / after the review's fixes, the primed learner running
on):

| | configured | OVP taper | temperature | the curve, raw | the curve, compensated | SoP | hard stop | ramp |
|---|---|---|---|---|---|---|---|---|
| primed, 201 h | 7977 / 7977 / 5466 | 0 / 0 / 0 | 1834 / 1834 / 1826 | 14 / 5 / 5 | 4 / 0 / 0 | 1213 / 1233 / 3712 | 1 / 2 / 2 | 1033 / 1024 / 1064 |
| primed, charge 1 | - | 0 / 0 / 0 | - | 4 / 5 / 5 | - | 126 / 124 / 129 | - | 135 / 135 / 130 |
| primed, charge 5 | 34 / 34 / 12 | - | 1 / 1 / 1 | 0 / 0 / 0 | 2 / 0 / - | 26 / 28 / 32 | 0 / 0 / 0 | 130 / 129 / 148 |
| primed, charge 6 | 70 / 70 / 70 | - | - | 3 / 0 / 0 | 0 / - / - | 19 / 24 / 24 | - / 0 / 0 | 24 / 22 / 23 |
| causal, 201 h | 5632 / 5632 | 126 / 166 | 1854 / 1854 | 65 / 23 | - | 3397 / 3397 | 1 / 2 | 1001 / 1002 |
| causal, charge 1 | 3 / 3 | 79 / 95 | 28 / 28 | 26 / 10 | - | - | - | 129 / 129 |
| causal, charge 5 | 50 / 50 | 10 / 17 | 1 / 1 | 14 / 5 | - | 4 / 4 | - / 0 | 115 / 116 |
| causal, charge 6 | 70 / 70 | 8 / 14 | - | 10 / 4 | - | - | - / 0 | 28 / 28 |

**Reading it.** Against the criteria: 1 holds (over@top 0 for every
variant but `C`, which is above the backstop at the very top: 0 at 3535 mV
where C still gives 12 A); 3 holds for the compensated backstop (comp >=
raw in every charge); 9 holds. The backstop binds a third as long as C's
curve did (primed 5 min against 18, causal 23 against 65): where C's curve
bound, the OVP taper (the configured current's share, from 3400 mV) now
binds, the backstop only in the last ~20 mV. The backstop is above C's
curve in the knee and up to ~3528 mV (`>C@top`: 180 samples at or above
the top-cell target where the CCL sent was above C's) and below it from
there to the stop; the 0.3 Ah "cut" is recorded current at the very top
(charges 1 and 5), where the backstop goes to 0 at the cell stop and C's
curve did not. In the one
charge where C's limit held the current (28 Nov) `all` would have allowed
7.9 Ah more (6.8 with C's curve as the cap), the backstop alone 7.4.

**Per sample** (`ccl-replay`'s last lines): the CCL `all` sent against
`raw` (the backstop on the raw voltage), by the highest cell. Below 3400
mV `raw` and `C` are the same (both at the configured 180 A there), so
the ratios are against either.

| | highest cell | every sample: lowest / 5th percentile | charging > 2 A: lowest / 5th percentile (samples) |
|---|---|---|---|
| causal | < 3350 mV | 0.63 / 0.87 | 0.70 / 0.76 (43 106) |
| causal | < 3380 mV | 0.62 / 0.87 | 0.62 / 0.74 (73 963) |
| causal | < 3400 mV | 0.60 / 0.82 | 0.60 / 0.70 (100 260) |
| primed | < 3350 mV | 0.60 / 0.87 | 0.70 / 0.76 |
| primed | < 3380 mV | 0.44 / 0.87 | 0.59 / 0.74 |
| primed | < 3400 mV | 0.44 / 0.79 | 0.48 / 0.68 |

What is below `raw` there is the state of power: a terminal-voltage limit
(criterion 3), down to 0.44 of 180 A (79 A) on the plateau in the primed
run. It never came near the recorded current on the plateau: at least
72.1 A of room above it while charging below 3400 mV (both runs). `all`
cut the recorded current where `raw` and `C` did not only from a highest
cell of 3528 mV (primed; causal never), above the top-cell target; the
0.3 Ah cut in the tables is at the very top, where the backstop cut it
too.
## 2026-12-07: each window scaled to its band's centre temperature

`outputs::balance_learn` scales each window's average-cell resistance to
its band's centre temperature (5 % per °C, within the band) before it
enters the band's median (for the SOH's resistance growth, `src/soc/SOH.md`).
The band's median, the charge limit's input, moves with it. Replay of the
batlog 23 Nov - 6 Dec 2026 (300 h, 672 Ah charged, 11 charges of 5 Ah or
more), before / after:

| | before | after |
|---|---|---|
| `learn-replay`: 10-15 °C (161 windows) | 1189 µΩ ± 85 | 1272 µΩ ± 78 |
| `learn-replay`: 15-20 °C (34 windows) | 896 µΩ ± 83 | 802 µΩ ± 77 |
| causal: `all` allowed, Ah | 48 868 | 48 699 (-0.35 %) |
| causal: extra / cut Ah, over@top, >C@top | 7.5 / 0.3, 0, 180 | 7.5 / 0.3, 0, 180 |
| causal: what bound `all`, min (configured, SoP) | 5632, 9236 | 8060, 6785 |
| causal: charging below 3400 mV, `all` / `raw` lowest, 5th pct | 0.60 / 0.71 | 0.59 / 0.69 |
| primed: `all` allowed, Ah | 48 446 | 48 243 (-0.4 %) |
| primed: extra / cut Ah, over@top, >C@top | 8.0 / 0.3, 0, 68 | 8.7 / 0.3, 0, 53 |
| primed: charging below 3400 mV, `all` / `raw` lowest, 5th pct | 0.48 / 0.70 | 0.45 / 0.68 |
| least room above the recorded current below 3400 mV | 72.1 A | 69.4 A |
| `all` cut the recorded current (where `raw` and C did not) from | 3528 mV (primed) | 3524 mV (primed) |

Per charge (causal, `all` allowed Ah): 2: 872 -> 877, 3: 774 -> 751, 4: 858
-> 849, 5: 474 -> 472, 8: 326 -> 310, 9: 648 -> 655, 10: 109 -> 117, 11: 966
-> 1057; 1, 6 and 7 unchanged. The windows of this winter sat at the warm
edge of 10-15 °C and the cold edge of 15-20 °C: the colder band reads 7 %
higher, the warmer 10 % lower, and the state of power follows (lower in the
cold band, higher in the warm one). Criteria 1, 3 and 9 hold as before:
over@top 0 for every variant but `C`, comp >= raw in every charge, the
backstop untouched. `cargo test-host` (the charge limit's scenarios
included) passes unchanged but for the learner's own expected value (900
µΩ at 13 °C is 922 at the band's centre).

## Not covered yet

- The pack itself (closed loop with the real MultiPlus and cells); a summer
  knee charge at high current with the bands Active.
- The learner's absolute resistance per cell (only the average cell's per
  band and the relative per cell are learned): a cell's R is their sum.
- Cell temperature gradients (the band is by the mean, the cold limit by
  the lowest sensor).
