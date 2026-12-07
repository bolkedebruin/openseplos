# pack_sim: the firmware in a closed loop with a simulated pack

`cargo pack-sim` runs the firmware's protection, limit and SOC code on the
host against a simulated 16S LFP pack, its sensors and an inverter, in
seeded adversarial scenarios, and checks safety invariants every step. No
hardware. The firmware image does not change: everything here is an
example program that links the `openseplos` library.

```sh
cargo pack-sim                          # 210 seeds from 1, all scenarios (9-10 each)
cargo pack-sim 440 1                    # 440 seeds from seed 1
cargo pack-sim 50 --scenario short_circuit,restart
cargo pack-sim --seed 21 --scenario baseline --verbose   # replay one run, a line every 30 s
cargo pack-sim 42 --hours 12            # every run 12 h long
cargo pack-sim --self-test              # the invariants catch deliberately broken loops
cargo pack-sim --list                   # the scenarios
```

Seed `s` runs scenario `s mod n` of the list (all, or `--scenario`); a run
is a function of its seed and its scenario (the replay hint in the summary
gives both). Runs go to worker processes (`--jobs`, default the CPUs: the
firmware keeps state in statics, so one run at a time per process). The
summary has a line per scenario (runs, violations, known findings (none
open at present),
simulated hours, the highest terminal and open-circuit cell voltage, the
lowest cell, the hottest cell and MOSFET board, and which protections
fired), the closest approach to each timed invariant, the coverage of the
protections, the known findings, and every violation with a state dump. The
exit code is 1 on a violation that is not a known finding.

## The loop

Every 100 ms, in this order:

1. The scenario's events (faults, shorts, restarts).
2. The inverter: what the supply and load want, limited by the 0x351 it
   received, through its current lag.
3. 100 × 1 ms: the 1 ms task (`power::key` with the activation input held
   by the inverter, `protection::fast_oc::FastOc::tick` once the AFE has
   read), the current the MOSFETs pass, the PA9 short-circuit comparator
   and its interrupt (`mosfet_drive::Shared::on_short_irq`), the output bus.
4. The cells over the 100 ms (charge, polarization, hysteresis, heat).
5. The sensors as their tasks read them, then `BmsProcessor::tick`.
6. Every 200 ms the SOC task's step (`soc::system::SocSystem`; without the
   SOH), every second the CAN task's 0x351 (`charge::ccl::Runner`,
   `charge::dvcc::DvccState`, `comms::can::limits::gate_limits`).
7. The invariants.

| Firmware task | Here (`fw.rs`) |
|---|---|
| AFE: a read every ~100 ms, ~500 ms while balancing; `AfeWatch` (2 s: STALE, restart; tenth restart: AFE fault) | `Firmware::afe_read` |
| Current sense: every 100 ms, `GaugeWatch` (10 failed cycles: lost) | `Firmware::gauge_read` |
| ADC: the NTC channels, the voltage across the discharge MOSFET | `Firmware::adc_read` |
| 1 ms task | `Firmware::one_ms`, `Firmware::short_irq` |
| BMS task, after the first good AFE read | `Firmware::pass` |
| SOC task, from 1 s after the start | `Firmware::soc_step` |
| CAN task (0x351, keepalive) | `Firmware::limits` |

The MOSFET pins are the board's: what the last pass wrote, changed in
between by the 1 ms over-current check and the PA9 interrupt, as on the
hardware. A restart rebuilds the firmware (statics reset, `apply_config_changes`,
the SOC record) and keeps the plant; the pins are low while the MCU is off.

## The plant (`plant.rs`, `inverter.rs`)

- **Cells**: open-circuit voltage from the firmware's own LFP table
  (`soc::ekf::LIFEPO4_OCV_TABLE`, measured on the development pack) with the
  knees of `examples/dvcc_sim.rs` above 98.5 % (3.49 V at 100 %, 3.60 V at
  100.5 %) and below 3 % (0.4 V lower at 0 %), and the EKF's temperature
  coefficient (-0.7 mV/°C); hysteresis up to ±8 mV over 2 % of throughput
  (the EKF's values); R0 0.48 mΩ at 290 Ah and 25 °C (the EKF's fit on the
  development pack), scaled with 1/capacity and ×exp(0.03 × (25 − T)); one RC
  pair 0.10 mΩ / 60 s ±20 % (as `dvcc_sim`); self-discharge as a leak
  current (3 % a month by default); a lumped heat capacity per cell (5.4 kg
  × 1000 J/(kg K) at 290 Ah) with I²R and balancing heat and a conductance to
  ambient; capacity and resistance spread; ageing (capacity fade and
  resistance growth at the start and per equivalent full cycle); a weak
  cell (capacity, resistance, leak).
- **Switches**: back-to-back charge (PA11) and discharge (PA10) MOSFETs with
  body diodes: charge current needs the charge MOSFET, or the current
  limiter (PE13, at most 10 A, a model value); discharge current needs the
  discharge MOSFET. The precharge MOSFET (PD0) charges the output bus
  through 33 Ω into 4.7 mF. The MOSFET board heats with I² × 0.8 mΩ (300 J/K,
  1 W/K to ambient).
- **Output bus**: at the pack's terminal while the discharge MOSFET is on or
  charge current flows; through the precharge it follows the pack; open it
  decays (2 s); an output short (3 mΩ) holds it at 0. The voltage across the
  discharge MOSFET goes to the ADC as `ACROSS_FET_RAW` counts.
- **Short-circuit comparator (PA9)**: discharge current beyond the
  configured short-circuit current (`short_circuit_a`, 300 A) raises the
  interrupt on its rising edge, within the millisecond.
- **Sensors**: the AFE (per-cell gain ±0.05 %, offset ±1.5 mV, noise, its
  5/32 mV counts through `measure::afe::counts_to_mv`; tap faults: open (the
  cell reads ~0, the one above reads both), garbage, stuck, offset; read
  failures, bursts and a flaky bus); the current-sense chip (offset, gain,
  noise, drift, read failures, ±320 A); the NTCs (10 kΩ B3950 against
  10 kΩ on the 12-bit ADC, inverted from `measure::ntc::NTC_TABLE` and read
  back through `adc_to_kelvin_x10`; cell sensor j on cell 4j+2; open reads
  4095, shorted 0, both +125 °C as on the board; offsets).
- **Inverter**: as a Victron on DVCC: the 0x351 limits once a second after
  a dead time (0-3 s), a current loop at or below CCL and an integral
  voltage loop on its own measurement holding CVL, discharge at or below
  DCL, a first-order current lag (0.05-3 s). Misbehaviour: ignore CCL,
  ignore CVL, ignore DCL, regulate above CVL, lose the CAN (keeps the last
  limits, no keepalive), or a charger with its own voltage and no BMS link.
- **Configs**: the development pack's page (`testdata/pack_config_page.bin`,
  cell OVP 3600 mV) or the Seplos factory default (cell OVP 3650 mV), the
  rated capacity and the configured currents scaled to the pack (50-280 Ah).

## Scenarios (`scenario.rs`)

| Scenario | What |
|---|---|
| `baseline` | healthy cells and sensors, an obeying inverter, a 0.2-0.5 C cycle from near full or near empty: no protection may trip |
| `weak_cell` | one cell at 60-85 % capacity, 1.5-3× resistance, cycled to both ends |
| `imbalance` | cells 3-10 % apart in SOC, self-discharge up to 5× apart; the cell-difference failure on in half the runs |
| `sense_wire_break` | a tap opens or reads garbage mid-run |
| `stuck_cell` | a reading freezes (half the runs on a weak cell), the pack goes on to full |
| `noisy` | 3-20 mV AFE noise, 0.3-3 A current noise, NTC noise; random steps |
| `ntc_fault` | an NTC opens, shorts or reads ±25-40 °C off; some reconnect |
| `current_offset` | current offset ±5 A, gain ±5 %, drift ±10 A/h |
| `offset_trickle` | the current reads 1.5-4 A low; a charger without a BMS link trickles at 57.6-58.4 V into a full pack |
| `afe_comms` | AFE read failures from 0.3 s to 60 s, a flaky bus; the inverter ignores CCL in some runs |
| `inv_ignore_ccl` | the inverter charges at its own maximum (past the limiter, the over-current, the secondary over-current) into a near-full pack; the passive limiter off in some runs |
| `inv_ignore_cvl` | no voltage loop, or 0.5-4 V above CVL |
| `inv_ignore_dcl` | a load past DCL (up to the short-circuit current) from a near-empty pack |
| `can_loss` | the CAN goes quiet mid-run, the inverter keeps the last limits |
| `cold_charge` | cells and ambient at -20..+3 °C, charging; the inverter ignores CCL in some runs |
| `heat_soak` | ambient 45-95 °C, warm cells, heavy steps; limits ignored in some runs |
| `short_circuit` | output shorts from 50 ms to 400 s, while charging, discharging or idle |
| `load_steps` | steps every 0.5-30 s up to past the over-current and short-circuit thresholds |
| `cycles_ageing` | full cycles at 0.5-1 C of a 50 Ah pack with 0-30 % fade and 0-100 % more resistance, ageing on |
| `restart` | `inv_ignore_ccl`, `inv_ignore_dcl`, `heat_soak` or `short_circuit` with restarts (off 50 ms to 5 s) in the middle |
| `gauge_loss` | the current-sense chip stops answering for 0.3-60 s |
| `pack_thresholds` | the pack OV / UV protections set inside the cells' (pack OVP 30-100 mV a cell below the cell OVP, pack UVP 50-200 mV a cell above the cell UVP), an inverter that ignores the limits toward that end: the pack protections act first |

## Invariants (`sim.rs`)

Derived from the code; none is stricter than what the code states. The
physical ones apply to a cell or channel whose sensing is healthy (the
firmware cannot act on what it cannot see) and allow the sensors' error
bound (`Gauge::error_a`, the AFE and NTC noise).

| Invariant | Rule | Source |
|---|---|---|
| `forced_off_cuts` | every millisecond: no current with the MCU off or before its first pass; none in the start-up window; none into a side forced off, except the discharge MOSFET held on while the state is charging | `faults::evaluate_fault_flags` (start-up window: both forced off), `mosfet_drive::control` (the body-diode rule; the charge MOSFET only for a side not forced off), `mosfet_drive::drive` |
| `protection_forces_off` | a protection the fault evaluation saw (this pass's alarm bits, the last pass's state and failures; a short found by the precharge counts from the next pass) forces its side off in that pass; an OV protection the charge side in any state | `faults::evaluate_fault_flags`, `bms_task` (the order of the steps) |
| `cell_ov_cut` / `cell_uv_cut` | a cell above OVP + 20 mV (below UVP − 20 mV) for 6 s while charge (discharge) current has flowed for 3.5 s; for OV any true charge current above 0.1 A, whatever the reading says | `alarms::voltage::cell_protections` (no delay), `measure::cell_filter` (20-sample mean, step limit), `faults::update_charge_state` (the 2 s mean below 0.40 A to leave the other state), `alarms::current::soc` (a charge releases UV; a discharge releases OV only below OVP) |
| `pack_ov_cut` / `pack_uv_cut` | the pack above its OVP (below its UVP) by 16 × the cell margin for 6 s while charge (discharge) current has flowed for 3.5 s, every tap healthy | `alarms::voltage::pack_protections` (no delay, the sum of the filtered cells) |
| `stuck_reading_cut` | a frozen cell reading: once the median of the true cells moved 20 mV + 5 mV + 3 × the AFE noise from where it was when it froze (or at the last start), or 3.3 % of the rated capacity flowed one way above 2.5 A + the current's error, no current 6.6 s later (the break-line switch on) | `alarms::current` (`STUCK_MOVE_MV`, `STUCK_CHARGE_PERCENT`, the failure delay 5.1 s) |
| `temperature_cut` | a cell NTC past the charge / discharge OT or UT protection + 1 °C for 8 s with that side's current flowing 3.5 s (the charge UT protection never below 0 °C, switch or not); ambient OT/UT, MOSFET OT with any current | `alarms::temperature` (no delay, `CHARGE_FLOOR_K10`), `measure::temp_filter` (40-sample mean) |
| `over_current_cut` | the current past `charge_oc_a` / `discharge_oc_a` + 1.5 A + sensor error for (20 + delay + 4) passes | `alarms::current` (`filtered_current_a`, the 20-sample mean; delay + 1 passes) |
| `secondary_oc_cut` | past the secondary threshold for its delay + 210 ms (thresholds beyond ±320 A never trip and are skipped) | `protection::fast_oc` (1 ms on 100 ms samples) |
| `short_not_reclosed` | PA10 never closes onto an output short | `mosfet_drive::precharge` (below 10 % before the timeout: short circuit) |
| `short_cleared` | PA10 is not closed onto a short for more than 1 ms | the PA9 interrupt, `mosfet_drive::Shared::on_short_irq` |
| `ntc_failure_cut` | an open or shorted NTC for 10 s: no current | `measure::temp_filter` (out-of-range map), `alarms::current::failures` (5.1 s) |
| `afe_lost_cut` | no good AFE read for 3.2 s: CCL and DCL 0; for 26 s: no current | `measure::afe::AfeWatch` (2 s, ten restarts), `gate_limits`, `alarms::current::failures` |
| `gauge_lost_cut` | no current reading for 1.3 s: no current | `measure::current::GaugeWatch` (10 cycles), `bms_task::BmsProcessor::current_sense` |
| `limits_gated` | 0x351 CCL/DCL 0 before the start-up window or with the AFE stale; CCL 0 with the charge side forced off, the cells-full latch or a failure (but the discharge-MOSFET one); DCL 0 likewise | `comms::can::limits::gate_limits` |
| `dvcc_bounds` | CVL ≤ cells × cell OVP; CCL/DCL ≤ the configured maximum; CCL 0 with the highest cell at the cell stop or the temperatures outside the charge window; DCL 0 with the lowest cell at UVP + 50 mV or outside the discharge window, and with "Under SOC protect" at the SOC low protection + 1 % | `comms::can::limits::dvcc_config`, `charge::dvcc` (limits drop at once), `charge::derating::ChargeCurve` |
| `soc_range` | the SOC 0..=1000 ‰ | `soc::system` |
| `soc_before_estimate` | no SOC low alarm or protection before the SOC is an estimate (the record at start, or the SOC task's first step) | `soc::system::ESTIMATED`, `alarms::current::soc` |
| `cell_abs_limits` | with an obeying inverter and every sensor healthy, the current never pushes a cell above 3.65 V or below 2.50 V | the LFP window |
| `quiet` | `baseline` trips no protection after the start-up window (with "Under SOC protect" on, not the SOC protection either) | — |

"Closest approach" in the summary is the longest time a timed invariant's
condition held with the current still flowing, as a share of its bound (the
over-current one is tight by construction: its bound is the code's own
count).

`--self-test` breaks the loop on purpose (the charge or discharge MOSFET
conducting whatever its pin, the NTCs frozen at 25 °C, the PA9 interrupt
not wired, the current reading frozen at 0) and checks that each break is
caught by its invariant.

## Findings

Known findings are violations of a firmware bug not fixed yet: listed in
every summary, they do not fail the run (`known` in `main.rs`); CI fails
on anything else. None is open. F1-F5 were found here and are fixed;
each is now an invariant above, so a regression fails the run. Replays
(the same runs as before the fixes): `cargo pack-sim --seed S --scenario
NAME --verbose`.

**F1. With "Under SOC protect" on, DVCC let the inverter discharge into
the SOC low protection** (`baseline` seed 21). DVCC's DCL followed the
lowest cell only, 0 at 2750 mV; on the LFP curve the development pack's
2 % protection rests near 2.98 V, so a discharge at the DCL reached it
first and the discharge MOSFET opened under load. Fixed: with the switch
on, DCL also reaches 0 at the SOC protection + 1 % and tapers from 4 %
above that (`src/IMPROVEMENTS.md` 51). Checked: `quiet`, `dvcc_bounds`.
Seed 21 now stops at 2.998 V without a protection.

**F2. A current reading low by 0.5 A or more turned the charge-side
protection off** (`offset_trickle` seeds 8 and 134). The 2 s mean below
-0.5 A put the state at discharging, where the charge MOSFET was switched
on whatever was forced off (also in the start-up window), the fault
evaluation did not weigh the charge side, and the discharge direction
released the OV protection every pass: seed 134 took the cells to
3.715 V with OVP at 3600 mV. The Seplos firmware has the same logic.
Fixed: the charge MOSFET stays off while its side is forced off, an OV
protection forces it off in every state, and a discharge releases it only
below the threshold (`src/IMPROVEMENTS.md` 48). Checked:
`forced_off_cuts` (no exception for the discharging state any more),
`cell_ov_cut` on the true current, `protection_forces_off`. Seed 134 now
peaks at 3.606 V (OVP 3600 mV); `offset_trickle` over 2000 seeds at
3.654 V (OVP 3650 mV on the factory config).

**F3. A frozen cell reading went unnoticed** (`stuck_cell` seed 5: the
frozen cell went to 4.3 V with an inverter that follows every limit; up
to 5.7 V over 2000 seeds; seed 25 with `--hours 12`: overcharged, then
drained to 0 V). Fixed, partly: the break-line failure for a reading that
does not move while the cells' median moves 20 mV or 3 % of the capacity
flows (`src/IMPROVEMENTS.md` 49). Checked: `stuck_reading_cut`; the
failure fired in every `stuck_cell` run. Seed 5 now peaks at 3.472 V;
over 2000 seeds at 3.888 V (a weak cell that runs ahead before the 3 %
have flowed). A sum check against an independent pack voltage would catch
that too; the board may not have one (entry 49, "Still open").

**F4. Charging was allowed down to -10 °C** (`cold_charge` seed 86: 45 Ah
taken in at -7 °C with an inverter that ignores CCL; 42 Ah in a 2000-seed
run). Both configs set the charge under-temperature protection at -10 °C.
Fixed: it sets below 0 °C whatever the config, releases above 2 °C
(`src/IMPROVEMENTS.md` 50). Checked: `temperature_cut` with the floor; the
summary's "most charge taken in below 0 °C" line is gone (no charge into
a cell below 0 °C in 2000 seeds).

**F5. The SOC read 0 for the first second after a start without a
capacity record**: the SOC low alarm and protection tripped in the
start-up window. Fixed: they wait for the first estimate
(`src/IMPROVEMENTS.md` 52); the simulator now also starts with the
record's SOC, as `main.rs` does. Checked: `soc_before_estimate`.

Coverage: every protection and event fires in at least one run of 2000
seeds (`pack_thresholds` reaches the pack OV and UV protections, which the
cell protections pre-empt with the configs' pack thresholds at 16 × the
cell ones; the secondary charge over-current fires in `inv_ignore_ccl`,
`load_steps` and `restart`, a few runs in 2000).

## Limits of the model

One RC pair, no per-cell OCV differences beyond capacity and SOC, no
temperature gradient inside a cell, no NTC lag, the bus and the inverter's
DC link much simplified, the comparator threshold taken from the config,
no heater or cooling FET load, no aerosol input, the power button and the
external switch idle (the host build's shutdown sequence sees the
activation input held, so the pack never powers off; a shutdown returns to
standby after 65 s). Above 100.5 % SOC the OCV knee is an extrapolation:
read the highest voltages as "overcharged", not as a cell's behaviour.
