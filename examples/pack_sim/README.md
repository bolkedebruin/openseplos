# pack_sim: the firmware in a closed loop with a simulated pack

`cargo pack-sim` runs the firmware's protection, limit and SOC code on the
host against a simulated 16S LFP pack, its sensors and an inverter, in
seeded adversarial scenarios, and checks safety invariants every step. No
hardware. The firmware image does not change: everything here is an
example program that links the `openseplos` library.

```sh
cargo pack-sim                          # 210 seeds from 1, all scenarios (10 each)
cargo pack-sim 420 1                    # 420 seeds from seed 1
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
summary has a line per scenario (runs, violations, known findings,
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

## Invariants (`sim.rs`)

Derived from the code; none is stricter than what the code states. The
physical ones apply to a cell or channel whose sensing is healthy (the
firmware cannot act on what it cannot see) and allow the sensors' error
bound (`Gauge::error_a`, the AFE and NTC noise).

| Invariant | Rule | Source |
|---|---|---|
| `forced_off_cuts` | every millisecond: no current with the MCU off or before its first pass; none in the start-up window; none into a side forced off, except the charge (discharge) MOSFET held on while the state is discharging (charging) | `faults::evaluate_fault_flags` (start-up window: both forced off), `mosfet_drive::control` (the body-diode rule), `mosfet_drive::drive` |
| `protection_forces_off` | a protection the fault evaluation saw (this pass's alarm bits, the last pass's state and failures; a short found by the precharge counts from the next pass) forces its side off in that pass | `faults::evaluate_fault_flags`, `bms_task` (the order of the steps) |
| `cell_ov_cut` / `cell_uv_cut` | a cell above OVP + 20 mV (below UVP − 20 mV) for 6 s while charge (discharge) current has flowed for 3.5 s | `alarms::voltage::cell_protections` (no delay), `measure::cell_filter` (20-sample mean, step limit), `faults::update_charge_state` (the 2 s mean below 0.40 A to leave the other state), `alarms::current::soc` (the other direction releases) |
| `temperature_cut` | a cell NTC past the charge / discharge OT or UT protection + 1 °C for 8 s with that side's current flowing 3.5 s; ambient OT/UT, MOSFET OT with any current | `alarms::temperature` (no delay), `measure::temp_filter` (40-sample mean) |
| `over_current_cut` | the current past `charge_oc_a` / `discharge_oc_a` + 1.5 A + sensor error for (20 + delay + 4) passes | `alarms::current` (`filtered_current_a`, the 20-sample mean; delay + 1 passes) |
| `secondary_oc_cut` | past the secondary threshold for its delay + 210 ms (thresholds beyond ±320 A never trip and are skipped) | `protection::fast_oc` (1 ms on 100 ms samples) |
| `short_not_reclosed` | PA10 never closes onto an output short | `mosfet_drive::precharge` (below 10 % before the timeout: short circuit) |
| `short_cleared` | PA10 is not closed onto a short for more than 1 ms | the PA9 interrupt, `mosfet_drive::Shared::on_short_irq` |
| `ntc_failure_cut` | an open or shorted NTC for 10 s: no current | `measure::temp_filter` (out-of-range map), `alarms::current::failures` (5.1 s) |
| `afe_lost_cut` | no good AFE read for 3.2 s: CCL and DCL 0; for 26 s: no current | `measure::afe::AfeWatch` (2 s, ten restarts), `gate_limits`, `alarms::current::failures` |
| `gauge_lost_cut` | no current reading for 1.3 s: no current | `measure::current::GaugeWatch` (10 cycles), `bms_task::BmsProcessor::current_sense` |
| `limits_gated` | 0x351 CCL/DCL 0 before the start-up window or with the AFE stale; CCL 0 with the charge side forced off, the cells-full latch or a failure (but the discharge-MOSFET one); DCL 0 likewise | `comms::can::limits::gate_limits` |
| `dvcc_bounds` | CVL ≤ cells × cell OVP; CCL/DCL ≤ the configured maximum; CCL 0 with the highest cell at the cell stop or the temperatures outside the charge window; DCL 0 with the lowest cell at UVP + 50 mV or outside the discharge window | `comms::can::limits::dvcc_config`, `charge::dvcc` (limits drop at once), `charge::derating::ChargeCurve` |
| `soc_range` | the SOC 0..=1000 ‰ | `soc::system` |
| `cell_abs_limits` | with an obeying inverter and every sensor healthy, the current never pushes a cell above 3.65 V or below 2.50 V | the LFP window |
| `quiet` | `baseline` trips no protection after the start-up window | — |

"Closest approach" in the summary is the longest time a timed invariant's
condition held with the current still flowing, as a share of its bound (the
over-current one is tight by construction: its bound is the code's own
count).

`--self-test` breaks the loop on purpose (the charge or discharge MOSFET
conducting whatever its pin, the NTCs frozen at 25 °C, the PA9 interrupt
not wired, the current reading frozen at 0) and checks that each break is
caught by its invariant.

## Findings

Known findings are listed in every summary and do not fail the run (CI
fails on anything else). Replays: `cargo pack-sim --seed S --scenario NAME
--verbose`.

**F1. With "Under SOC protect" on, DVCC lets the inverter discharge into
the SOC low protection** (`quiet`, `baseline`, e.g. seed 21). The
development pack's config enables the SOC low protection at 2 % (release
5 %). DVCC's DCL follows the lowest cell only: it tapers from UVP + 250 mV
to 0 at UVP + 50 mV (2750 mV; `dvcc_config`, `cell_voltage_discharge_derating`),
`soc_taper` off. On the firmware's own LFP curve 2 % rests near 2.98 V, so
a discharge at the DCL reaches the 2 % SOC estimate first, with an accurate
estimate and sooner with one a few % low: the discharge MOSFET opens under
load, the inverter sees a protection instead of DCL 0, and it only releases
at 5 % (a charge). Proposed fix: when the switch is on, a DCL limiter from
the SOC that reaches 0 above `soc_low_protection` (e.g. a taper from +5 % to
+1 %), with a test in `comms/can/limits.rs`.

**F2. A current reading low by 0.5 A or more turns the charge-side
protection off** (`forced_off_cuts` in the start-up window: every
`offset_trickle` run, e.g. seed 8; the cell voltages: `offset_trickle`
seed 134, where a true +2.9 A reads -1.1 A and the cells reach 3.715 V
while the firmware reads 3717 mV and holds no OV protection, OVP 3600 mV).
With the 2 s mean below -0.50 A the state goes to discharging
(`faults::update_charge_state`); there `mosfet_drive::control` switches the
charge MOSFET on whatever is forced off (also in the start-up window, where
`evaluate_fault_flags` forces both sides off), the fault evaluation does
not weigh the charge side, and below -1 A the discharge direction releases
the OV protection every pass (`alarms::current::soc`). A real charge
current up to the offset less 0.4 A then flows unweighed. The Seplos
firmware has the same logic. Proposed fixes: keep the charge MOSFET off
while the start-up window is open (no current can flow then, the
body-diode reason does not apply); release an OV protection on the
discharge direction only once the highest cell has fallen (a real
discharge pulls it down within seconds; here it kept rising).

**F3. A frozen cell reading goes unnoticed** (observation: `stuck_cell`,
e.g. seed 5: cell 5 reads 3432 mV while it rises to 4.3 V with an inverter
that follows every limit; seed 25 with `--hours 12`: a weak cell with a
frozen reading is overcharged, then drained to 0 V). Nothing compares the cells with each other over time or
with the pack voltage. The current-sense chip already measures the pack
voltage every 100 ms (`gauge_bus_voltage_mv`); its difference from the cell
sum, or a reading that does not move while the current flows, would show
it.

**F4. The charge under-temperature protection allows charging down to
-10 °C** (observation: `cold_charge`, e.g. seed 86: 45 Ah taken in at -7 °C
with an inverter that ignores CCL). Both configs set it at -10 °C (release
0 °C); DVCC's CCL is 0 from the charge low-temperature alarm (2 °C) as it
states, so an obeying inverter stops. A config with the protection at or
above 0 °C, or a hard stop at 0 °C, closes the gap.

**F5. The SOC reads 0 for the first second after a start** (observation):
the SOC task writes it after 1 s, so with "Under SOC protect" the SOC low
alarm and protection trip in the start-up window (harmless: both sides are
off until 2.5 s, and they release once the SOC is written). Coverage and
`quiet` count from the end of the start-up window. Writing the record's
SOC at start (`soc_from_record`, as the Seplos firmware does) would avoid it.

## Limits of the model

One RC pair, no per-cell OCV differences beyond capacity and SOC, no
temperature gradient inside a cell, no NTC lag, the bus and the inverter's
DC link much simplified, the comparator threshold taken from the config,
no heater or cooling FET load, no aerosol input, the power button and the
external switch idle (the host build's shutdown sequence sees the
activation input held, so the pack never powers off; a shutdown returns to
standby after 65 s). Above 100.5 % SOC the OCV knee is an extrapolation:
read the highest voltages as "overcharged", not as a cell's behaviour.
