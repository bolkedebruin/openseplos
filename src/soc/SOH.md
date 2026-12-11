# State of health: method and evidence

OpenSeplos reports one state of health: the capacity the pack holds over its
rated capacity. Resistance growth, the model and a confidence word are
reported beside it, never folded into it. Seplos reports 100 % less 0.1 % per
10 cycles of its own count (`src/IMPROVEMENTS.md` 11).

Code: `soc/soh.rs` (fusion, records, report), `soc/step.rs` (the plateau
step), `soc/aging.rs` (calendar model, resistance growth), `soc/system.rs`
(the SOC task drives them), `outputs/balance_learn.rs` (the resistance per
band). Registers: `comms/modbus/REGISTERS.md`, "State of health" (0xA050) and
"State of health: its parts" (0xA0C0).

## What goes where

| Where | What |
|---|---|
| Modbus 0x1006, CAN 0x355 bytes 2-3, the display, BLE, the bank | the capacity SOH: 50-100 %, at most 2 % down and 1 % up per 30 days (CAN carries whole %) |
| Modbus 0xA050 | the SOH, its source (0 model, 1 anchor estimates, 2 plateau step), the anchor estimates |
| Modbus 0xA0C0 | the target capacity, `Q_top`, `Q_low`, the step runs, the model and its calendar and cycle parts, the resistance growth per band and its baselines, the confidence word, "in service since" (written) |
| Home Assistant (batlog) | "SOH", "SOH source", "SOH confidence", "Capacity target", "Plateau step Q_top", "Resistance growth", "SOH model" |

Neither CAN protocol (Pylon 0x355, Victron's GX) carries a confidence: it is
on Modbus only.

## Capacity

### Sources

1. **Anchor estimates** (`soc::capacity`): the charge between two SOC
   anchors at least 30 % apart (a full charge with a CV tail, a 30 min rest
   below 35 % SOC on the steep end of the OCV curve), within 50-110 % of
   rated, taken for the SOH only when the mean cell temperature stayed
   within 15-45 °C over the span. The last 7 are kept with their SOC span;
   their median is **weighted by the span squared**: the weight a
   total-least-squares fit gives a pair when the SOC error dominates, which
   it does on LFP (Plett 2011). A 90 % span counts 9 times a 30 % one.
2. **The plateau step** (`soc::step`): an LFP/graphite cell discharges on
   two plateaus with a step between them, the graphite's stage 2 -> 1
   transition near 67 % SOC. The charge from a full charge to that step,
   `Q_top`, is the cyclable lithium less what the graphite holds below the
   step. Loss of lithium inventory, the main fade mode of LFP/graphite in the
   lab and in home storage (Dubarry & Liaw 2009; Figgener et al. 2024),
   shortens `Q_top` one for one; the charge below the step, `Q_low`, changes
   with loss of graphite (LAM_NE) only. Capacity = `Q_low` + `Q_top`. This
   is an inference from the degradation-mode picture (Dubarry & Anseán
   2022); related estimators count the charge between two differential-
   voltage features (Wang et al. 2016, Berecibar et al. 2016).

### Fusion

- `Q_top`s are corrected to 25 °C (2 ‰ of rated per °C) and the last 7
  kept; their median is used from the third.
- `Q_low` comes from an anchor estimate spanning 50 % or more: its capacity
  less the median `Q_top` (the last 5, weighted by span squared). Before the
  first one, a **prior**: the capacity in force when the third `Q_top` came
  (the anchors' median, else the measured SOH, else the model) less the
  median `Q_top`, taken once. The step-based capacity starts where the SOH
  stands and then follows `Q_top`.
- **The target**: `Q_low` + median `Q_top` with 3 `Q_top`s; else the
  anchors' weighted median with 3 estimates; else none (the model).
- The reported SOH starts at the first target at once, then moves toward it
  at most 2 % down or 1 % up per 30 days (a week's budget at most), within
  50-100 %. Upward moves stay allowed: capacity lost to shallow cycling is
  partly reversible (Spingler et al. 2020) and an early anode overhang can
  raise it (Lewerenz et al. 2017).
- Not used: ICA peak positions or heights (on charge at 0.07-0.2C and 13 °C
  the two plateaus merge into one peak on this pack; peak heights scatter
  tens of percent day to day), rests on the flat plateau in a least-squares
  fit (one month without informative pairs gave 239 Ah of 290), a joint or
  dual EKF capacity state (weakly observable on LFP; Lin & Stefanopoulou
  2015).

### The detector

| Parameter | Value | Why |
|---|---|---|
| Arm | the charge's CV tail: mean cell at the full anchor or more (absorption − 50 mV, within 3375-3450 mV; 3450 on the development pack) while charging below C/20, for 30 s; the anchor moves with each pass of the tail, so it sits where the tail ends | A charge stopped at a cell limit at high current (Seplos at 50-61 A) ends several Ah short of full and has no tail. The capacity learning's 3 min hold (Victron's charged detection time) is met 6 times in 4 months under Seplos's charge ending, the 30 s tail 50 times |
| Signal | the EKF's open-circuit voltage of the mean cell (R0·I, V_rc, hysteresis, temperature offset taken off) | |
| Samples | discharge at 0.01-0.1C, within 25 % + 1 A of the 60 s mean current, no recharge back from the deepest point (3 ‰), learning not paused (failure, protection, stale AFE) | The noise is the load, not the ADC: 1 Hz vs every 30 s, 0.6 vs 5 mV gave the same crossing within 0.7 Ah |
| Bins | 1 % of rated from 15 % deep; a bin needs 60 s of samples | |
| Crossing | the first bin below the threshold after one at or above it, with 3 or more non-empty bins among the 8 before, all above; then 2 more non-empty bins below; interpolated between the pair | A dip that comes back is not the step |
| Threshold | 3305 mV | see "Threshold" below; ~1.2 Ah per mV, so a constant, never learned |
| Aborts | a recharge of 1 % below the deepest point (hysteresis moves the step), outside 15-35 °C, 72 h, no step by 60 % deep. Runs count from 15 % deep | |
| Temperature | `Q_top25` = `Q_top` + 2 ‰ of rated x (25 °C - the run's mean) | see "Temperature" below |

## Resistance growth

The resistance is `outputs::balance_learn`'s average cell per 5 °C band
(600 s windows, median of 9) as `charge::ccl::RModel` believes it (Active).
Its relative per-cell values correlate 0.99 with a 5 s step analysis on the
same data: no second learner. Added:

- **Within-band normalization** (in the learner): each window is scaled to
  its band's centre temperature by 5 % per °C (Ea ≈ 35 kJ/mol at 285 K)
  before it enters the median. The band's median no longer moves with where
  in the band the season puts the cells (±12 % across 5 °C); within ±2.5 °C
  the result hardly depends on the activation energy (33 and 47 kJ/mol give
  the same daily scatter, 2.9-3.3 % against 5.5 % raw). This is the charge
  limit's input too: see `src/charge/CCL_TESTPLAN.md`, "2026-12-07".
- **Baselines**: per band, the resistance in use when the band is first
  Active; cleared with the learned resistances (Modbus 0xA00B). A baseline
  learned with a loose busbar is wrong.
- **Growth** per band = now / baseline, once 9 windows came after the
  baseline (or it is from an earlier start); the summary is the bands' mean
  weighted by their windows. Bands are not compared with each other: the
  fitted activation energy was 33-47 kJ/mol depending on range and window,
  18 % apart from 13 to 25 °C.
- 1000 ‰ is the pack as OpenSeplos first learned it, not as new: neither a
  1 kHz AC resistance (0.16-0.25 mΩ) nor a 10 s DC one (≤ 1.2-1.5 mΩ) on the
  datasheet compares with a 600 s fit that includes busbars. EVE ends a cell
  at 150 % of its initial resistance (LF280K, LF304); the confidence word
  flags 130 %. LFP's resistance grows slowly (+4 % at 12 % capacity loss,
  Schimpe et al. 2018): growth is a fault and plausibility signal.
- A single cell rising from its own baseline (`RModel`'s rising flag) is
  counted apart: a connection or a cell, not the pack's aging.

## The model

Used until a target exists, and as the prior's base:

- **Cycles**: 20 % lost in 3000 equivalent full cycles (between the LF304
  datasheet's ~0.005 %/cycle and BLAST-Lite's ~0.007 %/EFC at 180 EFC).
- **Calendar**: 20 ‰ x √(effective age / 1 year): 2 % after a year at 25 °C
  and 50 % SOC, 2.8 % after two. The published LFP/graphite models disagree
  by 2x (NREL BLAST-Lite `Lfp_Gr_250AhPrismatic` 1.6 %, Schimpe et al. 2018
  4.9 % at 25 °C for two years): a middle value. The effective age advances
  once an hour by the RTC, by an Arrhenius factor (25 kJ/mol: x0.48 at 5 °C
  to x1.89 at 45 °C, a table) times an SOC factor (x1.0 below 60 %, x1.15 to
  90 %, x1.5 above; BLAST-Lite's 100 % to 50 % ratio is ~1.56). Integer
  square root, no libm. Time while the BMS is off counts at the temperature
  and SOC of the next start, at most 92 days at once.
- **Unknown history**: the age counts from this build's first start. "In
  service since" (Modbus 0xA0DE, `osettings.py --in-service`) adds the days
  before it at 20 °C (x0.84).

## Confidence (Modbus 0xA0DD)

Bits 0-1: 0 the model; 1 measured, but the last estimate of the source in
use is over 180 days old or its ring's spread (half the interquartile range)
is over 3 % of rated; 2 measured, recent and consistent; 3 the step and the
anchors both present and within 3 %. Bit 4 the two more than 5 % apart; bit
5 no step result in 90 days; bit 6 resistance growth 130 % or more; bit 7 a
cell's resistance rising; bit 8 the features record not restored at this
start.

## Evidence: the development pack

16S LFP, 290 Ah rated, about two years old, ~180 equivalent full cycles,
home storage. Recordings: Home Assistant (GX values, 26 Jul - 23 Nov 2026,
logged on change, pack voltage at 10 mV, the current with gaps from mid
October) and batlog (1 Hz Modbus, 23 Nov - 6 Dec 2026, 11-20 °C). Every
measured value says the pack holds 290-306 Ah: **no fade can be seen in this
data**. The numbers below are scatter, bias and event counts.

`cargo soc-replay` on the 4-month export, the firmware's code:

| | |
|---|---|
| Step runs | 44 started (15 % deep), 9 completed, 35 aborted by a recharge (the night's discharge ended at 19-45 % deep and the morning's solar recharged before the step; three of them crossed the step during a recording gap) |
| `Q_top` as measured | median 98.3 Ah, robust sd 5.2 Ah, sd 4.4 Ah |
| `Q_top` at 25 °C | median 101.2 Ah, robust sd 1.7 Ah (0.6 % of rated), sd 3.0 Ah (1.0 %) |
| Anchor estimates | 4 (222.6, 299.6, 298.1, 306.0 Ah); the first and the last span recording gaps of 7 days and 16 h |
| The target | 297.8-298.1 Ah (the prior) from the 4th result; 303.6-305.9 Ah after the one calibration (from the 306.0 Ah estimate across a gap): range 0.8 % |
| Without the gap-spanning estimates (`--drop-gap-estimates --gap-s 3600`) | the prior from the model (98.7 %): 284.2-286.8 Ah |
| Reported SOH | 100 % (capped) at the end; source "plateau step"; no move beyond the slew limit (the largest in a day, 1 %, is the switch from the model at the first target) |

On the batlog: one tail, the run aborted by the temperature (14.9 °C at 18 %
deep); no anchor from a charge that ended without a tail.

Against the design's acceptance (4-month export): the robust spread of
`Q_top25` (0.6 %, criterion ≤ 2.5 %) and the month-to-month stability (0.8 %,
≤ 1.5 %) hold; 9 runs completed against ≥ 12, the recharge rule and the data
gaps costing the rest; the target sits 4-5 % above the deep-pair reference
(292 Ah, criterion ±3 %) because its one `Q_low` calibration came from an
estimate across a 16 h recording gap, which the firmware (counting without
gaps) never takes; without it 284-287 Ah (-2 to -3 %).

### Threshold

`cargo soc-replay --step-mv` (4-month export): the upper plateau sits at
3326-3333 mV of open-circuit voltage, the lower at 3293-3298 mV.

| mV | completed | `Q_top25` median | robust sd | sd |
|---|---|---|---|---|
| 3298 | 9 | 105.0 Ah | 4.3 | 3.8 |
| 3302 | 7 | 103.8 | 0.9 | 2.5 |
| 3305 | 9 | 101.2 | 1.7 | 3.0 |
| 3308 | 8 | 100.0 | 0.9 | 2.6 |
| 3311 (the table's step middle) | 9 | 98.3 | 0.9 | 5.2 |
| 3314 | 9 | 96.9 | 2.6 | 5.0 |

At 3311 and 3314 one result (16 °C, 12 A) falls to 77-78 Ah (90.8 at 3305):
what polarization remains at 0.04C in the cold lowers both plateaus, and a
threshold near the upper one cuts the step early. 3305 keeps the most
results without that outlier.

### Temperature

The 9 results' fit: +1.28 Ah per °C on temperature alone (4.4 ‰ of rated
per °C); with the current, +1.08 Ah per °C and -0.45 Ah per A. The design's
fit on 14 events (16-26 °C) gave 0.5-0.65 Ah per °C. Temperature, current
and season move together (warm summer nights at 5-7 A, autumn at 8-12 A),
and part of the autumn drop can be real, reversible capacity loss from
shallow cycling. The firmware keeps 2 ‰ per °C (`step::K_T_PERMILLE_PER_C`):
it halves the spread (sd 4.4 -> 3.0 Ah) without claiming the whole seasonal
drift; 4 ‰ would give 2.0 Ah. The replay prints the fit to refit it.

### Resistance

Step resistance from the batlog at 5 s: 802 µΩ (average cell, 235 steps,
half IQR 7.5 %); per cell 697-917 µΩ at 12-16 °C. `balance_learn`'s windows:
1189 µΩ ± 85 at 10-15 °C, 896 ± 83 at 15-20 °C before the normalization,
1272 ± 78 and 802 ± 77 after (`cargo learn-replay`). Two-week medians over
August-November (HA, normalized to 25 °C): 545-593 µΩ, sd ~3 %, no trend.

### Synthetic ageing (host tests)

- `soc::soh` `ageing_by_lithium_loss`: 295 -> 270 Ah over 700 days with
  `Q_low` fixed, a step result every 2 days (±1.5 %), an anchor estimate
  every 10 days (±2 %): the SOH stays within 1 % of the truth once 7 results
  are in, never faster than the slew.
- `ageing_by_graphite_loss`: `Q_low` shrinks, `Q_top` stays: the anchors'
  calibrations carry it, within 2 % at the end.
- `soc::system` `step_follows_fade_end_to_end`: a simulated pack through the
  EKF and the detector, `Q_top` 99 -> 90 -> 81 Ah with the resistance x1.0 ->
  x1.3: every result within 10 ‰ of the truth, the target within 10 ‰.
- `soc::aging` `growth_through_the_charge_limit_model`: band resistance
  +30 % over 200 windows through `RModel` and its report: growth within 2 %,
  the flag at 130 %, the reset.

## Open risks

1. **Fade tracking is not validated on real data.** The pack held 100-103 %
   of rated throughout. That `Q_top` shrinks one for one with lithium loss
   is an inference, not a published estimator with numbers. If a cell's
   discharge end is limited by the LFP early in life, lithium loss first
   shortens `Q_top` while the capacity holds, and the step SOH reads low
   until the anchors recalibrate `Q_low`; late in life loss of graphite
   shrinks `Q_low`, which only the anchors see. Hence the anchors stay and
   the slew stays slow.
2. **Temperature correction**: fitted on 9-14 events over 16-26 °C,
   confounded with the night load and the season (above).
3. **Packs that never cross the step** (held at 80-100 %, or recharged every
   morning before reaching ~67 %) or never end a charge with a CV tail get
   no step results; they keep the anchors and the model. On the development
   pack 35 of 44 runs ended in a recharge.
4. **Anchor quality**: an inverter that ends the charge without a tail
   (Seplos's cut at a cell limit) arms nothing; one that floats early in the
   knee arms early.
5. **Pack vs cell**: the mean cell's step measures the average cell; the
   usable capacity is set by the weakest cell and the imbalance (the step
   came at 81-91 Ah across the 16 cells in one event).
6. **Resistance**: the 600 s window holds diffusion and busbars; a baseline
   from a two-year-old pack is not "new"; LFP's resistance barely grows
   before 80 % capacity.
7. **Calendar model**: a middle value between models 2x apart; an unknown
   past is underestimated unless "in service since" is set.
8. **The 4-month export** has current gaps from mid October (filled with the
   inverter's current or held): some October-November numbers carry them.

## Replays

```sh
zcat ha_export_*.jsonl.gz | cargo soc-replay --every 100000 > /dev/null    # summary on stderr
zcat ha_export_*.jsonl.gz | cargo soc-replay --step-mv 3308 --step-debug   # another threshold, the bins at each abort
zcat ha_export_*.jsonl.gz | cargo soc-replay --drop-gap-estimates --gap-s 3600
(zcat batlog-*.jsonl.gz) | cargo learn-replay; (zcat batlog-*.jsonl.gz) | cargo ccl-replay [--prime]
```

## References

- Dubarry & Anseán 2022, best practices for incremental capacity analysis, Front. Energy Res., doi:10.3389/fenrg.2022.1023555
- Dubarry & Liaw 2009, identify capacity fading mechanism in a commercial LiFePO4 cell, J. Power Sources 194:541, doi:10.1016/j.jpowsour.2009.05.036
- Figgener et al. 2024, field data of home storage systems, Nat. Energy 9:1438, doi:10.1038/s41560-024-01620-9; arXiv 2411.08025
- Wang et al. 2016, differential voltage capacity estimation of LFP cells, Appl. Energy 168:465, doi:10.1016/j.apenergy.2016.01.125
- Berecibar et al. 2016, degradation mechanism detection for LFP cells, Energy 103:784, doi:10.1016/j.energy.2016.02.163
- Plett 2011, recursive approximate weighted total least squares capacity estimation, J. Power Sources 196:2319, doi:10.1016/j.jpowsour.2010.09.048
- Lin & Stefanopoulou 2015, analytic bound on capacity estimation accuracy, J. Electrochem. Soc. 162:A1879
- Schimpe et al. 2018, comprehensive modeling of temperature-dependent degradation of LFP/graphite cells, J. Electrochem. Soc. 165:A181, doi:10.1149/2.1181714jes
- NREL BLAST-Lite, `lfp_gr_250AhPrismatic_2019.py`; data doi:10.1016/j.est.2023.109042
- Spingler, Naumann, Jossen 2020, capacity recovery effect, J. Electrochem. Soc. 167:040526, doi:10.1149/1945-7111/ab7900
- Lewerenz et al. 2017, anode overhang, J. Power Sources 345:254, doi:10.1016/j.jpowsour.2017.01.133
- EVE LF304 specification PBRI-LF304-D06-01 Rev E; EVE LF280K specification
