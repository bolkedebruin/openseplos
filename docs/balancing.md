# Cell balancing

The cells of a pack drift apart over time: one charges a little faster or
self-discharges a little slower than the others. At the top of a charge the
cell that runs ahead reaches its stop voltage first and ends the charge for
the whole pack, while the others are not yet full. Balancing brings the
cells back together.

The Seplos board balances **passively**: it connects a resistor across a
high cell and burns off a small current from it, so that cell comes down to
the others. The low cells gain nothing. It only works near the top of the
charge, where the cells' voltages show how full each one is.

OpenSeplos balances exactly as the Seplos firmware does, with the same
settings (`src/outputs/balance.rs`). What it adds is the way it charges
the pack at the top, so the balancer gets the time it needs (below).

## Which cells balance

The BMS keeps the cells sorted by voltage, highest first, and walks down
the list. A cell balances when:

- it is above the **start voltage** (3400 mV with Seplos's factory
  config), and
- it is more than the **stop difference** above the lowest cell (10 mV on a
  typical config).

The walk stops at the first cell that fails either test. Cells within two
places of a balancing cell never balance at the same time, so at most every
third cell is on: for example cells 1, 4, 7, 10 and 15.

## When balancing runs

Balancing switches on when the cells are more than the **open difference**
apart (20 mV on a typical config) and at least one cell qualifies. It then
runs until no cell qualifies any more, which is when every cell above the
start voltage is within the stop difference of the lowest. The gap between
the two thresholds keeps it from switching on and off around one value.

It runs:

- **While charging.**
- **In standby too**, when "static balancing" is switched on in the config.
  Never while discharging.

It stops:

- **After the static time limit** (10 hours on a typical config) of
  balancing without current. It starts again once current flows.
- **Outside the temperature window** (the ambient temperature the BMS
  measures, for example 0 to 50 °C), with 3 °C of hysteresis, when the
  temperature limit is switched on.
- When balancing is switched off in the config, when the BMS is shutting
  down, or after a cell-difference failure.

All of these settings are Seplos's own, set with BMS-Studio: the
"equalization" settings for the voltages and differences, and the
balancing switches for static balancing, its time limit and the
temperature limit.

## How charging helps the balancer

A passive balancer moves little charge: far less than the charge current.
Near the top, one cell ahead can reach its stop voltage in a minute at 60 A,
and the balancer has done nothing yet. So OpenSeplos slows the charge down
as the highest cell gets close (see [`victron-gx.md`](victron-gx.md) for
the inverter side):

- **The top-cell curve.** The charge current the BMS allows falls as the
  highest cell approaches its target (3520 mV with a 3.55 V cell alarm):
  a quarter of the configured current 50 mV below it, 5 % at 25 mV, and
  about 0.5 % at the target. This is the default curve of
  dbus-serialbattery, measured from our target.
- **The top-cell regulation.** If a cell still goes past its target, the
  BMS lowers the charge voltage it asks for, so the inverter holds that cell
  where it is.
- **The absorption.** The pack stays at the top of the charge for up to 2
  hours, or 6 hours during a periodic full charge, so the balancer can work.

With the high cells held back and almost no current flowing, the balancer
bleeds the high cells down while the charge keeps the others topped up.

## When the pack counts as balanced

A charge ends **balanced** when, for 15 minutes in a row:

- the highest cell is within 5 mV of the absorption voltage per cell
  (3500 mV with a 3.55 V cell alarm), and
- the cells are within the stop difference of each other (10 mV on a
  typical config; 30 mV when that setting is 0).

That counts as a full charge, and the BMS switches to float. A periodic
full charge that does not get there ends after its 6 hours of absorption,
or when a cell reaches its stop voltage, and also counts as done. See
[`victron-gx.md`](victron-gx.md) for the periodic full charge.

## What you see in Home Assistant

Batlog shows whether balancing is on, how many and which cells are
balancing, the spread between the highest and lowest cell, and whether
balancing is held off (temperature, time limit). The cells that balance
change as the voltages move; with passive balancing a spread of 30 mV can
take many hours to close.

## What a long absorption looks like

During the absorption of a periodic full charge the pack sits at the top
with almost no current, and the numbers move in ways that can look wrong:

- **The current reads 0 A and the state flips between "standby" and
  "charging".** The charger still holds the pack voltage and pushes a
  fraction of an ampere, which is inside the current sensor's zero band.
  Balancing goes on either way.
- **One low cell stays low.** The balancer only bleeds high cells; it never
  adds charge to a low one. A cell 20-30 mV below the others stays the
  lowest, and the balancer works by bringing the others down to it.
- **The spread can grow for a while.** When the current stops, a cell's
  voltage settles toward its rest value. The low cell often settles a few
  mV further, so the spread widens before it starts to close.
- **The high cells creep up.** The charger holds the whole pack at its
  charge voltage. When one cell settles lower, the others rise a little to
  keep the same total. If the highest cell reaches its target, the top-cell
  regulation lowers the charge voltage, so it stops there.
- **The charge ends on time, not balanced.** The balancer moves far less
  charge than a charger: a spread of 30 mV or more takes many hours, often
  longer than the 6 hours of absorption. The periodic full charge then ends
  on the absorption time and still counts as done. In standby the balancer
  goes on (up to its static time limit), and every following charge picks
  up where it left off.

On a 290 Ah pack, a full charge that started with one cell 60 mV ahead
reached 100 % two minutes into absorption with the cells 30 mV apart. An
hour and a half later they were 38 mV apart: one low cell, the rest within
about 25 mV of each other.

OpenSeplos also learns, for information only, how much current the
balancer moves and how fast each cell drifts (`--learned` in
`tools/osettings.py`). Balancing itself does not use it.
