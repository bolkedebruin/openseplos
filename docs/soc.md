# How OpenSeplos estimates the state of charge

How a pack running OpenSeplos works out its state of charge (SOC), what it
measures at each point of the voltage curve, and why the figure it shows
can hold at 99.9 % or move slowly. The code is in [`src/soc/`](../src/soc/):
the filter in [`ekf.rs`](../src/soc/ekf.rs), the task that runs it in
[`system.rs`](../src/soc/system.rs).

Seplos's own firmware counts the charge in and out and resets the count at
a few fixed points. OpenSeplos counts too, but checks the count against the
cell voltage where the voltage can tell, and resets it at the top of a
real full charge.

## The voltage curve of an LFP cell

![Cell voltage against SOC, with the method OpenSeplos uses in each region](soc-curve.svg)

The curve is the rest voltage of one cell against its SOC, at 25 °C: the
table the firmware uses. From 10 to 90 % it was measured on the
development pack (16 cells, 290 Ah, 120 days of history: the cell voltage
after at least 10 minutes with less than 3 A, against the counted SOC).
Below 10 % the pack never rested in that data, so the two lowest points
are typical LFP values.

The curve is almost flat. From 30 % to 60 % the rest voltage rises 19 mV;
from 70 % to 100 % it rises 22 mV. A few mV of measurement or model error
there is ten percent of SOC or more. Only two parts of the curve are steep
enough to read the SOC from the voltage: the low end (0-30 %) and the step
between the two plateaus (60-70 %). A full pack rests at about 3.35 V per
cell, no higher than the top of the upper plateau, so a rested pack cannot
show from its voltage that it is full.

## Counting the charge

Every 200 ms the BMS adds up the current that flows in and out (coulomb
counting) and converts it to percent of the pack's capacity. This is the
main source of the SOC everywhere on the curve.

- **Charge efficiency:** a charge counts at 99.8 %; a discharge counts in
  full.
- **The standby drain:** the current reading misses a small steady
  discharge: the BMS's own supply, loads too small for the current sensor
  (below about 0.4-0.5 A), the sensor's offset. The count subtracts a
  drain all the time, 50 mA until the BMS has learned the pack's own value
  (below).
- **The capacity:** the percent per Ah comes from the learned capacity
  (below), not only from the rated capacity in the config.

A count drifts. A small error in the current reading adds up over days,
and nothing in the count alone corrects it. The rest of this page is about
what corrects it.

## The filter: count and voltage together

The estimator is an extended Kalman filter. It keeps two numbers: the SOC,
and the polarization voltage (the part of the cell voltage that builds up
under current and fades over about 30 seconds after it stops). At each
step it:

1. **Predicts** from the current: the count above, and the polarization
   moving toward its value at this current.
2. **Works out the cell voltage it expects:** the rest voltage from the
   table at the predicted SOC, plus three terms that are not SOC:
   - **temperature:** the rest voltage drops 0.7 mV per °C above 25 °C and
     rises below it (the mean cell temperature from the BMS's sensors);
   - **hysteresis:** an LFP cell rests a few mV higher after a charge than
     after a discharge. The filter keeps up to ±8 mV, which follows the
     direction of the last 2-4 % of SOC charged or discharged;
   - **resistance:** the current times the cell's resistance (0.48 mΩ per
     cell at 25 °C, about double for each 15 °C colder), plus the
     polarization.
3. **Compares** that with the measured voltage (the mean of the cells) and
   moves the SOC toward what the voltage says, but only where the voltage
   can be trusted (next section). The filter weighs the voltage lightly:
   one reading moves the SOC very little, and a steady difference moves it
   over minutes to hours.

### Where the voltage corrects the count

The voltage corrects the SOC only when both are true:

- **The pack has rested for 30 minutes:** the current has stayed below 1 A
  the whole time. Under load, and for a long time after a charge, the cell
  voltage sits tens of mV away from the rest curve. On the development
  pack a long charge at about 50 A held the cells 60-80 mV above it, and
  after a full charge they took hours to come down. The filter does not
  try to model that: under load it counts only.
- **The curve is steep at the SOC:** at least 0.25 mV per 0.1 % of SOC.
  With the table above that is 0-30 % and 60-70 % (green in the figure).
  On the plateaus (grey) the filter counts only.

So a pack that rests at night at 20 % gets its SOC checked against the
voltage; a pack that rests at 50 % or 85 % keeps its count.

There is no reset at the bottom. A low voltage does not set the SOC to 0 %;
the low end is corrected only by the rest voltage, as above.

## The full sync: 100 %

The count is reset to exactly 100 % at the end of a full charge. Two
conditions do this.

- **The full anchor:** the mean cell voltage at or above the anchor
  voltage while the pack is still charging, with the current tapered below
  C/20 (5 % of the capacity per hour: 14.5 A on a 290 Ah pack), for 3
  minutes without a break. This is the rule a Victron SmartShunt uses
  ("charged voltage", tail current, detection time). The 3 minutes keep a
  cloud or a load step at the end of the bulk charge from counting as
  full.
- **The cells-full latch:** the BMS's own end of charge (as in Seplos's
  firmware): the highest cell reaches the end of the charge current curve
  and the charge limit falls to 0, or the pack rests for 30 minutes with
  the mean cell above the cell high-voltage alarm (taken as 3500 mV if the
  alarm is set outside 3400-3500 mV).

**The anchor voltage** is 50 mV below the charge voltage per cell the BMS
asks the inverter for, and never below 3375 mV or above 3450 mV:

| Charge voltage per cell | Full anchor |
|---|---|
| 3500 mV (OpenSeplos's absorption, the development pack) | 3450 mV |
| 3450 mV (absorption with Seplos's factory config) | 3400 mV |
| 3600 mV (Seplos's 57.6 V, in the `c-limits` build) | 3450 mV (the upper bound) |

The anchor sits below the charge voltage because the inverter regulates at
its own terminals and the cells spread around the target: a mean cell that
had to reach the charge voltage itself often never would. It stays at or
below 3450 mV because a mean cell there with the current below C/20 is
already past the knee of the curve. It stays at or above 3375 mV because a
pack charging slowly on the upper plateau reads up to about 3365 mV, and a
lower anchor would call it full at 85-90 %. The anchor follows the config:
a change of the charge settings from BMS-Studio moves it at once.

The anchor is a voltage under charge. The rest curve never reaches it; in
the figure it lies above the curve for that reason.

## The 99.9 % hold

Without a full sync the SOC rises no higher than 99.9 %. The count and the
voltage correction both stop there. Only a full sync takes it to 100 %.
Above 99.9 % (after a sync) the SOC does not rise again; it falls with the
drain or a discharge until the next sync.

This keeps a count that drifted high from showing 100 % with the cells
still below the knee. On the development pack, 13 days after its last
full charge, the count reached 100 % with the highest cell at 3.415 V and
18 A still flowing; the rest of that charge went uncounted. With the hold
the SOC stops at 99.9 % and reaches 100 % only when the pack is full.

The inverter sees the hold as 99 % (next section). A pack that shows 99 %
for days has not had a full sync in that time. With a Victron GX, the
periodic full charge in [`victron-gx.md`](victron-gx.md#the-periodic-full-charge)
brings one after 14 days without it.

## What the BMS learns

### The standby drain

Between two full syncs the pack goes from full to full, so the charge
counted in and out between them should add up to zero. What is left is
the count's error over that time. The BMS turns the error into a drain
(mAh of error per hour of the interval = mA) and moves its drain toward
it.

- Only from an interval of at least 12 hours with at least 10 % of the
  capacity discharged in it; a shorter one is skipped and the interval runs
  on to the next sync.
- A longer interval weighs more (0.2 per day, between 0.1 and 0.5), and one
  estimate moves the drain by at most 25 mA. One odd charge moves it
  little; a real change takes a few full charges.
- The drain stays between 0 and 300 mA. On the development pack the count
  read high by 1.0-1.4 Ah a day without it (40-60 mA).

### The capacity

The BMS measures the pack's capacity from two points where it knows the
SOC, and the charge counted between them.

- **The points:** a full anchor (100 %, the same condition as the full
  sync above), and 30 minutes of rest (below 0.5 A) at a rest voltage that
  reads 0-25 %. Rest points higher on the curve are left out: on the
  plateaus, and even on the 60-70 % step, a few mV of error made capacity
  estimates 5-10 % off.
- **An estimate:** the charge between two points at least 30 % apart,
  divided by their SOC difference. An estimate outside 50-110 % of the
  rated capacity is dropped.
- **Into the SOC:** each estimate moves the learned capacity 20 % of the
  way toward it, and the counting uses the new capacity from that step.

At start-up the learned capacity comes from the EEPROM, with the last SOC.
The learned drain is saved too. The open drain interval and the last
capacity point continue across a restart when the BMS saved them on the
way down (a firmware update, a reset or a power-off by the BMS) and is
back within an hour; otherwise (a crash, a longer stop) they start again.

The state of health (SOH) has its own measurements on top of these (the
plateau step: the charge from full down to the step at 60-70 %). They
change the SOH only, not the SOC.

## Starting up

- **Normal start:** the SOC and the capacity from the EEPROM, as saved
  before the restart.
- **No usable record** (a new pack, a reset EEPROM): the SOC from the rest
  voltage one second after the start. On the plateaus that value can be
  far off; the next full sync puts it right.
- **A capacity written from BMS-Studio:** the SOC restarts from it.
- **After a factory reset** (Parameter Reset from a tool) or a start with
  an unreadable config: from the rest voltage, as Seplos's firmware does.

## What you see

| Where | Resolution | 99.9 % shows as |
|---|---|---|
| Victron GX and other CAN inverters (frame 0x355) | whole percent, rounded down | 99 % |
| Home Assistant (Modbus, `tools/batlog`) | 0.1 % | 99.9 % |

The Victron frame also carries the SOC in 0.01 %, but the GX reads only
the whole percent. The inverter's ESS sees 100 % only after a full sync.

## In short

| SOC | Curve | What sets the SOC |
|---|---|---|
| 0-30 % | steep | the count, corrected by the voltage after 30 min of rest; capacity points at 0-25 % |
| 30-60 % | flat | the count only |
| 60-70 % | the step | the count, corrected by the voltage after 30 min of rest |
| 70-99.9 % | flat | the count only |
| 99.9 % | | the hold: the count stops here |
| 100 % | | a full sync only: the full anchor or the cells-full latch |
