# When the pack switches itself off

The BMS runs on the pack's own cells. To keep its own consumption from
running a pack empty, it can switch itself off completely: the MOSFETs open,
the board loses power, and nothing on the CAN bus or the RS485 ports can
reach it any more. Only the power button brings it back for certain.

There are two reasons it switches off:

1. **The standby time**: a long time with no charge and no discharge.
2. **A protection or a failure that lasts 60 seconds**, for example a cell
   below its under-voltage protection.

OpenSeplos does both as the Seplos firmware does, with one difference:
the standby time does not count while an inverter is connected.

## The standby time

With the "Stand-by sleep" switch on (Seplos's factory config), the Seplos
firmware switches the pack off after the "Stand-by time" (48 hours in the
factory config) in standby, that is without charge or discharge. It does
this whatever is connected to the pack.

That goes wrong in a home system in winter. The system discharges the pack
to its minimum SOC, the sun is too weak to charge it, and the pack sits at
0 A for days while the inverter still uses it. After 48 hours the pack
switches itself off. The GX loses the battery, the next charge cannot reach
the cells, and someone has to press the button.

**What OpenSeplos does.** The standby time counts only while no inverter
talks to the pack over CAN. A Victron GX and Pylon inverters send a
keepalive frame about once a second; while it arrives, the inverter counts
as connected and the standby time waits. Ten minutes without a keepalive
and the inverter counts as gone; the standby time then starts from zero.

So:

| Situation | Seplos | OpenSeplos |
|---|---|---|
| Idle with the GX or a Pylon inverter connected | off after the standby time | stays on |
| Idle with no inverter (on a shelf, or an inverter without a CAN keepalive) | off after the standby time | off after the standby time |
| A protection or failure for 60 seconds | off | off |

### How to see it

When the pack hears the inverter, its log says so once after each start:

```
CAN: inverter connected (keepalive), the standby time waits
```

When the keepalive stops for 10 minutes the log says
`CAN: inverter keepalive lost`. `tools/osettings.py` shows the state at any
time:

```
inverter on CAN: connected (the standby time waits)
```

(Modbus FC04 0xA02A: bit 0 connected, bit 1 heard since the start.)

### The settings

"Stand-by sleep" and "Stand-by time" are Seplos settings and keep their
meaning; set them in BMS-Studio. With "Stand-by sleep" off the pack never
switches off on time, also without an inverter. Leave it on: the pack then
still switches off when it is left alone, and the inverter keeps it on while
it is in use.

## Under-voltage and other protections

When a cell drops below its under-voltage protection, the pack does not
switch off at once:

- Discharging stops: the discharge MOSFET opens and the discharge limit
  sent to the inverter goes to 0.
- Charging stays possible: the charge MOSFET stays on and the charge limit
  stays above 0.
- Any charge current clears the protection again.

So with a charge source present (grid or sun) the inverter charges the pack
out of under-voltage and it never switches off.

Only when the protection lasts **60 seconds** (no charge came) does the
pack switch off. The same holds for a failure, such as a broken temperature
sensor. An inverter being connected does not change this: the BMS must not
drain cells that are already empty.

## Switching off

Before the power goes, the pack goes through a short sequence: 5 seconds
in its off state, then it waits for the activation input to show nothing on
the output terminals for 2 seconds, and powers off. If something keeps
voltage on the terminals for 60 seconds, it goes back to standby instead;
whatever switched it off then counts again from the start.

## Switching it back on

**Press the power button.** The pack starts in about 3 seconds; a Victron
GX shows the battery and its limits within a second after that.

After an under-voltage switch-off the pack starts with charging allowed and
discharging blocked. The protection is still on, so the 60 seconds start
again: if no charge current flows within them, the pack switches off once
more. With grid present and the GX on "Keep batteries charged" the Multi
starts charging as soon as it may. How long that takes after a restart has
not been measured yet.

**The activation input.** The Seplos board has an input that senses
voltage on the output terminals ("charging activation" in Seplos's
documentation). Whether a charger on the terminals wakes a pack that has
switched off completely is not confirmed on this board. In a Victron system
it is unlikely to help: with the battery gone, the GX stops the Multi and
the solar chargers from charging, so no charger voltage reaches the
terminals.

## What other systems do

- **foxBMS** (Fraunhofer IISB, open source) has no idle timer. A
  controller connected over CAN decides when the contactors open; the BMS
  opens them itself when that controller goes silent or a safety limit is
  passed. Its electronics run on an external supply and never switch off.
- **Victron's Lynx Smart BMS** switches off at its discharge floor, after
  5 minutes without a charge voltage.
- **BYD's HVM** switches off after 30 minutes without inverter
  communication (from a seller's listing, not BYD's manual).

In each case the reason to switch off is an empty pack or a missing
inverter, not time alone. OpenSeplos's change follows that.

## In a bank

The standby time waits while the pack itself hears the inverter. In a
bank on RS485, a pack that is not on the inverter's CAN bus does not hear
it, and still switches off after the standby time while the master stays
on.

## Still open

These are in `TODO.md`:

- Measure the wake-up and the restart on a real pack: whether anything
  but the button wakes it, and how long the GX and the inverter take to
  start charging after a restart.
- Then decide how the pack should switch off and wake up: by how long the
  remaining charge can carry the BMS instead of a fixed time, a low-power
  sleep that wakes the pack on a timer instead of a full power-off, or a
  longer window after a button press under an under-voltage protection.

Code: `src/power/shutdown.rs`, `src/comms/can/task.rs`. The decision and
its comparison: `src/IMPROVEMENTS.md`, entry 54.
