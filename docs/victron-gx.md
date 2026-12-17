# Integrating OpenSeplos with a Victron GX

How to connect a pack running OpenSeplos to a Victron GX (Cerbo GX, Venus
OS) and a MultiPlus or Quattro, and which GX and ESS settings go with it.
The details behind each point are in
[`src/comms/can/VICTRON_CVL.md`](../src/comms/can/VICTRON_CVL.md) (the
limits OpenSeplos sends) and
[`src/comms/can/VICTRON_GX.md`](../src/comms/can/VICTRON_GX.md) (what the
GX reads).

## Connection

- **Cable:** the BMS's left "CAN/485" jack (pin 4 CAN-H, pin 5 CAN-L, pin 3
  or 6 ground) to the GX's VE.Can or BMS-Can port. Terminate both ends of
  the bus.
- **GX port profile:** "CAN-bus BMS LV (500 kbit/s)".
- **BMS protocol:** select the Victron entry (protocol 5, "MultiPlus-II" in
  BMS-Studio). OpenSeplos reports it as "Victron CAN 3.85". Any other CAN
  entry runs the Pylon protocol, which a GX also reads, but the GX ignores
  the Pylon full-charge request (below), so use the Victron entry with a GX.
- **After a firmware update** the GX can show an empty Manufacturer and
  Serial until it rescans the battery. Restart the GX or let the battery
  service time out and come back.

## What the GX gets

- **CVL, CCL and DCL from DVCC.** OpenSeplos computes the charge voltage
  and the current limits every second from the cells (absorption 56.0 V,
  float 54.0 V, a top-cell regulation that lowers CVL when one cell runs
  ahead, tapers at the temperature limits and near empty). DVCC must be on
  in the GX (Settings, DVCC); the GX uses the limits only then. A charge
  current limit set on the GX lower than the BMS's still applies; a higher
  one does nothing.
- **Alarms and warnings** in 0x35A. The GX shows them and sends
  notifications; it does not stop charging or discharging on them. The
  BMS stops the current itself with CCL or DCL = 0.
- **Which firmware:** the connection information shows "OpenSeplos" and
  the start of the build's git commit ("OpenSeplos ab351"), the firmware
  version shows major and minor (v2.2). The full version is in the boot
  log, the tools and Home Assistant.
- OpenSeplos does not identify as a Pylontech pack, so Victron's Pylontech
  workarounds and its own top-cell voltage loop stay off.

## The periodic full charge

An LFP pack needs a full charge now and then: the cells balance at the top,
and the SOC resets at 100 %. OpenSeplos does this in two steps.

1. **A full charge is due after 14 days without one.** A full charge is a
   charge that ends balanced or on the tail current. While one is due, the
   BMS starts a new charge at 98 % instead of 90 % and allows up to 6 hours
   of absorption. The charge
   ends when the pack is balanced, after the 6 hours, or when a cell
   reaches its stop voltage; any of these ends the due full charge. The source of the charge does not matter: the sun, the grid,
   or a charge planned by Dynamic ESS.
2. **After 15 days the BMS also asks the GX for a charge** (Victron frame
   0x360, `/Info/ChargeRequest`). The GX shows the system state "Recharge",
   and the ESS charges the battery, from the grid if the sun is not enough.
   The request stops when the charge ends.

Settings (`tools/osettings.py`, Modbus 0xA000/0xA003):

| Command | What it does |
|---|---|
| `osettings.py --serial PORT --request-days N` | Ask for a charge after N days without a full charge (default 15; 0 = never ask) |
| `osettings.py --serial PORT --request-now` | Ask now, until that charge ends |
| `osettings.py --serial PORT --request-stop` | Stop a request started by hand |

### The request does not look at prices

The ESS acts on the request when it arrives. It does not wait for a cheaper
hour. The ESS control on the GX is closed source; this is what the
open part of Venus OS shows and what a real pack did when it asked.

### With Dynamic ESS

Dynamic ESS has its own periodic full charge, which it plans at the
cheapest time: in VRM, Dynamic ESS settings, the battery tab (about every
14 days by default). With Dynamic ESS:

- Let Dynamic ESS do the full charge. When it ends balanced or on the tail
  current, OpenSeplos counts it as a full charge and starts its 15 days
  again.
- Set the OpenSeplos request longer than the Dynamic ESS interval, e.g.
  `--request-days 21`. It then goes out only when Dynamic ESS missed its
  charge. Users have reported Dynamic ESS balancing charges that were
  scheduled but did not happen.
- How Dynamic ESS reacts to a request from the BMS has not been tested.

Without Dynamic ESS, keep the default 15 days: the request is what makes
sure the pack gets a full charge in winter.

## ESS mode: Optimized without BatteryLife

Use **Optimized (without BatteryLife)**.

BatteryLife raises the minimum SOC when the battery has not been nearly
full lately (5 % for each day the SOC falls to the limit; down 5 % for
each day it reaches 85 % and another 5 % at 95 %). It was made against
sulphation in lead-acid batteries. It counts 95 % as full and never holds
the battery at the top, so it does not balance the cells or reset the SOC.
On an LFP pack with OpenSeplos it keeps part of the capacity unused in
winter and adds nothing that the full charge above does not do.

## Things to know

- **The pack stays on while the GX is connected.** Seplos switches a pack
  off after its "Stand-by time" (48 hours in the factory config) without
  charge or discharge. OpenSeplos does not count that time while the GX
  (or another inverter) talks to the pack over CAN, so a pack that sits at
  its minimum SOC for days in winter stays connected and takes the next
  charge. Without an inverter for 10 minutes the count starts. An
  under-voltage protection that lasts 60 seconds still switches the pack
  off; it then needs its button ([`power.md`](power.md)).
- **The battery service drops after about 5 seconds without CAN frames.**
  The GX then ignores the bus for a while (longer after repeated
  timeouts).
- **The GX's battery check.** With a battery that is not on Victron's brand
  list, the GX switches the Multi off when the battery current is exactly 0
  while the Multi's DC voltage differs more than 10 % from the battery's
  (for example, MOSFETs off with CAN still running).
- **Bank mode** (several packs, `src/bank/DESIGN.md`): only the bank's
  master sends to the GX, for the whole bank. A full-charge request from
  any pack goes out for the bank, and `--request-days` set on one pack
  reaches every pack.
