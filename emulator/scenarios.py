"""
BMS Test Scenarios — configurable battery simulation profiles.

Scenarios define how battery state changes over virtual time:
current, cell voltages, temperatures, SOC. They can trigger
protection events (OV, UV, OC, OT) for testing firmware responses.

Time is the emulator's guest clock (SeplosEmulator.guest_ms: CPU cycles at
the 48 MHz SYSCLK as the firmware's timers count them), the same for every
firmware image, so a step at t = 30 s lands at the same guest time for the
C firmware and the Rust port. (It was a batch count converted at 72 MHz,
which ran 1.5x slow and left out the WFI/WFE fast-forward of a sleeping
firmware.) The file format is unchanged: durations are in ms.

Scenarios are defined in JSON and loaded at startup or switched
at runtime via the TUI.
"""

import json
import logging

log = logging.getLogger("scenarios")


class ScenarioStep:
    """A single step in a scenario: hold state for a duration."""

    def __init__(self, duration_ms, **kwargs):
        self.duration_ms = duration_ms
        self.current_10ma = kwargs.get('current_10ma', None)
        self.cell_voltages = kwargs.get('cell_voltages', None)
        self.cell_temps = kwargs.get('cell_temps', None)
        self.soc_permille = kwargs.get('soc_permille', None)
        self.mosfet_temp = kwargs.get('mosfet_temp', None)
        self.ambient_temp = kwargs.get('ambient_temp', None)
        self.label = kwargs.get('label', '')

    def apply(self, battery):
        """Apply this step's values to the battery model."""
        if self.current_10ma is not None:
            battery.pack_current = self.current_10ma
        if self.cell_voltages is not None:
            if isinstance(self.cell_voltages, (int, float)):
                battery.cell_voltages = [int(self.cell_voltages)] * battery.cell_count
            else:
                battery.cell_voltages = [int(v) for v in self.cell_voltages]
        if self.cell_temps is not None:
            if isinstance(self.cell_temps, (int, float)):
                battery.cell_temps = [int(self.cell_temps)] * 4
            else:
                battery.cell_temps = [int(t) for t in self.cell_temps]
        if self.soc_permille is not None:
            battery.soc_permille = int(self.soc_permille)
        if self.mosfet_temp is not None:
            battery.mosfet_temp = int(self.mosfet_temp)
        if self.ambient_temp is not None:
            battery.ambient_temp = int(self.ambient_temp)


class Scenario:
    """A sequence of steps that simulate a battery event over time."""

    def __init__(self, name, steps, loop=False):
        self.name = name
        self.steps = steps
        self.loop = loop
        self.current_step = 0
        self.step_start_ms = 0
        self.started = False
        self.finished = False

    def start(self, vtime_ms):
        self.current_step = 0
        self.step_start_ms = vtime_ms
        self.started = True
        self.finished = False

    def tick(self, vtime_ms, battery):
        """Advance the scenario based on virtual time. Returns active step label."""
        if self.finished or not self.started:
            return None

        step = self.steps[self.current_step]
        elapsed = vtime_ms - self.step_start_ms

        if elapsed >= step.duration_ms:
            self.current_step += 1
            if self.current_step >= len(self.steps):
                if self.loop:
                    self.current_step = 0
                else:
                    self.finished = True
                    return None
            self.step_start_ms = vtime_ms
            step = self.steps[self.current_step]

        step.apply(battery)
        return step.label or f"step {self.current_step + 1}/{len(self.steps)}"

    @property
    def active_label(self):
        if self.finished:
            return f"{self.name} (done)"
        if not self.started:
            return f"{self.name} (pending)"
        step = self.steps[self.current_step]
        return step.label or f"{self.name} [{self.current_step + 1}/{len(self.steps)}]"


# =============================================================================
# Built-in scenarios
# =============================================================================
# The fault scenarios cross the firmware's factory thresholds with margin
# and last past its delays (ci/fault_scenarios.py checks them): cell OV
# above 3650 mV, released below 3400 mV; cell UV below 2700 mV, latched
# until a charge current; charge / discharge over-current at 110 A for
# more than 10 s; charge / discharge over-temperature above 55 / 60 °C;
# charge under-temperature below -10 °C, discharge below -15 °C
# (src/config/defaults.rs, src/alarms/).

BUILTIN_SCENARIOS = {
    "idle": Scenario("Idle", [
        ScenarioStep(999999, current_10ma=0, cell_voltages=3320,
                     soc_permille=800, label="Idle at 80% SOC"),
    ]),

    "charge": Scenario("Charge 0.5C", [
        ScenarioStep(5000, current_10ma=10000, cell_voltages=3200,
                     soc_permille=400, label="Charging at 100A"),
        ScenarioStep(5000, current_10ma=10000, cell_voltages=3350,
                     soc_permille=600, label="Charging — 60%"),
        ScenarioStep(5000, current_10ma=5000, cell_voltages=3450,
                     soc_permille=850, label="Tapering — 85%"),
        ScenarioStep(5000, current_10ma=500, cell_voltages=3500,
                     soc_permille=950, label="Near full — 95%"),
        ScenarioStep(5000, current_10ma=0, cell_voltages=3480,
                     soc_permille=1000, label="Full — 100%"),
    ]),

    "discharge": Scenario("Discharge 0.5C", [
        ScenarioStep(5000, current_10ma=-10000, cell_voltages=3400,
                     soc_permille=900, label="Discharging at 100A"),
        ScenarioStep(5000, current_10ma=-10000, cell_voltages=3300,
                     soc_permille=700, label="Discharging — 70%"),
        ScenarioStep(5000, current_10ma=-10000, cell_voltages=3200,
                     soc_permille=400, label="Discharging — 40%"),
        ScenarioStep(5000, current_10ma=-10000, cell_voltages=3100,
                     soc_permille=200, label="Low — 20%"),
        ScenarioStep(5000, current_10ma=-5000, cell_voltages=2900,
                     soc_permille=50, label="Critical — 5%"),
    ]),

    "cell_ov": Scenario("Cell Over-Voltage", [
        ScenarioStep(3000, current_10ma=5000, cell_voltages=3400,
                     soc_permille=800, label="Normal charge"),
        ScenarioStep(3000, current_10ma=5000,
                     cell_voltages=[3400]*3 + [3650] + [3400]*12,
                     label="Cell 4 rising"),
        ScenarioStep(5000, current_10ma=5000,
                     cell_voltages=[3400]*3 + [3750] + [3400]*12,
                     label="Cell 4 OV! (3750mV)"),
        ScenarioStep(5000, current_10ma=0,
                     cell_voltages=[3400]*3 + [3600] + [3400]*12,
                     label="Charge stopped, recovering"),
        ScenarioStep(5000, current_10ma=0, cell_voltages=3350,
                     label="Recovered, all cells 3350mV"),
    ]),

    "cell_uv": Scenario("Cell Under-Voltage", [
        ScenarioStep(3000, current_10ma=-10000, cell_voltages=3200,
                     soc_permille=300, label="Discharging"),
        ScenarioStep(3000, current_10ma=-10000,
                     cell_voltages=[3200]*5 + [2700] + [3200]*10,
                     label="Cell 6 dropping"),
        ScenarioStep(5000, current_10ma=-10000,
                     cell_voltages=[3200]*5 + [2400] + [3200]*10,
                     label="Cell 6 UV! (2400mV)"),
        ScenarioStep(5000, current_10ma=0,
                     cell_voltages=[3200]*5 + [2600] + [3200]*10,
                     label="Discharge stopped, recovering"),
        ScenarioStep(5000, current_10ma=2000,
                     cell_voltages=[3200]*5 + [2900] + [3200]*10,
                     label="Charging at 20A"),
    ]),

    "overcurrent_charge": Scenario("Charge Over-Current", [
        ScenarioStep(3000, current_10ma=5000, cell_voltages=3300,
                     label="Normal charge"),
        ScenarioStep(12000, current_10ma=15000, cell_voltages=3300,
                     label="OC! 150A charge"),
        ScenarioStep(5000, current_10ma=0, cell_voltages=3300,
                     label="Charge cut off"),
    ]),

    "overcurrent_discharge": Scenario("Discharge Over-Current", [
        ScenarioStep(3000, current_10ma=-5000, cell_voltages=3300,
                     label="Normal discharge"),
        ScenarioStep(12000, current_10ma=-15000, cell_voltages=3300,
                     label="OC! -150A discharge"),
        ScenarioStep(5000, current_10ma=0, cell_voltages=3300,
                     label="Discharge cut off"),
    ]),

    "high_temp": Scenario("High Temperature", [
        ScenarioStep(3000, cell_temps=250, label="Normal 25°C"),
        ScenarioStep(3000, cell_temps=450, label="Rising to 45°C"),
        ScenarioStep(5000, cell_temps=650, label="OT! 65°C"),
        ScenarioStep(5000, cell_temps=350, label="Cooling to 35°C"),
    ]),

    "low_temp": Scenario("Low Temperature", [
        ScenarioStep(3000, cell_temps=250, label="Normal 25°C"),
        ScenarioStep(3000, cell_temps=50, label="Dropping to 5°C"),
        ScenarioStep(5000, cell_temps=-120, label="UT! -12°C"),
        ScenarioStep(5000, cell_temps=100, label="Warming to 10°C"),
    ]),

    "imbalance": Scenario("Cell Imbalance", [
        ScenarioStep(3000, cell_voltages=3300, label="Balanced"),
        # No cell at 3300 mV, so every cell's reading moves with the step:
        # a cell held at exactly its "Balanced" value while the median moves
        # 40 mV is what the firmware's break-line check looks for (a frozen
        # reading, src/alarms/current.rs stuck_cells: 51 passes = 5.1 s),
        # and a 5 s step ends on one side of that or the other depending on
        # the AFE task's phase against the 100 ms pass. All below 3400 mV:
        # no balancing before the severe step.
        ScenarioStep(5000,
                     cell_voltages=[3390, 3370, 3350, 3330, 3310, 3290, 3270, 3250,
                                    3230, 3210, 3190, 3170, 3150, 3130, 3110, 3090],
                     label="Drifting apart (300mV spread)"),
        ScenarioStep(5000,
                     cell_voltages=[3500, 3450, 3400, 3350, 3300, 3250, 3200, 3150,
                                    3100, 3050, 3000, 2950, 2950, 2950, 2900, 2900],
                     label="Severe imbalance (600mV)"),
        ScenarioStep(5000,
                     cell_voltages=[3350, 3340, 3330, 3325, 3320, 3315, 3310, 3305,
                                    3300, 3295, 3290, 3285, 3280, 3275, 3270, 3265],
                     label="Balancing active"),
    ]),

    "short_circuit": Scenario("Short Circuit", [
        ScenarioStep(3000, current_10ma=-5000, cell_voltages=3300,
                     label="Normal discharge"),
        ScenarioStep(1000, current_10ma=-50000, cell_voltages=3300,
                     label="SHORT CIRCUIT! -500A"),
        ScenarioStep(5000, current_10ma=0, cell_voltages=3250,
                     label="MOSFET cut, waiting"),
    ]),

    "full_cycle": Scenario("Full Charge/Discharge Cycle", [
        ScenarioStep(3000, current_10ma=10000, cell_voltages=3200,
                     soc_permille=200, label="Charging from 20%"),
        ScenarioStep(3000, current_10ma=10000, cell_voltages=3350,
                     soc_permille=500, label="Charging — 50%"),
        ScenarioStep(3000, current_10ma=5000, cell_voltages=3450,
                     soc_permille=800, label="Charging — 80%"),
        ScenarioStep(3000, current_10ma=1000, cell_voltages=3500,
                     soc_permille=980, label="CV phase — 98%"),
        ScenarioStep(2000, current_10ma=0, cell_voltages=3480,
                     soc_permille=1000, label="Full, resting"),
        ScenarioStep(3000, current_10ma=-10000, cell_voltages=3400,
                     soc_permille=900, label="Discharging — 90%"),
        ScenarioStep(3000, current_10ma=-10000, cell_voltages=3300,
                     soc_permille=600, label="Discharging — 60%"),
        ScenarioStep(3000, current_10ma=-10000, cell_voltages=3200,
                     soc_permille=300, label="Discharging — 30%"),
        ScenarioStep(3000, current_10ma=-5000, cell_voltages=3050,
                     soc_permille=100, label="Low — 10%"),
        ScenarioStep(3000, current_10ma=0, cell_voltages=3000,
                     soc_permille=50, label="Empty, resting"),
    ]),
}


def load_scenario_file(path):
    """Load scenarios from a JSON file.

    Format:
    {
        "scenario_name": {
            "loop": false,
            "steps": [
                {
                    "duration_ms": 5000,
                    "current_10ma": -10000,
                    "cell_voltages": 3300,
                    "cell_temps": 250,
                    "soc_permille": 800,
                    "label": "Discharging"
                }
            ]
        }
    }
    """
    with open(path) as f:
        data = json.load(f)

    scenarios = {}
    for name, sdef in data.items():
        if name.startswith('_'):
            continue
        steps = []
        for sdata in sdef.get('steps', []):
            dur = sdata.pop('duration_ms', 5000)
            steps.append(ScenarioStep(dur, **sdata))
        scenarios[name] = Scenario(
            name, steps, loop=sdef.get('loop', False))
    return scenarios


class ScenarioRunner:
    """Manages scenario execution alongside the emulator."""

    def __init__(self, battery):
        self.battery = battery
        self.scenarios = dict(BUILTIN_SCENARIOS)
        self.active = None
        self.active_name = None

    def load_file(self, path):
        """Load additional scenarios from JSON file."""
        loaded = load_scenario_file(path)
        self.scenarios.update(loaded)
        log.info(f"Loaded {len(loaded)} scenarios from {path}")

    def list(self):
        """Return list of (name, description) tuples."""
        return [(name, s.name) for name, s in sorted(self.scenarios.items())]

    def start(self, name, vtime_ms):
        """Start a scenario by name."""
        if name not in self.scenarios:
            log.warning(f"Unknown scenario: {name}")
            return False
        self.active = self.scenarios[name]
        self.active_name = name
        self.active.start(vtime_ms)
        log.info(f"Scenario started: {self.active.name}")
        return True

    def stop(self):
        """Stop the active scenario."""
        if self.active:
            log.info(f"Scenario stopped: {self.active.name}")
        self.active = None
        self.active_name = None

    def tick(self, vtime_ms):
        """Advance active scenario. Returns label or None."""
        if not self.active:
            return None
        label = self.active.tick(vtime_ms, self.battery)
        if self.active.finished:
            log.info(f"Scenario finished: {self.active.name}")
            self.active = None
            self.active_name = None
        return label
