"""
quick_demo.py - Quick Demo Mode: CONTINUOUS piston motion while the Pixy camera is scanned,
using the same direct PCA9685 commands that worked by hand:

    i2c = busio.I2C(board.SCL, board.SDA); pca = PCA9685(i2c, address=0x40)
    pca.frequency = 50; motor = pca.channels[12]; motor.duty_cycle = 5780

How it moves
  * The motor runs smoothly at the selected duty while the camera is polled WITHOUT blocking
    (the newest camera frame is taken if one has arrived; the loop never waits for the camera).
  * The moment a complete block is confirmed in consecutive frames, neutral 5780 is written -
    before any printing, logging or navigation message.
  * One continuous run may last at most MAX_CONTINUOUS_MOTOR_TIME = 3.0 s. If 3.0 s is reached
    before the expected block, neutral is written and a TIMEOUT fault is latched. Nothing moves
    again until you inspect the crank and type ACK. The motor is never restarted automatically.
  * Travel protection is a TIME BUDGET: total forward motor-on seconds allowed since the piston was
    last confirmed at home (your verified safe crank travel). It is never reset by a new station or
    a new block, only by confirming home.
  * Crank position is an ESTIMATE (forward motor-on seconds since home; there is no encoder).
    The duty can change with that estimate (beginning / middle / end regions) without stopping.
  * Automatic retraction is not performed in Quick Demo. Retract with motor_test.py.

Files
  demo_config.json        settings (prepopulated with the confirmed hardware values)
  demo_state.json         motor-on time counters, home flag, latched faults (survives restarts)
  demo_state_dryrun.json  the same for --dry-run, so dry runs never touch the real counters
"""

import collections
import copy
import json
import os
import time

import delivery_protocol as P
from config_manager import ConfigManager, _atomic_write_json, timestamp
from motor_controller import AdafruitPCA9685Driver, KeyWatcher, NullKeys, register_readback
from pixy_controller import BlockAnalyzer, BlockSequenceDetector, CameraError, Detection, Frame

HERE = os.path.dirname(os.path.abspath(__file__))
DEMO_CONFIG_PATH = os.path.join(HERE, "demo_config.json")
DEMO_STATE_PATH = os.path.join(HERE, "demo_state.json")
DRY_RUN_STATE_PATH = os.path.join(HERE, "demo_state_dryrun.json")

MAX_CONTINUOUS_MOTOR_TIME = 3.0      # seconds - hard cap for ANY single continuous motor run
LOOP_SLEEP_S = 0.005                 # control loop period while the motor runs
FORWARD, REVERSE = "forward", "reverse"
REGIONS = ("beginning", "middle", "end")

CONFIRMED_HARDWARE = {
    "i2c_bus": 1, "i2c_address": 0x40, "channel": 12, "frequency_hz": 50,
    "neutral_duty": 5780, "forward_below_neutral": True,
}
CONFIRMED_CAMERA = {"red_signature": 1, "green_signature": 2, "yellow_signature": 3,
                    "motion_axis": "x", "motion_direction": -1}

DEFAULT_DEMO_CONFIG = {
    "_about": ("Quick Demo settings. Change them from the terminal: "
               "python3 delivery_controller.py --demo-setup   or   --demo-set KEY=VALUE"),
    "schema": 3,
    "hardware": dict(CONFIRMED_HARDWARE),
    "motion": {
        "MAX_CONTINUOUS_MOTOR_TIME": MAX_CONTINUOUS_MOTOR_TIME,
        "max_duty_offset": 800,          # never command farther than this from neutral
        "frame_timeout_s": 0.5,          # no new camera frame for this long while moving -> neutral + fault
        "dry_run_max_run_s": 15.0,       # --dry-run only (motor never energised): time to slide blocks by hand
        "dry_run_final_eject_s": 1.0,    # --dry-run only, when travel.final_eject_s is not set
        "confirm_frames": 3,
        "next_confirm_frames": 5,        # frames in a row that must show the NEXT block in front             # consecutive camera frames needed to accept a block
        "first_look_s": 1.5,             # time spent reading the (stationary) first block before GO starts it
        "detect_tolerance_fraction": 0.35,   # next block counts when its front edge is within 0.35 block of
                                             # where the first block's front edge was (the detection position)
        "lane_tolerance_fraction": 0.6,  # blobs farther than 0.6 block (sideways) from the block lane are ignored
        "final_absent_frames": 6,        # consecutive frames without the last block before it counts as gone
        "min_extent_ratio": 0.75,        # a block's visible length must be >= 75 % of its height (square face);
                                         # 0.90 rejected real blobs whose coloured face reads slightly narrow
        "min_extent_ratio_clipped": 0.90,    # ...but >= 90 % when the blob touches the image edge behind it
        "step_s": 0.06,                  # unloading pushes in short steps of this many seconds, then stops and
                                         # looks with the motor STILL (blocks blur when moving close to the
                                         # camera, and one long push dropped 2 blocks). 0 = one continuous push
        "step_settle_s": 0.10,           # after each step: wait this long for the crank to stop...
        "step_look_s": 0.15,             # ...then read the stationary camera this long before the next step
        "allow_top_bottom_edge": True,   # blocks sit at a fixed height on the platform, so a block touching
                                         # the top/bottom of the image is still a whole block along the push
    },
    "profiles": {r: {"forward_duty": 5600, "reverse_duty": 6100} for r in REGIONS},
    "regions": {
        "middle_starts_at_s": None,      # ESTIMATED crank position = forward motor-on seconds since home
        "end_starts_at_s": None,         # None = the whole stroke uses the 'beginning' duties
    },
    "travel": {                          # enter your VERIFIED values (never invented by the program)
        "forward_budget_s": None,        # total forward motor-on seconds from home to max safe extension
        "final_eject_s": None,           # MAXIMUM continuous run for the last block (<= 3.0); stops earlier
                                         # as soon as the camera sees the block leave
        "reverse_budget_s": None,        # total reverse motor-on seconds allowed (motor_test.py attached mode)
        "forward_budget_source": None,   # how the value was obtained: "measured ..." or "PROVISIONAL ..."
        "final_eject_source": None,
    },
    "retraction": {"auto_retract_enabled": False,
                   "_note": "Quick Demo never retracts automatically; use motor_test.py"},
    "camera": dict(CONFIRMED_CAMERA),
}

# Short names accepted by --demo-set
SET_ALIASES = {
    "forward_budget_s": "travel.forward_budget_s", "final_eject_s": "travel.final_eject_s",
    "reverse_budget_s": "travel.reverse_budget_s", "middle_starts_at_s": "regions.middle_starts_at_s",
    "end_starts_at_s": "regions.end_starts_at_s", "frame_timeout_s": "motion.frame_timeout_s",
    "forward_duty": "profiles.*.forward_duty", "reverse_duty": "profiles.*.reverse_duty",
    "neutral_duty": "hardware.neutral_duty",
    "step_s": "motion.step_s", "step_settle_s": "motion.step_settle_s", "step_look_s": "motion.step_look_s",
}


class DemoFault(Exception):
    pass


class OperatorStop(Exception):
    pass


def _merge(defaults, loaded):
    out = copy.deepcopy(defaults)
    for k, v in (loaded or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _merge(out[k], v)
        else:
            out[k] = v
    return out


PROVISIONAL = "PROVISIONAL - entered by hand, NOT physically verified"


def upgrade_demo_config(loaded):
    """Convert older demo_config.json files. Schema 1 (pulses/steps) -> 2 (time budget) -> 3 (sources)."""
    notes = []
    if loaded.get("schema", 1) >= 3:
        return loaded, notes
    if loaded.get("schema", 1) == 2:
        data = copy.deepcopy(loaded)
        travel = data.setdefault("travel", {})
        for key, src in (("forward_budget_s", "forward_budget_source"), ("final_eject_s", "final_eject_source")):
            if travel.get(key) is not None and not travel.get(src):
                travel[src] = PROVISIONAL
                notes.append("travel.%s = %r kept but labelled %s" % (key, travel[key], PROVISIONAL))
        data["schema"] = 3
        notes.append("demo_config.json updated to schema 3 (block tracking settings added)")
        return data, notes
    data = copy.deepcopy(loaded)
    for region, prof in data.get("profiles", {}).items():
        for k in ("forward_pulse_s", "reverse_pulse_s"):
            if k in prof:
                prof.pop(k)
    if "regions" in data:
        if data["regions"].get("middle_starts_at_step") is not None or data["regions"].get("end_starts_at_step") is not None:
            notes.append("step-based region boundaries removed (they cannot be converted to seconds); "
                         "set middle_starts_at_s / end_starts_at_s if you need them")
        data["regions"] = {"middle_starts_at_s": None, "end_starts_at_s": None}
    lim = data.pop("limits", {}) or {}
    travel = data.setdefault("travel", {})
    if lim.get("max_forward_time_s") is not None:
        travel["forward_budget_s"] = lim["max_forward_time_s"]
        notes.append("forward_budget_s = your measured max_forward_time_s (%.3f s)" % lim["max_forward_time_s"])
    if lim.get("max_reverse_time_s") is not None:
        travel["reverse_budget_s"] = lim["max_reverse_time_s"]
        notes.append("reverse_budget_s = your measured max_reverse_time_s (%.3f s)" % lim["max_reverse_time_s"])
    if lim.get("final_eject_step") is not None:
        notes.append("final_eject_step cannot be converted to seconds; set final_eject_s")
    data.pop("records", None)
    for k in ("settle_s", "frames_per_look", "blank_look_retries", "dry_run_max_steps"):
        data.get("motion", {}).pop(k, None)
    data["schema"] = 3
    for key, src in (("forward_budget_s", "forward_budget_source"), ("final_eject_s", "final_eject_source")):
        if travel.get(key) is not None:
            travel[src] = "measured with the earlier step procedure (converted)" if key == "forward_budget_s" else PROVISIONAL
    notes.append("demo_config.json converted to continuous motion (time budget instead of steps)")
    return data, notes


# ==========================================================================
# Settings
# ==========================================================================
class DemoConfig:
    def __init__(self, path=DEMO_CONFIG_PATH, main_config_path=None, autosave=True):
        self.path = path
        self.autosave = autosave
        self.notes = []
        if os.path.exists(path):
            with open(path) as handle:
                loaded, self.notes = upgrade_demo_config(json.load(handle))
            self.data = _merge(DEFAULT_DEMO_CONFIG, loaded)
            if self.notes:
                self.save()
        else:
            self.data = copy.deepcopy(DEFAULT_DEMO_CONFIG)
            self._seed_from_main(main_config_path)
            self.save()

    def _seed_from_main(self, main_config_path):
        path = main_config_path or os.path.join(os.path.dirname(os.path.abspath(self.path)), "config.json")
        if not os.path.exists(path):
            self.notes.append("no config.json found - using the confirmed hardware values only")
            return
        try:
            main = ConfigManager(path=path, autosave=False)
        except Exception as exc:
            self.notes.append("config.json not readable (%s) - using confirmed values" % exc)
            return
        c = main.camera
        for key in CONFIRMED_CAMERA:
            if c.get(key) is not None and c.get(key) != CONFIRMED_CAMERA[key]:
                self.notes.append("config.json camera.%s=%r kept (you calibrated it)" % (key, c[key]))
                self.data["camera"][key] = c[key]
        self.notes.append("camera thresholds and navigation topics are read from config.json")

    def save(self):
        if self.autosave:
            _atomic_write_json(self.path, self.data)

    @property
    def hw(self):
        return self.data["hardware"]

    @property
    def motion(self):
        return self.data["motion"]

    @property
    def travel(self):
        return self.data["travel"]

    def region_for(self, position_s):
        r = self.data["regions"]
        if r["end_starts_at_s"] is not None and position_s >= r["end_starts_at_s"]:
            return "end"
        if r["middle_starts_at_s"] is not None and position_s >= r["middle_starts_at_s"]:
            return "middle"
        return "beginning"

    def duty_at(self, direction, position_s):
        return int(self.data["profiles"][self.region_for(position_s)]["%s_duty" % direction])

    def duty_problem(self, direction, duty):
        n = self.hw["neutral_duty"]
        if not isinstance(duty, int) or isinstance(duty, bool):
            return "duty must be a whole number"
        if abs(duty - n) > self.motion["max_duty_offset"]:
            return "duty %d is more than %d from neutral %d" % (duty, self.motion["max_duty_offset"], n)
        if duty >> 4 == n >> 4:
            return "duty %d is the same register value as neutral (%d)" % (duty, register_readback(n))
        want_below = self.hw["forward_below_neutral"] if direction == FORWARD else not self.hw["forward_below_neutral"]
        if (duty < n) != want_below:
            return "%s duty must be %s neutral %d (got %d)" % (direction, "below" if want_below else "above", n, duty)
        return None

    @staticmethod
    def duration_problem(seconds):
        if not isinstance(seconds, (int, float)) or seconds <= 0:
            return "duration must be greater than 0"
        if seconds > MAX_CONTINUOUS_MOTOR_TIME:
            return "duration %.2f s exceeds MAX_CONTINUOUS_MOTOR_TIME %.1f s" % (seconds, MAX_CONTINUOUS_MOTOR_TIME)
        return None

    def config_problems(self):
        out = []
        for region in REGIONS:
            for direction in (FORWARD, REVERSE):
                d = self.duty_problem(direction, self.data["profiles"][region]["%s_duty" % direction])
                if d:
                    out.append("profiles.%s: %s" % (region, d))
        r = self.data["regions"]
        if r["middle_starts_at_s"] is not None and r["end_starts_at_s"] is not None \
                and r["end_starts_at_s"] <= r["middle_starts_at_s"]:
            out.append("regions.end_starts_at_s must be after regions.middle_starts_at_s")
        t = self.travel
        for key in ("forward_budget_s", "reverse_budget_s"):
            if t[key] is not None and (not isinstance(t[key], (int, float)) or t[key] <= 0):
                out.append("travel.%s must be a positive number of seconds" % key)
        if t["final_eject_s"] is not None:
            p = self.duration_problem(t["final_eject_s"])
            if p:
                out.append("travel.final_eject_s: " + p)
        return out

    def readiness_problems(self):
        """Why POWERED Quick Demo is disabled (empty list = enabled)."""
        out = self.config_problems()
        for key in ("forward_budget_s", "final_eject_s"):
            if self.travel[key] is None:
                out.append("travel.%s is not set -> python3 delivery_controller.py --demo-set %s=SECONDS "
                           "(use your verified value)" % (key, key))
        return out

    def provisional_items(self):
        out = []
        for key, src in (("forward_budget_s", "forward_budget_source"), ("final_eject_s", "final_eject_source")):
            if self.travel[key] is not None and not str(self.travel.get(src) or "").startswith("measured"):
                out.append("travel.%s = %s s is %s" % (key, self.travel[key], self.travel.get(src) or PROVISIONAL))
        return out

    def set_value(self, key, text, source=None):
        """--demo-set KEY=VALUE. Returns a message; raises ValueError if refused (nothing saved)."""
        path = SET_ALIASES.get(key, key)
        if text.strip().lower() in ("none", "null", ""):
            value = None
        else:
            try:
                value = int(text) if path.endswith("_duty") else float(text)
            except ValueError:
                raise ValueError("%s needs a number (got %r)" % (key, text))
        if path.endswith("_duty") and value is None:
            raise ValueError("a duty cannot be empty")
        backup = copy.deepcopy(self.data)
        parts = path.split(".")
        targets = REGIONS if parts[1:2] == ["*"] else None
        if parts[0] not in self.data or (targets is None and len(parts) < 2):
            raise ValueError("unknown setting %r" % key)
        if targets:
            for region in targets:
                self.data["profiles"][region][parts[2]] = value
        else:
            node = self.data
            for p in parts[:-1]:
                if not isinstance(node.get(p), dict):
                    raise ValueError("unknown setting %r" % key)
                node = node[p]
            if parts[-1] not in node or parts[-1].startswith("_"):
                raise ValueError("unknown setting %r" % key)
            node[parts[-1]] = value
        problems = self.config_problems()
        if problems:
            self.data = backup
            raise ValueError("; ".join(problems))
        label = ""
        for key, src in (("travel.forward_budget_s", "forward_budget_source"),
                         ("travel.final_eject_s", "final_eject_source")):
            if path == key:
                self.travel[src] = None if value is None else (source or PROVISIONAL)
                label = " (%s)" % self.travel[src] if value is not None else ""
        self.save()
        return "%s = %r saved%s" % (path, value, label)

    def lines(self):
        hw, t, reg = self.hw, self.travel, self.data["regions"]
        out = ["Motor: bus %d, address 0x%02X, channel %d, %d Hz, neutral %d (register %d), "
               "MAX_CONTINUOUS_MOTOR_TIME %.1f s" % (hw["i2c_bus"], hw["i2c_address"], hw["channel"],
                                                     hw["frequency_hz"], hw["neutral_duty"],
                                                     register_readback(hw["neutral_duty"]), MAX_CONTINUOUS_MOTOR_TIME),
               "Regions (ESTIMATED position = forward motor-on s since home): middle from %s s, end from %s s"
               % (reg["middle_starts_at_s"], reg["end_starts_at_s"])]
        for region in REGIONS:
            p = self.data["profiles"][region]
            out.append("  %-9s forward duty %d | reverse duty %d" % (region, p["forward_duty"], p["reverse_duty"]))
        out.append("Travel: forward budget %s s [%s] | final ejection run max %s s [%s] | reverse budget %s s" % (
            t["forward_budget_s"], t.get("forward_budget_source") or "not set", t["final_eject_s"],
            t.get("final_eject_source") or "not set", t["reverse_budget_s"]))
        c = self.data["camera"]
        out.append("Camera signatures: red %s, green %s, yellow %s, motion %s %+d | automatic retraction: OFF" % (
            c["red_signature"], c["green_signature"], c["yellow_signature"], c["motion_axis"].upper(),
            c["motion_direction"]))
        return out


class DemoState:
    DEFAULT = {"home_verified": False, "position_known": False, "fwd_time_s": 0.0, "rev_time_s": 0.0,
               "moving": False, "fault": None, "updated": None}

    def __init__(self, path=DEMO_STATE_PATH, autosave=True):
        self.path, self.autosave = path, autosave
        self.data = dict(self.DEFAULT)
        if os.path.exists(path):
            try:
                with open(path) as handle:
                    loaded = json.load(handle)
                self.data.update({k: v for k, v in loaded.items() if k in self.DEFAULT})
            except ValueError:
                self.data.update(home_verified=False, fault="demo_state.json unreadable; position unknown")
        if self.data.get("moving"):
            self.data.update(moving=False, home_verified=False, position_known=False,
                             fault=self.data.get("fault") or "Program stopped while the motor was running. "
                             "Piston position is UNCERTAIN. Check it, move it home (motor_test.py or by hand "
                             "with motor power off), then confirm home.")
            self.save()

    def save(self):
        self.data["updated"] = timestamp()
        if self.autosave:
            _atomic_write_json(self.path, self.data)

    def update(self, **kw):
        self.data.update(kw)
        self.save()

    def confirm_home(self):
        self.update(home_verified=True, position_known=True, fwd_time_s=0.0, rev_time_s=0.0)

    def estimate_text(self):
        d = self.data
        return ("ESTIMATED piston position: %.2f s forward and %.2f s reverse motor-on time since home was "
                "last confirmed%s" % (d["fwd_time_s"], d["rev_time_s"],
                                      "" if d["home_verified"] else " (not at confirmed home)"))


# ==========================================================================
# Motor
# ==========================================================================
class DryRunDriver:
    """--dry-run: records requests, never touches the PCA9685."""

    def __init__(self):
        self.regs, self.writes, self.listeners = {}, [], []

    def set_frequency(self, hz):
        return float(hz)

    def write_duty(self, channel, duty):
        self.regs[channel] = register_readback(duty)
        self.writes.append((channel, duty))
        for fn in self.listeners:
            fn(channel, duty)

    def read_duty(self, channel):
        return self.regs.get(channel, 0)

    def close(self):
        pass


class DemoMotor:
    def __init__(self, dcfg, state, driver=None, dry_run=False, clock=time.monotonic,
                 sleep=time.sleep, log=print):
        self.dcfg, self.state, self.driver, self.dry_run = dcfg, state, driver, dry_run
        self.clock, self.sleep, self.log = clock, sleep, log
        self.last_neutral_ok, self.last_readback = None, None
        self.runs = []                 # (direction, [duties written], target_s, actual_s, outcome)
        self.last_command_readback = None   # register value read right after the motor command
        self.connected = False
        self._run_start = None
        self._run_direction = None

    @property
    def channel(self):
        return int(self.dcfg.hw["channel"])

    @property
    def neutral_duty(self):
        return int(self.dcfg.hw["neutral_duty"])

    @property
    def fault(self):
        return self.state.data.get("fault")

    @property
    def max_run_s(self):
        """3.0 s for the real motor. --dry-run (never energised) uses its own simulated window."""
        return self.dcfg.motion["dry_run_max_run_s"] if self.dry_run else MAX_CONTINUOUS_MOTOR_TIME

    def connect(self):
        hw = self.dcfg.hw
        if self.driver is None:
            self.driver = DryRunDriver() if self.dry_run else AdafruitPCA9685Driver(hw["i2c_bus"], hw["i2c_address"])
        self.driver.set_frequency(hw["frequency_hz"])
        self.connected = True
        if not self.neutral():
            raise DemoFault(self.fault)

    def neutral(self):
        """Write neutral (3 tries) then read the register back. Failure latches a power-disconnect fault."""
        if self.driver is None:
            return True
        ok = False
        for _ in range(3):
            try:
                self.driver.write_duty(self.channel, self.neutral_duty)
                ok = True
                break
            except Exception:
                continue
        rb = None
        if ok:
            try:
                rb = self.driver.read_duty(self.channel)
            except Exception:
                rb = None
        ok = ok and rb is not None and abs(rb - self.neutral_duty) < 16
        self.last_neutral_ok, self.last_readback = ok, rb
        if not ok:
            self.state.update(fault="NEUTRAL NOT CONFIRMED (register readback %r). DISCONNECT MOTOR POWER "
                                    "NOW with the physical cutoff." % (rb,))
        return ok

    def neutral_text(self):
        if self.dry_run:
            return "[DRY RUN] motor not energised; neutral only recorded in software."
        if self.last_neutral_ok:
            return ("Neutral %d written to channel %d; register reads %s. Register readback is software only - "
                    "LOOK at the motor to confirm it stopped." % (self.neutral_duty, self.channel, self.last_readback))
        return "NEUTRAL NOT CONFIRMED. DISCONNECT MOTOR POWER NOW."

    def position_s(self):
        """ESTIMATED crank position: forward motor-on seconds since home (live during a forward run)."""
        pos = self.state.data["fwd_time_s"]
        if self._run_start is not None and self._run_direction == FORWARD:
            pos += self.clock() - self._run_start
        return pos

    def budget_left(self, direction):
        t = self.dcfg.travel
        if direction == FORWARD:
            return None if t["forward_budget_s"] is None else t["forward_budget_s"] - self.state.data["fwd_time_s"]
        return None if t["reverse_budget_s"] is None else t["reverse_budget_s"] - self.state.data["rev_time_s"]

    def run(self, direction, target_s=None, duty=None, poll=None, keys=None, enforce_budget=True):
        """
        One CONTINUOUS run. Duty follows the estimated crank position (region profiles) unless a fixed
        `duty` is given. Ends at the first of:
          poll() returns a value     -> ('detected', value)   [neutral written first]
          target_s reached           -> ('target', None)
          stop key                   -> OperatorStop
          budget used up             -> DemoFault (travel budget)
          max run time reached       -> DemoFault TIMEOUT (latched; ACK needed)
        Any exception (camera, navigation, keyboard interrupt) writes neutral first, then propagates.
        Returns (outcome, value, actual_seconds).
        """
        if self.fault:
            raise DemoFault("fault latched: %s" % self.fault)
        if not self.connected:
            raise DemoFault("motor not initialised")
        if target_s is not None:
            problem = self.dcfg.duration_problem(target_s) if not self.dry_run else None
            if problem:
                raise DemoFault("movement refused: " + problem)
        if duty is not None:
            problem = self.dcfg.duty_problem(direction, duty)
            if problem:
                raise DemoFault("movement refused: " + problem)
        limit = self.max_run_s
        budget = self.budget_left(direction) if enforce_budget else None
        if enforce_budget and budget is None:
            raise DemoFault("%s travel budget not set (python3 delivery_controller.py --demo-set %s_budget_s=SECONDS)"
                            % (direction, direction))
        if budget is not None and target_s is not None and target_s > budget + 1e-9:
            raise DemoFault("movement refused: %.2f s would exceed the remaining %s travel budget (%.2f s)"
                            % (target_s, direction, budget))
        if budget is not None and budget <= 0:
            raise DemoFault("%s travel budget used up (%.2f s since home). Retract, confirm home." % (
                direction, self.state.data["fwd_time_s" if direction == FORWARD else "rev_time_s"]))
        keys = keys or NullKeys()
        written = []
        outcome, value = None, None
        self.state.update(moving=True)                     # saved BEFORE energising
        t0 = self.clock()
        self._run_start, self._run_direction = t0, direction
        current = None
        try:
            while True:
                elapsed = self.clock() - t0
                want = duty if duty is not None else self.dcfg.duty_at(direction, self.position_s())
                if want != current:
                    if current is not None:
                        problem = self.dcfg.duty_problem(direction, want)
                        if problem:
                            raise DemoFault("region duty refused: " + problem)
                    elif duty is None:
                        problem = self.dcfg.duty_problem(direction, want)
                        if problem:
                            raise DemoFault("movement refused: " + problem)
                    self.driver.write_duty(self.channel, int(want))
                    if current is None:
                        try:
                            self.last_command_readback = self.driver.read_duty(self.channel)
                        except Exception:
                            self.last_command_readback = None
                    current = want
                    written.append(int(want))
                if target_s is not None and elapsed >= target_s:
                    outcome = "target"
                    break
                if elapsed >= limit:
                    outcome = "timeout"
                    break
                if budget is not None and elapsed >= budget:
                    outcome = "budget"
                    break
                if keys.poll() in (" ", "s", "q"):
                    outcome = "key"
                    break
                if poll is not None:
                    value = poll()
                    if value is not None:
                        outcome = "detected"
                        break
                self.sleep(LOOP_SLEEP_S)
        finally:
            ok = self.neutral()                                 # FIRST thing after the loop
            actual = self.clock() - t0
            self._run_start = self._run_direction = None
            d = self.state.data
            key = "fwd_time_s" if direction == FORWARD else "rev_time_s"
            d[key] = round(d[key] + actual, 4)
            d["moving"] = not ok
            d["home_verified"] = False
            self.state.save()
            self.runs.append((direction, written, target_s, actual, outcome))
        if not ok:
            raise DemoFault(self.fault)
        if outcome == "timeout":
            if self.dry_run:
                raise DemoFault("[DRY RUN] simulated run window of %.0f s ended before the expected block" % limit)
            self.state.update(fault="TIMEOUT: the motor ran %.1f s (MAX_CONTINUOUS_MOTOR_TIME) without the "
                                    "expected block. Neutral was written. Check the crank and blocks, then type ACK."
                              % MAX_CONTINUOUS_MOTOR_TIME)
            raise DemoFault(self.fault)
        if outcome == "budget":
            raise DemoFault("%s travel budget used up (%.2f s of %.2f s since home)" % (
                direction, self.state.data["fwd_time_s" if direction == FORWARD else "rev_time_s"],
                self.dcfg.travel["%s_budget_s" % direction]))
        if outcome == "key":
            raise OperatorStop("stopped by operator key")
        return outcome, value, actual

    def close(self):
        try:
            self.neutral()
        finally:
            if self.driver is not None and not isinstance(self.driver, DryRunDriver):
                try:
                    self.driver.close()
                except Exception:
                    pass


# ==========================================================================
# Keyboard-simulated camera (dry run without a camera)
# ==========================================================================
class KeyboardCamera:
    """
    For --dry-run without a camera. You type the loaded colours (front first). The blocks sit in a
    touching row: the front block is fully in view at the detection position and the others are
    behind it. Simulated forward motor time pushes the row; the front block 'falls' when the next
    block reaches the detection position - the same geometry as the real platform.
    """
    W, H = 316, 208
    SIZE = 100
    DETECT_LEAD = 230          # motion-coordinate pixels
    SPEED = 150.0              # pixels per simulated second of forward motor time

    def __init__(self, colors, cam_cfg, position_fn):
        self.colors = list(colors)
        self.sig = {c: cam_cfg["%s_signature" % c] for c in ("red", "yellow", "green")}
        self.direction = int(cam_cfg.get("motion_direction") or 1)
        self.position_fn = position_fn
        self.seq = 0
        self.info = {"width": self.W, "height": self.H}

    def _frame(self):
        offset = self.SPEED * self.position_fn()
        S, P = self.SIZE, self.DETECT_LEAD
        groups = []
        for i, color in enumerate(self.colors):
            lead = P - i * S + offset
            if lead >= P + S:            # the next block has reached the detection position -> fallen
                continue
            if groups and groups[-1][0] == color:
                groups[-1][1] = lead - S
            else:
                groups.append([color, lead - S, lead])
        dets = []
        for color, lo, hi in groups:
            lo, hi = max(lo, 0.0), min(hi, float(self.W))
            if hi - lo < 2:
                continue
            x = (lo + hi) / 2.0
            if self.direction < 0:
                x = self.W - x
            dets.append(Detection(self.sig[color], int(round(x)), 104, int(round(hi - lo)), S, 1, 10))
        self.seq += 1
        return Frame(self.seq, time.monotonic(), self.W, self.H, dets)

    def latest(self):
        return self._frame()

    def wait_for_frame(self, after_seq, timeout):
        return self._frame()

    def close(self):
        pass


# ==========================================================================
# Front-block tracking during one continuous run
# ==========================================================================
def perp_center(analyzer, det):
    return det.y if analyzer.axis == "x" else det.x


def describe_blobs(analyzer, frame):
    """One diagnostic line per blob, front-most first: signature, colour, centre, size, edges, verdict."""
    out = []
    blobs = []
    for d in frame.blocks:
        try:
            blobs.append(analyzer.to_blob(d, frame.width, frame.height))
        except Exception:
            continue
    for b in sorted(blobs, key=lambda b: -b.lead):
        d = b.det
        full, why = analyzer.is_full(b)
        if b.color is None:
            verdict = "REJECTED: signature %d is not red/green/yellow" % d.sig
        else:
            verdict = "OK: full block" if full else "REJECTED: %s" % why
            if full and b.perp_clipped:
                verdict += " (touches top/bottom of image - allowed)"
        out.append("sig %d (%s) centre x=%d y=%d  w=%d h=%d  edges L=%d R=%d T=%d B=%d (frame %dx%d) -> %s" % (
            d.sig, b.color or "?", d.x, d.y, d.w, d.h, d.x - d.w // 2, d.x + d.w // 2, d.y - d.h // 2,
            d.y + d.h // 2, frame.width, frame.height, verdict))
    return out


class BlockTracker:
    """
    Tracks the block row while the piston pushes it. Positions are "motion coordinates": pixels along
    the pushing direction (camera X with direction -1 is handled for you); "lead" = front edge,
    "trail" = back edge, L = image length. Works when the camera is so close that the front block
    starts near the image edge, touches it after a few pixels, or covers the whole image.

    Movement evidence (a commanded motor is never proof): the front block's front edge advanced by half
    a block or all the way to the image edge (whichever is smaller), or its back edge advanced by 40 %
    of a block, or - when the old block fell within one push - the block now in front has its front edge
    at least 40 % of a block ahead of where the old block's back edge started.

    mode 'next' : the next block counts ONLY when ALL of these hold for `next_confirm_frames` frames
                  in a row:
                    1. movement evidence (above);
                    2. the front-most blob in the block lane is a DIFFERENT block from the old front block:
                       its back edge is at least half a block behind the old block's back edge, or the old
                       block had been pushed onto the image edge and the front-most blob is now clear of
                       it, or its colour differs;
                    3. it is a recognised colour with the same height as the old block;
                    4. if both edges can be compared, only ONE block went: the new front edge is not more
                       than half a block behind the old block's back edge (otherwise: fault, 2 blocks
                       dropped).
                  A dropout of the front block before it moved, a block already visible behind it, or a
                  flicker shorter than the confirmation cannot trigger a delivery.
    mode 'final': 'gone' when movement evidence exists and the lane has then been empty for
                  `final_absent_frames` frames.
    Blobs outside the block lane (sideways) are ignored.
    """

    def __init__(self, analyzer, reference, detect_lead, motion, mode, size_tolerance=0.30, block_len=None):
        self.a = analyzer
        self.mode = mode
        self.size = float(reference.perp)
        self.color = reference.color
        self.length = float(block_len or (reference.along if not (reference.lead_clipped or reference.trail_clipped)
                                          else reference.perp))
        self.q = perp_center(analyzer, reference.det)
        self.detect_lead = float(detect_lead)
        self.start_lead = float(reference.L if reference.lead_clipped else reference.lead)
        self.max_lead = self.start_lead
        self.start_trail = None if reference.trail_clipped else float(reference.trail)
        self.front_trail = self.start_trail
        # where the NEXT block's front edge started: touching the old block's back edge
        self.next_start = self.start_trail if self.start_trail is not None else self.start_lead - self.length
        self.next_max = None
        self.L = float(reference.L)
        self.confirm = int(motion.get("next_confirm_frames", max(5, motion["confirm_frames"])))
        self.lane_tol = motion["lane_tolerance_fraction"] * self.size
        self.absent_needed = int(motion["final_absent_frames"])
        self.size_tol = size_tolerance
        self.inside_margin = max(0.10 * self.size, float(analyzer.cfg["edge_clearance_px"]) + 3.0)
        room = self.L - self.start_lead
        self.lead_needed = max(min(0.5 * self.length, 0.8 * room), 3.0)
        self.trail_needed = 0.4 * self.length
        self.at_edge = bool(reference.lead_clipped)
        self.count = 0
        self.cand = None
        self.unknown = 0
        self.absent = 0
        self.frames = 0
        self.reason = "no camera frame yet"

    @property
    def lead_advance(self):
        return self.max_lead - self.start_lead

    @property
    def trail_advance(self):
        if self.start_trail is None or self.front_trail is None:
            return 0.0
        return self.front_trail - self.start_trail

    @property
    def next_advance(self):
        return 0.0 if self.next_max is None else self.next_max - self.next_start

    @property
    def advance_px(self):
        return max(self.lead_advance, self.trail_advance, self.next_advance)

    @property
    def size_px(self):
        return self.length

    @property
    def moved(self):
        return (self.lead_advance >= self.lead_needed or self.trail_advance >= self.trail_needed
                or self.next_advance >= self.trail_needed)

    def lane(self, blobs):
        return [b for b in blobs if abs(perp_center(self.a, b.det) - self.q) <= self.lane_tol
                and b.perp >= 0.5 * self.size]

    def _different(self, lb):
        if self.front_trail is not None and lb.trail < self.front_trail - 0.5 * self.length:
            return True
        if self.at_edge and self.moved and not lb.lead_clipped:
            return True
        return lb.color is not None and self.color is not None and lb.color != self.color

    def update(self, frame):
        an = self.a.analyze(frame)
        if an.error:
            return "fault", an.error
        self.frames += 1
        blobs = self.lane(an.blobs)
        if not blobs:
            self.count, self.cand = 0, None
            self.absent += 1
            self.reason = "no block in the lane (camera dropout or block gone)"
            if self.absent >= self.absent_needed and self.moved:
                return "gone", None
            return "none", None
        self.absent = 0
        lb = max(blobs, key=lambda b: b.lead)
        if lb.color is None:
            self.unknown += 1
            self.count = 0
            if self.unknown >= self.confirm:
                return "fault", "leading object in the block lane has unrecognised signature %d" % lb.det.sig
            return "none", None
        self.unknown = 0
        different = self._different(lb)
        if not different:                                   # still the old front block: follow it
            self.max_lead = max(self.max_lead, lb.L if lb.lead_clipped else lb.lead)
            if lb.lead_clipped and self.moved:
                self.at_edge = True
            if not lb.trail_clipped:
                self.front_trail = lb.trail if self.front_trail is None else max(self.front_trail, lb.trail)
            self.count, self.cand = 0, None
            self.reason = ("old front block still in view (front edge %s, moved %.0f px)" % (
                "at the image edge" if lb.lead_clipped else "%.0f px" % lb.lead, self.advance_px))
            return "none", None
        # The old front block may fall within one push, before the camera saw it move. The block now in
        # front then carries the evidence: its front edge started at the old block's back edge.
        eff = lb.L if lb.lead_clipped else lb.lead
        self.next_max = eff if self.next_max is None else max(self.next_max, eff)
        checks = [
            (self.moved, "front block not yet seen moving (advance %.0f px)" % self.advance_px),
            (abs(lb.perp - self.size) <= self.size_tol * self.size, "height differs from the previous block"),
        ]
        failed = [text for ok, text in checks if not ok]
        if failed:
            self.count, self.cand = 0, None
            self.reason = failed[0]
            return "none", None
        if (self.front_trail is not None and not lb.lead_clipped
                and lb.lead < self.front_trail - 0.5 * self.length):
            self.count += 1
            self.reason = "TWO blocks appear to have left"
            if self.count >= self.confirm:
                return "fault", ("two blocks appear to have been pushed off at once (new front edge %.0f px, old "
                                 "block's back edge %.0f px) - check the platform" % (lb.lead, self.front_trail))
            return "none", None
        if lb.color == self.cand:
            self.count += 1
        else:
            self.cand, self.count = lb.color, 1
        self.reason = "next %s block in front (%d/%d frames)" % (lb.color, self.count, self.confirm)
        if self.count >= self.confirm:
            return "new", lb
        return "none", None


# ==========================================================================
# Continuous delivery sequence
# ==========================================================================
class DemoSequencer:
    def __init__(self, dcfg, cam_cfg, motor, camera, nav, ask, log=print, keys_cm=None,
                 dry_run=False, sleep=time.sleep):
        self.dcfg, self.motor, self.camera, self.nav = dcfg, motor, camera, nav
        self.ask, self.log = ask, log
        self.keys_cm = keys_cm or (lambda: KeyWatcher())
        self.dry_run, self.sleep = dry_run, sleep
        cam = dict(cam_cfg)
        cam.update({k: dcfg.data["camera"][k] for k in CONFIRMED_CAMERA})
        cam["confirm_frames"] = dcfg.motion["confirm_frames"]
        cam["min_extent_ratio"] = dcfg.motion.get("min_extent_ratio", cam.get("min_extent_ratio", 0.9))
        cam["min_extent_ratio_clipped"] = dcfg.motion.get("min_extent_ratio_clipped", 0.9)
        cam["allow_perp_clipping"] = dcfg.motion.get("allow_top_bottom_edge", True)
        self.cam_cfg = cam
        self.analyzer = BlockAnalyzer(cam)
        self.total = self.delivered = 0
        self.detect_lead = None
        self.label = "[SIMULATED - motor NOT energised] " if dry_run else ""

    @property
    def state(self):
        return self.motor.state.data

    # ---- camera ---------------------------------------------------------
    def make_poll(self, tracker, nav_check, track=True):
        """Nonblocking: uses the newest frame if one has arrived, never waits for the camera."""
        latest = self.camera.latest()
        box = {"seq": latest.seq if latest is not None else 0, "last_new": self.motor.clock()}
        frame_timeout = self.dcfg.motion["frame_timeout_s"]

        def poll():
            ok, reason = nav_check()
            if not ok:
                raise DemoFault("navigation condition lost: %s" % reason)
            try:
                frame = self.camera.latest()
            except CameraError as exc:
                raise DemoFault("camera communication failed: %s" % exc)
            now = self.motor.clock()
            if frame is None or frame.seq == box["seq"]:
                if now - box["last_new"] > frame_timeout:
                    raise DemoFault("camera stalled: no new frame for %.2f s while the motor was running"
                                    % frame_timeout)
                return None
            box["seq"], box["last_new"] = frame.seq, now
            if not track:
                return None                 # step mode: blocks are judged only with the motor stopped
            kind, value = tracker.update(frame)
            if kind == "fault":
                raise DemoFault("uncertain block identification: %s" % value)
            if kind in ("new", "gone"):
                return (kind, value)
            return None
        return poll

    def read_first_block(self):
        """Motor stays at neutral. Read the stationary first block for up to first_look_s."""
        det = BlockSequenceDetector(self.analyzer, "first")
        end = self.motor.clock() + self.dcfg.motion["first_look_s"]
        seq, frames = 0, 0
        self.first_diag = {"frames": 0, "empty": 0, "rejections": collections.Counter(), "last": []}
        while frames < 3 or self.motor.clock() < end:
            try:
                frame = self.camera.wait_for_frame(seq, self.dcfg.motion["frame_timeout_s"] * 2)
            except CameraError as exc:
                raise DemoFault("camera communication failed: %s" % exc)
            if frame is None:
                raise DemoFault("camera delivered no frame")
            seq = frame.seq
            frames += 1
            analysis = self.analyzer.analyze(frame)
            self._note_first(frame, analysis)
            kind, value = det.update(analysis)
            if kind == "new":
                return value
            if kind == "fault":
                raise DemoFault("uncertain block identification: %s" % value)
            if frames > 600:
                break
        return None

    def _note_first(self, frame, analysis):
        d = self.first_diag
        d["frames"] += 1
        if not frame.blocks:
            d["empty"] += 1
            return
        d["last"] = describe_blobs(self.analyzer, frame)
        if analysis.error:
            d["rejections"][analysis.error] += 1
        elif analysis.leading is not None and not analysis.full:
            b = analysis.leading
            d["rejections"]["sig %d %s" % (b.det.sig, analysis.reason)] += 1
        elif analysis.leading is not None and analysis.leading.color is None:
            d["rejections"]["unrecognised signature %d" % analysis.leading.det.sig] += 1

    def first_failure_text(self):
        d = self.first_diag
        lines = ["the first block is not fully visible / not reliably detected (piston NOT moved).",
                 "Camera frames read: %d, frames with NO blocks at all: %d." % (d["frames"], d["empty"])]
        if d["frames"] and d["empty"] == d["frames"]:
            lines.append("The camera reported no blocks in any frame: check the lens view and lighting, that the "
                         "camera's saved signatures match the blocks (python3 delivery_controller.py --camera-test), "
                         "and that the correct camera library is in use (see the startup camera line).")
        for reason, count in d["rejections"].most_common(3):
            lines.append("Rejected in %d frame(s): %s" % (count, reason))
        if d["last"]:
            lines.append("Last frame (front-most first):")
            lines.extend("  " + text for text in d["last"])
        return "\n".join(lines)

    def frames_still(self, seconds, minimum=8):
        """Frames read with the motor at neutral (used for the final check)."""
        out, seq = [], 0
        end = self.motor.clock() + seconds
        while len(out) < minimum or self.motor.clock() < end:
            try:
                frame = self.camera.wait_for_frame(seq, 1.0)
            except CameraError as exc:
                raise DemoFault("camera failed during the final check (%s) - confirm the last block manually" % exc)
            if frame is None:
                raise DemoFault("camera silent during the final check - confirm the last block manually")
            seq = frame.seq
            out.append(frame)
            if len(out) > 300:
                break
        return out

    # ---- motor -----------------------------------------------------------
    def _enforce(self):
        return not (self.dry_run and self.dcfg.travel["forward_budget_s"] is None)

    def step_mode(self):
        return (not self.dry_run) and float(self.dcfg.motion.get("step_s") or 0) > 0

    def look_still(self, tracker, nav_check):
        """Motor at neutral: let the crank stop, then feed stationary frames to the tracker."""
        m = self.dcfg.motion
        self.motor.sleep(float(m.get("step_settle_s", 0.10)))
        latest = self.camera.latest()
        seq = latest.seq if latest is not None else 0
        t_end = self.motor.clock() + float(m.get("step_look_s", 0.15))
        last_new = self.motor.clock()
        while self.motor.clock() < t_end:
            ok, reason = nav_check()
            if not ok:
                raise DemoFault("navigation condition lost: %s" % reason)
            try:
                frame = self.camera.latest()
            except CameraError as exc:
                raise DemoFault("camera communication failed: %s" % exc)
            now = self.motor.clock()
            if frame is not None and frame.seq != seq:
                seq, last_new = frame.seq, now
                kind, value = tracker.update(frame)
                if kind == "fault":
                    raise DemoFault("uncertain block identification: %s" % value)
                if kind in ("new", "gone"):
                    return (kind, value)
            elif now - last_new > m["frame_timeout_s"]:
                raise DemoFault("camera stalled: no new frame for %.2f s with the motor stopped" % m["frame_timeout_s"])
            self.motor.sleep(LOOP_SLEEP_S)
        return None

    def _stepped(self, tracker, nav_check, target_s):
        """Short forward steps; after each, the stationary camera decides whether to continue."""
        step = float(self.dcfg.motion["step_s"])
        done, steps = 0.0, 0
        while True:
            run_s = step
            if target_s is not None:
                if target_s - done <= 1e-6:
                    return "target", None, done, steps, None
                run_s = min(run_s, target_s - done)
            budget = self.motor.budget_left(FORWARD)
            if self._enforce() and budget is not None:
                if budget <= 1e-6:
                    return None, None, done, steps, DemoFault(
                        "forward travel budget used up (%.2f s of %.2f s since home)" % (
                            self.motor.state.data["fwd_time_s"], self.dcfg.travel["forward_budget_s"]))
                run_s = min(run_s, budget)
            runs_before = len(self.motor.runs)
            try:
                with self.keys_cm() as keys:
                    outcome, value, actual = self.motor.run(FORWARD, target_s=run_s, keys=keys,
                                                            poll=self.make_poll(tracker, nav_check, track=False),
                                                            enforce_budget=self._enforce())
            except (DemoFault, OperatorStop) as exc:
                if len(self.motor.runs) == runs_before and steps == 0:
                    raise                                # refused before the motor was ever commanded
                if len(self.motor.runs) > runs_before:
                    done += self.motor.runs[-1][3]
                return None, None, done, steps + 1, exc
            done += actual
            steps += 1
            if outcome == "detected":
                return outcome, value, done, steps, None
            try:
                seen = self.look_still(tracker, nav_check)
            except DemoFault as exc:
                return None, None, done, steps, exc
            if seen is not None:
                return "detected", seen, done, steps, None

    def forward_run(self, tracker, nav_check, purpose, target_s=None):
        """A forward push with tracking: short steps with stationary looks (step_s > 0) or one continuous
        run. Prints a summary AFTER neutral."""
        duty = self.dcfg.duty_at(FORWARD, self.motor.position_s())
        outcome, value, error = None, None, None
        steps = 0
        if self.step_mode():
            outcome, value, actual, steps, error = self._stepped(tracker, nav_check, target_s)
        else:
            runs_before = len(self.motor.runs)
            try:
                with self.keys_cm() as keys:
                    outcome, value, actual = self.motor.run(FORWARD, target_s=target_s, keys=keys,
                                                            poll=self.make_poll(tracker, nav_check),
                                                            enforce_budget=self._enforce())
            except (DemoFault, OperatorStop) as exc:
                if len(self.motor.runs) == runs_before:
                    raise                                # refused before the motor was commanded
                error = exc
            run = self.motor.runs[-1]
            actual = run[3] if run else 0.0
        if outcome == "detected":
            reason = "next block seen in front" if value[0] == "new" else "lane empty - last block left the camera view"
        elif outcome == "target":
            reason = "final ejection run reached its maximum %.2f s" % target_s
        else:
            reason = str(error)
        moved = tracker.moved
        budget = self.motor.budget_left(FORWARD)
        self.log("%s%s: motor COMMANDED forward at duty %s for %.2f s%s (register read back %s right after the "
                 "command; a register value is not proof of motion)." % (
                     self.label, purpose, duty, actual,
                     " in %d step(s), camera checked with the motor stopped after each" % steps if steps else "",
                     self.motor.last_command_readback))
        self.log("    Stop reason: %s. Neutral 5780 written%s." % (
            reason, "" if self.motor.last_neutral_ok or self.dry_run else " - NOT CONFIRMED, DISCONNECT MOTOR POWER"))
        self.log("    Camera evidence: front block advanced %.0f px (one block = %.0f px) -> physical movement %s."
                 " Last check: %s." % (tracker.advance_px, tracker.size_px,
                                       "OBSERVED by the camera" if moved else "NOT observed", tracker.reason))
        self.log("    Remaining forward travel budget: %s." % ("%.2f s" % budget if budget is not None else "not enforced (dry run)"))
        if error is not None:
            if not moved and isinstance(error, DemoFault):
                raise DemoFault("%s. The camera saw NO block movement while the motor was commanded forward: the "
                                "piston probably did not physically move (check the motor battery and cutoff, the "
                                "MC29 connection on channel 12, and whether duty %s is strong enough under load)."
                                % (error, duty))
            raise error
        return outcome, value

    # ---- sequence steps ----------------------------------------------------
    def find_first(self):
        blob = self.read_first_block()
        if blob is None:
            raise DemoFault(self.first_failure_text())
        self.detect_lead = blob.lead
        clipped = blob.lead_clipped or blob.trail_clipped
        # one block's length along the push; a blob much longer than it is tall is two touching
        # same-colour blocks seen as one, so the block's height is used instead
        self.block_len = blob.perp if (clipped or blob.along > 1.3 * blob.perp) else blob.along
        self.log("Initial block recognised while the motor is STATIONARY: %s (signature %d, front edge at %.0f px = "
                 "detection position)." % (blob.color.upper(), blob.det.sig, blob.lead))
        return blob

    def travel(self, color):
        self.log("Destination requested: %s station (piston at neutral)." % color.upper())
        req = self.nav.request_destination(color)
        self.nav.wait_for_arrival(req, color)
        self.log("Arrival confirmed: robot at the %s station and stationary." % color.upper())
        return req

    def unload(self, current, req, station, last_by_count):
        """
        Push until EITHER a different block is in front ('new' -> returned) OR the lane is empty
        ('gone' -> None, after a stationary check). Touching blocks of the same colour can look like one
        block to the camera; they go to the same station, so no trip is lost - the push simply continues
        until the colour in front changes or the row is gone. When the declared count says this is the
        last block, the push is limited to final_eject_s.
        """
        limit = None
        if last_by_count:
            limit = self.dcfg.travel["final_eject_s"]
            if limit is None and self.dry_run:
                limit = self.dcfg.motion["dry_run_final_eject_s"]
            budget = self.motor.budget_left(FORWARD)
            if self._enforce() and budget is not None and limit is not None:
                limit = min(limit, budget)
            if limit is not None and limit <= 0:
                raise DemoFault("no forward travel budget left for the final ejection")
        self.nav.announce(P.UNL_UNLOADING, active_req=req, color=station, delivered=self.delivered, total=self.total)
        tracker = BlockTracker(self.analyzer, current, self.detect_lead, self.dcfg.motion, "next",
                               self.cam_cfg.get("size_tolerance_fraction", 0.30), block_len=self.block_len)
        self.log("Unloading %s block %d of %d: front block %s.%s" % (
            current.color.upper(), self.delivered + 1, self.total,
            "at the image edge" if current.lead_clipped else "at %.0f px" % current.lead,
            " Last block by count: push of at most %.2f s." % limit if limit is not None else ""))
        purpose = "Final ejection" if last_by_count else "Unload block %d" % (self.delivered + 1)
        nav_check = lambda: self.nav.holding_ok(req, station)
        start_fwd = self.motor.state.data["fwd_time_s"]
        for attempt in range(6):
            target = None
            if limit is not None:
                target = limit - (self.motor.state.data["fwd_time_s"] - start_fwd)
                if target <= 1e-3:
                    outcome, value = "target", None
                    break
            outcome, value = self.forward_run(tracker, nav_check, purpose, target_s=target)
            if outcome != "detected":
                break
            kind = value[0]
            frames = self.frames_still(0.3)
            old_seen = empty = 0
            for frame in frames:
                an = self.analyzer.analyze(frame)
                if an.error:
                    continue
                lane = tracker.lane(an.blobs)
                if not lane:
                    empty += 1
                elif not tracker._different(max(lane, key=lambda b: b.lead)):
                    old_seen += 1
            if kind == "new" and old_seen <= len(frames) // 4:
                blob = value[1]
                self.log("    Checked with the motor stopped (%d frames): the old front block has left the camera "
                         "view; the next block (%s) is now in front (front edge %s)." % (
                             len(frames), blob.color.upper(),
                             "at the image edge" if blob.lead_clipped else "%.0f px" % blob.lead))
                return blob
            if kind == "gone" and empty == len(frames):
                self.log("    Final ejection result: row seen moving (%.0f px) and the lane is empty in all %d frames "
                         "read with the motor stopped -> INFERRED: all blocks delivered (no ejection sensor)." % (
                             tracker.advance_px, len(frames)))
                return None
            self.log("    Re-check with the motor stopped does NOT confirm it (old block seen in %d, empty in %d of "
                     "%d frames): treated as a camera dropout, pushing on." % (old_seen, empty, len(frames)))
            tracker.count, tracker.cand, tracker.absent = 0, None, 0
        else:
            raise DemoFault("the camera kept losing the blocks (6 unconfirmed detections) - check the camera view "
                            "and lighting")
        if outcome == "target":
            if not tracker.moved:
                raise DemoFault("final ejection: the camera did not see the last block move (advance %.0f px) - it "
                                "was NOT delivered. Check the motor, or measure final_eject_s again."
                                % tracker.advance_px)
            raise DemoFault("final ejection: the last %s block is still visible after the %.2f s push - it was NOT "
                            "confirmed delivered (%s). Check the robot; if it needs a longer push, measure "
                            "final_eject_s again." % (current.color, limit, tracker.reason))
        raise DemoFault("the next block did not appear (%s)" % tracker.reason)

    def run(self, n_blocks):
        result = {"status": "fault", "delivered": 0, "colors": [], "trips": [], "message": "",
                  "simulated": self.dry_run}
        problems = self.dcfg.config_problems() if self.dry_run else self.dcfg.readiness_problems()
        if n_blocks not in (1, 2, 3):
            problems.append("number of loaded blocks must be 1, 2 or 3 (got %r)" % (n_blocks,))
        if self.motor.fault:
            problems.insert(0, "fault latched: %s" % self.motor.fault)
        if not self.state["home_verified"] or self.state["fwd_time_s"] or self.state["rev_time_s"]:
            problems.append("piston home not confirmed")
        if problems:
            result["message"] = "refused: " + "; ".join(problems)
            return result
        self.total, self.delivered = n_blocks, 0
        req = station = None
        try:
            current = self.find_first()
            result["colors"].append(current.color)
            while True:
                if station != current.color:
                    req = self.travel(current.color)
                    station = current.color
                    result["trips"].append(station)
                nxt = self.unload(current, req, station, self.total - self.delivered == 1)
                if nxt is None:
                    self.delivered = self.total
                    break
                self.delivered += 1
                if self.delivered >= self.total:
                    self.log("NOTE: another block is in front although %d block(s) were declared - continuing "
                             "with it." % self.total)
                    self.total = self.delivered + 1
                self.log("%sPrevious block (%s, #%d) INFERRED delivered at %s. Next block colour: %s%s." % (
                    self.label, current.color.upper(), self.delivered, station.upper(), nxt.color.upper(),
                    " (same station - no trip)" if nxt.color == station else " (new station)"))
                result["colors"].append(nxt.color)
                current = nxt
            result["delivered"] = self.delivered
            self.nav.announce(P.UNL_UNLOADING_COMPLETE, active_req=req, delivered=self.delivered, total=self.total)
            self.log("All %d block(s) delivered (inferred). Piston left extended - automatic retraction is OFF; "
                     "retract later with python3 motor_test.py." % self.delivered)
            rs = self.nav.request_return_start()
            self.nav.announce(P.UNL_ALL_COMPLETE, next_req=rs, delivered=self.delivered, total=self.total)
            result.update(status="complete", message="%sdelivered %d" % (self.label, self.delivered))
            return result
        except OperatorStop as exc:
            self.motor.neutral()
            self.motor.state.update(fault=self.motor.fault or "Operator stop after %d block(s). Check the robot, "
                                    "then type ACK." % self.delivered)
            self.nav.announce(P.UNL_FAULT, detail=str(exc))
            result.update(status="stopped", delivered=self.delivered, message=str(exc))
            return result
        except Exception as exc:
            self.motor.neutral()
            if not self.motor.fault:
                self.motor.state.update(fault="%s (after %d delivered)" % (exc, self.delivered))
            try:
                self.nav.announce(P.UNL_FAULT, detail=str(exc))
            except Exception:
                pass
            result.update(status="fault", delivered=self.delivered, message=str(exc))
            return result
        except BaseException:
            self.motor.neutral()
            try:
                self.nav.announce(P.UNL_FAULT, detail="interrupted")
            except Exception:
                pass
            raise
        finally:
            self.motor.neutral()


# ==========================================================================
# Terminal helpers and the short settings editor
# ==========================================================================
def _ask(prompt):
    while True:
        a = input(prompt + " [y/n] ").strip().lower()
        if a in ("y", "yes"):
            return True
        if a in ("n", "no"):
            return False


def acknowledge_fault(state):
    if not state.data.get("fault"):
        return True
    print("\n!! FAULT: %s" % state.data["fault"])
    if input("Inspect the robot. Type ACK to clear the fault (anything else keeps it): ").strip() == "ACK":
        state.update(fault=None)
        return True
    return False


def confirm_home(state):
    print("  " + state.estimate_text())
    if _ask("Look at the crank: is the piston FULLY RETRACTED at home right now?"):
        state.confirm_home()
        print("  Home confirmed. Motor-on time counters reset to 0.")
        return True
    print("  Not confirmed. Move it home (python3 motor_test.py, or by hand with motor power off) and try again.")
    return False


EDITABLE = [
    ("travel.forward_budget_s", "Forward travel budget: total forward motor-on seconds from home to max SAFE extension"),
    ("travel.final_eject_s", "Final ejection run: seconds of forward motion that push the last block off (<= 3.0)"),
    ("travel.reverse_budget_s", "Reverse budget for motor_test.py attached mode (seconds, optional)"),
    ("profiles.beginning.forward_duty", "Beginning-region forward duty (below 5780)"),
    ("profiles.middle.forward_duty", "Middle-region forward duty"),
    ("profiles.end.forward_duty", "End-region forward duty"),
    ("profiles.beginning.reverse_duty", "Beginning-region reverse duty (above 5780)"),
    ("profiles.middle.reverse_duty", "Middle-region reverse duty"),
    ("profiles.end.reverse_duty", "End-region reverse duty"),
    ("regions.middle_starts_at_s", "Middle region starts at this ESTIMATED position (forward s; none = unused)"),
    ("regions.end_starts_at_s", "End region starts at (forward s; none = unused)"),
    ("motion.frame_timeout_s", "Camera frame timeout while moving (s)"),
]


def _get(data, path):
    node = data
    for p in path.split("."):
        node = node[p]
    return node


def run_setup(dcfg):
    print("\n=== QUICK DEMO SETTINGS === (%s)" % dcfg.path)
    print("Press Enter to keep a value, type a number to change it, or 'none' to clear it.")
    print("Enter only values you have VERIFIED on the real crank.")
    for path, text in EDITABLE:
        current = _get(dcfg.data, path)
        answer = input("%s\n  %s [%s]: " % (text, path, current)).strip()
        if not answer:
            continue
        try:
            print("  " + dcfg.set_value(path, answer))
        except ValueError as exc:
            print("  NOT saved: %s" % exc)
    print()
    for line in dcfg.lines():
        print("  " + line)
    problems = dcfg.readiness_problems()
    print("POWERED Quick Demo: %s" % ("ENABLED" if not problems else "DISABLED until:"))
    for p in problems:
        print("   - " + p)


def apply_set_args(pairs, dcfg=None):
    """--demo-set KEY=VALUE [KEY=VALUE ...]. Returns True if everything was saved."""
    dcfg = dcfg or DemoConfig()
    ok = True
    for pair in pairs:
        if "=" not in pair:
            print("ignored %r (use KEY=VALUE)" % pair)
            ok = False
            continue
        key, value = pair.split("=", 1)
        try:
            print(dcfg.set_value(key.strip(), value.strip()))
        except ValueError as exc:
            print("NOT saved %s: %s" % (key, exc))
            ok = False
    for line in dcfg.lines():
        print("  " + line)
    problems = dcfg.readiness_problems()
    print("POWERED Quick Demo: %s" % ("ENABLED" if not problems else "DISABLED until: " + "; ".join(problems)))
    return ok


# ==========================================================================
# Quick Demo startup
# ==========================================================================
def _open_navigation(nav_cfg, force_standalone, log=print):
    from navigation_interface import Ros2Navigation, StandaloneNavigation
    if force_standalone:
        return StandaloneNavigation(), "terminal (you confirm each arrival)"
    try:
        nav = Ros2Navigation(nav_cfg, log=log)
    except Exception as exc:
        log("ROS 2 not available (%s)." % exc)
        nav = None
    if nav is not None:
        deadline = time.monotonic() + 5.0
        reason = ""
        while time.monotonic() < deadline:
            ok, reason = nav.stationary_ok()
            if ok:
                return nav, "ROS 2: trident_navigator responding"
            time.sleep(0.2)
        log("Navigation program not ready: %s" % reason)
        nav.close()
    if _ask("Use TERMINAL navigation instead (you drive/confirm arrivals yourself)?"):
        return StandaloneNavigation(), "terminal (you confirm each arrival)"
    return None, "none"


def run_quick_demo(dry_run=False, force_standalone=False, sim_camera=False, driver=None, camera=None,
                   main_cfg=None):
    from pixy_controller import PixyCamera
    cfgm = main_cfg or ConfigManager()
    dcfg = DemoConfig()
    state = DemoState(DRY_RUN_STATE_PATH if dry_run else DEMO_STATE_PATH)
    for note in dcfg.notes:
        print("  (settings) " + note)
    title = "QUICK DEMO - DRY RUN (motor NOT energised; unloading is SIMULATED)" if dry_run else "QUICK DEMO"
    print("\n================ %s ================" % title)
    if not dry_run:
        print("SAFETY: keep the physical motor power cutoff in your hand. Software cannot guarantee a stop.")
        problems = dcfg.readiness_problems()
        if problems:
            print("POWERED Quick Demo is DISABLED until:")
            for p in problems:
                print("   - " + p)
            print("Enter your verified values: python3 delivery_controller.py --demo-set forward_budget_s=SECONDS "
                  "final_eject_s=SECONDS")
            print("Or run the motor-disabled demo now: python3 delivery_controller.py --demo --dry-run")
            return None
    motor = DemoMotor(dcfg, state, driver=None if dry_run else driver, dry_run=dry_run)
    own_camera = camera is None
    nav = None
    try:
        try:
            motor.connect()
            print("[1] Motor: " + motor.neutral_text())
        except Exception as exc:
            print("[1] Motor NOT available: %s" % exc)
            print("    Try: python3 delivery_controller.py --demo --dry-run")
            return None
        if camera is None and not sim_camera:
            try:
                camera = PixyCamera(cfgm.camera)
                info = camera.open()
                print("[2] Camera detected: %s, %dx%d frames (%s; library %s)" % (
                    info["model"], info["width"], info["height"], info["how"], info["library"]))
                for attempt in info.get("attempts", []):
                    print("    (tried first: %s)" % attempt)
            except Exception as exc:
                print("[2] Camera NOT available: %s" % exc)
                camera = None
                if not dry_run:
                    return None
                if not _ask("Use a KEYBOARD-SIMULATED camera (you type the block colours)?"):
                    return None
        if camera is None:
            print("[2] Camera: KEYBOARD-SIMULATED (you will type the block colours)")
        nav, nav_text = _open_navigation(cfgm.navigation, force_standalone)
        if nav is None:
            return None
        print("[3] Navigation: " + nav_text)
        print("[4] Saved settings (demo_config.json):")
        for line in dcfg.lines():
            print("    " + line)
        provisional = [] if dry_run else dcfg.provisional_items()
        if provisional:
            print("NOTE - travel protection values that are NOT physically verified:")
            for item in provisional:
                print("   - " + item)
            print("   Quickest way to measure them: python3 motor_test.py, then type: measure budget / measure eject")
            if not _ask("Run the powered demo with these PROVISIONAL limits anyway?"):
                return None
        if not acknowledge_fault(state):
            return None
        print("[5] Piston home")
        if not confirm_home(state):
            return None
        while True:
            text = input("[6] How many blocks are loaded? (1, 2 or 3; 0 = cancel): ").strip()
            if text in ("0", "1", "2", "3"):
                break
        n = int(text)
        if n == 0:
            return None
        if camera is None:
            colors = ""
            while len(colors) != n or any(ch not in "ryg" for ch in colors):
                colors = input("    Simulated camera: type the %d colour(s) front to back, e.g. ryg: " % n).strip().lower()
            camera = KeyboardCamera([{"r": "red", "y": "yellow", "g": "green"}[ch] for ch in colors],
                                    dcfg.data["camera"], motor.position_s)
        elif dry_run:
            print("    Real camera, motor disabled: when it 'unloads', slide the block row by hand toward the edge until")
            print("    the next block is where the first block was.")
        if not _ask("[6b] Is the robot at START facing forward%s?" % (
                "" if dry_run else ", with the motor power cutoff in your hand")):
            return None
        if input("[7] Type GO to start the delivery: ").strip().upper() != "GO":
            return None
        seq = DemoSequencer(dcfg, cfgm.camera, motor, camera, nav, ask=_ask, dry_run=dry_run)
        print("[8] Running. SPACE or s stops the piston; Ctrl+C stops everything.")
        result = seq.run(n)
        print("\nRESULT: %s - %s | colours %s | stations %s" % (
            result["status"].upper(), result["message"], result["colors"], result["trips"]))
        if result["status"] != "complete":
            print(state.data.get("fault") or "")
        return result
    finally:
        if motor.connected:
            motor.neutral()
            print(motor.neutral_text())
        if nav is not None:
            try:
                nav.close()
            except Exception:
                pass
        if own_camera and camera is not None:
            try:
                camera.close()
            except Exception:
                pass


def run_setup_entry(driver=None):
    """--demo-setup: a single short list of values. No motor movement, no calibration procedure."""
    run_setup(DemoConfig())


# ==========================================================================
# Camera-only diagnostic (never touches the motor or the robot)
# ==========================================================================
def run_camera_diagnostic(main_cfg=None, seconds=None):
    """python3 delivery_controller.py --camera-test : live signatures, sizes, edges and verdicts."""
    from pixy_controller import PixyCamera, api_report
    cfgm = main_cfg or ConfigManager()
    dcfg = DemoConfig()
    cam_cfg = dict(cfgm.camera)
    cam_cfg.update({k: dcfg.data["camera"][k] for k in CONFIRMED_CAMERA})
    cam_cfg["min_extent_ratio"] = dcfg.motion.get("min_extent_ratio", cam_cfg.get("min_extent_ratio"))
    cam_cfg["min_extent_ratio_clipped"] = dcfg.motion.get("min_extent_ratio_clipped", 0.9)
    cam_cfg["allow_perp_clipping"] = dcfg.motion.get("allow_top_bottom_edge", True)
    print("CAMERA-ONLY DIAGNOSTIC - the motor and the robot are not used.")
    for line in api_report(cam_cfg):
        print("  " + line)
    camera = PixyCamera(cam_cfg)
    try:
        info = camera.open()
    except CameraError as exc:
        print("Camera NOT available: %s" % exc)
        return False
    print("Camera detected: %s, %dx%d frames (%s; library %s)" % (
        info["model"], info["width"], info["height"], info["how"], info["library"]))
    for attempt in info.get("attempts", []):
        print("  (tried first: %s)" % attempt)
    print("Signatures: red %s, green %s, yellow %s | motion %s %+d | press q (or Ctrl+C) to stop" % (
        cam_cfg["red_signature"], cam_cfg["green_signature"], cam_cfg["yellow_signature"],
        str(cam_cfg["motion_axis"]).upper(), int(cam_cfg["motion_direction"])))
    analyzer = BlockAnalyzer(cam_cfg)
    seq, last_print = 0, 0.0
    end = None if seconds is None else time.monotonic() + seconds
    try:
        with KeyWatcher() as keys:
            while keys.poll() != "q" and (end is None or time.monotonic() < end):
                frame = camera.wait_for_frame(seq, 1.0)
                if frame is None:
                    print("  (no frame for 1 s)")
                    continue
                seq = frame.seq
                if time.monotonic() - last_print < 0.5:
                    continue
                last_print = time.monotonic()
                fps = camera.fps
                print("--- %d block(s), %s fps" % (len(frame.blocks), "%.0f" % fps if fps else "?"))
                for line in describe_blobs(analyzer, frame):
                    print("  " + line)
    except KeyboardInterrupt:
        pass
    except CameraError as exc:
        print("CAMERA ERROR: %s" % exc)
    finally:
        camera.close()
    return True
