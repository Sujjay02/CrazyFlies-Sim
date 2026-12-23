#!/usr/bin/env python3
"""Patch CrazySim's MuJoCo simulator so the CONTROL-loop plant (the drone's motors,
thrust and mass) can be perturbed from environment variables, the same way
apply_pose_patch.py perturbs the navigation measurement.

Stock CrazySim reads one fixed set of motor parameters per model. Real Crazyflies differ
from those numbers: props wear, the battery sags during a flight so the same command
gives less thrust, motors respond more slowly than modelled, payload changes the mass.
This patch scales the parameters before the sim starts, so a sweep can ask how much of
the sim-to-real gap each one explains:

  CF_TAU_SCALE      multiplies the motor time constant (both spin-up and spin-down).
                    1.5 = motors respond 50% more slowly. Default 1.
  CF_THRUST_SCALE   multiplies the thrust a given motor command produces. 0.85 mimics
                    a sagging battery or worn props: the firmware has to command more
                    to hover. Default 1.
  CF_MASS_SCALE     multiplies the drone mass. 1.1 = 10% heavier (extra deck, tape,
                    battery). Default 1.

It can also drain a pretend battery. Stock CrazySim has none: pm.vbat always reads 4.2 V.
Every drone's voltage falls in a straight line from when its motors start:

  CF_BATT_DROP_V_PER_MIN     volts lost per minute. Unset or 0 = no battery model.
  CF_BATT_START_V            voltage at take-off. Default 4.1.
  CF_BATT_THRUST_LOSS_PER_V  fraction of thrust lost per volt below 4.2 V. 0.2 = 20% less
                             thrust at 3.2 V. Default 0.

These are made-up numbers for testing the low-battery landing and analyze_battery.py, not
a model of a real cell.

With none set the behaviour is identical to stock CrazySim. The values in effect are
printed once at start-up, prefixed "[crazysim] control patch".

It also fixes a crash in stock CrazySim: with --ground-effect the sim casts a ray from
each drone before the first physics step, when MuJoCo has not computed the drones'
orientation yet, and dies with "mj_ray: vector length is too small".

The patch is idempotent. It shares the backup file crazysim.py.orig with
apply_pose_patch.py (created only if it does not exist yet).

Usage:  python3 sim/apply_motor_patch.py [path/to/crazysim.py]
"""
import os
import shutil
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_PATH = os.path.join(ROOT, "CrazySim/crazyflie-firmware/tools/crazyflie-simulation",
                            "simulator_files/mujoco/crazysim.py")
MARKER = "# --- motor-params patch (apply_motor_patch.py) ---"
ANCHOR = "MOTOR_PARAMS: dict[str, MotorParams] = _load_motor_params()\n"

BLOCK = '''\
# --- motor-params patch (apply_motor_patch.py) ---
def _apply_motor_env(params_by_name):
    """Scale motor time constant, thrust gain and mass from CF_*_SCALE env variables."""
    import dataclasses

    def num(name):
        raw = os.environ.get(name, '').strip()
        return float(raw) if raw else 1.0

    tau_s, thrust_s, mass_s = (num('CF_TAU_SCALE'), num('CF_THRUST_SCALE'),
                               num('CF_MASS_SCALE'))
    if min(tau_s, thrust_s, mass_s) <= 0:
        raise ValueError('CF_TAU_SCALE, CF_THRUST_SCALE and CF_MASS_SCALE must be > 0 '
                         f'(got {tau_s}, {thrust_s}, {mass_s})')
    if tau_s == 1.0 and thrust_s == 1.0 and mass_s == 1.0:
        return params_by_name
    print(f'[crazysim] control patch: tau x{tau_s:g}  thrust x{thrust_s:g}  '
          f'mass x{mass_s:g}')
    return {name: dataclasses.replace(
                p, tau_up=p.tau_up * tau_s, tau_down=p.tau_down * tau_s,
                pwm_thrust_full=p.pwm_thrust_full * thrust_s, mass=p.mass * mass_s)
            for name, p in params_by_name.items()}


MOTOR_PARAMS = _apply_motor_env(MOTOR_PARAMS)
'''

# --ground-effect crash fix: compute the initial poses before the first motor update.
GROUND_MARKER = "# --- ground-effect start-up fix (apply_motor_patch.py) ---"
GROUND_ANCHOR = '''\
        def _step_and_send():
            """One physics step + CRTP packet dispatch for all agents."""
'''
GROUND_BLOCK = f'''\
        {GROUND_MARKER}
        if any(agent._ground_effect for agent in self.agents):
            mujoco.mj_forward(self.model, self.data)

'''

# Pretend battery: three small edits to DroneAgent.
BATT_MARKER = "# --- battery patch (apply_motor_patch.py) ---"
BATT_ANCHOR = "    def _pwm_to_rpm(self, pwm: int) -> float:\n"
BATT_BLOCK = f'''\
    {BATT_MARKER}
    _batt_drop = float(os.environ.get('CF_BATT_DROP_V_PER_MIN', '').strip() or 0)
    _batt_start = float(os.environ.get('CF_BATT_START_V', '').strip() or 4.1)
    _batt_loss = float(os.environ.get('CF_BATT_THRUST_LOSS_PER_V', '').strip() or 0)
    _batt_gain = 1.0      # thrust multiplier at the present voltage
    _batt_t0 = None       # when the motors started
    _batt_sent = 0.0

    def _update_battery(self, pwms):
        """Drain the pretend battery and report its voltage to the firmware at 10 Hz."""
        now = time.monotonic()
        if self._batt_drop <= 0 or now - self._batt_sent < 0.1:
            return
        self._batt_sent = now
        if self._batt_t0 is None and max(pwms) >= 7000:
            self._batt_t0 = now
        minutes = (now - self._batt_t0) / 60.0 if self._batt_t0 is not None else 0.0
        volts = max(self._batt_start - self._batt_drop * minutes, 2.5)
        self._batt_gain = max(1.0 - self._batt_loss * (4.2 - volts), 0.0)
        # SENSOR_BATT_SIM packet: type 4, then the voltage as a float32
        self._sock.sendto(struct.pack('<BBf', CRTP_HDR_SIM, 4, volts), self._firmware_addr)

'''
BATT_GAIN_MARKER = "self._params.pwm_thrust_full * self._batt_gain"
BATT_GAIN_ANCHOR = "        thrust = (pwm / 65535.0) * self._params.pwm_thrust_full\n"
BATT_CALL_MARKER = "self._update_battery((m0, m1, m2, m3))"
BATT_CALL_ANCHOR = "                m0, m1, m2, m3 = struct.unpack_from('<HHHH', data, 1)\n"

# (name, marker, anchor, replacement). Each is applied on its own, so a clone that
# already has an older version of this patch gets only what it is missing.
EDITS = [
    ("motor-params", MARKER, ANCHOR, ANCHOR + "\n" + BLOCK),
    ("ground-effect fix", GROUND_MARKER, GROUND_ANCHOR, GROUND_BLOCK + GROUND_ANCHOR),
    ("battery", BATT_MARKER, BATT_ANCHOR, BATT_BLOCK + BATT_ANCHOR),
    ("battery thrust", BATT_GAIN_MARKER, BATT_GAIN_ANCHOR,
     f"        thrust = (pwm / 65535.0) * {BATT_GAIN_MARKER}\n"),
    ("battery update", BATT_CALL_MARKER, BATT_CALL_ANCHOR,
     BATT_CALL_ANCHOR + f"                {BATT_CALL_MARKER}\n"),
]


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_PATH
    if not os.path.isfile(path):
        print(f"apply_motor_patch: {path} not found; run sim/build_crazysim.sh first")
        return 1
    with open(path) as fh:
        src = fh.read()
    new, applied = src, []
    for name, marker, anchor, replacement in EDITS:
        if marker in new:
            continue   # already applied
        if new.count(anchor) != 1:
            print(f"apply_motor_patch: could not find where to apply '{name}' in "
                  "crazysim.py (CrazySim changed?). Refusing to patch.")
            return 1
        new = new.replace(anchor, replacement, 1)
        applied.append(name)
    if not applied:
        return 0
    backup = path + ".orig"
    if not os.path.exists(backup):
        shutil.copy2(path, backup)
    with open(path, "w") as fh:
        fh.write(new)
    print(f"apply_motor_patch: applied {', '.join(applied)} to {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
