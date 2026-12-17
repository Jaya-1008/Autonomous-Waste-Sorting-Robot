"""
disturbance_models.py  -  wheel slip and sensor noise for the experiments.

WHY A KINEMATIC SLIP MODEL (limitation, please state it in the report):
Webots can model slip through ContactProperties (friction / forceDependentSlip),
but at our low speeds (0.2 m/s) and gentle accelerations the wheels hardly slip,
so a pure physics approach would give almost no disturbance and the comparison
would be meaningless.  Instead the effective wheel speed is reduced by a
slip ratio  s_i(t):      w_effective = w_command * (1 - s_i(t)).
 s_i(t) = clip( SLIP_MEAN + bias_i + n_i(t), 0, SLIP_MAX )
  * SLIP_MEAN  : average loss of 5 %.  Mecanum/omni wheels on smooth floors are
                 commonly reported to lose several percent of their speed.
  * bias_i     : constant per-wheel difference (wheel wear, uneven load,
                 patch of floor), drawn ONCE from N(0, SLIP_BIAS_SIGMA).
                 Unequal bias between wheels is what makes a robot curve.
  * n_i(t)     : slowly varying Ornstein-Uhlenbeck noise (correlation time
                 SLIP_TAU), because real slip changes smoothly, not as white noise.
Sensor noise: Gaussian white noise on the measured pose (position and heading),
like a localisation system with ~2 cm / ~0.6 deg standard deviation.
It only matters when a feedback controller USES the measurement.

REPEATABILITY: each model owns a seeded random generator and draws the same
number of random values at every control step, so Video 2 and Video 3 receive
exactly the same disturbance sequence.
"""
import math
import random


class WheelSlipModel:
    def __init__(self, seed, dt_s, mean, bias_sigma, ou_sigma, tau, max_slip):
        rng_bias = random.Random(seed)
        self.bias = [rng_bias.gauss(0.0, bias_sigma) for _ in range(4)]
        self.rng = random.Random(seed + 1)
        self.mean, self.max_slip = mean, max_slip
        self.a = math.exp(-dt_s / tau)
        self.s = ou_sigma * math.sqrt(1.0 - self.a * self.a)
        self.state = [0.0] * 4
        self.slip = [mean] * 4

    def step(self):
        """Advance one control step (call exactly once per step)."""
        for i in range(4):
            self.state[i] = self.a * self.state[i] + self.s * self.rng.gauss(0.0, 1.0)
            self.slip[i] = min(max(self.mean + self.bias[i] + self.state[i], 0.0), self.max_slip)
        return list(self.slip)

    def apply(self, wheel_speeds):
        return [v * (1.0 - s) for v, s in zip(wheel_speeds, self.slip)]


class SensorNoise:
    def __init__(self, seed, pos_sigma, heading_sigma):
        self.rng = random.Random(seed + 2)
        self.ps, self.hs = pos_sigma, heading_sigma

    def measure(self, x, y, heading):
        """Always draws 3 values, so the sequence is identical in every run."""
        return (x + self.rng.gauss(0.0, self.ps),
                y + self.rng.gauss(0.0, self.ps),
                heading + self.rng.gauss(0.0, self.hs))
