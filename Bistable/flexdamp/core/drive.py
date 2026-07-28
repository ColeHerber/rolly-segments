"""Drive architectures — how the motor gets motion into the chain base.

This is decision ``D1`` in PLAN.md, and it is the single most consequential
choice in the whole model. Two architectures are implemented so the choice is
made on numbers rather than assumption.

RECIPROCATING (``reciprocating``)
    A crank of radius ``r`` converts shaft rotation into base translation. The
    rotor reverses every half cycle, so it must be accelerated back and forth
    through ``theta = A_b / r``:

        tau = J_eff * A_b * omega^2 / r   +   r * F_chain

    The first term is brutal because ``J_eff = J_rotor * n_gear^2`` -- a 7.75:1
    reduction makes the rotor look ~60x heavier at the output. This term is
    what the existing MATLAB sims omit entirely, and it is what caps the usable
    frequency an order of magnitude below where those sims were sweeping.

CONTINUOUS ECCENTRIC (``eccentric``)
    The motor spins one direction at constant speed with an unbalance mass.
    Centrifugal force ``F = m_u * e * omega^2`` shakes the base. There is no
    reciprocation penalty at all, and the force GROWS with frequency instead of
    falling -- which is why this looked like the escape hatch from the
    reciprocating ceiling.

    It is not. Continuous rotation is capped by the no-load shaft speed:

        f_max_rotation = omega_max_out / (2*pi) = 50.265 / 6.283 = 8.0 Hz

    The drive frequency IS the shaft speed, so this architecture simply cannot
    be run above 8 Hz on an RS05 output shaft. (Tapping the rotor pre-gearbox
    would give 7.75x that, but a sealed QDD offers no such access.)

    Both architectures therefore land in the same place: the RS05 can only
    usefully drive this mechanism below ~10 Hz. They get there by completely
    different physics, which is worth knowing, but the design conclusion is the
    same.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .config import Actuator

DRIVES = ("reciprocating", "eccentric")


@dataclass
class DriveLimit:
    """Base amplitude the actuator can deliver, and what limited it."""

    base_amp: np.ndarray  # [m] per frequency
    limited_by: list[str]
    torque_per_unit_amp: np.ndarray  # [N*m/m], for reporting
    r_opt: np.ndarray  # [m] inertia-matched lever arm, advisory only


def _reciprocating(
    act: Actuator,
    omega: np.ndarray,
    force_per_unit: np.ndarray,
    use_torque_limit: bool,
) -> DriveLimit:
    r = act.lever_arm

    # Torque per unit base amplitude. Summed as phasors, so the rotor-inertia
    # term and the chain-reaction term can partially cancel near resonance --
    # that cancellation is real (it is inertia matching) and is exercised by
    # tests/test_torque_phasor.py.
    tau_inertia = -act.J_eff * omega**2 / r  # real, in phase with -x_base
    tau_spring = r * force_per_unit  # complex
    tau_per_unit = np.abs(tau_inertia + tau_spring)

    base_vel = r * act.omega_max_out / np.maximum(omega, 1e-12)
    if use_torque_limit:
        base_torque = act.tau_budget / np.maximum(tau_per_unit, 1e-12)
    else:
        base_torque = np.full_like(base_vel, np.inf)

    base = np.minimum(base_vel, base_torque)
    limited = ["torque" if bt <= bv else "velocity" for bt, bv in zip(base_torque, base_vel)]

    # Advisory: the lever arm that would balance rotor inertia against chain
    # reaction, minimising total torque. NOT applied -- r is a user input (A3).
    f_chain = np.abs(force_per_unit) * np.maximum(base, 1e-12)
    r_opt = np.sqrt(
        act.J_eff * np.maximum(base, 1e-12) * omega**2 / np.maximum(f_chain, 1e-12)
    )
    return DriveLimit(base, limited, tau_per_unit, r_opt)


def _eccentric(
    act: Actuator,
    omega: np.ndarray,
    force_per_unit: np.ndarray,
    use_torque_limit: bool,
) -> DriveLimit:
    f = omega / (2.0 * math.pi)
    f_max = act.omega_max_out / (2.0 * math.pi)  # 8.0 Hz on an RS05 output shaft

    # Centrifugal force available from the unbalance.
    f_avail = act.unbalance_me * omega**2

    # Base amplitude that force produces against the chain's input impedance.
    base = f_avail / np.maximum(np.abs(force_per_unit), 1e-12)

    # Hard speed wall: the drive frequency IS the shaft speed.
    over_speed = f > f_max
    base = np.where(over_speed, 0.0, base)

    # Sustaining torque: power into the chain divided by shaft speed. Bounded
    # above by (1/2)*|F|*A_b, which assumes force fully in phase with velocity.
    tau_sustain = 0.5 * f_avail * base
    if use_torque_limit:
        over_torque = tau_sustain > act.tau_budget
        scale = np.where(
            over_torque, act.tau_budget / np.maximum(tau_sustain, 1e-12), 1.0
        )
        base = base * scale
    else:
        over_torque = np.zeros_like(base, dtype=bool)

    limited = [
        "shaft-speed (8 Hz wall)" if os else ("torque" if ot else "unbalance force")
        for os, ot in zip(over_speed, over_torque)
    ]
    tau_per_unit = np.where(base > 0, tau_sustain / np.maximum(base, 1e-12), np.inf)
    return DriveLimit(base, limited, tau_per_unit, np.full_like(base, np.nan))


def available_base_amplitude(
    drive: str,
    act: Actuator,
    omega: np.ndarray,
    force_per_unit: np.ndarray,
    use_torque_limit: bool,
) -> DriveLimit:
    """Base amplitude the actuator can deliver at each frequency.

    ``force_per_unit`` is the complex force the drive must exert on the chain
    per unit base amplitude, i.e. ``k1*(1+i*eta)*(1 - X1_per_unit)``.
    """
    if drive == "reciprocating":
        return _reciprocating(act, omega, force_per_unit, use_torque_limit)
    if drive == "eccentric":
        return _eccentric(act, omega, force_per_unit, use_torque_limit)
    raise ValueError(f"unknown drive {drive!r}; expected one of {DRIVES}")
