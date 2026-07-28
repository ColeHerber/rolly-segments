"""Physics of the planar stagger-tuned flexure chain.

Topology
--------
A flat rectangular strip, length along X, width ``W`` across Y, thickness
``T`` out of plane. Slots are cut through it. Each slot of length ``L``
leaves two parallel leaf springs of width ``w`` at the strip edges -- a
parallel-leaf (parallelogram) flexure guiding motion along Y. The solid
regions between slots are the tuned mass blocks::

              motion  |
       +--------------v------------------------------------+
       | mount  |=========| block 1 |=========| block 2 ... |   W
       |        |  slot   |         |  slot   |             |
       +---------------------------------------------------+
                 <-- L -->           <-- L -->

Why this topology
-----------------
* Bending is about the out-of-plane axis, so ``I = T*w^3/12`` and stiffness
  scales as ``w^3/L^3`` while root strain scales only as ``w/L^2``. Long and
  thin buys stroke faster than it costs stiffness -- that asymmetry is the
  whole design lever.
* Out-of-plane stiffness exceeds in-plane by ``(T/w)^2``, so motion stays in
  the intended plane. ``ChainDesign.oop_stiffness_ratio`` reports it.
* Flexure ``L`` and ``w`` are held COMMON across stages, so every flexure is
  identical and every stage has the same strain capacity. Stagger-tuning is
  achieved by varying the BLOCK LENGTHS only, which is the manufacturable
  way to do it: one flexure geometry, N different masses.

Damping model
-------------
Structural (hysteretic) damping via complex stiffness ``K(1 + i*eta)`` with
``eta = 2*zeta``. This is the right model for a polymer flexure and avoids
having to invent Rayleigh coefficients.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .config import Actuator, Config, Material


@dataclass
class ChainDesign:
    """A candidate chain. Lengths in metres."""

    n_stages: int
    flexure_length: float  # L, common to all stages
    flexure_width: float  # w, common to all stages
    block_lengths: np.ndarray  # [N] per-stage block length along X
    width: float  # W, strip width
    thickness: float  # T, out of plane
    material: Material
    mount_length: float

    # ── derived geometry ──────────────────────────────────────────────

    @property
    def slot_width(self) -> float:
        """Clear gap between the two leaf springs of a stage."""
        return self.width - 2.0 * self.flexure_width

    @property
    def total_length(self) -> float:
        return self.mount_length + self.n_stages * self.flexure_length + float(
            self.block_lengths.sum()
        )

    @property
    def oop_stiffness_ratio(self) -> float:
        """Out-of-plane / in-plane bending stiffness. Want >> 1."""
        return (self.thickness / self.flexure_width) ** 2

    # ── derived mechanics ─────────────────────────────────────────────

    @property
    def stage_stiffness(self) -> float:
        """Stiffness of one stage [N/m].

        Two fixed-guided leaf springs in parallel: ``k = 2 * 12*E*I/L^3``
        with ``I = T*w^3/12``, giving ``k = 2*E*T*w^3/L^3``.
        """
        E, T, w, L = self.material.E, self.thickness, self.flexure_width, self.flexure_length
        return 2.0 * E * T * w**3 / L**3

    @property
    def flexure_mass(self) -> float:
        """Mass of one stage's pair of leaf springs [kg]."""
        return self.material.rho * self.thickness * 2.0 * self.flexure_width * self.flexure_length

    def stage_masses(self, flexure_mass_fraction: float) -> np.ndarray:
        """Lumped mass at each stage [kg].

        Block mass plus a share of the flexures on either side of it.
        """
        m_block = self.material.rho * self.thickness * self.width * self.block_lengths
        m_flex = self.flexure_mass
        m = m_block + flexure_mass_fraction * m_flex  # flexure before each block
        m[:-1] += flexure_mass_fraction * m_flex  # flexure after, except the last block
        return m

    def total_mass(self, flexure_mass_fraction: float) -> float:
        m_mount = self.material.rho * self.thickness * self.width * self.mount_length
        return float(self.stage_masses(flexure_mass_fraction).sum()) + m_mount


@dataclass
class BandResponse:
    """Chain response sampled across the target band, at the base amplitude
    actually required to hit the stroke target."""

    freqs_hz: np.ndarray
    base_amp_needed: np.ndarray  # [m] to reach target stroke at each f
    base_amp_available: np.ndarray  # [m] motor limit at each f
    peak_strain: np.ndarray  # [-] worst flexure root strain at that base amp
    stroke_pp_at_limit: np.ndarray  # [m] stroke if driven at the motor limit
    torque_needed: np.ndarray  # [N*m] at base_amp_needed
    limited_by: list[str]  # "torque" | "velocity", per frequency

    @property
    def feasible(self) -> np.ndarray:
        return self.base_amp_needed <= self.base_amp_available


def _assemble(design: ChainDesign, flexure_mass_fraction: float) -> tuple[np.ndarray, np.ndarray]:
    """Mass and stiffness matrices in ABSOLUTE coordinates.

    Stage 1's spring connects to the driven base; the base term therefore
    appears on the right-hand side, not in K.
    """
    n = design.n_stages
    k = design.stage_stiffness
    m = design.stage_masses(flexure_mass_fraction)

    M = np.diag(m)
    K = np.zeros((n, n))
    for i in range(n):
        K[i, i] += k  # spring to the left (base for i=0, block i-1 otherwise)
        if i + 1 < n:
            K[i, i] += k  # spring to the right
            K[i, i + 1] -= k
            K[i + 1, i] -= k
    return M, K


def natural_frequencies(design: ChainDesign, flexure_mass_fraction: float) -> np.ndarray:
    """Undamped natural frequencies of the chain [Hz], base held fixed."""
    from scipy.linalg import eigh

    M, K = _assemble(design, flexure_mass_fraction)
    eigvals = eigh(K, M, eigvals_only=True)
    return np.sqrt(np.maximum(eigvals, 0.0)) / (2.0 * math.pi)


def unit_response(
    design: ChainDesign,
    freqs_hz: np.ndarray,
    zeta: float,
    flexure_mass_fraction: float,
) -> np.ndarray:
    """Complex absolute displacement of every stage per unit base amplitude.

    Returns an ``[n_freq, n_stages]`` array. Structural damping is applied as
    a complex stiffness ``K(1 + i*eta)``, ``eta = 2*zeta``.
    """
    M, K = _assemble(design, flexure_mass_fraction)
    n = design.n_stages
    eta = 2.0 * zeta
    Kc = K * (1.0 + 1j * eta)
    k1c = design.stage_stiffness * (1.0 + 1j * eta)

    omega = 2.0 * math.pi * np.asarray(freqs_hz, dtype=float)
    Z = Kc[None, :, :] - (omega**2)[:, None, None] * M[None, :, :]

    # Explicit trailing axis: numpy >= 2 treats a 2-D ``b`` as a stack of
    # matrices, not of vectors, so the vector case must be spelled out.
    rhs = np.zeros((omega.size, n, 1), dtype=complex)
    rhs[:, 0, 0] = k1c  # base drives stage 1 through the first flexure
    return np.linalg.solve(Z, rhs)[:, :, 0]


def evaluate(
    design: ChainDesign,
    cfg: Config,
    act: Actuator,
    freqs_hz: np.ndarray,
    zeta: float,
) -> BandResponse:
    """Evaluate a design across the band.

    For each frequency: find the base amplitude needed to hit the stroke
    target, the base amplitude the motor can actually deliver against this
    specific chain, the resulting flexure root strain, and the stroke that
    would be obtained if driven right at the motor limit.
    """
    X = unit_response(design, freqs_hz, zeta, cfg.flexure_mass_fraction)  # [nf, n]
    omega = 2.0 * math.pi * np.asarray(freqs_hz, dtype=float)
    r = act.lever_arm

    # Output amplitude per unit base amplitude.
    if cfg.stroke_frame == "absolute":
        out_per_unit = np.abs(X[:, -1])
    else:
        out_per_unit = np.abs(X[:, -1] - 1.0)
    out_per_unit = np.maximum(out_per_unit, 1e-12)

    base_needed = cfg.stroke_pp / (2.0 * out_per_unit)

    # Force the drive must exert on the chain, per unit base amplitude.
    # The drive model turns this into an available base amplitude.
    k1c = design.stage_stiffness * (1.0 + 1j * 2.0 * zeta)
    force_per_unit = k1c * (1.0 - X[:, 0])

    lim = available_base_amplitude(
        cfg.drive, act, omega, force_per_unit, cfg.use_torque_limit
    )
    base_available = lim.base_amp
    limited_by = lim.limited_by
    tau_per_unit = lim.torque_per_unit_amp

    # Root strain at the base amplitude actually required.
    # Relative deflection of stage i is |X_i - X_{i-1}|, with X_{-1} = base.
    X_full = np.concatenate([np.ones((X.shape[0], 1), dtype=complex), X], axis=1)
    rel = np.abs(np.diff(X_full, axis=1))  # [nf, n], per unit base amplitude
    strain_per_unit = 3.0 * design.flexure_width * rel / design.flexure_length**2
    peak_strain = (strain_per_unit * base_needed[:, None]).max(axis=1)

    return BandResponse(
        freqs_hz=np.asarray(freqs_hz, dtype=float),
        base_amp_needed=base_needed,
        base_amp_available=base_available,
        peak_strain=peak_strain,
        stroke_pp_at_limit=2.0 * out_per_unit * base_available,
        torque_needed=tau_per_unit * base_needed,
        limited_by=limited_by,
    )


def derive_default_band(act: Actuator) -> tuple[float, float]:
    """Frequency band the actuator can usefully drive, chain-independent.

    Upper limit is set by the torque needed to reciprocate the reflected
    rotor inertia alone -- ``tau = J_eff * theta * omega^2`` -- which is the
    constraint the existing MATLAB sims omit entirely. The band ends where
    the available base amplitude falls below ``band_min_base_amp``.
    """
    f = np.linspace(act.band_lo_hz, act.band_hi_search_hz, 2000)
    omega = 2.0 * math.pi * f
    a_vel = act.lever_arm * act.omega_max_out / omega
    a_tau = act.tau_budget * act.lever_arm / (act.J_eff * omega**2)
    a = np.minimum(a_vel, a_tau)
    ok = a >= act.band_min_base_amp
    if not ok.any():
        raise ValueError(
            "actuator cannot deliver band_min_base_amp anywhere in the search "
            "range -- check J_rotor, lever_arm and band_min_base_amp"
        )
    return float(act.band_lo_hz), float(f[ok].max())
