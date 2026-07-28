"""Constrained search for a chain that meets the stroke target across the band.

Search variables, per stage count ``N``:

    L                 flexure length, common to all stages
    w                 flexure width,  common to all stages
    block_lengths[N]  one per stage -- this is what staggers the tuning

Holding ``L`` and ``w`` common keeps every flexure identical (one geometry to
manufacture, one strain capacity to reason about) and puts all the tuning
freedom in the block masses. With ``optimizer.stagger = false`` the block
lengths collapse to a single shared variable.

Constraints, all enforced at every sampled frequency in the band:
    * base amplitude needed to hit the stroke target <= what the motor can
      deliver against this specific chain (velocity AND reflected-inertia
      torque limits)
    * flexure root strain at that base amplitude <= material allowable
    * total part length <= envelope
    * flexure width and slot width within process limits (bounds)
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from scipy.optimize import differential_evolution

from .chain import BandResponse, ChainDesign, evaluate, natural_frequencies
from .config import Actuator, Config, DutyPreset, Material

PENALTY = 1.0e3


@dataclass
class Solution:
    design: ChainDesign
    response: BandResponse
    feasible: bool
    eps_allow: float
    freqs_hz: np.ndarray
    worst_strain_ratio: float
    worst_drive_ratio: float
    natural_freqs_hz: np.ndarray
    achievable_band_hz: tuple[float, float] | None
    n_stages: int
    covered_fraction: float


def _bounds(cfg: Config, n: int) -> list[tuple[float, float]]:
    # Flexure width: process floor; must leave a clearable slot; and must
    # keep the out-of-plane stiffness ratio (T/w)^2 above its floor so the
    # motion actually stays in the plane of the part.
    w_lo = max(cfg.min_feature, 1e-4)
    w_hi = min(
        (cfg.width - cfg.min_slot) / 2.0,
        cfg.thickness / math.sqrt(cfg.min_oop_stiffness_ratio),
    )
    if w_hi <= w_lo:
        raise ValueError(
            f"no legal flexure width: process floor is {cfg.min_feature*1e3:.2f} mm "
            f"but the out-of-plane constraint caps it at "
            f"{cfg.thickness/math.sqrt(cfg.min_oop_stiffness_ratio)*1e3:.2f} mm "
            f"(thickness {cfg.thickness*1e3:.1f} mm, ratio floor "
            f"{cfg.min_oop_stiffness_ratio}). Increase part.thickness_mm, or "
            f"lower part.min_oop_stiffness_ratio."
        )
    # Flexure length: long enough to matter, short enough that N of them fit.
    L_lo = max(5.0 * cfg.min_feature, 4.0 * cfg.fillet)
    L_hi = cfg.max_length / max(n, 1) * 0.9
    # Block length: fillets of adjacent slots must not merge; the final block
    # must also be long enough to carry the output mounting holes.
    b_lo = max(2.0 * cfg.fillet, cfg.min_feature, 2.0 * cfg.mount_hole_inset)
    b_hi = cfg.max_length / max(n, 1) * 0.9
    n_block_vars = n if cfg.stagger else 1
    return [(L_lo, L_hi), (w_lo, w_hi)] + [(b_lo, b_hi)] * n_block_vars


def _unpack(x: np.ndarray, cfg: Config, n: int, mat: Material, mount_len: float) -> ChainDesign:
    L, w = float(x[0]), float(x[1])
    if cfg.stagger:
        blocks = np.asarray(x[2 : 2 + n], dtype=float)
    else:
        blocks = np.full(n, float(x[2]))
    return ChainDesign(
        n_stages=n,
        flexure_length=L,
        flexure_width=w,
        block_lengths=blocks,
        width=cfg.width,
        thickness=cfg.thickness,
        material=mat,
        mount_length=mount_len,
    )


def _score(
    x: np.ndarray,
    cfg: Config,
    mat: Material,
    act: Actuator,
    n: int,
    freqs: np.ndarray,
    eps_allow: float,
    mount_len: float,
    coverage: float,
) -> float:
    d = _unpack(x, cfg, n, mat, mount_len)
    try:
        resp = evaluate(d, cfg, act, freqs, cfg.zeta_design)
    except np.linalg.LinAlgError:
        return 1e6

    drive_ratio = resp.base_amp_needed / np.maximum(resp.base_amp_available, 1e-15)
    strain_ratio = resp.peak_strain / eps_allow

    # Per-frequency constraint violation. With coverage < 1 the design is
    # allowed to miss the worst (1 - coverage) of the band, so only the
    # best `n_need` frequencies are required to be clean.
    viol = np.maximum(
        np.maximum(drive_ratio - 1.0, 0.0), np.maximum(strain_ratio - 1.0, 0.0)
    )
    n_need = max(1, math.ceil(coverage * viol.size))
    v_band = float(np.sort(viol)[:n_need].sum())
    v_len = max(0.0, d.total_length / cfg.max_length - 1.0)

    if cfg.objective == "min_mass":
        obj = d.total_mass(cfg.flexure_mass_fraction) / (
            mat.rho * cfg.thickness * cfg.width * cfg.max_length
        )
    else:
        obj = d.total_length / cfg.max_length

    if not np.isfinite(obj):
        return 1e6
    return obj + PENALTY * (v_band + v_len)


def _achievable_band(resp: BandResponse, eps_allow: float) -> tuple[float, float] | None:
    """Widest contiguous run of frequencies where the design actually works."""
    ok = (resp.base_amp_needed <= resp.base_amp_available) & (resp.peak_strain <= eps_allow)
    if not ok.any():
        return None
    best: tuple[int, int] | None = None
    start: int | None = None
    for i, good in enumerate(ok):
        if good and start is None:
            start = i
        elif not good and start is not None:
            if best is None or (i - start) > (best[1] - best[0] + 1):
                best = (start, i - 1)
            start = None
    if start is not None:
        if best is None or (len(ok) - start) > (best[1] - best[0] + 1):
            best = (start, len(ok) - 1)
    assert best is not None
    return float(resp.freqs_hz[best[0]]), float(resp.freqs_hz[best[1]])


def solve(
    cfg: Config,
    mat: Material,
    act: Actuator,
    duty: DutyPreset,
    freqs: np.ndarray,
    coverage: float = 1.0,
    verbose: bool = True,
) -> Solution:
    """Search stage counts and return the best design found.

    Prefers any feasible design over any infeasible one; among feasible
    designs, takes the one the objective likes best.
    """
    eps_allow = mat.allowable_strain(duty.safety_factor, duty.use_fatigue, cfg.kt)
    mount_len = 2.0 * cfg.mount_hole_inset

    best: Solution | None = None
    for n in range(cfg.n_stages_min, cfg.n_stages_max + 1):
        bounds = _bounds(cfg, n)
        result = differential_evolution(
            _score,
            bounds,
            args=(cfg, mat, act, n, freqs, eps_allow, mount_len, coverage),
            seed=cfg.seed,
            maxiter=cfg.maxiter,
            popsize=cfg.popsize,
            tol=1e-8,
            polish=True,
            init="sobol",
        )
        d = _unpack(result.x, cfg, n, mat, mount_len)
        resp = evaluate(d, cfg, act, freqs, cfg.zeta_design)

        dr = resp.base_amp_needed / np.maximum(resp.base_amp_available, 1e-15)
        sr = resp.peak_strain / eps_allow
        drive_ratio = float(dr.max())
        strain_ratio = float(sr.max())
        met = (dr <= 1.0) & (sr <= 1.0)
        covered = float(met.mean())
        feasible = covered >= coverage - 1e-9 and d.total_length <= cfg.max_length

        sol = Solution(
            design=d,
            response=resp,
            feasible=feasible,
            eps_allow=eps_allow,
            freqs_hz=freqs,
            worst_strain_ratio=strain_ratio,
            worst_drive_ratio=drive_ratio,
            natural_freqs_hz=natural_frequencies(d, cfg.flexure_mass_fraction),
            achievable_band_hz=_achievable_band(resp, eps_allow),
            n_stages=n,
            covered_fraction=covered,
        )

        if verbose:
            band = sol.achievable_band_hz
            band_s = f"{band[0]:.1f}-{band[1]:.1f} Hz" if band else "none"
            print(
                f"  N={n}: len={d.total_length*1e3:6.1f} mm  "
                f"L={d.flexure_length*1e3:5.1f}  w={d.flexure_width*1e3:4.2f}  "
                f"drive x{drive_ratio:5.2f}  strain x{strain_ratio:5.2f}  "
                f"cover {covered*100:3.0f}%  "
                f"{'FEASIBLE' if feasible else 'infeasible'}  works: {band_s}"
            )

        if best is None:
            best = sol
        elif sol.feasible and not best.feasible:
            best = sol
        elif sol.feasible == best.feasible:
            key_new = (
                sol.design.total_mass(cfg.flexure_mass_fraction)
                if cfg.objective == "min_mass"
                else sol.design.total_length
            )
            key_old = (
                best.design.total_mass(cfg.flexure_mass_fraction)
                if cfg.objective == "min_mass"
                else best.design.total_length
            )
            # Among infeasible designs, prefer the one that works over the
            # widest slice of the band rather than the shortest one.
            if not sol.feasible:
                if sol.covered_fraction > best.covered_fraction:
                    best = sol
            elif key_new < key_old:
                best = sol

    assert best is not None
    return best


def zeta_sensitivity(
    sol: Solution, cfg: Config, act: Actuator
) -> dict[str, dict[str, float]]:
    """Stroke delivered at the ends of the damping uncertainty band.

    Damping is the weakest number in the model and amplification is
    ``Q = 1/(2*zeta)``, so this is the honest way to report the design's
    exposure rather than quoting a single stroke figure.
    """
    out: dict[str, dict[str, float]] = {}
    for label, z in (
        ("zeta_lo", cfg.zeta_lo),
        ("zeta_design", cfg.zeta_design),
        ("zeta_hi", cfg.zeta_hi),
    ):
        r = evaluate(sol.design, cfg, act, sol.freqs_hz, z)
        ok = (r.base_amp_needed <= r.base_amp_available) & (r.peak_strain <= sol.eps_allow)
        out[label] = {
            "zeta": z,
            "Q": 1.0 / (2.0 * z),
            "min_stroke_pp_at_limit_mm": float(r.stroke_pp_at_limit.min() * 1e3),
            "max_stroke_pp_at_limit_mm": float(r.stroke_pp_at_limit.max() * 1e3),
            "band_fraction_met": float(ok.mean()),
        }
    return out
