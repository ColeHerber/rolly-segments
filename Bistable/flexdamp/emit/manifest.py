"""Companion spec file emitted alongside the DXF.

The DXF is pure 2D. Everything the geometry cannot carry -- thickness above
all, plus the material block used, the solved dimensions, the mode table and
every stress/drive margin -- lives here. This is the file the downstream
extrude/print step should read for thickness.
"""

from __future__ import annotations

import json
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import numpy as np

from ..core.chain import ChainDesign
from ..core.config import Actuator, Config, DutyPreset, Material
from ..core.optimize import Solution
from .dxf import stage_x_positions

MM = 1000.0


def build_manifest(
    sol: Solution,
    cfg: Config,
    mat: Material,
    act: Actuator,
    duty: DutyPreset,
    zeta_band: dict[str, dict[str, float]],
    dxf_name: str,
) -> dict[str, Any]:
    d: ChainDesign = sol.design
    r = sol.response

    flex_mass_total = d.flexure_mass * d.n_stages
    total_mass = d.total_mass(cfg.flexure_mass_fraction)

    return {
        "schema": "flexdamp/spec/1",
        "generated_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "dxf": dxf_name,
        "geometry_units": "mm",
        # ── The value the DXF cannot carry ───────────────────────────
        "thickness_mm": cfg.thickness * MM,
        "part": {
            "total_length_mm": d.total_length * MM,
            "width_mm": d.width * MM,
            "envelope_limit_mm": cfg.max_length * MM,
            "n_stages": d.n_stages,
            "flexure_length_mm": d.flexure_length * MM,
            "flexure_width_mm": d.flexure_width * MM,
            "slot_width_mm": d.slot_width * MM,
            "fillet_mm": cfg.fillet * MM,
            "block_lengths_mm": [float(b) * MM for b in d.block_lengths],
            "mount_length_mm": d.mount_length * MM,
            "stage_x_mm": [
                {
                    "stage": i + 1,
                    "slot_start": a * MM,
                    "slot_end": b * MM,
                    "block_start": c * MM,
                    "block_end": e * MM,
                }
                for i, (a, b, c, e) in enumerate(stage_x_positions(d))
            ],
            "total_mass_g": total_mass * 1e3,
            "flexure_mass_frac_of_total": flex_mass_total / total_mass,
            "out_of_plane_stiffness_ratio": d.oop_stiffness_ratio,
        },
        "material": {
            "name": mat.name,
            "E_Pa": mat.E,
            "rho_kg_m3": mat.rho,
            "sigma_yield_Pa": mat.sigma_yield,
            "poisson": mat.poisson,
            "anisotropy_knockdown": mat.anisotropy_knockdown,
            "fatigue_frac_1e6": mat.fatigue_frac_1e6,
            "source": mat.source,
        },
        "duty": {
            "preset": duty.name,
            "safety_factor": duty.safety_factor,
            "use_fatigue": duty.use_fatigue,
            "stress_concentration_kt": cfg.kt,
            "allowable_strain": sol.eps_allow,
            "allowable_strain_pct": sol.eps_allow * 100.0,
            "note": duty.note,
        },
        "actuator": {
            "name": act.name,
            "tau_rated_Nm": act.tau_rated,
            "torque_budget_Nm": act.tau_budget,
            "n_gear": act.n_gear,
            "J_rotor_kgm2": act.J_rotor,
            "J_eff_kgm2": act.J_eff,
            "lever_arm_m": act.lever_arm,
            "omega_max_out_rad_s": act.omega_max_out,
            "f_cut_hz": act.f_cut,
            "torque_limit_enforced": cfg.use_torque_limit,
        },
        "requirement": {
            "stroke_pp_mm": cfg.stroke_pp * MM,
            "stroke_frame": cfg.stroke_frame,
            "band_lo_hz": float(sol.freqs_hz.min()),
            "band_hi_hz": float(sol.freqs_hz.max()),
            "n_band_samples": int(sol.freqs_hz.size),
        },
        "result": {
            "feasible_over_full_band": bool(sol.feasible),
            "achievable_band_hz": list(sol.achievable_band_hz)
            if sol.achievable_band_hz
            else None,
            "worst_drive_ratio": sol.worst_drive_ratio,
            "worst_strain_ratio": sol.worst_strain_ratio,
            "natural_frequencies_hz": [float(f) for f in sol.natural_freqs_hz],
            "stage_stiffness_N_m": d.stage_stiffness,
            "stage_masses_g": [
                float(m) * 1e3 for m in d.stage_masses(cfg.flexure_mass_fraction)
            ],
        },
        "band_detail": [
            {
                "f_hz": float(f),
                "base_amp_needed_mm": float(bn) * MM,
                "base_amp_available_mm": float(ba) * MM,
                "limited_by": lb,
                "peak_root_strain_pct": float(ps) * 100.0,
                "torque_needed_Nm": float(tn),
                "stroke_pp_at_motor_limit_mm": float(sl) * MM,
                "meets_requirement": bool(bn <= ba and ps <= sol.eps_allow),
            }
            for f, bn, ba, lb, ps, tn, sl in zip(
                r.freqs_hz,
                r.base_amp_needed,
                r.base_amp_available,
                r.limited_by,
                r.peak_strain,
                r.torque_needed,
                r.stroke_pp_at_limit,
            )
        ],
        "damping_sensitivity": zeta_band,
        "caveats": [
            "Thickness is NOT encoded in the DXF. Use thickness_mm from this file.",
            "Flexure model is closed-form fixed-guided Euler-Bernoulli; it does "
            "not capture shear, large-deflection stiffening, or the true root "
            "stress concentration. Kt is applied as a flat multiplier.",
            "Damping (zeta) is estimated, not measured, and amplification is "
            "1/(2*zeta). See damping_sensitivity for the exposure.",
            "Actuator J_rotor is an estimate; it sets the upper frequency limit. "
            "See docs/rotor_inertia_measurement.md.",
            "Material properties are as-printed estimates pending coupon tests.",
        ],
    }


def write_manifest(manifest: dict[str, Any], path: Path) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)

    def default(o: Any) -> Any:
        if isinstance(o, (np.integer,)):
            return int(o)
        if isinstance(o, (np.floating,)):
            return float(o)
        if isinstance(o, np.ndarray):
            return o.tolist()
        raise TypeError(f"not JSON serialisable: {type(o)}")

    path.write_text(json.dumps(manifest, indent=2, default=default) + "\n")
    return path
