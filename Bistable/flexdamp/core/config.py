"""Configuration loading for flexdamp.

Every tunable lives in config.toml / materials.toml / actuators.toml. This
module loads them, converts the ``_mm`` / ``_hz`` suffixed fields to SI, and
validates that nothing required is missing. No design value is defaulted in
Python -- a missing key is an error, not a silent fallback.
"""

from __future__ import annotations

import tomllib
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

PKG_ROOT = Path(__file__).resolve().parent.parent


class ConfigError(ValueError):
    """Raised when a config file is missing a required key or is inconsistent."""


def _load_toml(path: Path) -> dict[str, Any]:
    if not path.is_file():
        raise ConfigError(f"config file not found: {path}")
    with path.open("rb") as fh:
        return tomllib.load(fh)


def _require(block: dict[str, Any], keys: tuple[str, ...], where: str) -> None:
    missing = [k for k in keys if k not in block]
    if missing:
        raise ConfigError(f"{where} is missing required key(s): {', '.join(missing)}")


# ── Material ──────────────────────────────────────────────────────────────

MATERIAL_KEYS = (
    "E",
    "rho",
    "sigma_yield",
    "poisson",
    "zeta",
    "anisotropy_knockdown",
    "fatigue_frac_1e6",
    "min_feature_mm",
    "max_service_c",
    "source",
)


@dataclass(frozen=True)
class Material:
    """As-printed material properties. All SI."""

    name: str
    E: float
    rho: float
    sigma_yield: float
    poisson: float
    zeta: float
    anisotropy_knockdown: float
    fatigue_frac_1e6: float
    min_feature: float  # [m]
    max_service_c: float
    source: str

    def allowable_strain(self, safety_factor: float, use_fatigue: bool, kt: float) -> float:
        """Allowable bending strain at a flexure root.

        The stress-concentration factor is applied here rather than at the
        stress-evaluation site so that every consumer of this number is
        automatically working with root strain, not nominal strain.
        """
        strength_frac = self.fatigue_frac_1e6 if use_fatigue else 1.0
        sigma_allow = self.sigma_yield * self.anisotropy_knockdown * strength_frac
        return sigma_allow / (self.E * safety_factor * kt)


@dataclass(frozen=True)
class DutyPreset:
    name: str
    safety_factor: float
    use_fatigue: bool
    note: str


def load_material(name: str, path: Path | None = None) -> Material:
    data = _load_toml(path or PKG_ROOT / "materials.toml")
    if name not in data:
        available = [k for k in data if not k.startswith("_")]
        raise ConfigError(f"material {name!r} not in table. Available: {', '.join(available)}")
    block = data[name]
    _require(block, MATERIAL_KEYS, f"material [{name}]")
    return Material(
        name=name,
        E=float(block["E"]),
        rho=float(block["rho"]),
        sigma_yield=float(block["sigma_yield"]),
        poisson=float(block["poisson"]),
        zeta=float(block["zeta"]),
        anisotropy_knockdown=float(block["anisotropy_knockdown"]),
        fatigue_frac_1e6=float(block["fatigue_frac_1e6"]),
        min_feature=float(block["min_feature_mm"]) * 1e-3,
        max_service_c=float(block["max_service_c"]),
        source=str(block["source"]),
    )


def load_duty(name: str, path: Path | None = None) -> DutyPreset:
    data = _load_toml(path or PKG_ROOT / "materials.toml")
    presets = data.get("_duty_cycle_presets", {})
    if name not in presets:
        raise ConfigError(
            f"duty preset {name!r} not found. Available: {', '.join(presets)}"
        )
    block = presets[name]
    _require(block, ("safety_factor", "use_fatigue", "note"), f"duty [{name}]")
    return DutyPreset(
        name=name,
        safety_factor=float(block["safety_factor"]),
        use_fatigue=bool(block["use_fatigue"]),
        note=str(block["note"]),
    )


# ── Actuator ──────────────────────────────────────────────────────────────

ACTUATOR_KEYS = (
    "tau_rated",
    "tau_peak",
    "torque_budget_frac",
    "omega_max_out",
    "n_gear",
    "J_rotor",
    "J_gear",
    "J_output",
    "lever_arm",
    "unbalance_me",
    "k_gear",
    "band_lo_hz",
    "band_hi_search_hz",
    "band_min_base_amp",
)


@dataclass(frozen=True)
class Actuator:
    """Actuator limits, output-referred. All SI."""

    name: str
    tau_rated: float
    tau_peak: float
    torque_budget_frac: float
    omega_max_out: float
    n_gear: float
    J_rotor: float
    J_gear: float
    J_output: float
    lever_arm: float
    unbalance_me: float
    k_gear: float
    band_lo_hz: float
    band_hi_search_hz: float
    band_min_base_amp: float

    @property
    def tau_budget(self) -> float:
        """Commandable torque [N*m] -- the design budget, not the peak rating."""
        return self.tau_rated * self.torque_budget_frac

    @property
    def J_eff(self) -> float:
        """Inertia referred to the output shaft [kg*m^2].

        The ``n_gear**2`` term is what makes reciprocation expensive and is
        exactly what the existing MATLAB sims omit.
        """
        return self.J_rotor * self.n_gear**2 + self.J_gear + self.J_output

    @property
    def f_cut(self) -> float | None:
        """Gearbox mechanical low-pass corner [Hz], or None if k_gear unknown."""
        if self.k_gear <= 0.0:
            return None
        import math

        return math.sqrt(self.k_gear / self.J_eff) / (2.0 * math.pi)


def load_actuator(name: str, path: Path | None = None) -> Actuator:
    data = _load_toml(path or PKG_ROOT / "actuators.toml")
    if name not in data:
        raise ConfigError(f"actuator {name!r} not in table. Available: {', '.join(data)}")
    block = data[name]
    _require(block, ACTUATOR_KEYS, f"actuator [{name}]")
    return Actuator(name=name, **{k: float(block[k]) for k in ACTUATOR_KEYS})


# ── Top-level design config ───────────────────────────────────────────────


@dataclass
class Config:
    """Everything from config.toml, in SI."""

    # design
    stroke_pp: float
    stroke_frame: str
    freq_lo_hz: float
    freq_hi_hz: float
    n_band_samples: int
    material_name: str
    # part
    thickness: float
    width: float
    max_length: float
    fillet: float
    kt: float
    min_oop_stiffness_ratio: float
    flexure_mass_fraction: float
    # process
    min_feature: float
    min_slot: float
    # optimizer
    n_stages_min: int
    n_stages_max: int
    stagger: bool
    objective: str
    seed: int
    maxiter: int
    popsize: int
    # damping
    zeta_design: float
    zeta_lo: float
    zeta_hi: float
    # actuator
    actuator_name: str
    use_torque_limit: bool
    # output
    dxf_version: str
    units: str
    layer_outline: str
    layer_slots: str
    layer_holes: str
    layer_notes: str
    mount_hole_dia: float
    mount_hole_inset: float

    raw: dict[str, Any] = field(default_factory=dict, repr=False)


def load_config(path: Path | None = None) -> Config:
    p = path or PKG_ROOT / "config.toml"
    d = _load_toml(p)
    for section in ("design", "material", "part", "process", "optimizer", "damping",
                    "actuator", "output"):
        if section not in d:
            raise ConfigError(f"{p} is missing the [{section}] section")

    des, mat, part = d["design"], d["material"], d["part"]
    proc, opt, damp = d["process"], d["optimizer"], d["damping"]
    act, out = d["actuator"], d["output"]

    if des["stroke_frame"] not in ("absolute", "relative"):
        raise ConfigError("design.stroke_frame must be 'absolute' or 'relative'")
    if opt["objective"] not in ("min_length", "min_mass"):
        raise ConfigError("optimizer.objective must be 'min_length' or 'min_mass'")

    return Config(
        stroke_pp=float(des["stroke_pp_mm"]) * 1e-3,
        stroke_frame=str(des["stroke_frame"]),
        freq_lo_hz=float(des["freq_lo_hz"]),
        freq_hi_hz=float(des["freq_hi_hz"]),
        n_band_samples=int(des["n_band_samples"]),
        material_name=str(mat["name"]),
        thickness=float(part["thickness_mm"]) * 1e-3,
        width=float(part["width_mm"]) * 1e-3,
        max_length=float(part["max_length_mm"]) * 1e-3,
        fillet=float(part["fillet_mm"]) * 1e-3,
        kt=float(part["stress_concentration_kt"]),
        min_oop_stiffness_ratio=float(part["min_oop_stiffness_ratio"]),
        flexure_mass_fraction=float(part["flexure_mass_fraction"]),
        min_feature=float(proc["min_feature_mm"]) * 1e-3,
        min_slot=float(proc["min_slot_mm"]) * 1e-3,
        n_stages_min=int(opt["n_stages_min"]),
        n_stages_max=int(opt["n_stages_max"]),
        stagger=bool(opt["stagger"]),
        objective=str(opt["objective"]),
        seed=int(opt["seed"]),
        maxiter=int(opt["maxiter"]),
        popsize=int(opt["popsize"]),
        zeta_design=float(damp["zeta_design"]),
        zeta_lo=float(damp["zeta_lo"]),
        zeta_hi=float(damp["zeta_hi"]),
        actuator_name=str(act["name"]),
        use_torque_limit=bool(act["use_torque_limit"]),
        dxf_version=str(out["dxf_version"]),
        units=str(out["units"]),
        layer_outline=str(out["layer_outline"]),
        layer_slots=str(out["layer_slots"]),
        layer_holes=str(out["layer_holes"]),
        layer_notes=str(out["layer_notes"]),
        mount_hole_dia=float(out["mount_hole_dia_mm"]) * 1e-3,
        mount_hole_inset=float(out["mount_hole_inset_mm"]) * 1e-3,
        raw=d,
    )
