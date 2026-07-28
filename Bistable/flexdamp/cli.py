"""flexdamp CLI.

    python -m flexdamp                       # all defaults, RS05-derived band
    python -m flexdamp --freq 8 25           # explicit band [Hz]
    python -m flexdamp --stroke 30           # explicit stroke [mm, peak-to-peak]
    python -m flexdamp --material petg_cf    # swap the material
    python -m flexdamp --duty high_cycle     # fatigue-governed allowable strain

Every default comes from config.toml / materials.toml / actuators.toml. CLI
flags override those files; nothing is defaulted in Python.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

from .core.chain import derive_default_band
from .core.config import (
    ConfigError,
    load_actuator,
    load_config,
    load_duty,
    load_material,
)
from .core.optimize import solve, zeta_sensitivity
from .emit.dxf import write_dxf
from .emit.manifest import build_manifest, write_manifest

MM = 1000.0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="flexdamp",
        description="Generate a DXF for a stagger-tuned planar flexure "
        "mass-damper chain that meets a stroke target across a frequency band.",
    )
    p.add_argument("--config", type=Path, default=None, help="path to config.toml")
    p.add_argument("--material", default=None, help="material key (default: from config)")
    p.add_argument("--material-file", type=Path, default=None, help="alternate material table")
    p.add_argument("--actuator", default=None, help="actuator key (default: from config)")
    p.add_argument(
        "--duty",
        default="one_shot",
        help="duty preset from materials.toml [_duty_cycle_presets] (default: one_shot)",
    )
    p.add_argument(
        "--freq",
        nargs=2,
        type=float,
        metavar=("LO", "HI"),
        default=None,
        help="frequency band in Hz (default: derived from the actuator)",
    )
    p.add_argument(
        "--stroke", type=float, default=None, help="output stroke, mm peak-to-peak"
    )
    p.add_argument("--thickness", type=float, default=None, help="part thickness, mm")
    p.add_argument(
        "--coverage",
        type=float,
        default=1.0,
        help="fraction of the band that must meet the stroke target "
        "(1.0 = every frequency, the literal reading of 'work within the "
        "range'; lower it to accept partial coverage). Default 1.0.",
    )
    p.add_argument("--max-length", type=float, default=None, help="envelope limit, mm")
    p.add_argument("--out", type=Path, default=Path("out"), help="output directory")
    p.add_argument("--name", default="flexchain", help="output file basename")
    p.add_argument("--quiet", action="store_true")
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)

    try:
        cfg = load_config(args.config)
        if args.material:
            cfg.material_name = args.material
        if args.actuator:
            cfg.actuator_name = args.actuator
        if args.stroke is not None:
            cfg.stroke_pp = args.stroke * 1e-3
        if args.thickness is not None:
            cfg.thickness = args.thickness * 1e-3
        if args.max_length is not None:
            cfg.max_length = args.max_length * 1e-3

        mat = load_material(cfg.material_name, args.material_file)
        act = load_actuator(cfg.actuator_name)
        duty = load_duty(args.duty, args.material_file)
    except ConfigError as e:
        print(f"config error: {e}", file=sys.stderr)
        return 2

    # ── Frequency band ────────────────────────────────────────────────
    if args.freq is not None:
        band = (args.freq[0], args.freq[1])
        band_src = "command line"
    elif cfg.freq_lo_hz > 0.0 and cfg.freq_hi_hz > 0.0:
        band = (cfg.freq_lo_hz, cfg.freq_hi_hz)
        band_src = "config.toml"
    else:
        band = derive_default_band(act)
        band_src = f"derived from actuator '{act.name}'"
    freqs = np.linspace(band[0], band[1], cfg.n_band_samples)

    v = not args.quiet
    eps_allow = mat.allowable_strain(duty.safety_factor, duty.use_fatigue, cfg.kt)

    if v:
        print("=" * 72)
        print("  flexdamp — stagger-tuned planar flexure chain")
        print("=" * 72)
        print(f"  material      {mat.name}   E={mat.E/1e9:.2f} GPa  "
              f"sigma_y={mat.sigma_yield/1e6:.0f} MPa  rho={mat.rho:.0f} kg/m3")
        print(f"  duty          {duty.name}  SF={duty.safety_factor}  "
              f"fatigue={duty.use_fatigue}  Kt={cfg.kt}")
        print(f"  allowable strain at flexure root = {eps_allow*100:.3f} %")
        print(f"  actuator      {act.name}  budget={act.tau_budget:.3f} N*m "
              f"(2/3 of {act.tau_rated} rated)")
        print(f"                J_eff = {act.J_eff:.3e} kg*m2 "
              f"(= J_rotor {act.J_rotor:.1e} x n_gear^2 {act.n_gear}^2)")
        print(f"                force at lever arm = "
              f"{act.tau_budget/act.lever_arm:.1f} N")
        print(f"  band          {band[0]:.2f} – {band[1]:.2f} Hz  ({band_src})")
        print(f"  stroke target {cfg.stroke_pp*MM:.1f} mm peak-to-peak, "
              f"{cfg.stroke_frame} frame")
        print(f"  thickness     {cfg.thickness*MM:.2f} mm   "
              f"width {cfg.width*MM:.1f} mm   envelope {cfg.max_length*MM:.0f} mm")
        print(f"  damping       zeta={cfg.zeta_design} (Q={1/(2*cfg.zeta_design):.1f}), "
              f"sensitivity band {cfg.zeta_lo}–{cfg.zeta_hi}")
        print(f"  coverage req  {args.coverage*100:.0f}% of band samples")
        print("-" * 72)
        print("  searching stage counts...")

    sol = solve(cfg, mat, act, duty, freqs, coverage=args.coverage, verbose=v)
    zband = zeta_sensitivity(sol, cfg, act)

    d = sol.design
    if v:
        print("-" * 72)
        print(f"  SELECTED: N={d.n_stages} stages")
        print(f"    flexure      L={d.flexure_length*MM:.2f} mm  "
              f"w={d.flexure_width*MM:.3f} mm  slot={d.slot_width*MM:.2f} mm")
        print(f"    blocks       " +
              ", ".join(f"{b*MM:.1f}" for b in d.block_lengths) + " mm")
        print(f"    total        {d.total_length*MM:.1f} mm long x "
              f"{d.width*MM:.1f} mm wide x {cfg.thickness*MM:.1f} mm thick")
        print(f"    mass         {d.total_mass(cfg.flexure_mass_fraction)*1e3:.1f} g")
        print(f"    stage k      {d.stage_stiffness:.1f} N/m")
        print(f"    stage m      " +
              ", ".join(f"{m*1e3:.1f}" for m in d.stage_masses(cfg.flexure_mass_fraction))
              + " g")
        print(f"    modes        " +
              ", ".join(f"{f:.2f}" for f in sol.natural_freqs_hz) + " Hz")
        print(f"    out-of-plane stiffness ratio = "
              f"{d.oop_stiffness_ratio:.0f}x  (want >> 1)")
        print()
        print(f"    worst drive demand  x{sol.worst_drive_ratio:.2f} "
              f"({'OK' if sol.worst_drive_ratio <= 1 else 'EXCEEDS MOTOR'})")
        print(f"    worst root strain   x{sol.worst_strain_ratio:.2f} of allowable "
              f"({'OK' if sol.worst_strain_ratio <= 1 else 'OVERSTRESSED'})")
        if sol.feasible:
            print(f"    >>> meets {cfg.stroke_pp*MM:.0f} mm p-p across the whole "
                  f"{band[0]:.1f}–{band[1]:.1f} Hz band")
        else:
            ab = sol.achievable_band_hz
            if ab:
                print(f"    >>> DOES NOT meet the {args.coverage*100:.0f}% coverage "
                      f"requirement. Covers {sol.covered_fraction*100:.0f}%.")
                print(f"        Widest contiguous run that works: "
                      f"{ab[0]:.2f}–{ab[1]:.2f} Hz.")
            else:
                print(f"    >>> DOES NOT meet the requirement anywhere in the band.")

        print()
        print("    damping sensitivity (stroke at the motor limit):")
        for label, row in zband.items():
            print(f"      {label:12s} zeta={row['zeta']:.3f} Q={row['Q']:5.1f}  "
                  f"stroke {row['min_stroke_pp_at_limit_mm']:7.1f}–"
                  f"{row['max_stroke_pp_at_limit_mm']:.1f} mm p-p  "
                  f"band met {row['band_fraction_met']*100:3.0f}%")

    # ── Emit ──────────────────────────────────────────────────────────
    outdir: Path = args.out
    dxf_path = outdir / f"{args.name}.dxf"
    spec_path = outdir / f"{args.name}.spec.json"

    notes = [
        f"BAND {band[0]:.1f}-{band[1]:.1f} Hz   STROKE {cfg.stroke_pp*MM:.0f} mm p-p "
        f"({cfg.stroke_frame})",
        f"N={d.n_stages}  L={d.flexure_length*MM:.2f}  w={d.flexure_width*MM:.3f}  "
        f"fillet R{cfg.fillet*MM:.2f}",
        "PRINT FLAT. In-plane bending must act within layers, not across them.",
    ]
    write_dxf(d, cfg, dxf_path, notes=notes)
    manifest = build_manifest(sol, cfg, mat, act, duty, zband, dxf_path.name)
    manifest["requirement"]["coverage_required"] = args.coverage
    manifest["result"]["coverage_achieved"] = sol.covered_fraction
    write_manifest(manifest, spec_path)

    if v:
        print()
        print(f"  wrote {dxf_path}")
        print(f"  wrote {spec_path}   <- thickness lives here, not in the DXF")
        print("=" * 72)

    return 0 if sol.feasible else 1


if __name__ == "__main__":
    raise SystemExit(main())
