# Plan: `flexdamp` — stagger-tuned planar flexure chain generator

> **How to comment:** every item is numbered (`A1`, `§4.2`, `D1`…). Edit inline,
> or drop notes under the `<!-- COMMENT -->` markers. Anything you strike out or
> mark `REJECT` I won't build. Nothing below is built beyond §0.

**Status:** rev 2 — graphic added (§3.1), decisions resolved (§11), executing
**Date:** 2026-07-27
**Blocking decisions:** none remaining. `D1` provisionally resolved as
"model both" (§11.1) because that option cannot foreclose anything; `D2`
answered by you; `D3` needs no advance choice; `D4` deferred until Phase 2
produces the data to decide on. Override any of them by editing §11.

---

## 0. Current status

Already written and running in `/Users/cole/Desktop/Rolly/Bistable/flexdamp/`:

| File | Purpose |
|---|---|
| `config.toml` | master config, every variable exposed + commented |
| `materials.toml` | material table, PETG seeded, open for more |
| `actuators.toml` | RS05 |
| `core/config.py` | loaders + validation |
| `core/chain.py` | topology, stiffness, FRF, band derivation |
| `core/optimize.py` | constrained search |
| `emit/dxf.py` | DXF writer |
| `emit/manifest.py` | spec JSON writer |
| `cli.py` | CLI |

It produces a valid DXF + spec JSON end to end. **What it produces is currently
infeasible against the stated defaults**, which is what triggered this replan.
Venv at `.venv/` with numpy 2.5.1 / scipy 1.18.0 / ezdxf 1.4.4.

<!-- COMMENT §0 -->

---

## 1. Deliverable

A CLI taking material, frequency range, stroke, and force ceiling, emitting:

- **`<name>.dxf`** — 2D profile, R2010, layers `OUTLINE` / `FLEXURE` / `MOUNT` / `ANNOTATION`
- **`<name>.spec.json`** — everything the DXF can't carry: **thickness**, material
  block used, solved dimensions, mode table, per-frequency margins, damping
  sensitivity, caveats

DXF only. No DWG — `ezdxf` cannot write it, and there is no ODA File Converter
or FreeCAD in this toolchain.

<!-- COMMENT §1 -->

---

## 2. Assumptions

Tagged **[HIGH]** / **[MED]** / **[LOW]** for my confidence, with the consequence
if wrong. Mark any of these `REJECT` or correct them inline.

### 2.1 Mechanism architecture

| # | Assumption | Conf | If wrong |
|---|---|---|---|
| **A1** | Role is a **resonant stroke amplifier**: motor makes small base motion, chain amplifies it | HIGH | Confirmed by you |
| **A2** | ~~Motor drives via a **reciprocating** crank/lever~~ → **now a switchable model, not an assumption**. Both reciprocating and continuous-eccentric implemented and compared | n/a | Resolved by `D1`. Reciprocating pays `J_eff·ω²`; continuous pays nothing and its force grows as `ω²` |
| **A3** | `lever_arm` = motor axis → centre of first module, **user input, default 40 mm** | HIGH | Your correction, adopted |
| **A4** | Base motion is a prescribed sinusoid; base is rigid | MED | A compliant base adds a mode and changes the reaction force |
| **A5** | Chain motion is 1-D in-plane translation, perpendicular to the part's long axis | HIGH | Enforced by the out-of-plane constraint (A21) |
| **A6** | Linear dynamics; deflections small relative to flexure length | **MED** | At 25 mm on an 84 mm flexure this is ~30%. Large-deflection stiffening is real and unmodelled — conservative on frequency, **non-conservative on stress** |

### 2.2 Actuator (RS05)

| # | Assumption | Conf | If wrong |
|---|---|---|---|
| **A7** | τ_rated 1.6 N·m, τ_peak 5.5 N·m, no-load 480 rpm, Kt 0.94 N·m/Arms — all **output-referred** | HIGH | Verified: Kt × 1.7 Arms = 1.6 N·m ✓ |
| **A8** | Gear ratio **7.75:1** | MED-HIGH | Not stated in the RS05 manual. Cross-checks: 7.4 Vrms/kRPM at 48 V → rotor ~3720 rpm; 3720 / 480 = 7.75 ✓ |
| **A9** | **J_rotor = 3×10⁻⁵ kg·m²** | **LOW** | **[EST]** from a 20-pole rotor, 191 g total, 70 mm frame. Plausible range 2–5×10⁻⁵. Ceiling scales as 1/J — this alone moves it ±50% |
| **A10** | Speed limit and torque limit are **independent** | MED | Optimistic. The real T-N curve couples them; not modelled |
| **A11** | Gearbox low-pass `f_cut` **not** enforced (k_gear unknown) | MED | Your own derivation says "verify f_n1 < f_cut". Can't, without k_gear |

### 2.3 Material (PETG)

| # | Assumption | Conf | If wrong |
|---|---|---|---|
| **A12** | E = 2.0 GPa **as printed**, σ_y = 50 MPa, ρ = 1270 kg/m³ | MED | **[EST]**. Every computed frequency scales as √E |
| **A13** | ζ = 0.015, sensitivity band 0.010–0.040 | **LOW** | **Amplification is 1/(2ζ).** A 4× spread in ζ is a 4× spread in achievable stroke. Always reported as a band, never as one number |
| **A14** | Printed **flat**, so in-plane bending acts within layers → mild anisotropy knockdown 0.85 | HIGH | Printed on edge it delaminates at the roots; knockdown would be ~0.5 |
| **A15** | Allowable strain = σ_y · 0.85 / (E · SF 2.0 · Kt 1.6) = **0.664 %** | MED | Kt = 1.6 is **[EST]** for a generous fillet. SF = 2.0 is your one-shot choice |

### 2.4 Structural model

| # | Assumption | Conf | If wrong |
|---|---|---|---|
| **A16** | Each stage = **two fixed-guided leaf springs** in parallel: `k = 2·E·T·w³/L³` | HIGH | Standard closed form |
| **A17** | Root strain `ε = 3wδ/L²`, maximum at both beam ends | HIGH | Standard |
| **A18** | Structural damping via complex stiffness `K(1+iη)`, `η = 2ζ` | MED | Right family for a polymer; avoids inventing Rayleigh coefficients |
| **A19** | Flexure mass split 50/50 onto the adjacent blocks | MED | Rigorous value ~0.37/end. Second order while blocks stay heavy — manifest reports the fraction |
| **A20** | Mass blocks are **rigid** | MED | Same material as the flexures; only valid while blocks are short and wide |
| **A21** | Out-of-plane stiffness ratio `(T/w)² ≥ 10` as a **hard** constraint | HIGH | Without it the optimizer picks w = 8 mm, ratio → 1, and the part sways out of plane instead. Already observed in a live run |

<!-- COMMENT §2 -->

---

## 3. Physics model and physical layout

### 3.1 System layout, with every physical limit marked

```
  ┌─ MOTOR LIMITS ────────────────────────────────────────────────────┐
  │  τ  ≤ 1.067 N·m      2/3 × 1.6 N·m rated          ← YOUR CEILING  │
  │  ω  ≤ 50.3 rad/s     480 rpm no-load, output-referred             │
  │  J_eff = 1.80e-3 kg·m²   = J_rotor(3e-5)[EST] × n_gear(7.75)²     │
  │         └─ reciprocating costs τ = J_eff·θ̈ ... THE CEILING (A2)   │
  └───────────────────────────────────────────────────────────────────┘
                                 │
                  ╔══════════════╧══════════════╗
                  ║        RS05  70 × 70        ║
                  ║      ╭─────────────────╮    ║
                  ║      │   ⊕ motor axis  │    ║
                  ║      ╰────────┬────────╯    ║
                  ╚═══════════════╪═════════════╝
                                  │
                     crank / lever │  r = 40 mm   ◄── [USER INPUT, A3]
                                  │  θ = A_b / r
                                  ▼
                    ● drive point ≡ centre of MODULE 1
                       base motion A_b (small: 0.4–24 mm)
                                  │
                                  ▼
   ═══════════════════════ THE PART (the DXF) ═══════════════════════

   Plan view = the DXF plane.  Motion is ↕ in this view.  Thickness T is
   out of the page and lives ONLY in the .spec.json.

              ← L →                ← L →                ← L →
   ┌─────────┬───────┬──────────┬───────┬──────────┬───────┬─────────┐
   │▓▓▓▓▓▓▓▓▓│═══════│▓▓▓▓▓▓▓▓▓▓│═══════│▓▓▓▓▓▓▓▓▓▓│═══════│▓▓▓▓▓▓▓▓▓│ ↕w
   │▓ MOUNT ▓│       │▓ BLOCK 1▓│       │▓ BLOCK 2▓│       │▓ OUTPUT▓│
   │▓  ○  ○ ▓│ slot  │▓   m₁   ▓│ slot  │▓   m₂   ▓│ slot  │▓ ○  ○  ▓│ W
   │▓▓▓▓▓▓▓▓▓│(void) │▓▓▓▓▓▓▓▓▓▓│       │▓▓▓▓▓▓▓▓▓▓│       │▓▓▓▓▓▓▓▓▓│ 40
   │▓▓▓▓▓▓▓▓▓│═══════│▓▓▓▓▓▓▓▓▓▓│═══════│▓▓▓▓▓▓▓▓▓▓│═══════│▓▓▓▓▓▓▓▓▓│ ↕w
   └─────────┴───────┴──────────┴───────┴──────────┴───────┴─────────┘
      16 mm      ↑        ℓ₁                 ℓ₂                ≥16 mm
                 │
        the two ═══ edges spanning each slot ARE the leaf-spring pair
        R1.5 fillet at all four slot corners ← highest stress in the part
                                  │
                                  ▼
                    OUTPUT: 50 mm peak-to-peak, ground frame
                                  │
                                  ▼
                       (drives the bistable hook —
                        never actuated directly, per standing constraint)

   ├──────────────── total length ≤ 350 mm [ENVELOPE] ─────────────────┤
```

### 3.2 Where each limit bites

| Limit | Where | Value | Scaling |
|---|---|---|---|
| **Motor torque** | crank | 1.067 N·m | `A_b ∝ r/ω²` — kills the top of the band |
| **Motor velocity** | crank | 50.3 rad/s | `A_b ∝ r/ω` — never binds; inertia binds first |
| **Root strain** | slot corners | 0.664 % | `δ = εL²/3w` — kills large stroke per stage |
| **Out-of-plane** | flexures | (T/w)² ≥ 10 | caps `w ≤ T/√10` = 1.90 mm at T=6 |
| **Process** | flexures | w ≥ 1.2 mm | 3 perimeters at 0.4 mm nozzle |
| **Envelope** | whole part | 350 mm | caps N × (L + ℓ) |

The two that actually bind are **motor torque** and **root strain**, and they
pull in opposite directions: beating the torque limit wants high frequency
(small A_b is fine if gain is high), beating strain wants long soft flexures
(which lowers frequency). That tension is the whole design problem.

### 3.3 Constraint cascade

```mermaid
flowchart TD
    A["τ ≤ 1.067 N·m<br/>J_eff = 1.80e-3"] --> B["A_b available<br/>0.40 mm @ 34.6 Hz"]
    C["r = 40 mm"] --> B
    B --> D{"gain needed<br/>= 25 mm / A_b"}
    D -->|"62× @ 34.6 Hz"| E["Q = 1/2ζ = 33<br/>NOT ENOUGH"]
    D -->|"3.3× @ 10 Hz"| F["within Q<br/>FEASIBLE"]
    E --> G["relax: stroke, band,<br/>material, or A2"]
    H["ε ≤ 0.664 %<br/>δ = εL²/3w"] --> I["8 mm per stage<br/>@ L=84, w=1.9"]
    I --> J["need 25 mm<br/>→ N ≥ 3 stages"]
    J --> K["length ≤ 350 mm"]
    F --> L["EMIT DXF"]
    K --> L
```

### 3.4 Stagger-tuning

L and w are **common to all stages** (one flexure geometry, one strain capacity
to reason about); only the **block lengths vary**. That is the manufacturable way
to stagger the tuning — one slot geometry repeated, N different masses.

**Dynamics** — absolute coordinates, N-DOF, base drives stage 1 through the
first flexure:

```
[ K(1 + iη) − ω²M ] X = { k₁(1 + iη)·A_b , 0, … , 0 }ᵀ
```

Output stroke (peak-to-peak, absolute frame) = `2·|X_N|`.
Stage relative deflection `δᵢ = |Xᵢ − Xᵢ₋₁|`, with `X₀ = A_b`.

<!-- COMMENT §3 -->

---

## 4. Force / torque model

*This is the part you challenged. Written out in full.*

**Interpretation (confirmed by you):** 2/3 rated torque is a **ceiling on
commandable torque**, not a force the output must deliver.

```
τ_budget = (2/3) × 1.6 = 1.067 N·m
```

That budget is spent on two things, summed as **phasors** so they can partially
cancel near resonance:

```
τ(ω) = −J_eff·A_b·ω²/r        ← reciprocating the rotor
     + r·k₁(1+iη)·(A_b − X₁)  ← reacting the chain

J_eff = J_rotor · n_gear² = 3e-5 × 7.75² = 1.802e-3 kg·m²
```

Available base amplitude:

```
A_b(ω) = min(  r·ω_max / ω        ← velocity limit
             , τ_budget / |τ per unit A_b|  ← inertia + reaction limit )
```

### 4.1 Fixes to make (Phase 1)

1. **Delete the decorative "21.3 N at lever arm" line** from the CLI header. It
   is printed but never constrains anything. Misleading — my error.
2. **Verify the phasor sign convention** with a unit test against a hand-computed
   1-DOF case below / at / above resonance. Inertia and spring torque *should*
   partially cancel (that is inertia matching); I asserted this rather than
   testing it.
3. **Report `r_opt = sqrt(J_eff·A_b·ω² / F_chain)`** as advisory next to your
   specified `r`, so you can see whether 40 mm sits near the inertia-matched
   value. **Advisory only** — `r` stays your input per `A3`.

### 4.2 Consequence of r = 40 mm

Down from the 50 mm I actually ran. Available base amplitude is **linear in r**,
so everything gets ~20 % worse:

- derived band **5–38.7 Hz → 5–34.6 Hz**
- at the top of band, A_b drops **0.50 → 0.40 mm**
- required gain rises **50× → 62×**

<!-- COMMENT §4 -->

---

## 5. Inputs and defaults

| Input | Default | Source |
|---|---|---|
| material | `petg` | `materials.toml`, swappable table |
| frequency range | **auto-derived from RS05** | ends where A_b < 0.5 mm |
| stroke | **50 mm peak-to-peak, absolute frame** | your spec |
| force ceiling | 2/3 × rated = 1.067 N·m | your spec |
| lever arm | **40 mm** | your correction |
| thickness | 6 mm | config; **deliberately not in the DXF** |
| width | 40 mm | config |
| envelope | 350 mm | your answer |
| duty | `one_shot`, SF = 2.0 | your answer |
| coverage | 1.0 (every frequency in band) | literal reading of "work within the range" |

<!-- COMMENT §5 -->

---

## 6. Constraints

All enforced at every sampled frequency in the band:

1. Base amplitude needed ≤ base amplitude available (velocity **and** inertia-torque limits)
2. Flexure root strain ≤ 0.664 %
3. Total length ≤ 350 mm
4. w ≥ 1.2 mm (process floor), slot ≥ 2.0 mm
5. **(T/w)² ≥ 10** — out-of-plane guidance
6. Final block ≥ 16 mm to carry the output mounting holes

<!-- COMMENT §6 -->

---

## 7. Optimizer

Outer loop over stage count N = 1…6. Inner `scipy.differential_evolution` over
`[L, w, block₁ … block_N]` with penalty aggregation. Objective: minimise total
length (or mass, switchable). Feasibility beats objective; among infeasible
candidates, prefer the one covering more of the band.

<!-- COMMENT §7 -->

---

## 8. Outputs

DXF with filleted slots (true bulge arcs, R1.5), mount holes, and an annotation
layer carrying `THICKNESS 6.00 mm — NOT IN GEOMETRY, SEE .spec.json`.

Manifest carries thickness, full per-frequency band table, mode list, all
margins, damping sensitivity, and an explicit caveats list.

<!-- COMMENT §8 -->

---

## 9. Validation

1. Unit tests: k, σ, ε against textbook fixed-guided closed forms
2. Unit test: torque phasor cancellation (§4.1 fix 2)
3. Uniform-chain eigenvalues vs analytic `2·sin((2j−1)π / (2(2N+1)))`
4. DXF re-imported and checked for closed, non-self-intersecting loops
5. Regression case reproducing the hand calculations

<!-- COMMENT §9 -->

---

## 10. Limitations I am **not** fixing

- No FE. Closed-form Euler-Bernoulli only; Kt applied as a flat multiplier
- No large-deflection stiffening (`A6` — genuinely marginal at these deflections)
- No creep, no temperature, no print-defect statistics
- No T-N curve coupling (`A10`)
- No `f_cut` gearbox check (`A11` — needs k_gear)
- Damping estimated, never measured (`A13`)

<!-- COMMENT §10 -->

---

## 11. Open decisions

### 11.1 `D1` — Drive architecture (**blocking**)

Assumption `A2` (reciprocating) is the sole cause of the frequency ceiling.

| | Reciprocating | Continuous eccentric |
|---|---|---|
| Rotor motion | reverses each half-cycle | spins one direction |
| Inertia penalty | **J_eff·ω² — brutal** | none |
| Force vs frequency | falls as 1/ω² | **grows as ω²** |
| 50 mm stroke ceiling | ~10–12 Hz | far higher |
| Amplitude control | independent | locked to shaft speed |

Your brief said *"a full rotation is not required."* I read that as **permission**
(you don't have to complete a revolution), but I **modelled it as prohibition**.
If continuous rotation is allowed, most of the infeasibility disappears.

- [ ] Reciprocating only (keep `A2`)
- [ ] Continuous eccentric only (drop `A2`)
- [x] **Model both, compare envelopes** ← proceeding this way

**Resolved by me, provisionally.** You hadn't answered and it blocks everything,
so I picked the option that **cannot be wrong**: implement both drive models and
report both envelopes. If you then pick one, nothing is wasted; if the answer is
"continuous", the infeasibility largely evaporates and I'll have the numbers to
prove it. Override by ticking a different box.

### 11.2 `D2` — Rotor inertia — **ANSWERED**

- [x] Use the `3e-5` estimate now, flagged `[EST]` throughout
- [x] **and** write the spin-down / torque-step measurement procedure

Your instruction verbatim: *"Write 2, but use the estimate for now. Make sure all
variables are exposed in a master file with notes and comments for later."*
Done — `actuators.toml` carries the estimate with its derivation and a pointer to
the procedure.

### 11.3 `D3` — Coverage

- [x] **Default to full band, fail loudly, and always report the covered fraction**

Not really a fork: `--coverage` already takes a fraction, defaults to 1.0, and
the covered fraction plus the widest contiguous working sub-band are reported
either way. No reason to choose in advance.

### 11.4 `D4` — If still infeasible, relax which first?

- [ ] Stroke (50 mm → 30 mm)
- [ ] Band (narrow the top)
- [ ] Material (CF-PETG / nylon / spring steel)
- [ ] Envelope (> 350 mm, or multi-piece)

**Deferred to you, with data.** Phase 2 emits the frontier across all four axes
so this is a choice made on numbers, not preference. Nothing blocks on it.

<!-- COMMENT §11 -->

---

## 12. Execution phases

| Phase | Work | Gate |
|---|---|---|
| **1a** | Force-model fixes (§4.1): lever arm as input at 40 mm, delete the decorative force line, `r_opt` advisory | — |
| **1b** | **Add the continuous-eccentric drive model** alongside reciprocating (`D1`) | both selectable via `--drive` |
| **1c** | Unit tests: closed-form k/σ/ε, torque phasor cancellation, uniform-chain eigenvalues | tests pass |
| **2** | Feasibility map across **both drives** × stroke × band | frontier reported → answers `D4` |
| **3** | Emit DXF + manifest for the honest answer | Verify DXF re-imports cleanly |
| **4** | Docs: README, rotor-inertia measurement procedure, ζ measurement procedure | — |

<!-- COMMENT §12 -->

---

## 13. What the numbers said last run

Run at **r = 50 mm**, so likely optimistic by ~20 % against the corrected 40 mm.

| Band | Stroke | Result |
|---|---|---|
| 5–10 Hz | 50 mm | **feasible**, N=1, 144 mm part |
| 5–12 Hz | 50 mm | 93 % coverage |
| 5–15 Hz | 50 mm | 27 % |
| 5–15 Hz | 30 mm | **feasible** |
| 5–20 Hz | 20 mm | **feasible**, N=3, 255 mm |
| 5–38.7 Hz | 50 mm | 4 % — the stated default |

Two independent walls at high frequency: **motor torque** (rotor inertia) and
**PETG strain**. Both trace back to `A2`.

Supporting figures, all at r = 50 mm:

| f (Hz) | A_b available | base alone (p-p) | gain needed for 50 mm |
|---|---|---|---|
| 5 | 29.99 mm | 59.98 mm | 0.8× |
| 10 | 7.50 mm | 14.99 mm | 3.3× |
| 15 | 3.33 mm | 6.66 mm | 7.5× |
| 20 | 1.87 mm | 3.75 mm | 13.3× |
| 25 | 1.20 mm | 2.40 mm | 20.8× |
| 30 | 0.83 mm | 1.67 mm | 30.0× |
| 35 | 0.61 mm | 1.22 mm | 40.8× |
| 38.7 | 0.50 mm | 1.00 mm | 49.9× |

Available gain at a single resonance is `Q = 1/(2ζ) = 33`, and less than that
across a band once the modes are staggered.

<!-- COMMENT §13 -->

---

## Appendix A — Errors found in the existing MATLAB code

Recorded here because several of them motivate choices above. Full detail was
given in the review; this is the index.

### Tier 1 — invalidates plotted results

- **A.** `optimize_displacement_sim2.m:311` — `build_force_model_raw(…, ~, ~)`
  discards `h_apex` and `t_beam`, the two parameters the sensitivity sweep
  varies. Panels 5 and 6 plot flat lines rendered as data.
- **B.** Binary searches return their **upper bound** as "the minimum" when no
  snap exists (`bistable_excitation_sim.m:192-203`, `:298-308`;
  `bistable_curved_beam.m:264-276`). The 3-D surfaces have a fake 5000 g plateau.
- **C.** **No actuator bandwidth limit anywhere.** Only the 480 rpm velocity
  limit is modelled (`:190`); sweeps run to 650 Hz (`:105`, `:111`). Your own
  derivation contains the gearbox `f_cut` fix and the rule "verify f_n1 < f_cut";
  the code never applies it. → motivates `A9`, `A11`, §4.
- **D.** Support stiffness is **retuned to the drive frequency inside the sweep**
  (`:196`, `:302`). The plant changes with the sweep variable, so the "optimal
  frequency" is an artifact.
- **E.** Fixed `MaxStep = 5e-4` (`:174-177`) is ~3 samples/cycle at 650 Hz.

### Tier 2 — wrong physics or unsourced values

- **F.** `d_push = 0.27·d_stroke` is not where the cubic peaks (correct value
  0.2255·d_stroke for `d_saddle_frac = 0.545`) — peak force ~3 % off spec.
- **G.** No single source of truth: stroke/apex ratio 3.3 vs 2.2; `F_push_1cell`
  12.55 vs 52.40 N; `h_apex` 2.5 vs 3.5 mm; `zeta_hook` 0.05 vs 0.02.
- **H.** Beam width `b` is back-calculated by inverting the Qiu formula against
  one measured force (`:62-64`), absorbing all model error, then printed as a
  physical dimension (`:151`) and scaled 1.5×.
- **I.** **No stress or strain check anywhere.** Peak snap-through strain is
  ~1.7 % — at ABS yield. → motivates `A15` and constraint 2.
- **J.** TMD panel legend prints `k_eff_s1`/`k_eff_s2` but the computation uses
  `k_TMD`/`k_b_state2`. `amp_noTMD` computed and never plotted. `L_TMD_ref` and
  the (L/(L+d))³ shift are invented.
- **K.** `k_main` 'paper' vs 'experiment' differ **32×** in stiffness; the toggle
  hides which reading is wrong.
- **L.** `A_1cell` (`:111-114`) is dead code and dimensionally wrong.
- **M.** `sgtitle` prints an invented ΔE formula while the correct barrier is
  computed at `:51` and discarded.
- **N.** Q ≥ 2.35 is the **mode-2-suppressed** threshold; Panel 1 draws a plain
  arch with no suppression.
- **O.** Wall patches use metre coords ×1e3 → 1500 mm walls next to a 42 mm beam
  (`:398`, `:731`), hidden by `xlim` clipping.
- **P.** Chirp centrifugal force omits the tangential `m·e·ω̇` term (`:702`).
- **Q.** `sweep.h_apex.F0_min` is assigned total push force, not a threshold.
- **R.** `F0_chirp = 1.0` with a comment claiming a 10 N default and deriving
  120 N from "6 N·m" — but peak torque is 5.5 and rated is 1.6.
- **S.** `amp_presnapvec` takes `max` over the full transient including startup.
- **T.** Direct-drive reference line (`:603`) contradicts the standing constraint
  that the hook is never directly actuated.

<!-- COMMENT Appendix A -->
