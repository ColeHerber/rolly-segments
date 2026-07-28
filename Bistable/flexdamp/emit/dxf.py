"""DXF emitter.

Emits a pure-2D profile. The part's out-of-plane thickness is NOT in this
file -- DXF has no notion of it. Thickness is declared in config.toml and
written to the companion ``<part>.spec.json`` manifest, which is what the
downstream extrude/print step should read.

DXF only. ezdxf cannot write DWG, and there is no ODA File Converter or
FreeCAD available in this toolchain. R2010 imports into every CAD package
worth using.

Layers
------
OUTLINE     part boundary                    -- cut
FLEXURE     slots that form the leaf springs -- cut
MOUNT       mounting holes                   -- cut
ANNOTATION  text                             -- NOT a cut path, strip before manufacturing
"""

from __future__ import annotations

import math
from pathlib import Path

import ezdxf
import numpy as np

from ..core.chain import ChainDesign
from ..core.config import Config

# Bulge for a 90-degree arc: tan(theta/4) with theta = pi/2.
BULGE_90 = math.tan(math.pi / 8.0)

M_TO_MM = 1000.0


def _rounded_rect(x0: float, y0: float, x1: float, y1: float, r: float):
    """CCW vertex list for a rectangle with four filleted corners.

    Returned as ``(x, y, bulge)`` triples; the bulge is carried on the vertex
    where each arc begins. Positive bulge is a counter-clockwise arc, which
    is what a CCW traversal of convex corners needs.
    """
    r = max(0.0, min(r, (x1 - x0) / 2.0, (y1 - y0) / 2.0))
    if r <= 0.0:
        return [(x0, y0, 0.0), (x1, y0, 0.0), (x1, y1, 0.0), (x0, y1, 0.0)]
    return [
        (x0 + r, y0, 0.0),
        (x1 - r, y0, BULGE_90),
        (x1, y0 + r, 0.0),
        (x1, y1 - r, BULGE_90),
        (x1 - r, y1, 0.0),
        (x0 + r, y1, BULGE_90),
        (x0, y1 - r, 0.0),
        (x0, y0 + r, BULGE_90),
    ]


def stage_x_positions(design: ChainDesign) -> list[tuple[float, float, float, float]]:
    """Per-stage ``(slot_start, slot_end, block_start, block_end)`` in metres."""
    out = []
    x = design.mount_length
    for i in range(design.n_stages):
        slot_start = x
        slot_end = x + design.flexure_length
        block_start = slot_end
        block_end = block_start + float(design.block_lengths[i])
        out.append((slot_start, slot_end, block_start, block_end))
        x = block_end
    return out


def write_dxf(
    design: ChainDesign,
    cfg: Config,
    path: Path,
    notes: list[str] | None = None,
) -> Path:
    doc = ezdxf.new(cfg.dxf_version, setup=True)
    doc.header["$INSUNITS"] = 4  # millimetres
    msp = doc.modelspace()

    for layer, color in (
        (cfg.layer_outline, 7),
        (cfg.layer_slots, 1),
        (cfg.layer_holes, 3),
        (cfg.layer_notes, 8),
    ):
        if layer not in doc.layers:
            doc.layers.add(layer, color=color)

    L_tot = design.total_length * M_TO_MM
    W = design.width * M_TO_MM
    r_fillet = cfg.fillet * M_TO_MM

    # ── Outer boundary ────────────────────────────────────────────────
    msp.add_lwpolyline(
        [(0.0, 0.0), (L_tot, 0.0), (L_tot, W), (0.0, W)],
        format="xy",
        close=True,
        dxfattribs={"layer": cfg.layer_outline},
    )

    # ── Flexure slots ─────────────────────────────────────────────────
    w_flex = design.flexure_width * M_TO_MM
    for slot_start, slot_end, _, _ in stage_x_positions(design):
        msp.add_lwpolyline(
            _rounded_rect(
                slot_start * M_TO_MM, w_flex, slot_end * M_TO_MM, W - w_flex, r_fillet
            ),
            format="xyb",
            close=True,
            dxfattribs={"layer": cfg.layer_slots},
        )

    # ── Mounting holes: two across the width, in the fixed mount block
    #    and in the final (output) block. ───────────────────────────────
    r_hole = cfg.mount_hole_dia / 2.0 * M_TO_MM
    inset = cfg.mount_hole_inset * M_TO_MM
    positions = design.mount_length / 2.0 * M_TO_MM
    stages = stage_x_positions(design)
    out_block_mid = (stages[-1][2] + stages[-1][3]) / 2.0 * M_TO_MM
    for cx in (positions, out_block_mid):
        for cy in (inset, W - inset):
            msp.add_circle(
                (cx, cy), r_hole, dxfattribs={"layer": cfg.layer_holes}
            )

    # ── Annotation (not a cut path) ───────────────────────────────────
    text_lines = [
        f"THICKNESS {cfg.thickness*M_TO_MM:.2f} mm - NOT IN GEOMETRY, SEE .spec.json",
        f"MATERIAL {design.material.name.upper()}  E={design.material.E/1e9:.2f} GPa",
    ] + (notes or [])
    y_text = -6.0
    for line in text_lines:
        msp.add_text(
            line,
            height=3.0,
            dxfattribs={"layer": cfg.layer_notes},
        ).set_placement((0.0, y_text))
        y_text -= 5.0

    path.parent.mkdir(parents=True, exist_ok=True)
    doc.saveas(path)
    return path
