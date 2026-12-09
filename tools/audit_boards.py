#!/usr/bin/env python3
"""Audit KiCad boards against what the rubberband router supports.

Run with KiCad's Python (needs pcbnew):
    PY=/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/3.9/bin/python3
    "$PY" tools/audit_boards.py <file_or_dir> [...] [--json out.json] [--skip-drc]

For each .kicad_pcb it reports:
  - the copper stack (layer count, signal/power/mixed types, zones and tracks per layer);
  - vias (through only vs blind/buried/micro);
  - BGA / fine pitch (smallest pad pitch within one footprint);
  - KiCad DRC of the original layout (unconnected, copper errors): evidence a human routed it;
  - whether kicad/export_board.py exports it cleanly with a non-empty outline;
  - a category: 1layer / 2layer / multilayer_signal / multilayer_planes / excluded_hdi / excluded_export.

An inner layer counts as a plane if its type is power, or it carries a zone covering
at least 20% of the board bbox, or it has zones and no tracks: most real 4- and 6-layer
KiCad boards leave In1/In2 typed "signal" and just pour GND or a supply over them.
"""
import collections
import json
import math
import os
import subprocess
import sys
import tempfile

import pcbnew

MM = 1e-6
KC = "/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli"
PY = sys.executable

COPPER_DRC_SKIP = {
    "lib_footprint_issues",
    "lib_footprint_mismatch",
    "text_thickness",
    "text_height",
    "courtyards_overlap",
    "missing_courtyard",
    "malformed_courtyard",
    "duplicate_footprint",
    "extra_footprint",
    "missing_footprint",
    "footprint_symbol_mismatch",
    "footprint_type_mismatch",
    "solder_mask_bridge",
    "silk_over_copper",
    "silk_overlap",
    "silk_edge_clearance",
    "mirrored_text_on_front",
    "text_on_edge_cuts",
    "invalid_outline",
    "schematic_parity",
    "unresolved_variable",
    "isolated_copper",
    "zone_has_empty_net",
    "footprints_inside_courtyard",
}


def find_pcbs(paths):
    out = []
    for p in paths:
        if os.path.isfile(p) and p.endswith(".kicad_pcb"):
            out.append(os.path.abspath(p))
        elif os.path.isdir(p):
            for root, dirs, files in os.walk(p):
                dirs.sort()
                for f in sorted(files):
                    if f.endswith(".kicad_pcb"):
                        out.append(os.path.join(os.path.abspath(root), f))
    return out


def footprint_min_pitch(fp):
    pts = [(p.GetPosition().x * MM, p.GetPosition().y * MM) for p in fp.Pads()]
    if len(pts) < 2:
        return None
    best = None
    # O(n^2) per footprint is tiny except for huge BGAs; cap at 500 pads
    pts = pts[:500]
    for i in range(len(pts)):
        xi, yi = pts[i]
        for j in range(i + 1, len(pts)):
            d = math.hypot(xi - pts[j][0], yi - pts[j][1])
            if d > 0.05 and (best is None or d < best):
                best = d
    return round(best, 3) if best is not None else None


def is_bga_footprint(fp):
    fp_name = str(fp.GetFPID().GetLibItemName()).upper()
    if any(k in fp_name for k in ("BGA", "WLCSP", "DSBGA", "FBGA", "LFBGA", "TFBGA", "UFBGA", "VFBGA")):
        return True
    smd_pads = [p for p in fp.Pads() if not p.HasHole()]
    if len(smd_pads) >= 36:
        xs = sorted({round(p.GetPosition().x * MM, 2) for p in smd_pads})
        ys = sorted({round(p.GetPosition().y * MM, 2) for p in smd_pads})
        if len(xs) >= 5 and len(ys) >= 5:
            # Check if pads actually fill interior (not just perimeter QFN/QFP)
            x0, x1 = xs[0], xs[-1]
            y0, y1 = ys[0], ys[-1]
            dx = (x1 - x0) * 0.15
            dy = (y1 - y0) * 0.15
            interior = sum(
                1 for p in smd_pads
                if (x0 + dx) < p.GetPosition().x * MM < (x1 - dx)
                and (y0 + dy) < p.GetPosition().y * MM < (y1 - dy)
            )
            if interior >= 9:
                return True
    return False


def poly_area(ps):
    # Approximate bbox area of SHAPE_POLY_SET in mm^2
    bb = ps.BBox()
    return (bb.GetWidth() * MM) * (bb.GetHeight() * MM)


def run_drc(pcb_path):
    with tempfile.TemporaryDirectory() as td:
        out_json = os.path.join(td, "drc.json")
        subprocess.run(
            [KC, "pcb", "drc", "--format", "json", "--severity-all", "-o", out_json, pcb_path],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=120,
        )
        if not os.path.exists(out_json):
            return {"ok": False}
        d = json.load(open(out_json))
        unconn = len(d.get("unconnected_items", []))
        all_err = 0
        copper_err = collections.Counter()
        copper_warn = collections.Counter()
        for v in d.get("violations", []):
            sev = v.get("severity", "error")
            t = v.get("type", "unknown")
            if sev == "error":
                all_err += 1
            if t in COPPER_DRC_SKIP or t.startswith("silk"):
                continue
            if sev == "error":
                copper_err[t] += 1
            elif sev == "warning":
                copper_warn[t] += 1
        return {
            "ok": True,
            "unconnected": unconn,
            "all_errors": all_err,
            "copper_errors": sum(copper_err.values()),
            "copper_error_types": dict(copper_err),
            "copper_warnings": sum(copper_warn.values()),
        }


def test_export(pcb_path, repo_root):
    exp = os.path.join(repo_root, "kicad", "export_board.py")
    with tempfile.TemporaryDirectory() as td:
        dst = os.path.join(td, "board.json")
        r = subprocess.run(
            [PY, exp, pcb_path, dst],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            timeout=60,
        )
        if r.returncode != 0 or not os.path.exists(dst):
            return {"ok": False, "error": (r.stderr or r.stdout).strip()[:200]}
        data = json.load(open(dst))
        return {
            "ok": True,
            "has_outline": bool(data.get("outline")),
            "n_classes": len(data.get("classes", {})),
            "json_kb": round(os.path.getsize(dst) / 1024, 1),
        }


def audit_one(pcb_path, repo_root, skip_drc=False):
    b = pcbnew.LoadBoard(pcb_path)
    copper = [l for l in b.GetEnabledLayers().CuStack()]
    lname = b.GetLayerName
    ds = b.GetDesignSettings()

    layers_info = [
        {"name": lname(l), "type": pcbnew.LAYER.ShowType(b.GetLayerType(l))}
        for l in copper
    ]
    inner_names = [x["name"] for x in layers_info[1:-1]] if len(layers_info) > 2 else []

    outline = pcbnew.SHAPE_POLY_SET()
    b.GetBoardPolygonOutlines(outline, False)
    obb = outline.BBox()
    width_mm = round(obb.GetWidth() * MM, 1) if outline.OutlineCount() else 0.0
    height_mm = round(obb.GetHeight() * MM, 1) if outline.OutlineCount() else 0.0
    board_area = max(width_mm * height_mm, 1.0)

    # Footprints, pads, nets, BGA
    net_pads = collections.Counter()
    n_pads = 0
    bgas = []
    min_pitch = None
    for fp in b.GetFootprints():
        fp_pads = list(fp.Pads())
        n_pads += len(fp_pads)
        for p in fp_pads:
            nn = p.GetNetname()
            if nn:
                net_pads[nn] += 1
        pitch = footprint_min_pitch(fp)
        if pitch is not None and (min_pitch is None or pitch < min_pitch):
            min_pitch = pitch
        if is_bga_footprint(fp):
            bgas.append({
                "ref": fp.GetReference(),
                "lib": str(fp.GetFPID().GetUniStringLibId()),
                "pads": len(fp_pads),
                "pitch_mm": pitch,
            })

    routable_nets = {k: v for k, v in net_pads.items() if v >= 2}
    n_connections = sum(v - 1 for v in routable_nets.values())

    # Tracks & Vias
    tracks_per_layer = collections.Counter()
    human_len_mm = 0.0
    vias_through = 0
    vias_blind_buried = 0
    vias_micro = 0
    for t in b.GetTracks():
        if t.Type() == pcbnew.PCB_VIA_T:
            vt = t.GetViaType()
            if vt == pcbnew.VIATYPE_THROUGH:
                vias_through += 1
            elif vt == getattr(pcbnew, "VIATYPE_MICROVIA", None):
                vias_micro += 1
            else:
                vias_blind_buried += 1
        else:
            tracks_per_layer[lname(t.GetLayer())] += 1
            human_len_mm += t.GetLength() * MM

    # Zones
    zones_per_layer = collections.defaultdict(list)
    large_zones_per_layer = collections.defaultdict(list)
    n_zones = 0
    n_keepouts = 0
    for z in b.Zones():
        if z.GetIsRuleArea():
            n_keepouts += 1
            continue
        n_zones += 1
        za = poly_area(z.Outline())
        znet = z.GetNetname() or "(no-net)"
        for l in copper:
            if z.IsOnLayer(l):
                ln = lname(l)
                zones_per_layer[ln].append(znet)
                if za >= 0.20 * board_area:
                    large_zones_per_layer[ln].append(znet)

    # Determine inner layer roles
    inner_plane_layers = []
    inner_signal_layers = []
    for li in layers_info[1:-1]:
        ln = li["name"]
        is_plane = (
            li["type"].lower() == "power"
            or len(large_zones_per_layer.get(ln, [])) > 0
            or (len(zones_per_layer.get(ln, [])) > 0 and tracks_per_layer.get(ln, 0) == 0)
        )
        if is_plane:
            inner_plane_layers.append(ln)
        else:
            inner_signal_layers.append(ln)

    base = os.path.splitext(pcb_path)[0]
    has_pro = os.path.exists(base + ".kicad_pro") or os.path.exists(base + ".pro")
    has_dru = os.path.exists(base + ".kicad_dru")

    drc = {"ok": False, "skipped": True} if skip_drc else run_drc(pcb_path)
    exp = test_export(pcb_path, repo_root)

    through_only = (vias_blind_buried == 0 and vias_micro == 0)
    has_fine_bga = any((g["pitch_mm"] or 9) <= 0.65 for g in bgas)

    # Classification
    n_layers = len(layers_info)
    if not exp["ok"] or not exp.get("has_outline"):
        category = "excluded_export"
    elif not through_only:
        category = "excluded_hdi"
    elif n_layers == 1:
        category = "1layer"
    elif n_layers == 2:
        category = "2layer"
    elif len(inner_plane_layers) == 0:
        category = "multilayer_signal"
    else:
        category = "multilayer_planes"

    return {
        "path": pcb_path,
        "name": os.path.basename(os.path.dirname(pcb_path)) + "/" + os.path.basename(pcb_path),
        "category": category,
        "layers": n_layers,
        "layer_stack": layers_info,
        "inner_signal_layers": inner_signal_layers,
        "inner_plane_layers": inner_plane_layers,
        "size_mm": [width_mm, height_mm],
        "footprints": len(list(b.GetFootprints())),
        "pads": n_pads,
        "nets": len(routable_nets),
        "connections": n_connections,
        "tracks": sum(tracks_per_layer.values()),
        "tracks_per_layer": dict(tracks_per_layer),
        "human_length_mm": round(human_len_mm, 1),
        "vias": {
            "through": vias_through,
            "blind_buried": vias_blind_buried,
            "micro": vias_micro,
            "through_only": through_only,
        },
        "zones": n_zones,
        "zones_per_layer": {k: sorted(set(v)) for k, v in zones_per_layer.items()},
        "keepouts": n_keepouts,
        "bgas": bgas,
        "has_fine_bga": has_fine_bga,
        "min_pitch_mm": min_pitch,
        "rules": {
            "min_clearance": round(ds.m_MinClearance * MM, 4),
            "min_track": round(ds.m_TrackMinWidth * MM, 4),
            "min_via": round(ds.m_ViasMinSize * MM, 4),
            "min_drill": round(ds.m_MinThroughDrill * MM, 4),
        },
        "has_pro": has_pro,
        "has_dru": has_dru,
        "drc": drc,
        "export": exp,
    }


def main():
    args = sys.argv[1:]
    out_json = None
    skip_drc = False
    paths = []
    i = 0
    while i < len(args):
        if args[i] == "--json":
            out_json = args[i + 1]
            i += 2
        elif args[i] == "--skip-drc":
            skip_drc = True
            i += 1
        else:
            paths.append(args[i])
            i += 1
    repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    pcbs = find_pcbs(paths)
    results = []
    for p in pcbs:
        try:
            res = audit_one(p, repo_root, skip_drc=skip_drc)
            results.append(res)
            v = res["vias"]
            d = res["drc"]
            bga_s = f" BGA({len(res['bgas'])})" if res["bgas"] else ""
            drc_s = f"unconn={d.get('unconnected','?')} cu_err={d.get('copper_errors','?')}" if d.get("ok") else "drc=skip/fail"
            print(
                f"[{res['category']:17s}] {res['layers']}L "
                f"nets={res['nets']:3d} conn={res['connections']:4d} pads={res['pads']:4d} "
                f"vias={v['through']:4d}(bb={v['blind_buried']},u={v['micro']}) "
                f"planes={len(res['inner_plane_layers'])} {drc_s}{bga_s}  | {res['name']}",
                flush=True,
            )
        except Exception as e:
            print(f"[ERROR            ] {p}: {e}", flush=True)
    if out_json:
        with open(out_json, "w") as f:
            json.dump(results, f, indent=2, ensure_ascii=False)
    sys.stdout.flush()
    os._exit(0)  # KiCad 10 Python GC crash workaround


if __name__ == "__main__":
    main()
