#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
"""KiCad board -> JSON for the router core. Run with KiCad's Python (needs pcbnew).

    PY=/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/3.9/bin/python3
    "$PY" kicad/export_board.py board.kicad_pcb out/board.json [intent.kicad_dru]

intent.kicad_dru: KiCad rules appended to the board's own (test_data/intent/ has them for test boards whose
designers left their pairs or planes unsaid).

All lengths in mm. Polygons are lists of contours [[x, y], ...]: the first is the outer one, the rest are holes.
.kicad_pro must be next to the board: net classes come from it.
"""
import json
import os
import re
import sys

import pcbnew

MM = 1e-6  # nm -> mm


def pt(p):
    return [round(p.x * MM, 5), round(p.y * MM, 5)]


def polyset(ps):
    out = []
    for i in range(ps.OutlineCount()):
        contours = [[pt(ps.Outline(i).CPoint(k)) for k in range(ps.Outline(i).PointCount())]]
        for h in range(ps.HoleCount(i)):
            hole = ps.Hole(i, h)
            contours.append([pt(hole.CPoint(k)) for k in range(hole.PointCount())])
        out.append(contours)
    return out


def outline_of(item, layer, err):
    """Copper of a shape on a layer as polygons round it: arcs by chords at most `err` (the board's arc
    error) outside them (ERROR_OUTSIDE), so the outline holds all the copper."""
    ps = pcbnew.SHAPE_POLY_SET()
    item.TransformShapeToPolygon(ps, layer, 0, err, pcbnew.ERROR_OUTSIDE)
    ps.Simplify()
    return polyset(ps)


def conn(c):
    """KiCad ZONE_CONNECTION -> int, None for inherited."""
    return None if int(c) == int(pcbnew.ZONE_CONNECTION_INHERITED) else int(c)


def opt_mm(v):
    """KiCad local clearance (optional or a number, 0 = not set) -> mm or None."""
    if hasattr(v, 'has_value'):
        v = v.value() if v.has_value() else None
    return v * MM if v else None


def main(src, dst, intent=None):
    b = pcbnew.LoadBoard(src)
    copper = [l for l in b.GetEnabledLayers().CuStack()]
    lname = b.GetLayerName
    ds = b.GetDesignSettings()

    outline = pcbnew.SHAPE_POLY_SET()
    b.GetBoardPolygonOutlines(outline, False)

    classes, nets = {}, {}
    ns = ds.m_NetSettings

    def size(nc):
        # the class's sizes, inside the board's own minimums (KiCad takes the class's and flags them in DRC):
        # track width, hole, via diameter, annular ring
        drill = max(nc.GetViaDrill() * MM, ds.m_MinThroughDrill * MM)
        return {
            'clearance': nc.GetClearance() * MM,
            'track_width': max(nc.GetTrackWidth() * MM, ds.m_TrackMinWidth * MM),
            'via_diameter': max(nc.GetViaDiameter() * MM, ds.m_ViasMinSize * MM, drill + 2 * ds.m_ViasMinAnnularWidth * MM),
            'via_drill': drill,
        }

    # Default even when no net has it: a pad without a net takes its clearance
    classes['Default'] = size(ns.GetDefaultNetclass())
    # GetNetsByName is broken in KiCad 10 (swig): nets by number
    for code in range(b.GetNetCount()):
        n = b.FindNet(code)
        name = str(n.GetNetname()) if n else ''
        if not name:
            continue
        nc = ns.GetEffectiveNetClass(name)
        cname = str(nc.GetName())
        classes[cname] = size(nc)
        nets[name] = {'class': cname}

    # how far KiCad's solder mask bridge test looks from an item (DRC_TEST_PROVIDER_SOLDER_MASK's
    # m_largestClearance: twice the largest mask expansion of the pads and graphics, the web width, at least the
    # mask-to-copper and silk clearances; the routed board's tracks have none): its R-tree finds copper only
    # that near, and the test then compares squared distances, so a pad's negative clearance (a mask margin
    # under its copper) bars copper within that reach as a positive one would
    shapes_of = lambda: [d for fp in b.GetFootprints() for d in fp.GraphicalItems()] + list(b.GetDrawings())
    widest = max([p.GetSolderMaskExpansion(pcbnew.PADSTACK.ALL_LAYERS) for p in b.GetPads()]
                 + [d.GetSolderMaskExpansion() for d in shapes_of() if d.Type() == pcbnew.PCB_SHAPE_T] + [0])
    mask_reach = max(2 * widest + ds.m_SolderMaskMinWidth, ds.m_SolderMaskToCopperClearance, ds.m_SilkClearance) * MM

    pads, footprints = [], []
    for fp in b.GetFootprints():
        fp.BuildCourtyardCaches()
        side = pcbnew.B_CrtYd if fp.IsFlipped() else pcbnew.F_CrtYd
        crt = polyset(fp.GetCourtyard(side))
        if not crt:  # no courtyard: footprint bounding box without texts
            bb = fp.GetBoundingBox(False)
            crt = [[[pt(pcbnew.VECTOR2I(bb.GetLeft(), bb.GetTop())), pt(pcbnew.VECTOR2I(bb.GetRight(), bb.GetTop())),
                     pt(pcbnew.VECTOR2I(bb.GetRight(), bb.GetBottom())), pt(pcbnew.VECTOR2I(bb.GetLeft(), bb.GetBottom()))]]]
        footprints.append({
            'ref': fp.GetReference(), 'lib': str(fp.GetFPID().GetUniStringLibId()),
            'pos': pt(fp.GetPosition()), 'orientation': fp.GetOrientationDegrees(),
            'side': 'B' if fp.IsFlipped() else 'F', 'locked': fp.IsLocked(),
            'courtyard': crt, 'pads': [], 'local_clearance': opt_mm(fp.GetLocalClearance()),
            'zone_connection': conn(fp.GetLocalZoneConnection()),
        })
        for p in fp.Pads():
            footprints[-1]['pads'].append(len(pads))
            layers = [lname(l) for l in copper if p.IsOnLayer(l)]
            shapes = {}
            for l in copper:
                if p.IsOnLayer(l) and p.FlashLayer(l):
                    # arcs by chords outside them: the outline holds all the copper
                    shapes[lname(l)] = polyset(p.GetEffectivePolygon(l, pcbnew.ERROR_OUTSIDE))
            pads.append({
                'ref': fp.GetReference(), 'num': p.GetNumber(), 'net': p.GetNetname(),
                'pos': pt(p.GetPosition()), 'layers': layers, 'shapes': shapes,
                'drill': p.GetDrillSize().x * MM if p.HasHole() else 0,
                'clearance': p.GetOwnClearance(copper[0]) * MM,
                'local_clearance': opt_mm(p.GetLocalClearance()),
                'orientation': p.GetOrientationDegrees(), 'spoke_angle': p.GetThermalSpokeAngleDegrees(),
                # local overrides of the zones' connection to it (None: inherited)
                'zone_connection': conn(p.GetLocalZoneConnection()),
                'thermal_gap': opt_mm(p.GetLocalThermalGapOverride(None)),
                'spoke_width': opt_mm(p.GetLocalThermalSpokeWidthOverride()),
                # the solder mask opening round its copper on an outer layer, with the board's mask-to-copper
                # clearance: another net's copper inside it is bared next to this pad (a solder mask bridge), by
                # KiCad's test: the size of that clearance, within its reach
                'mask': {lname(cu): min(abs(p.GetSolderMaskExpansion(mk) + ds.m_SolderMaskToCopperClearance) * MM, mask_reach)
                         for cu, mk in ((pcbnew.F_Cu, pcbnew.F_Mask), (pcbnew.B_Cu, pcbnew.B_Mask))
                         if p.IsOnLayer(mk) and lname(cu) in shapes},
            })

    # copper graphics (lines, circles, polygons, text drawn on a copper layer; a logo in a footprint) are copper of
    # their net, or of none: pads without a hole for the router, one per outline, never a wire's end
    # (`graphic`; a net tie's are part of its pads). A text is the area round its strokes.
    gfx_clr = max([c['clearance'] for c in classes.values()] or [ds.m_MinClearance * MM])
    gfx = [(None, d) for d in b.GetDrawings()]
    gfx += [(fp, d) for fp in b.GetFootprints() if not fp.IsNetTie() for d in fp.GraphicalItems()]
    for fp, d in gfx:
        if d.Type() not in (pcbnew.PCB_SHAPE_T, pcbnew.PCB_TEXT_T, pcbnew.PCB_TEXTBOX_T) or d.GetLayer() not in copper:
            continue
        l = d.GetLayer()
        shp = outline_of(d, l, ds.m_MaxError)
        if not shp:
            continue
        net = d.GetNetname() if hasattr(d, 'GetNetname') else ''
        clr = d.GetOwnClearance(l) * MM if hasattr(d, 'GetOwnClearance') else gfx_clr
        for poly in shp:
            xs, ys = [q[0] for q in poly[0]], [q[1] for q in poly[0]]
            pads.append({
                'ref': fp.GetReference() if fp else '', 'num': '', 'net': net,
                'pos': [round((min(xs) + max(xs)) / 2, 5), round((min(ys) + max(ys)) / 2, 5)],
                'layers': [lname(l)], 'shapes': {lname(l): [poly]},
                'drill': 0, 'clearance': clr, 'local_clearance': None,
                'orientation': 0.0, 'spoke_angle': 90.0, 'graphic': True,
            })

    tracks, vias = [], []
    for t in b.GetTracks():
        if t.Type() == pcbnew.PCB_VIA_T:
            vias.append({'net': t.GetNetname(), 'pos': pt(t.GetPosition()),
                         'diameter': t.GetWidth(copper[0]) * MM, 'drill': t.GetDrillValue() * MM,
                         'locked': t.IsLocked()})
        else:
            d = {'net': t.GetNetname(), 'layer': lname(t.GetLayer()), 'width': t.GetWidth() * MM,
                 'start': pt(t.GetStart()), 'end': pt(t.GetEnd()), 'locked': t.IsLocked()}
            if t.Type() == pcbnew.PCB_ARC_T:
                d['mid'] = pt(t.GetMid())
            tracks.append(d)

    zones, keepouts = [], []
    # the board's zones, and rule areas inside footprints (a mounting hole's keepout)
    fp_areas = [z for fp in b.GetFootprints() for z in fp.Zones() if z.GetIsRuleArea()]
    # teardrops (KiCad's own zones joining a track to a pad or via) belong to the board's routing, which is
    # dropped: not pours
    for z in [z for z in b.Zones() if not z.IsTeardropArea()] + fp_areas:
        layers = [lname(l) for l in copper if z.IsOnLayer(l)]
        poly = polyset(z.Outline())
        if z.GetIsRuleArea():
            keepouts.append({'name': z.GetZoneName(), 'layers': layers, 'poly': poly,
                             'no_tracks': z.GetDoNotAllowTracks(), 'no_vias': z.GetDoNotAllowVias(),
                             'no_pour': z.GetDoNotAllowZoneFills()})
        else:
            clr = z.GetLocalClearance()
            clr = clr.value() if hasattr(clr, 'value') else clr
            zones.append({'name': z.GetZoneName(), 'net': z.GetNetname(), 'layers': layers,
                          'poly': poly, 'priority': z.GetAssignedPriority(), 'uuid': z.m_Uuid.AsString(),
                          'clearance': (clr or 0) * MM, 'min_thickness': z.GetMinThickness() * MM,
                          'thermal_gap': z.GetThermalReliefGap() * MM,
                          'spoke_width': z.GetThermalReliefSpokeWidth() * MM,
                          'pad_connection': int(z.GetPadConnection()),
                          'islands': int(z.GetIslandRemovalMode()), 'min_island_area': z.GetMinIslandArea() * MM * MM})

    # solder mask openings drawn as graphics that bare no pad: copper of two nets in one bridges (KiCad's solder
    # mask bridge), so tracks and vias keep out of it on its copper layer (with the board's mask-to-copper
    # clearance); one that bares pads is the footprint's own
    for g in list(b.GetDrawings()) + [g for fp in b.GetFootprints() if not fp.AllowSolderMaskBridges() for g in fp.GraphicalItems()]:
        for mk, cu in ((pcbnew.F_Mask, pcbnew.F_Cu), (pcbnew.B_Mask, pcbnew.B_Cu)):
            if g.GetClass() != 'PCB_SHAPE' or not g.IsOnLayer(mk) or lname(cu) not in [lname(l) for l in copper]:
                continue
            ps = pcbnew.SHAPE_POLY_SET()
            g.TransformShapeToPolygon(ps, mk, g.GetSolderMaskExpansion() + ds.m_SolderMaskToCopperClearance, ds.m_MaxError,
                                      pcbnew.ERROR_OUTSIDE)
            if any(p.IsOnLayer(cu) and ps.Collide(p.GetEffectiveShape(cu)) for fp in b.GetFootprints() for p in fp.Pads()):
                continue
            fp = g.GetParentFootprint()
            keepouts.append({'name': f"mask opening {fp.GetReference() if fp else 'board'}", 'layers': [lname(cu)],
                             'poly': polyset(ps), 'no_tracks': True, 'no_vias': True, 'no_pour': False})
    # a pad's mask opening on a side where it has no copper (an exposed pad on the back opened on the front over
    # its thermal vias): an opening by itself there, foreign copper in it bridges to the pad's own
    for fp in b.GetFootprints():
        if fp.AllowSolderMaskBridges():
            continue
        for p in fp.Pads():
            for mk, cu in ((pcbnew.F_Mask, pcbnew.F_Cu), (pcbnew.B_Mask, pcbnew.B_Cu)):
                if not p.IsOnLayer(mk) or p.IsOnLayer(cu) or lname(cu) not in [lname(l) for l in copper]:
                    continue
                ps = pcbnew.SHAPE_POLY_SET()
                p.TransformShapeToPolygon(ps, mk, p.GetSolderMaskExpansion(mk) + ds.m_SolderMaskToCopperClearance, ds.m_MaxError,
                                          pcbnew.ERROR_OUTSIDE)
                # a netless one (an aperture over an exposed pad) bares the copper under it: that copper's net
                # may lie in it, if one net only (of more the board bridges them itself)
                net = p.GetNetname() or None
                if net is None:
                    box, bared = ps.BBox(), set()
                    for q in b.GetPads():
                        if q.IsOnLayer(cu) and q.GetNetname() and q.GetBoundingBox().Intersects(box):
                            qs = pcbnew.SHAPE_POLY_SET()
                            q.TransformShapeToPolygon(qs, cu, 0, ds.m_MaxError, pcbnew.ERROR_INSIDE)
                            qs.BooleanIntersection(ps)
                            if qs.OutlineCount():
                                bared.add(q.GetNetname())
                    net = bared.pop() if len(bared) == 1 else None
                keepouts.append({'name': f"mask opening {fp.GetReference()} {p.GetNumber()}", 'layers': [lname(cu)],
                                 'poly': polyset(ps), 'no_tracks': True, 'no_vias': True, 'no_pour': False, 'net': net})

    out = {
        'source': src,
        'layers': [{'name': lname(l), 'type': pcbnew.LAYER.ShowType(b.GetLayerType(l))} for l in copper],
        'outline': polyset(outline),
        'rules': {'min_clearance': ds.m_MinClearance * MM, 'min_track': ds.m_TrackMinWidth * MM,
                  'min_via': ds.m_ViasMinSize * MM, 'min_drill': ds.m_MinThroughDrill * MM,
                  'min_annular': ds.m_ViasMinAnnularWidth * MM,
                  # the outline's arcs are chords with their ends on the arc, up to the board's max error off it
                  # (out of the board on a concave arc): copper keeps that much further from the outline
                  'edge_clearance': (ds.m_CopperEdgeClearance + ds.m_MaxError) * MM,
                  'hole_clearance': ds.m_HoleClearance * MM, 'min_spokes': ds.m_MinResolvedSpokes},
        'classes': classes, 'nets': nets, 'pads': pads, 'tracks': tracks, 'vias': vias,
        'zones': zones, 'keepouts': keepouts, 'footprints': footprints,
    }
    dru = os.path.splitext(src)[0] + '.kicad_dru'
    out['dru'] = open(dru).read() if os.path.exists(dru) else ''
    if intent:
        # the designer's intent the board's own rules leave out (which nets are pairs, a layer kept whole), as
        # KiCad rules after the board's: the last matching rule wins
        extra = re.sub(r'^\s*\(version \d+\)', '', open(intent).read())
        out['dru'] = (out['dru'] or '(version 1)\n') + '\n' + extra
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import dru as dru_mod
    out['clr'] = dru_mod.clearance_tables(out, out['dru'])
    out['width_rules'] = dru_mod.width_rules(out, out['dru'])
    out['net_rules'] = dru_mod.net_rules(out, out['dru'])
    dru_mod.zone_pads(out, out['dru'])
    with open(dst, 'w') as f:
        json.dump(out, f, ensure_ascii=False)
    print(f'{len(pads)} pads, {len(nets)} nets, {len(tracks)} tracks, {len(vias)} vias, '
          f'{len(zones)} zones, {len(keepouts)} keepouts → {dst}')
    sys.stdout.flush()
    os._exit(0)  # KiCad 10 Python crashes in GC on exit


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2], sys.argv[3] if len(sys.argv) > 3 else None)
