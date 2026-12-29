// SPDX-FileCopyrightText: 2026 Sergei Gavrilov
// SPDX-License-Identifier: AGPL-3.0-only
//! Board from the JSON written by `kicad/export_board.py`. Lengths in mm.

use crate::fm::Portable;
use serde::Deserialize;
use std::collections::BTreeMap;

pub type Pt = [f64; 2];
/// Polygon: the first contour is the outer one, the rest are holes.
pub type Poly = Vec<Vec<Pt>>;

#[derive(Deserialize, Debug, Clone)]
pub struct Layer {
    pub name: String,
    #[serde(rename = "type")]
    pub kind: String,
}

#[derive(Deserialize, Debug, Clone)]
pub struct Rules {
    pub min_clearance: f64,
    pub min_track: f64,
    pub min_via: f64,
    pub min_drill: f64,
    pub edge_clearance: f64,
    pub hole_clearance: f64,
    /// smallest annular ring of a via (0 in boards exported before it was)
    #[serde(default)]
    pub min_annular: f64,
    /// spokes a thermal relief needs (KiCad's min_resolved_spokes)
    #[serde(default = "two")]
    pub min_spokes: usize,
}

fn two() -> usize {
    2
}

#[derive(Deserialize, Debug, Clone)]
pub struct NetClass {
    pub clearance: f64,
    pub track_width: f64,
    pub via_diameter: f64,
    pub via_drill: f64,
}

#[derive(Deserialize, Debug, Clone)]
pub struct NetInfo {
    pub class: String,
}

#[derive(Deserialize, Debug, Clone)]
pub struct Pad {
    #[serde(rename = "ref")]
    pub reference: String,
    pub num: String,
    pub net: String,
    pub pos: Pt,
    pub layers: Vec<String>,
    /// layer -> pad polygons on it (only layers where the pad has copper)
    pub shapes: BTreeMap<String, Vec<Poly>>,
    pub drill: f64,
    #[serde(default)]
    pub orientation: f64,
    #[serde(default = "default_spoke_angle")]
    pub spoke_angle: f64,
    /// copper graphics (a line, a logo) on a copper layer: copper of its net, but no wire ends at it
    #[serde(default)]
    pub graphic: bool,
}

fn default_spoke_angle() -> f64 {
    90.0
}

#[derive(Deserialize, Debug, Clone)]
pub struct Track {
    pub net: String,
    pub layer: String,
    pub width: f64,
    pub start: Pt,
    pub end: Pt,
}

#[derive(Deserialize, Debug, Clone)]
pub struct Via {
    pub net: String,
    pub pos: Pt,
    pub diameter: f64,
    pub drill: f64,
}

#[derive(Deserialize, Debug, Clone)]
pub struct Zone {
    pub name: String,
    pub net: String,
    pub layers: Vec<String>,
    pub poly: Vec<Poly>,
    #[serde(default)]
    pub clearance: f64,
    #[serde(default)]
    pub min_thickness: f64,
    #[serde(default)]
    pub thermal_gap: f64,
    #[serde(default)]
    pub spoke_width: f64,
    /// pad connection to the zone (KiCad ZONE_CONNECTION): 1 = thermal relief, 2 = solid, 3 = thermal relief for
    /// drilled pads only
    #[serde(default)]
    pub pad_connection: i32,
    /// a zone of higher priority is filled first, and one of lower keeps its clearance from it
    #[serde(default)]
    pub priority: i32,
    /// KiCad's tie-break between zones of equal priority
    #[serde(default)]
    pub uuid: String,
    /// pieces no pad reaches (KiCad ISLAND_REMOVAL_MODE): 0 removed, 1 kept, 2 removed under `min_island_area`
    #[serde(default)]
    pub islands: i32,
    /// mm^2
    #[serde(default)]
    pub min_island_area: f64,
    /// pads of its net that connect to it otherwise (own setting, a rule or their footprint's): pad index ->
    /// (connection as `pad_connection`, thermal gap, spoke width)
    #[serde(default)]
    pub pads: BTreeMap<usize, (i32, f64, f64)>,
}

impl Zone {
    /// Filled before `o` (KiCad's ZONE::HigherPriority): a higher priority, or the same and a greater uuid.
    pub fn above(&self, o: &Zone) -> bool {
        (self.priority, &self.uuid) > (o.priority, &o.uuid)
    }

    /// How pad `pi` of the zone's net connects to it: (connection, thermal gap, spoke width).
    pub fn pad(&self, pi: usize) -> (i32, f64, f64) {
        self.pads.get(&pi).copied().unwrap_or((self.pad_connection, self.thermal_gap, self.spoke_width))
    }
}

/// A rule area (KiCad keepout) on copper layers: what may not enter it.
#[derive(Deserialize, Debug, Clone)]
pub struct Keepout {
    pub name: String,
    pub layers: Vec<String>,
    pub poly: Vec<Poly>,
    #[serde(default)]
    pub no_tracks: bool,
    #[serde(default)]
    pub no_vias: bool,
    #[serde(default)]
    pub no_pour: bool,
    /// the net whose copper may lie in it (a pad's mask opening on a side it has no copper: only another net's
    /// copper there bridges to it)
    #[serde(default)]
    pub net: Option<String>,
}

#[derive(Deserialize, Debug, Clone)]
pub struct Footprint {
    #[serde(rename = "ref")]
    pub reference: String,
    pub lib: String,
    pub pos: Pt,
    pub orientation: f64,
    pub side: String,
    pub locked: bool,
    pub courtyard: Vec<Poly>,
    /// indices into `Board::pads`
    pub pads: Vec<usize>,
}

/// A `.kicad_dru` rule: inside courtyards of matching footprints a track may neck down to `min`.
#[derive(Deserialize, Debug, Clone)]
pub struct WidthRule {
    pub name: String,
    pub courtyard: String,
    pub min: f64,
    #[serde(default)]
    pub opt: Option<f64>,
    /// nets the rule applies to (the rule's net condition); None: old JSON, all nets
    #[serde(default)]
    pub nets: Option<Vec<String>>,
}

#[derive(Deserialize, Debug, Clone)]
pub struct Board {
    pub layers: Vec<Layer>,
    pub outline: Vec<Poly>,
    pub rules: Rules,
    pub classes: BTreeMap<String, NetClass>,
    pub nets: BTreeMap<String, NetInfo>,
    pub pads: Vec<Pad>,
    pub zones: Vec<Zone>,
    #[serde(default)]
    pub keepouts: Vec<Keepout>,
    #[serde(default)]
    pub footprints: Vec<Footprint>,
    #[serde(default)]
    pub tracks: Vec<Track>,
    #[serde(default)]
    pub vias: Vec<Via>,
    #[serde(default)]
    pub width_rules: Vec<WidthRule>,
    /// what the `.kicad_dru` rules say of each net as a track (`kicad/dru.py`'s `net_rules`)
    #[serde(default)]
    pub net_rules: NetRules,
    /// pairwise clearance tables from KiCad rules (`kicad/dru.py`); see [`crate::rules::Clr`]
    #[serde(default)]
    pub clr: Option<ClrJson>,
}

/// A differential pair the board's rules declare: a `diff_pair_gap` rule holding two nets KiCad pairs by name.
#[derive(Deserialize, Debug, Clone)]
pub struct PairRule {
    pub p: String,
    pub n: String,
    pub gap: f64,
}

#[derive(Deserialize, Debug, Clone, Default)]
pub struct NetRules {
    #[serde(default)]
    pub pairs: Vec<PairRule>,
    /// a net's track width by a `track_width` rule
    #[serde(default)]
    pub width: BTreeMap<String, f64>,
    /// per layer, the nets a `disallow track` rule bars from it
    #[serde(default)]
    pub no_track: BTreeMap<String, Vec<String>>,
}

/// A clearance table row: default value and exceptions by column index.
pub type ClrRow = (f64, BTreeMap<String, f64>);

#[derive(Deserialize, Debug, Clone)]
pub struct ClrJson {
    pub nets: Vec<String>,
    pub layers: Vec<String>,
    pub ww: BTreeMap<String, BTreeMap<String, Vec<ClrRow>>>,
    pub pw: BTreeMap<String, BTreeMap<String, Vec<ClrRow>>>,
    pub zw: BTreeMap<String, BTreeMap<String, Vec<ClrRow>>>,
    pub zp: BTreeMap<String, Vec<ClrRow>>,
}

impl Board {
    /// Rings of the board edge: every outline and every cutout in it (closing point dropped).
    pub fn edge_rings(&self) -> Vec<Vec<Pt>> {
        self.outline.iter().flatten().map(|r| crate::geom::open_ring(r)).collect()
    }

    /// Point on the board: inside an outline and outside its cutouts.
    pub fn on_board(&self, p: Pt) -> bool {
        self.outline.iter().any(|poly| crate::geom::in_poly(p, poly))
    }

    /// Bounding box of the board: [x0, y0, x1, y1].
    pub fn bbox(&self) -> [f64; 4] {
        let pts: Vec<Pt> = self.outline.iter().flat_map(|poly| poly[0].iter().copied()).collect();
        crate::geom::bbox(&pts)
    }

    /// The largest clearance of pad `i` to any track or via on the given layers (its rows of the clearance tables).
    fn pad_clearance(&self, i: usize, layers: &[String]) -> f64 {
        let Some(c) = &self.clr else { return 0.0 };
        let key = |l: &String| if c.pw.contains_key(l) { l.clone() } else { "*".to_string() };
        layers.iter().flat_map(|l| c.pw[&key(l)].values()).map(|rows| &rows[i]).fold(0.0, |m, (d, x)| x.values().fold(m.max(*d), |m, v| m.max(*v)))
    }

    /// Areas copper may not enter: the board's keepouts, and every hole on the layers its pad has no copper
    /// on (a mounting hole, an unflashed layer), as a polygon round it at the hole clearance from its wall, or
    /// at the pad's own clearance where that is larger (KiCad holds a hole without copper by both)
    /// (circumscribed, so the clearance holds between the vertices too). Nothing of any net, no via and no
    /// pour goes in.
    pub fn keepout_areas(&self) -> Vec<Keepout> {
        const SIDES: usize = 32;
        let mut out = self.keepouts.clone();
        for (i, p) in self.pads.iter().enumerate().filter(|(_, p)| p.drill > 0.0) {
            let layers: Vec<String> = self.layers.iter().map(|l| l.name.clone()).filter(|l| !p.shapes.contains_key(l)).collect();
            if layers.is_empty() {
                continue;
            }
            let r = (p.drill / 2.0 + self.rules.hole_clearance.max(self.pad_clearance(i, &layers))) / (std::f64::consts::PI / SIDES as f64).pcos();
            let ring: Vec<Pt> = (0..=SIDES)
                .map(|k| {
                    let a = std::f64::consts::TAU * (k % SIDES) as f64 / SIDES as f64;
                    [p.pos[0] + r * a.pcos(), p.pos[1] + r * a.psin()]
                })
                .collect();
            out.push(Keepout { name: format!("hole {} {}", p.reference, p.num), layers, poly: vec![vec![ring]], no_tracks: true, no_vias: true, no_pour: true, net: None });
        }
        out
    }

    pub fn load(path: &str) -> anyhow::Result<Board> {
        let f = std::fs::File::open(path)?;
        let mut b: Board = serde_json::from_reader(std::io::BufReader::new(f))?;
        // a contour with a point repeated in a row (the export rounds to 10 nm) has a side of no length: one point
        let polys = b.outline.iter_mut().chain(b.pads.iter_mut().flat_map(|p| p.shapes.values_mut().flatten())).chain(b.zones.iter_mut().flat_map(|z| z.poly.iter_mut())).chain(b.keepouts.iter_mut().flat_map(|k| k.poly.iter_mut()));
        for ring in polys.flatten() {
            ring.dedup();
        }
        Ok(b)
    }
}
