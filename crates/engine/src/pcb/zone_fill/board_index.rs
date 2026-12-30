// Port of KiCad 10.0.8 pcbnew/zone_filler.cpp (the item boxes and knockout drawings that ZONE_FILLER::Fill gathers once).

use crate::pcb::board::indices;
use std::collections::{HashMap, HashSet};

use rayon::prelude::*;

use crate::geom::box2::Box2I;
use crate::geom::rtree::RTree;

use super::super::board::Board;
use super::super::expr::item::ItemId;
use super::super::layer::{Lset, PcbLayerId, EDGE_CUTS, MARGIN};
use super::super::pad::PadAttrib;
use super::super::text::FieldId;
use super::super::track::BoardTrack;
use super::copper::track_knockout_key;
use super::Worker;

pub(super) fn rtree_bounds(b: Box2I, inflate: i64) -> Option<([i32; 2], [i32; 2])> {
    if !b.is_valid() {
        return None;
    }
    let inf = inflate.max(0);
    let x0 = i64::from(b.x());
    let x1 = x0 + b.width();
    let y0 = i64::from(b.y());
    let y1 = y0 + b.height();
    let (lx, hx) = if x0 <= x1 { (x0, x1) } else { (x1, x0) };
    let (ly, hy) = if y0 <= y1 { (y0, y1) } else { (y1, y0) };
    let min_x = (lx - inf).clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32;
    let min_y = (ly - inf).clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32;
    let max_x = (hx + inf).clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32;
    let max_y = (hy + inf).clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32;
    Some(([min_x, min_y], [max_x, max_y]))
}

pub(super) struct BoardIndex {
    pub(super) boxes: HashMap<ItemId, Box2I>,
    pads_by_layer: HashMap<PcbLayerId, RTree<(u32, u32), i32>>,
    vias_by_layer: HashMap<PcbLayerId, RTree<u32, i32>>,
    dedup_tracks_by_layer: HashMap<PcbLayerId, RTree<u32, i32>>,
    drawings_by_layer: HashMap<PcbLayerId, RTree<u32, i32>>,
    edge_margin_drawings: RTree<u32, i32>,
    fp_fields_by_layer: HashMap<PcbLayerId, RTree<(u32, u8, u32), i32>>,
    edge_margin_fp_fields: RTree<(u32, u8, u32), i32>,
    fp_drawings_by_layer: HashMap<PcbLayerId, RTree<(u32, u32), i32>>,
    edge_margin_fp_drawings: RTree<(u32, u32), i32>,
    courtyard_footprints: Option<RTree<u32, i32>>,
}

fn query_sorted<D: Copy + Ord>(tree: &RTree<D, i32>, bbox: &Box2I, inflate: i64, out: &mut Vec<D>) {
    if let Some((min, max)) = rtree_bounds(*bbox, inflate) {
        tree.search(min, max, |d| {
            out.push(d);
            true
        });
    }
}

fn insert_box<D: Copy + Ord>(tree: &mut RTree<D, i32>, bbox: Box2I, data: D) {
    if let Some((min, max)) = rtree_bounds(bbox, 0) {
        tree.insert(min, max, data);
    }
}

impl BoardIndex {
    pub(super) fn new(board: &Board, worker: &Worker, active_layers: Lset, need_courtyards: bool) -> BoardIndex {
        let layers: Vec<PcbLayerId> = active_layers.seq().collect();
        let mut relevant_layers = active_layers;
        relevant_layers.set(EDGE_CUTS);
        relevant_layers.set(MARGIN);
        let rel_list: Vec<PcbLayerId> = relevant_layers.seq().collect();

        let mut items: Vec<ItemId> = Vec::new();
        for (t, track) in (0u32..).zip(board.tracks.iter()) {
            let item = ItemId::Track(t);
            let on_active = match track {
                BoardTrack::Via(via) => layers.iter().any(|&l| via.is_on_layer(l, board)),
                BoardTrack::Track(_) => layers.iter().any(|&l| item.is_on_layer(board, l)),
            };
            if on_active {
                items.push(item);
            }
        }
        for d in indices(&board.drawings) {
            let item = ItemId::Drawing(d);
            if rel_list.iter().any(|&l| item.is_on_layer(board, l)) {
                items.push(item);
            }
        }
        for (f, fp) in (0u32..).zip(board.footprints.iter()) {
            if need_courtyards {
                items.push(ItemId::Footprint(f));
            }
            for (p, pad) in (0u32..).zip(fp.pads.iter()) {
                let npth_with_hole = pad.attribute == PadAttrib::Npth && pad.padstack.drill.size.x > 0;
                if npth_with_hole || layers.iter().any(|&l| pad.is_on_layer(l)) {
                    items.push(ItemId::Pad { footprint: f, pad: p });
                }
            }
            for (idx, field) in (0u32..).zip(fp.fields.iter()) {
                if field.id == FieldId::Reference || field.id == FieldId::Value {
                    let item = ItemId::Field { footprint: f, field: idx };
                    if rel_list.iter().any(|&l| item.is_on_layer(board, l)) {
                        items.push(item);
                    }
                }
            }
            for d in indices(&fp.drawings) {
                let item = ItemId::FpDrawing { footprint: f, drawing: d };
                if rel_list.iter().any(|&l| item.is_on_layer(board, l)) {
                    items.push(item);
                }
            }
        }

        let boxes: HashMap<ItemId, Box2I> = items
            .par_chunks(64)
            .map(|chunk| chunk.iter().map(|&item| (item, worker.expr.bounding_box(item))).collect::<Vec<_>>())
            .collect::<Vec<_>>()
            .into_iter()
            .flatten()
            .collect();

        let mut pads_by_layer: HashMap<PcbLayerId, RTree<(u32, u32), i32>> = HashMap::new();
        let mut vias_by_layer: HashMap<PcbLayerId, RTree<u32, i32>> = HashMap::new();
        let mut dedup_tracks_by_layer: HashMap<PcbLayerId, RTree<u32, i32>> = HashMap::new();
        let mut drawings_by_layer: HashMap<PcbLayerId, RTree<u32, i32>> = HashMap::new();
        let mut edge_margin_drawings = RTree::new();
        let mut fp_fields_by_layer: HashMap<PcbLayerId, RTree<(u32, u8, u32), i32>> = HashMap::new();
        let mut edge_margin_fp_fields = RTree::new();
        let mut fp_drawings_by_layer: HashMap<PcbLayerId, RTree<(u32, u32), i32>> = HashMap::new();
        let mut edge_margin_fp_drawings = RTree::new();
        let mut courtyard_footprints = need_courtyards.then(RTree::new);

        for &layer in &layers {
            let mut processed_vias = HashSet::new();
            let mut processed_tracks = HashSet::new();
            let mut via_tree = RTree::new();
            let mut track_tree = RTree::new();
            for (t, track) in (0u32..).zip(board.tracks.iter()) {
                let item = ItemId::Track(t);
                if let BoardTrack::Via(via) = track {
                    if via.is_on_layer(layer, board) {
                        insert_box(&mut via_tree, via.bounding_box(), t);
                    }
                }
                if !item.is_on_layer(board, layer) {
                    continue;
                }
                let fresh = match track {
                    BoardTrack::Via(via) => processed_vias.insert((via.pos, via.drill_value(&board.legacy, board.net_name(via.net)).max(via.width(layer)), via.net)),
                    BoardTrack::Track(track) => processed_tracks.insert(track_knockout_key(track.start, track.end, track.width)),
                };
                if fresh {
                    if let Some(&b) = boxes.get(&item) {
                        insert_box(&mut track_tree, b, t);
                    }
                }
            }
            vias_by_layer.insert(layer, via_tree);
            dedup_tracks_by_layer.insert(layer, track_tree);
        }

        for d in indices(&board.drawings) {
            let item = ItemId::Drawing(d);
            let Some(&b) = boxes.get(&item) else { continue };
            if item.is_on_layer(board, EDGE_CUTS) || item.is_on_layer(board, MARGIN) {
                insert_box(&mut edge_margin_drawings, b, d);
            }
            for &layer in &layers {
                if item.is_on_layer(board, layer) {
                    insert_box(drawings_by_layer.entry(layer).or_default(), b, d);
                }
            }
        }

        for (f, fp) in (0u32..).zip(board.footprints.iter()) {
            if let Some(tree) = courtyard_footprints.as_mut() {
                if let Some(&b) = boxes.get(&ItemId::Footprint(f)) {
                    insert_box(tree, b, f);
                }
            }
            for (p, pad) in (0u32..).zip(fp.pads.iter()) {
                let item = ItemId::Pad { footprint: f, pad: p };
                let Some(&b) = boxes.get(&item) else { continue };
                let npth_with_hole = pad.attribute == PadAttrib::Npth && pad.padstack.drill.size.x > 0;
                for &layer in &layers {
                    if npth_with_hole || pad.is_on_layer(layer) {
                        insert_box(pads_by_layer.entry(layer).or_default(), b, (f, p));
                    }
                }
            }
            for (id_rank, id) in [FieldId::Reference, FieldId::Value].into_iter().enumerate() {
                if let Some(field) = fp.fields.iter().position(|field| field.id == id) {
                    let field = field as u32;
                    let item = ItemId::Field { footprint: f, field };
                    let Some(&b) = boxes.get(&item) else { continue };
                    let key = (f, id_rank as u8, field);
                    if item.is_on_layer(board, EDGE_CUTS) || item.is_on_layer(board, MARGIN) {
                        insert_box(&mut edge_margin_fp_fields, b, key);
                    }
                    for &layer in &layers {
                        if item.is_on_layer(board, layer) {
                            insert_box(fp_fields_by_layer.entry(layer).or_default(), b, key);
                        }
                    }
                }
            }
            for d in indices(&fp.drawings) {
                let item = ItemId::FpDrawing { footprint: f, drawing: d };
                let Some(&b) = boxes.get(&item) else { continue };
                if item.is_on_layer(board, EDGE_CUTS) || item.is_on_layer(board, MARGIN) {
                    insert_box(&mut edge_margin_fp_drawings, b, (f, d));
                }
                for &layer in &layers {
                    if item.is_on_layer(board, layer) {
                        insert_box(fp_drawings_by_layer.entry(layer).or_default(), b, (f, d));
                    }
                }
            }
        }

        BoardIndex {
            boxes,
            pads_by_layer,
            vias_by_layer,
            dedup_tracks_by_layer,
            drawings_by_layer,
            edge_margin_drawings,
            fp_fields_by_layer,
            edge_margin_fp_fields,
            fp_drawings_by_layer,
            edge_margin_fp_drawings,
            courtyard_footprints,
        }
    }

    pub(super) fn pads_in(&self, layer: PcbLayerId, bbox: &Box2I, inflate: i64) -> Vec<(u32, u32)> {
        let mut out = Vec::new();
        if let Some(tree) = self.pads_by_layer.get(&layer) {
            query_sorted(tree, bbox, inflate, &mut out);
            out.sort_unstable();
            out.dedup();
        }
        out
    }

    pub(super) fn vias_in(&self, layer: PcbLayerId, bbox: &Box2I, inflate: i64) -> Vec<u32> {
        let mut out = Vec::new();
        if let Some(tree) = self.vias_by_layer.get(&layer) {
            query_sorted(tree, bbox, inflate, &mut out);
            out.sort_unstable();
            out.dedup();
        }
        out
    }

    pub(super) fn tracks_in(&self, layer: PcbLayerId, bbox: &Box2I, inflate: i64) -> Vec<u32> {
        let mut out = Vec::new();
        if let Some(tree) = self.dedup_tracks_by_layer.get(&layer) {
            query_sorted(tree, bbox, inflate, &mut out);
            out.sort_unstable();
            out.dedup();
        }
        out
    }

    pub(super) fn courtyards_in(&self, bbox: &Box2I, inflate: i64) -> Vec<u32> {
        let mut out = Vec::new();
        if let Some(tree) = &self.courtyard_footprints {
            query_sorted(tree, bbox, inflate, &mut out);
            out.sort_unstable();
            out.dedup();
        }
        out
    }

    pub(super) fn drawings_in(&self, layer: PcbLayerId, bbox: &Box2I, inflate: i64) -> Vec<u32> {
        let mut out = Vec::new();
        if let Some(tree) = self.drawings_by_layer.get(&layer) {
            query_sorted(tree, bbox, inflate, &mut out);
        }
        query_sorted(&self.edge_margin_drawings, bbox, inflate, &mut out);
        out.sort_unstable();
        out.dedup();
        out
    }

    pub(super) fn fp_fields_in(&self, layer: PcbLayerId, bbox: &Box2I, inflate: i64) -> Vec<(u32, u8, u32)> {
        let mut out = Vec::new();
        if let Some(tree) = self.fp_fields_by_layer.get(&layer) {
            query_sorted(tree, bbox, inflate, &mut out);
        }
        query_sorted(&self.edge_margin_fp_fields, bbox, inflate, &mut out);
        out.sort_unstable();
        out.dedup();
        out
    }

    pub(super) fn fp_drawings_in(&self, layer: PcbLayerId, bbox: &Box2I, inflate: i64) -> Vec<(u32, u32)> {
        let mut out = Vec::new();
        if let Some(tree) = self.fp_drawings_by_layer.get(&layer) {
            query_sorted(tree, bbox, inflate, &mut out);
        }
        query_sorted(&self.edge_margin_fp_drawings, bbox, inflate, &mut out);
        out.sort_unstable();
        out.dedup();
        out
    }
}
