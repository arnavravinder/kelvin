// Port of KiCad 10.0.8 pcbnew/zone_filler.cpp: RESULTS, VERTEX_CONNECTOR and ZONE_FILLER::connect_nearby_polys.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::atomic::{AtomicU8, Ordering};

use rayon::prelude::*;

use crate::geom::box2::Box2I;
use crate::geom::shape_poly_set::ShapePolySet;
use crate::geom::vertex_set::VertexSet;
use crate::geom::V2;

const TRIANGULATE_SIMPLIFICATION_LEVEL: i32 = 50;
const PARALLEL_SEARCH_VERTICES: usize = 16_384;

type Connection = (i32, i32, i32, i32);

#[derive(Clone, Copy)]
struct PointEntry {
    idx: u32,
    z_rank: u32,
    x: f64,
    y: f64,
}

#[derive(Clone, Copy)]
struct ReflexEntry {
    idx: u32,
    user_data: u32,
    x: f64,
    y: f64,
}

struct UniformGrid<T> {
    min_x: f64,
    min_y: f64,
    inv_cell: f64,
    nx: usize,
    ny: usize,
    offsets: Vec<u32>,
    entries: Vec<T>,
}

impl<T: Copy> UniformGrid<T> {
    fn build(
        items: &[(T, f64, f64)],
        min_x: f64,
        min_y: f64,
        max_x: f64,
        max_y: f64,
        cell: f64,
        max_cells: usize,
    ) -> UniformGrid<T> {
        let dx = (max_x - min_x).max(0.0);
        let dy = (max_y - min_y).max(0.0);
        let mut cell = if cell > 0.0 && cell.is_finite() { cell } else { dx.max(dy).max(1.0) };
        let mut nx = ((dx / cell).floor() as usize + 1).clamp(1, 4096);
        let mut ny = ((dy / cell).floor() as usize + 1).clamp(1, 4096);
        while nx * ny > max_cells {
            cell *= 1.25;
            nx = ((dx / cell).floor() as usize + 1).clamp(1, 4096);
            ny = ((dy / cell).floor() as usize + 1).clamp(1, 4096);
        }
        let inv_cell = 1.0 / cell;
        let ncells = nx * ny;
        let mut offsets = vec![0u32; ncells + 1];
        let cell_of = |x: f64, y: f64| -> usize {
            let cx = (((x - min_x) * inv_cell).floor() as isize).clamp(0, nx as isize - 1) as usize;
            let cy = (((y - min_y) * inv_cell).floor() as isize).clamp(0, ny as isize - 1) as usize;
            cy * nx + cx
        };
        for &(_, x, y) in items {
            offsets[cell_of(x, y) + 1] += 1;
        }
        for c in 0..ncells {
            offsets[c + 1] += offsets[c];
        }
        let mut cursor = offsets[..ncells].to_vec();
        let mut entries = vec![items[0].0; items.len()];
        for &(item, x, y) in items {
            let c = cell_of(x, y);
            let pos = cursor[c] as usize;
            cursor[c] += 1;
            entries[pos] = item;
        }
        UniformGrid { min_x, min_y, inv_cell, nx, ny, offsets, entries }
    }

    fn cell_of(&self, x: f64, y: f64) -> (usize, usize) {
        let cx = (((x - self.min_x) * self.inv_cell).floor() as isize).clamp(0, self.nx as isize - 1) as usize;
        let cy = (((y - self.min_y) * self.inv_cell).floor() as isize).clamp(0, self.ny as isize - 1) as usize;
        (cx, cy)
    }
}

fn scan_order(q_rank: u32, a_rank: u32) -> u32 {
    if q_rank > a_rank {
        q_rank - a_rank
    } else {
        (1u32 << 31) | (a_rank - q_rank)
    }
}

struct VertexConnector {
    set: VertexSet,
    results: BTreeSet<Connection>,
    outline_distances: Vec<Vec<f64>>,
    dist: i32,
    z_rank: Vec<u32>,
    same_prev: Vec<u32>,
    same_next: Vec<u32>,
    point_grid: Option<UniformGrid<PointEntry>>,
    reflex_grid: Option<UniformGrid<ReflexEntry>>,
    reflex_list: Vec<ReflexEntry>,
    ear_match_cache: Vec<AtomicU8>,
}

impl VertexConnector {
    fn new(bbox: Box2I, polys: &ShapePolySet, dist: i32) -> VertexConnector {
        let mut set = VertexSet::new(TRIANGULATE_SIMPLIFICATION_LEVEL);
        set.bbox = bbox;
        let mut outline_distances = Vec::new();
        let mut tail = None;
        let outline_count = polys.outline_count() as usize;
        for i in 0..polys.outline_count() {
            let outline = polys.coutline(i);
            let mut distances = Vec::with_capacity(outline.point_count() as usize + 1);
            distances.push(0.0);
            for j in 0..outline.point_count() {
                let last = *distances.last().expect("the distances start with zero");
                distances.push(last + f64::from((outline.cpoint(j + 1) - outline.cpoint(j)).euclidean_norm()));
            }
            outline_distances.push(distances);
            tail = set.create_list_after(outline, tail, i as usize);
        }
        let n = set.vertices.len();
        let mut z_rank = vec![0u32; n];
        let mut same_prev = vec![0u32; n];
        let mut same_next = vec![0u32; n];
        let mut point_grid = None;
        let mut reflex_grid = None;
        let mut reflex_list = Vec::new();
        if let Some(tail) = tail {
            set.update_list_without_grid(tail);
            let mut z_head = tail;
            while let Some(pz) = set.vertices[z_head].prev_z {
                z_head = pz;
            }
            let mut rank = 0u32;
            let mut z_cur = Some(z_head);
            while let Some(q) = z_cur {
                z_rank[q] = rank;
                rank += 1;
                z_cur = set.vertices[q].next_z;
            }
            let mut first_of = vec![None; outline_count];
            let mut last_of = vec![None; outline_count];
            let mut points = Vec::with_capacity(n);
            let mut reflexes = Vec::new();
            let mut min_x = f64::INFINITY;
            let mut min_y = f64::INFINITY;
            let mut max_x = f64::NEG_INFINITY;
            let mut max_y = f64::NEG_INFINITY;
            let mut rmin_x = f64::INFINITY;
            let mut rmin_y = f64::INFINITY;
            let mut rmax_x = f64::NEG_INFINITY;
            let mut rmax_y = f64::NEG_INFINITY;
            let mut p = tail;
            loop {
                let v = &set.vertices[p];
                let ud = v.user_data;
                if let Some(prev) = last_of[ud] {
                    same_next[prev] = p as u32;
                    same_prev[p] = prev as u32;
                } else {
                    first_of[ud] = Some(p);
                }
                last_of[ud] = Some(p);
                min_x = min_x.min(v.x);
                min_y = min_y.min(v.y);
                max_x = max_x.max(v.x);
                max_y = max_y.max(v.y);
                points.push((PointEntry { idx: p as u32, z_rank: z_rank[p], x: v.x, y: v.y }, v.x, v.y));
                if set.area(set.prev(p), p, set.next(p)) >= 0.0 {
                    rmin_x = rmin_x.min(v.x);
                    rmin_y = rmin_y.min(v.y);
                    rmax_x = rmax_x.max(v.x);
                    rmax_y = rmax_y.max(v.y);
                    reflexes.push((ReflexEntry { idx: p as u32, user_data: ud as u32, x: v.x, y: v.y }, v.x, v.y));
                }
                p = set.next(p);
                if p == tail {
                    break;
                }
            }
            for ud in 0..outline_count {
                if let (Some(first), Some(last)) = (first_of[ud], last_of[ud]) {
                    same_next[last] = first as u32;
                    same_prev[first] = last as u32;
                }
            }
            if dist > 0 && !points.is_empty() && (max_x > min_x || max_y > min_y) {
                let dx = (max_x - min_x).max(0.0);
                let dy = (max_y - min_y).max(0.0);
                let max_cells = (points.len() * 4).clamp(256, 262_144);
                let min_cell = f64::from(dist) * (1.0 + 1e-9);
                let cell = min_cell.max(((dx * dy) / max_cells as f64).sqrt());
                point_grid = Some(UniformGrid::build(&points, min_x, min_y, max_x, max_y, cell, 262_144));
            }
            if reflexes.len() >= 64 && (rmax_x > rmin_x || rmax_y > rmin_y) {
                let dx = (rmax_x - rmin_x).max(0.0);
                let dy = (rmax_y - rmin_y).max(0.0);
                let target = reflexes.len().clamp(64, 65_536) as f64;
                let cell = if dx == 0.0 {
                    dy / target.min(4096.0)
                } else if dy == 0.0 {
                    dx / target.min(4096.0)
                } else {
                    ((dx * dy) / target).sqrt()
                };
                reflex_grid = Some(UniformGrid::build(&reflexes, rmin_x, rmin_y, rmax_x, rmax_y, cell, 65_536));
            } else {
                reflex_list = reflexes.into_iter().map(|(e, _, _)| e).collect();
            }
        }
        let ear_match_cache = (0..n).map(|_| AtomicU8::new(0)).collect();
        VertexConnector {
            set,
            results: BTreeSet::new(),
            outline_distances,
            dist,
            z_rank,
            same_prev,
            same_next,
            point_grid,
            reflex_grid,
            reflex_list,
            ear_match_cache,
        }
    }

    fn is_ear_fast(&self, this: usize, match_user_data: bool) -> bool {
        if match_user_data {
            match self.ear_match_cache[this].load(Ordering::Relaxed) {
                1 => return false,
                2 => return true,
                _ => {}
            }
        }
        let (a, c) = if match_user_data {
            (self.same_prev[this] as usize, self.same_next[this] as usize)
        } else {
            (self.set.prev(this), self.set.next(this))
        };
        let res = if self.set.area(a, this, c) >= 0.0 {
            false
        } else {
            let user_data = self.set.vertices[this].user_data as u32;
            let (va, vb, vc) = (&self.set.vertices[a], &self.set.vertices[this], &self.set.vertices[c]);
            let min_tx = va.x.min(vb.x.min(vc.x));
            let min_ty = va.y.min(vb.y.min(vc.y));
            let max_tx = va.x.max(vb.x.max(vc.x));
            let max_ty = va.y.max(vb.y.max(vc.y));
            let blocks = |e: &ReflexEntry| {
                let q = e.idx as usize;
                q != this
                    && q != a
                    && q != c
                    && (!match_user_data || e.user_data == user_data)
                    && e.x >= min_tx
                    && e.x <= max_tx
                    && e.y >= min_ty
                    && e.y <= max_ty
                    && self.set.vertices[q].in_triangle(va, vb, vc)
            };
            match &self.reflex_grid {
                Some(grid) => {
                    let (x0, y0) = grid.cell_of(min_tx, min_ty);
                    let (x1, y1) = grid.cell_of(max_tx, max_ty);
                    if (x1 - x0 + 1) * (y1 - y0 + 1) > (grid.nx * grid.ny) / 2 {
                        !grid.entries.iter().any(blocks)
                    } else {
                        let mut blocked = false;
                        for cy in y0..=y1 {
                            let row = cy * grid.nx;
                            let start = grid.offsets[row + x0] as usize;
                            let end = grid.offsets[row + x1 + 1] as usize;
                            if grid.entries[start..end].iter().any(blocks) {
                                blocked = true;
                                break;
                            }
                        }
                        !blocked
                    }
                }
                None => !self.reflex_list.iter().any(blocks),
            }
        };
        if match_user_data {
            self.ear_match_cache[this].store(if res { 2 } else { 1 }, Ordering::Relaxed);
        }
        res
    }

    fn get_point(&self, pt: usize) -> Option<usize> {
        let grid = self.point_grid.as_ref()?;
        let set = &self.set;
        let a = set.v(pt);
        let a_rank = self.z_rank[pt];
        let dist = f64::from(self.dist);
        let max_z = set.z_order(a.x + dist, a.y + dist);
        let min_z = set.z_order(a.x - dist, a.y - dist);
        let limit2 = i64::from(self.dist) * i64::from(self.dist);
        let mut min_dist = i64::MAX;
        let mut best_order = u32::MAX;
        let mut retval = None;
        let (cx, cy) = grid.cell_of(a.x, a.y);
        let x0 = cx.saturating_sub(1);
        let x1 = (cx + 1).min(grid.nx - 1);
        let y0 = cy.saturating_sub(1);
        let y1 = (cy + 1).min(grid.ny - 1);
        for ry in y0..=y1 {
            let row = ry * grid.nx;
            let start = grid.offsets[row + x0] as usize;
            let end = grid.offsets[row + x1 + 1] as usize;
            for entry in &grid.entries[start..end] {
                let (dx, dy) = (entry.x - a.x, entry.y - a.y);
                let dist2 = (dx * dx + dy * dy) as i64;
                if dist2 <= 0 || dist2 >= limit2 {
                    continue;
                }
                let ord = scan_order(entry.z_rank, a_rank);
                if dist2 > min_dist || (dist2 == min_dist && ord >= best_order) {
                    continue;
                }
                let q = entry.idx as usize;
                let v = set.v(q);
                if v.z < min_z || v.z > max_z {
                    continue;
                }
                if v.user_data == a.user_data {
                    let distances = &self.outline_distances[v.user_data];
                    let direct_distance = (distances[v.i as usize] - distances[a.i as usize]).abs();
                    let contour_distance = direct_distance.min(distances.last().expect("an outline has distances") - direct_distance);
                    if contour_distance < dist {
                        continue;
                    }
                }
                if self.is_ear_fast(q, true) {
                    min_dist = dist2;
                    best_order = ord;
                    retval = Some(q);
                }
            }
        }
        retval
    }

    fn find_results(&mut self) {
        if self.set.vertices.is_empty() {
            return;
        }
        let front = 0;
        let mut order = Vec::with_capacity(self.set.vertices.len());
        let mut p = self.set.next(front);
        while p != front {
            order.push(p);
            p = self.set.next(p);
        }
        let candidate = |&p: &usize| if self.is_ear_fast(p, false) { self.get_point(p).map(|q| (p, q)) } else { None };
        let candidates: Vec<(usize, usize)> = if order.len() < PARALLEL_SEARCH_VERTICES {
            order.iter().filter_map(candidate).collect()
        } else {
            super::inner_pool().install(|| order.par_iter().with_min_len(512).filter_map(candidate).collect())
        };
        let mut visited = vec![false; self.set.vertices.len()];
        for (p, q) in candidates {
            if visited[p] {
                continue;
            }
            visited[p] = true;
            let (vp, vq) = (self.set.v(p), self.set.v(q));
            let connection = (vp.user_data as i32, vq.user_data as i32, vp.i, vq.i);
            if !visited[q] && self.results.insert(connection) {
                for r in [p, q] {
                    let prev = self.set.prev(r);
                    let next = self.set.next(r);
                    visited[prev] = true;
                    visited[self.set.prev(prev)] = true;
                    visited[next] = true;
                    visited[self.set.next(next)] = true;
                }
                visited[q] = true;
            }
        }
    }
}

pub(super) fn connect_nearby_polys(polys: &mut ShapePolySet, distance: i32) {
    if polys.outline_count() < 1 {
        return;
    }
    let mut connector = VertexConnector::new(polys.bbox_from_caches(), polys, distance);
    connector.find_results();
    let mut insertion_points: BTreeMap<i32, Vec<(usize, V2)>> = BTreeMap::new();
    for &(outline1, outline2, vertex1, vertex2) in &connector.results {
        let pt1 = polys.coutline(outline1).cpoint(vertex1);
        let pt2 = polys.coutline(outline2).cpoint(vertex2);
        let points = insertion_points.entry(outline1).or_default();
        points.push((vertex1 as usize, pt1));
        points.push((vertex1 as usize, pt2));
    }
    for (outline, mut vertices) in insertion_points {
        vertices.sort_by(|a, b| b.0.cmp(&a.0));
        polys.outline_mut(outline).insert_after_vertices(&vertices);
    }
}
