use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicI32, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

pub use crate::geom::memo::{Digest, Memo};
use crate::geom::memo::{DEFAULT_BUDGET_BYTES, DEFAULT_MIN_VERTICES};
use crate::geom::shape_poly_set::ShapePolySet;

static ENABLED: AtomicBool = AtomicBool::new(false);
static MIN_VERTICES: AtomicI32 = AtomicI32::new(DEFAULT_MIN_VERTICES);
static OWNERS: Mutex<Vec<Slot>> = Mutex::new(Vec::new());
static SLOT_ADDED: Condvar = Condvar::new();

const IDLE_RELEASE_AFTER: Duration = Duration::from_secs(60);
const TOTAL_BUDGET_BYTES: usize = DEFAULT_BUDGET_BYTES;
const EPHEMERAL_BUDGET_BYTES: usize = 64 << 20;
const HEAVY_PERMITS: usize = 3;

pub(super) fn ephemeral() -> Arc<Memo> {
    Arc::new(Memo::new(EPHEMERAL_BUDGET_BYTES, DEFAULT_MIN_VERTICES))
}

pub(super) struct HeavyGate {
    state: Mutex<usize>,
    changed: Condvar,
}

impl Default for HeavyGate {
    fn default() -> HeavyGate {
        HeavyGate { state: Mutex::new(0), changed: Condvar::new() }
    }
}

pub(super) struct HeavyPermit<'a> {
    gate: &'a HeavyGate,
    count: usize,
}

impl Drop for HeavyPermit<'_> {
    fn drop(&mut self) {
        if self.count == 0 {
            return;
        }
        let mut used = self.gate.state.lock().unwrap_or_else(|poisoned| poisoned.into_inner());
        *used = used.saturating_sub(self.count);
        drop(used);
        self.gate.changed.notify_all();
    }
}

impl HeavyGate {
    pub(super) fn acquire(&self, count: usize) -> HeavyPermit<'_> {
        if count == 0 {
            return HeavyPermit { gate: self, count: 0 };
        }
        let need = count.min(HEAVY_PERMITS);
        let mut used = self.state.lock().unwrap_or_else(|poisoned| poisoned.into_inner());
        while *used > 0 && *used + need > HEAVY_PERMITS {
            used = self.changed.wait(used).unwrap_or_else(|poisoned| poisoned.into_inner());
        }
        *used += need;
        HeavyPermit { gate: self, count: need }
    }

    pub(super) fn acquire_if(&self, heavy: bool) -> HeavyPermit<'_> {
        self.acquire(usize::from(heavy))
    }
}

struct FlightEntry<V> {
    result: Option<V>,
    done: bool,
}

pub(super) struct Flight<V> {
    map: Mutex<HashMap<Digest, Arc<(Mutex<FlightEntry<V>>, Condvar)>>>,
}

impl<V> Default for Flight<V> {
    fn default() -> Flight<V> {
        Flight { map: Mutex::new(HashMap::new()) }
    }
}

struct FlightGuard<'a, V> {
    flight: &'a Flight<V>,
    key: Digest,
    slot: Arc<(Mutex<FlightEntry<V>>, Condvar)>,
    finished: bool,
}

impl<V> Drop for FlightGuard<'_, V> {
    fn drop(&mut self) {
        if !self.finished {
            self.flight.map.lock().unwrap_or_else(|poisoned| poisoned.into_inner()).remove(&self.key);
            let mut entry = self.slot.0.lock().unwrap_or_else(|poisoned| poisoned.into_inner());
            entry.done = true;
            drop(entry);
            self.slot.1.notify_all();
        }
    }
}

impl<V: Clone> Flight<V> {
    pub(super) fn run(&self, key: Digest, compute: impl FnOnce() -> V) -> V {
        let (slot, leader) = {
            let mut map = self.map.lock().unwrap_or_else(|poisoned| poisoned.into_inner());
            if let Some(existing) = map.get(&key) {
                (existing.clone(), false)
            } else {
                let slot = Arc::new((Mutex::new(FlightEntry { result: None, done: false }), Condvar::new()));
                map.insert(key, slot.clone());
                (slot, true)
            }
        };
        if leader {
            let mut guard = FlightGuard { flight: self, key, slot: slot.clone(), finished: false };
            let value = compute();
            {
                let mut entry = slot.0.lock().unwrap_or_else(|poisoned| poisoned.into_inner());
                entry.result = Some(value.clone());
                entry.done = true;
            }
            guard.finished = true;
            self.map.lock().unwrap_or_else(|poisoned| poisoned.into_inner()).remove(&key);
            slot.1.notify_all();
            return value;
        }
        drop(compute);
        let mut entry = slot.0.lock().unwrap_or_else(|poisoned| poisoned.into_inner());
        while !entry.done {
            entry = slot.1.wait(entry).unwrap_or_else(|poisoned| poisoned.into_inner());
        }
        entry.result.clone().expect("coalesced zone fill task panicked")
    }
}

#[derive(Default)]
pub(super) struct FillFlight {
    pub(super) polys: Flight<Arc<ShapePolySet>>,
    pub(super) jobs: Flight<Arc<JobResult>>,
    pub(super) triangulations: Flight<()>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pass {
    Whole,
    Partial,
}

struct Slot {
    path: PathBuf,
    memo: Arc<Memo>,
}

fn owners() -> std::sync::MutexGuard<'static, Vec<Slot>> {
    OWNERS.lock().unwrap_or_else(|poisoned| poisoned.into_inner())
}

pub fn set_enabled(on: bool) {
    ENABLED.store(on, Ordering::Relaxed);
}

pub fn enabled() -> bool {
    ENABLED.load(Ordering::Relaxed)
}

pub fn set_min_vertices(vertices: i32) {
    MIN_VERTICES.store(vertices, Ordering::Relaxed);
}

pub fn for_board(path: &Path) -> Option<Arc<Memo>> {
    if !enabled() {
        return None;
    }
    start_idle_release();
    Some(slot_for(path))
}

fn slot_for(path: &Path) -> Arc<Memo> {
    let mut owners = owners();
    let memo = match owners.iter().find(|slot| slot.path == path) {
        Some(slot) => slot.memo.clone(),
        None => {
            let memo = Arc::new(Memo::new(DEFAULT_BUDGET_BYTES, MIN_VERTICES.load(Ordering::Relaxed)));
            owners.push(Slot { path: path.to_path_buf(), memo: memo.clone() });
            SLOT_ADDED.notify_all();
            memo
        }
    };
    memo.touch();
    memo
}

pub fn finish_fill(path: &Path, pass: Pass) {
    let mut owners = owners();
    if let Some(slot) = owners.iter().find(|slot| slot.path == path) {
        match pass {
            Pass::Whole => slot.memo.end_pass(),
            Pass::Partial => slot.memo.end_partial_pass(),
        }
    }
    release_least_recent_over(&mut owners, path, TOTAL_BUDGET_BYTES);
}

fn release_least_recent_over(owners: &mut Vec<Slot>, keep: &Path, total_budget: usize) {
    while owners.iter().map(|slot| slot.memo.size().1).sum::<usize>() > total_budget {
        let oldest = owners
            .iter()
            .enumerate()
            .filter(|(_, slot)| slot.path != keep && Arc::strong_count(&slot.memo) == 1)
            .max_by_key(|(_, slot)| slot.memo.idle_for())
            .map(|(at, _)| at);
        let Some(at) = oldest else { break };
        owners.remove(at);
    }
}

pub fn release(path: &Path) {
    owners().retain(|slot| slot.path != path);
}

pub fn release_idle(older_than: Duration) {
    release_idle_from(&mut owners(), older_than);
}

fn release_idle_from(owners: &mut Vec<Slot>, older_than: Duration) {
    owners.retain(|slot| Arc::strong_count(&slot.memo) > 1 || slot.memo.idle_for() < older_than);
}

fn start_idle_release() {
    static STARTED: std::sync::Once = std::sync::Once::new();
    STARTED.call_once(|| {
        let _ = std::thread::Builder::new().name("fill-memo-idle".into()).spawn(|| release_when_due(&OWNERS, &SLOT_ADDED, IDLE_RELEASE_AFTER));
    });
}

fn release_when_due(owners: &Mutex<Vec<Slot>>, slot_added: &Condvar, after: Duration) -> ! {
    let mut held = owners.lock().unwrap_or_else(|poisoned| poisoned.into_inner());
    loop {
        release_idle_from(&mut held, after);
        held = match next_due(&held, after) {
            None => slot_added.wait(held).unwrap_or_else(|poisoned| poisoned.into_inner()),
            Some(wait) => slot_added.wait_timeout(held, wait).unwrap_or_else(|poisoned| poisoned.into_inner()).0,
        };
    }
}

fn next_due(owners: &[Slot], after: Duration) -> Option<Duration> {
    owners.iter().map(|slot| Some(after.saturating_sub(slot.memo.idle_for())).filter(|left| !left.is_zero()).unwrap_or(after)).min()
}

#[derive(Debug)]
pub struct Owner(PathBuf);

impl Owner {
    pub fn new(board: PathBuf) -> Owner {
        Owner(board)
    }
}

impl Drop for Owner {
    fn drop(&mut self) {
        release(&self.0);
    }
}

pub fn release_all() {
    owners().clear();
}

pub fn owned_stats(path: &Path) -> Option<((u64, u64), (usize, usize))> {
    owners().iter().find(|slot| slot.path == path).map(|slot| (slot.memo.stats(), slot.memo.size()))
}

pub struct JobResult {
    pub fill: ShapePolySet,
    pub pre_knockout_fill: Option<ShapePolySet>,
    pub same_net_apron: Option<ShapePolySet>,
}

pub struct RefillResult {
    pub fill: ShapePolySet,
}

fn heap(poly: &Option<ShapePolySet>) -> usize {
    poly.as_ref().map_or(0, ShapePolySet::heap_bytes)
}

pub fn get_poly(memo: Option<&Memo>, key: Digest) -> Option<Arc<ShapePolySet>> {
    memo?.get::<ShapePolySet>(key)
}

pub fn put_poly(memo: Option<&Memo>, key: Digest, poly: &ShapePolySet, cost: Duration) {
    if let Some(memo) = memo {
        let stored = poly.clone_drop_triangulation();
        let bytes = stored.heap_bytes();
        memo.put(key, stored, bytes, cost);
    }
}

pub fn get_job(memo: Option<&Memo>, key: Digest) -> Option<Arc<JobResult>> {
    memo?.get::<JobResult>(key)
}

pub(super) fn put_job_arc(memo: Option<&Memo>, key: Digest, result: Arc<JobResult>, cost: Duration) {
    let Some(memo) = memo else { return };
    let bytes = result.fill.heap_bytes() + heap(&result.pre_knockout_fill) + heap(&result.same_net_apron);
    memo.put_arc(key, result, bytes, cost);
}

pub fn get_refill(memo: Option<&Memo>, key: Digest) -> Option<Arc<RefillResult>> {
    memo?.get::<RefillResult>(key)
}

pub fn put_refill(memo: Option<&Memo>, key: Digest, fill: &ShapePolySet, cost: Duration) {
    if let Some(memo) = memo {
        let stored = fill.clone_drop_triangulation();
        let bytes = stored.heap_bytes();
        memo.put(key, RefillResult { fill: stored }, bytes, cost);
    }
}

pub(super) fn simplify_coalesced(memo: Option<&Memo>, flight: &FillFlight, poly: &mut ShapePolySet) {
    let Some(key) = memo.and_then(|memo| memo.poly_key(1, &[poly], &[])) else {
        poly.simplify();
        return;
    };
    if let Some(done) = get_poly(memo, key) {
        *poly = done.clone_drop_triangulation();
        return;
    }
    let work = std::mem::take(poly);
    let done = flight.polys.run(key, || {
        if let Some(done) = get_poly(memo, key) {
            return done;
        }
        let started = Instant::now();
        let mut work = work;
        work.simplify();
        let arc = Arc::new(work.clone_drop_triangulation());
        if let Some(memo) = memo {
            let bytes = arc.heap_bytes();
            memo.put_arc(key, arc.clone(), bytes, started.elapsed());
        }
        arc
    });
    *poly = done.clone_drop_triangulation();
}

pub(super) fn inflate_round_coalesced(memo: Option<&Memo>, flight: &FillFlight, source: &ShapePolySet, amount: i32, max_error: i32) -> ShapePolySet {
    let Some(key) = memo.and_then(|memo| memo.poly_key(4, &[source], &[i64::from(amount), i64::from(max_error)])) else {
        let mut inflated = source.clone();
        inflated.inflate(amount, crate::geom::corner_strategy::CornerStrategy::RoundAllCorners, max_error, false);
        return inflated;
    };
    if let Some(done) = get_poly(memo, key) {
        return done.clone_drop_triangulation();
    }
    let done = flight.polys.run(key, || {
        if let Some(done) = get_poly(memo, key) {
            return done;
        }
        let started = Instant::now();
        let mut inflated = source.clone_drop_triangulation();
        inflated.inflate(amount, crate::geom::corner_strategy::CornerStrategy::RoundAllCorners, max_error, false);
        let arc = Arc::new(inflated);
        if let Some(memo) = memo {
            let bytes = arc.heap_bytes();
            memo.put_arc(key, arc.clone(), bytes, started.elapsed());
        }
        arc
    });
    done.clone_drop_triangulation()
}

pub fn inflate_with_linked_holes(memo: Option<&Memo>, poly: &mut ShapePolySet, amount: i32, max_error: i32) {
    let key = memo.and_then(|memo| memo.poly_key(6, &[poly], &[i64::from(amount), i64::from(max_error)]));
    if let Some(done) = key.and_then(|key| get_poly(memo, key)) {
        *poly = done.clone_drop_triangulation();
        return;
    }
    let started = Instant::now();
    poly.inflate_with_linked_holes(amount, crate::geom::corner_strategy::CornerStrategy::RoundAllCorners, max_error);
    if let Some(key) = key {
        put_poly(memo, key, poly, started.elapsed());
    }
}

pub(super) fn inflate_with_linked_holes_coalesced(memo: Option<&Memo>, flight: &FillFlight, poly: &mut ShapePolySet, amount: i32, max_error: i32) {
    let Some(key) = memo.and_then(|memo| memo.poly_key(6, &[poly], &[i64::from(amount), i64::from(max_error)])) else {
        poly.inflate_with_linked_holes(amount, crate::geom::corner_strategy::CornerStrategy::RoundAllCorners, max_error);
        return;
    };
    if let Some(done) = get_poly(memo, key) {
        *poly = done.clone_drop_triangulation();
        return;
    }
    let work = std::mem::take(poly);
    let done = flight.polys.run(key, || {
        if let Some(done) = get_poly(memo, key) {
            return done;
        }
        let started = Instant::now();
        let mut work = work;
        work.inflate_with_linked_holes(amount, crate::geom::corner_strategy::CornerStrategy::RoundAllCorners, max_error);
        let arc = Arc::new(work.clone_drop_triangulation());
        if let Some(memo) = memo {
            let bytes = arc.heap_bytes();
            memo.put_arc(key, arc.clone(), bytes, started.elapsed());
        }
        arc
    });
    *poly = done.clone_drop_triangulation();
}

pub(super) fn triangulation_key(zone: usize, fill: &ShapePolySet) -> Digest {
    let mut hasher = crate::geom::memo::Hasher::new(0x7472_6961_6E67_0001);
    hasher.word(zone as u64);
    let _ = hasher.poly(fill);
    hasher.finish()
}
