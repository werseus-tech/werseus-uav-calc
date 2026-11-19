// SPDX-License-Identifier: AGPL-3.0-or-later
//! The sweep: a full grid over the search space, evaluated on several threads.
//!
//! Meant to be called from a worker thread (the UI never blocks on it). Progress is reported
//! through an atomic counter and the sweep stops early when the cancel flag is set. The result
//! is deterministic: outcomes are stored in grid order whatever the thread timing.
use super::eval::{Outcome, baseline, evaluate_design};
use super::pareto::{self, Picks};
use super::prices::PriceTable;
use super::space::{Family, GridIdx, MAX_GRID, Requirements, SearchSpace};
use crate::calc::Library;
use crate::project::Project;
use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::time::Instant;

/// Everything a sweep needs, owned so it can move to a worker thread.
pub struct Job {
    pub base: Project,
    pub req: Requirements,
    pub space: SearchSpace,
    pub prices: PriceTable,
    pub lib: Library,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SweepError {
    /// The vehicle type is not supported yet.
    Unsupported,
    /// The grid has more points than [`MAX_GRID`].
    TooLarge(usize),
    /// An axis of the grid is empty (no cell selected, for example).
    Empty,
}

pub struct SweepResult {
    pub family: Family,
    /// Every evaluated candidate, in grid order.
    pub outcomes: Vec<Outcome>,
    /// Grid position -> index into `outcomes`.
    pub index: HashMap<GridIdx, usize>,
    /// The user's design as it is, for comparison.
    pub baseline: Outcome,
    /// Pareto front of the feasible candidates (indices into `outcomes`).
    pub front: Vec<usize>,
    pub picks: Picks,
    /// Requirements the sweep ran with.
    pub req: Requirements,
    pub cancelled: bool,
    pub elapsed_s: f64,
}

impl SweepResult {
    pub fn feasible_count(&self) -> usize {
        self.outcomes.iter().filter(|o| o.feasible()).count()
    }
}

/// Copy of the data tables (the library itself is not `Clone`).
pub fn library_snapshot(lib: &Library) -> Library {
    Library {
        materials: lib.materials.clone(),
        cells: lib.cells.clone(),
        packs: lib.packs.clone(),
        db_info: lib.db_info.clone(),
    }
}

/// Number of grid points the job would evaluate, or why it cannot run.
pub fn check(job: &Job) -> Result<usize, SweepError> {
    let fam = Family::of(job.base.drone_type).ok_or(SweepError::Unsupported)?;
    let n = job.space.size(fam);
    if n == 0 {
        return Err(SweepError::Empty);
    }
    if n > MAX_GRID {
        return Err(SweepError::TooLarge(n));
    }
    Ok(n)
}

/// Run the sweep. `progress` counts evaluated candidates.
pub fn run(
    job: &Job,
    progress: &AtomicUsize,
    cancel: &AtomicBool,
) -> Result<SweepResult, SweepError> {
    let start = Instant::now();
    check(job)?;
    let fam = Family::of(job.base.drone_type).ok_or(SweepError::Unsupported)?;
    let grid = job.space.enumerate(fam);
    let n = grid.len();
    let threads = std::thread::available_parallelism()
        .map(|t| t.get())
        .unwrap_or(1)
        .clamp(1, 8)
        .min(n.max(1));
    let next = AtomicUsize::new(0);
    let mut slots: Vec<Option<Outcome>> = vec![None; n];
    std::thread::scope(|s| {
        let handles: Vec<_> = (0..threads)
            .map(|_| {
                s.spawn(|| {
                    let mut local = Vec::new();
                    loop {
                        if cancel.load(Ordering::Relaxed) {
                            break;
                        }
                        let i = next.fetch_add(1, Ordering::Relaxed);
                        if i >= n {
                            break;
                        }
                        let (idx, d) = &grid[i];
                        let o =
                            evaluate_design(&job.base, &job.req, d, *idx, &job.prices, &job.lib);
                        local.push((i, o));
                        progress.fetch_add(1, Ordering::Relaxed);
                    }
                    local
                })
            })
            .collect();
        for h in handles {
            if let Ok(local) = h.join() {
                for (i, o) in local {
                    slots[i] = Some(o);
                }
            }
        }
    });
    let cancelled = cancel.load(Ordering::Relaxed);
    let outcomes: Vec<Outcome> = slots.into_iter().flatten().collect();
    let index = outcomes
        .iter()
        .enumerate()
        .map(|(i, o)| (o.idx, i))
        .collect();
    let front = pareto::front(&outcomes);
    let picks = pareto::picks(&outcomes, &front);
    let baseline = baseline(&job.base, &job.req, &job.prices, &job.lib);
    Ok(SweepResult {
        family: fam,
        outcomes,
        index,
        baseline,
        front,
        picks,
        req: job.req.clone(),
        cancelled,
        elapsed_s: start.elapsed().as_secs_f64(),
    })
}
