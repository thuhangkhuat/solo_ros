//! `ripopt`: a Rust port of the parts of IPOPT 3.14.19 that the upstream MPC uses
//! (exact Hessian, gradient-based NLP scaling, monotone barrier update, filter line search
//! with second-order corrections, watchdog and soft restoration, MinC_1Nrm restoration
//! phase, primal-dual full-space KKT solver with inertia correction and iterative
//! refinement). The sparse symmetric indefinite solver is pluggable ([`linsol`]).
pub mod alg;
pub mod kkt;
pub mod linsol;
pub mod nlp;
pub mod resto;
pub mod vec;

pub use alg::{Options, SolverReturn};
pub use linsol::{LinearSolver, MumpsBackend, MumpsInterface, SymStatus};
pub use nlp::Tnlp;

use std::cell::RefCell;
use std::rc::Rc;

#[derive(Debug, Clone)]
pub struct SolveOutput {
    pub x: Vec<f64>,
    pub status: SolverReturn,
    pub iter_count: i32,
    /// unscaled objective at the returned point (NaN if it cannot be evaluated)
    pub obj: f64,
    pub n_restorations: i32,
    pub n_factorizations: usize,
}

/// Solve a TNLP with IPOPT's algorithm. Returns the solver output and the TNLP back.
pub fn solve<T: Tnlp>(tnlp: T, o: Options, solver: Box<dyn LinearSolver>) -> Result<(SolveOutput, T), String> {
    let nlp = nlp::OrigNlp::new(tnlp, &o.nlp)?;
    let mut aug = kkt::StdAug::new(solver);
    aug.ensure_structure(&nlp.h_pat, &nlp.jc_pat, &nlp.jd_pat);
    let aug = Rc::new(RefCell::new(aug));
    let mut a = alg::Alg::new(nlp, o, aug.clone());
    let status = a.optimize();
    let x = match &a.curr {
        Some(c) => c.x.to_vec(),
        None => a.nlp.x_start.clone(),
    };
    let obj = match a.curr.clone() {
        Some(c) => a.nlp.f(&c.x).map(|f| f / a.nlp.df).unwrap_or(f64::NAN),
        None => f64::NAN,
    };
    let out = SolveOutput {
        x,
        status,
        iter_count: a.iter,
        obj,
        n_restorations: a.n_restorations,
        n_factorizations: aug.borrow().solver.n_factorizations(),
    };
    Ok((out, a.into_nlp().tnlp))
}
