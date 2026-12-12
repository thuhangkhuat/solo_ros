//! Solve the MPC NLP with `ripopt` (the Rust port of IPOPT) instead of the IPOPT C library.
//! The linear solver is either `rmumps` (Rust port of MUMPS, the default) or, with the
//! `mumps-ref` cargo feature, the real MUMPS from the CasADi wheel (validation only).
use crate::problem::{Problem, Scratch};
use crate::solver::{OptValue, SolveResult};
use ripopt::{LinearSolver, MumpsInterface, Options, SolverReturn, Tnlp};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::time::Instant;

/// `rmumps` behind ripopt's MUMPS interface.
pub struct RustMumps(pub rmumps::Mumps);

impl ripopt::MumpsBackend for RustMumps {
    fn set_structure(&mut self, n: usize, irn: &[i32], jcn: &[i32]) {
        self.0.set_structure(n, irn, jcn)
    }
    fn analyze(&mut self, a: &[f64], pivtol: f64) -> i32 {
        self.0.analyze(a, pivtol)
    }
    fn factor(&mut self, a: &[f64]) -> (i32, i32) {
        self.0.factor(a)
    }
    fn solve(&mut self, rhs: &mut [f64]) -> i32 {
        self.0.solve(rhs)
    }
}

/// Which sparse LDL^T factorization ripopt uses.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LinSolver {
    /// pure-Rust port of MUMPS 5.8.2 (crate `rmumps`)
    Rust,
}

struct ProblemTnlp<'a> {
    prob: &'a Problem,
    scratch: Scratch,
    x_start: &'a [f64],
    eval_s: f64,
    iters: i32,
}

impl ProblemTnlp<'_> {
    fn timed(&mut self, f: impl FnOnce(&Problem, &mut Scratch)) -> bool {
        let t = Instant::now();
        let prob = self.prob;
        let ok = catch_unwind(AssertUnwindSafe(|| f(prob, &mut self.scratch))).is_ok();
        self.eval_s += t.elapsed().as_secs_f64();
        ok
    }
}

impl Tnlp for ProblemTnlp<'_> {
    fn sizes(&self) -> (usize, usize, usize, usize) {
        (self.prob.nx(), self.prob.ng(), self.prob.jac_row.len(), self.prob.hess_row.len())
    }
    fn bounds(&self, x_l: &mut [f64], x_u: &mut [f64], g_l: &mut [f64], g_u: &mut [f64]) {
        // CasADi passes lbx = -inf, ubx = +inf for this problem
        x_l.iter_mut().for_each(|v| *v = -1e19);
        x_u.iter_mut().for_each(|v| *v = 1e19);
        g_l.copy_from_slice(&self.prob.lbg);
        g_u.copy_from_slice(&self.prob.ubg);
    }
    fn starting_point(&self, x: &mut [f64]) {
        x.copy_from_slice(self.x_start);
    }
    fn eval_f(&mut self, x: &[f64]) -> Option<f64> {
        let mut f = f64::NAN;
        let ok = self.timed(|p, _| f = p.eval_f(x));
        ok.then_some(f)
    }
    fn eval_grad_f(&mut self, x: &[f64], g: &mut [f64]) -> bool {
        self.timed(|p, _| p.eval_grad_f(x, g))
    }
    fn eval_g(&mut self, x: &[f64], g: &mut [f64]) -> bool {
        self.timed(|p, _| p.eval_g(x, g))
    }
    fn jac_structure(&self, rows: &mut [usize], cols: &mut [usize]) {
        for k in 0..rows.len() {
            rows[k] = self.prob.jac_row[k] as usize;
            cols[k] = self.prob.jac_col[k] as usize;
        }
    }
    fn eval_jac_g(&mut self, x: &[f64], vals: &mut [f64]) -> bool {
        self.timed(|p, _| p.eval_jac_g(x, vals))
    }
    fn hess_structure(&self, rows: &mut [usize], cols: &mut [usize]) {
        for k in 0..rows.len() {
            rows[k] = self.prob.hess_row[k] as usize;
            cols[k] = self.prob.hess_col[k] as usize;
        }
    }
    fn eval_h(&mut self, x: &[f64], obj_factor: f64, lambda: &[f64], vals: &mut [f64]) -> bool {
        self.timed(|p, s| p.eval_h(x, obj_factor, lambda, vals, s))
    }
    fn intermediate(&mut self, _mode: i32, iter: i32, _obj: f64, _pr: f64, _du: f64, _mu: f64) -> bool {
        self.iters = iter;
        true
    }
}

/// IPOPT options as CasADi passes them, mapped onto ripopt. Output-only options are
/// accepted and ignored; anything that would change the algorithm and is not ported is an
/// error, so a run never silently differs from the IPOPT configuration.
pub fn ripopt_options(opts: &[(std::ffi::CString, OptValue)]) -> Result<Options, String> {
    let mut o = Options::default();
    for (k, v) in opts {
        let key = k.to_string_lossy();
        let num = match v {
            OptValue::Int(i) => Some(*i as f64),
            OptValue::Num(f) => Some(*f),
            OptValue::Str(_) => None,
        };
        let s = match v {
            OptValue::Str(s) => Some(s.to_string_lossy().into_owned()),
            _ => None,
        };
        let need = || num.ok_or_else(|| format!("option {key} needs a number"));
        match key.as_ref() {
            "tol" => o.tol = need()?,
            "max_iter" => o.max_iter = need()? as i32,
            "max_cpu_time" => o.max_cpu_time = need()?,
            "max_wall_time" => o.max_cpu_time = o.max_cpu_time.min(need()?),
            "acceptable_tol" => o.acceptable_tol = need()?,
            "acceptable_iter" => o.acceptable_iter = need()? as i32,
            "acceptable_constr_viol_tol" => o.acceptable_constr_viol_tol = need()?,
            "acceptable_dual_inf_tol" => o.acceptable_dual_inf_tol = need()?,
            "acceptable_compl_inf_tol" => o.acceptable_compl_inf_tol = need()?,
            "acceptable_obj_change_tol" => o.acceptable_obj_change_tol = need()?,
            "constr_viol_tol" => {
                o.constr_viol_tol = need()?;
                o.nlp.constr_viol_tol = o.constr_viol_tol;
            }
            "dual_inf_tol" => o.dual_inf_tol = need()?,
            "compl_inf_tol" => o.compl_inf_tol = need()?,
            "mu_init" => o.mu_init = need()?,
            "bound_relax_factor" => o.nlp.bound_relax_factor = need()?,
            "print_level" | "print_time" | "sb" | "file_print_level" | "print_user_options" => {}
            "linear_solver" if s.as_deref() == Some("mumps") => {}
            "hessian_approximation" if s.as_deref() == Some("exact") => {}
            "mu_strategy" if s.as_deref() == Some("monotone") => {}
            _ => return Err(format!("IPOPT option {key} is not supported by the ripopt engine")),
        }
    }
    Ok(o)
}

fn make_linear_solver(kind: LinSolver, o: &Options) -> Result<Box<dyn LinearSolver>, String> {
    match kind {
        LinSolver::Rust => Ok(Box::new(MumpsInterface::new(RustMumps(rmumps::Mumps::new()), o.mumps_pivtol, o.mumps_pivtolmax))),
    }
}

/// Run ripopt from `x` with the problem's current parameters (x is overwritten).
pub fn solve_native(prob: &Problem, opts: &[(std::ffi::CString, OptValue)], kind: LinSolver, x: &mut Vec<f64>) -> Result<SolveResult, String> {
    let t0 = Instant::now();
    let o = ripopt_options(opts)?;
    let ls = make_linear_solver(kind, &o)?;
    let start = x.clone();
    let tnlp = ProblemTnlp { prob, scratch: prob.scratch(), x_start: &start, eval_s: 0.0, iters: 0 };
    let (out, tnlp) = ripopt::solve(tnlp, o, ls)?;
    let (code, _) = out.status.app_status();
    x.copy_from_slice(&out.x);
    Ok(SolveResult {
        x: x.clone(),
        status: code,
        success: matches!(out.status, SolverReturn::Success | SolverReturn::StopAtAcceptablePoint | SolverReturn::FeasiblePointFound),
        iter_count: out.iter_count,
        obj: out.obj,
        ipopt_s: t0.elapsed().as_secs_f64(),
        eval_s: tnlp.eval_s,
    })
}
