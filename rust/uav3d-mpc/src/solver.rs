//! IPOPT driver: the same options and success rule as CasADi's ipopt plugin.
#[cfg(feature = "ipopt-c")]
use crate::ipopt::*;
use crate::problem::{Params, Problem, BIG};
#[cfg(feature = "ipopt-c")]
use crate::problem::Scratch;
use std::ffi::CString;
#[cfg(feature = "ipopt-c")]
use std::panic::{catch_unwind, AssertUnwindSafe};
#[cfg(feature = "ipopt-c")]
use std::time::Instant;

#[derive(Clone, Debug)]
pub enum OptValue {
    Int(i32),
    Num(f64),
    Str(CString),
}

pub struct SolveResult {
    pub x: Vec<f64>,
    pub status: i32,
    pub success: bool,
    pub iter_count: i32,
    pub obj: f64,
    /// wall time inside IpoptSolve (problem setup + iterations + callbacks)
    pub ipopt_s: f64,
    /// wall time inside the Rust NLP callbacks (f, grad f, g, Jacobian, Hessian)
    pub eval_s: f64,
}

/// Raw per-solve inputs (the arguments of `MPCProblem._solve`).
pub struct SolveArgs<'a> {
    pub x0: &'a [f64],
    pub a_hard: &'a [f64],
    pub b_hard: &'a [f64],
    pub a_cost: &'a [f64],
    pub b_cost: &'a [f64],
    pub use_corr_cost: bool,
    pub others: &'a [f64],
    pub nb_flags: &'a [f64],
    pub tgt: &'a [f64],
    pub w_search: f64,
    pub slot: &'a [f64],
    pub w_slot: f64,
    pub leader: f64,
    pub ref_: &'a [f64],
    pub trk_goal: &'a [f64],
    pub s_ref: f64,
    pub w_tra: f64,
    pub x_init: &'a [f64],
    pub u_init: &'a [f64],
    pub xb_init: Option<&'a [f64]>,
    pub ub_init: Option<&'a [f64]>,
}

/// Which NLP solver runs the MPC.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Engine {
    /// the IPOPT C++ library from the CasADi wheel (with its MUMPS)
    Ipopt,
    /// `ripopt`, the Rust port of IPOPT, with the given sparse factorization
    Ripopt(crate::native::LinSolver),
}

pub struct Solver {
    pub prob: Problem,
    pub options: Vec<(CString, OptValue)>,
    pub engine: Engine,
}

#[cfg(feature = "ipopt-c")]
struct Ctx {
    prob: *const Problem,
    scratch: Scratch,
    iters: i32,
    eval_s: f64,
}

#[cfg(feature = "ipopt-c")]
#[inline]
unsafe fn ctx<'a>(ud: UserDataPtr) -> &'a mut Ctx {
    &mut *(ud as *mut Ctx)
}

#[cfg(feature = "ipopt-c")]
fn timed(c: &mut Ctx, f: impl FnOnce(&Problem, &mut Scratch)) -> bool {
    let t = Instant::now();
    let prob = unsafe { &*c.prob };
    let ok = catch_unwind(AssertUnwindSafe(|| f(prob, &mut c.scratch))).is_ok();
    c.eval_s += t.elapsed().as_secs_f64();
    ok
}

#[cfg(feature = "ipopt-c")]
extern "C" fn cb_f(n: ipindex, x: *mut f64, _new: bool, obj: *mut f64, ud: UserDataPtr) -> bool {
    let c = unsafe { ctx(ud) };
    timed(c, |p, _| unsafe {
        *obj = p.eval_f(std::slice::from_raw_parts(x, n as usize));
    })
}

#[cfg(feature = "ipopt-c")]
extern "C" fn cb_grad_f(n: ipindex, x: *mut f64, _new: bool, g: *mut f64, ud: UserDataPtr) -> bool {
    let c = unsafe { ctx(ud) };
    timed(c, |p, _| unsafe {
        p.eval_grad_f(
            std::slice::from_raw_parts(x, n as usize),
            std::slice::from_raw_parts_mut(g, n as usize),
        );
    })
}

#[cfg(feature = "ipopt-c")]
extern "C" fn cb_g(
    n: ipindex,
    x: *mut f64,
    _new: bool,
    m: ipindex,
    g: *mut f64,
    ud: UserDataPtr,
) -> bool {
    let c = unsafe { ctx(ud) };
    timed(c, |p, _| unsafe {
        p.eval_g(
            std::slice::from_raw_parts(x, n as usize),
            std::slice::from_raw_parts_mut(g, m as usize),
        );
    })
}

#[cfg(feature = "ipopt-c")]
extern "C" fn cb_jac_g(
    n: ipindex,
    x: *mut f64,
    _new: bool,
    _m: ipindex,
    nele: ipindex,
    irow: *mut ipindex,
    jcol: *mut ipindex,
    vals: *mut f64,
    ud: UserDataPtr,
) -> bool {
    let c = unsafe { ctx(ud) };
    timed(c, |p, _| unsafe {
        let ne = nele as usize;
        if vals.is_null() {
            std::slice::from_raw_parts_mut(irow, ne).copy_from_slice(&p.jac_row);
            std::slice::from_raw_parts_mut(jcol, ne).copy_from_slice(&p.jac_col);
        } else {
            p.eval_jac_g(
                std::slice::from_raw_parts(x, n as usize),
                std::slice::from_raw_parts_mut(vals, ne),
            );
        }
    })
}

#[cfg(feature = "ipopt-c")]
extern "C" fn cb_h(
    n: ipindex,
    x: *mut f64,
    _new_x: bool,
    sigma: f64,
    m: ipindex,
    lam: *mut f64,
    _new_lam: bool,
    nele: ipindex,
    irow: *mut ipindex,
    jcol: *mut ipindex,
    vals: *mut f64,
    ud: UserDataPtr,
) -> bool {
    let c = unsafe { ctx(ud) };
    timed(c, |p, s| unsafe {
        let ne = nele as usize;
        if vals.is_null() {
            std::slice::from_raw_parts_mut(irow, ne).copy_from_slice(&p.hess_row);
            std::slice::from_raw_parts_mut(jcol, ne).copy_from_slice(&p.hess_col);
        } else {
            p.eval_h(
                std::slice::from_raw_parts(x, n as usize),
                sigma,
                std::slice::from_raw_parts(lam, m as usize),
                std::slice::from_raw_parts_mut(vals, ne),
                s,
            );
        }
    })
}

#[cfg(feature = "ipopt-c")]
extern "C" fn cb_iter(
    _mode: ipindex,
    iter: ipindex,
    _obj: f64,
    _pr: f64,
    _du: f64,
    _mu: f64,
    _dn: f64,
    _reg: f64,
    _adu: f64,
    _apr: f64,
    _ls: ipindex,
    ud: UserDataPtr,
) -> bool {
    let c = unsafe { ctx(ud) };
    c.iters = iter;
    true
}

impl Solver {
    pub fn new(prob: Problem) -> Self {
        #[cfg(feature = "ipopt-c")]
        let engine = Engine::Ipopt;
        #[cfg(not(feature = "ipopt-c"))]
        let engine = Engine::Ripopt(crate::native::LinSolver::Rust);
        Solver {
            prob,
            options: Vec::new(),
            engine,
        }
    }

    /// Port of the argument handling in `MPCProblem._solve` (padding, corr_relax, broadcasts).
    pub fn params_from(&self, a: &SolveArgs) -> Result<Params, String> {
        let l = &self.prob.l;
        let cfg = &self.prob.cfg;
        let mut p = Params::zeros(l);
        if a.x0.len() != 6 {
            return Err("x0 must have 6 entries".into());
        }
        p.x0.copy_from_slice(a.x0);
        let pad =
            |am: &[f64], bm: &[f64], ap: &mut Vec<f64>, bp: &mut Vec<f64>| -> Result<(), String> {
                if !am.len().is_multiple_of(2) || am.len() / 2 != bm.len() {
                    return Err(format!(
                        "A ({}) and b ({}) do not describe the same faces",
                        am.len(),
                        bm.len()
                    ));
                }
                if bm.len() > l.nf {
                    return Err(format!(
                        "{} corridor faces exceed the {} the MPC was built for",
                        bm.len(),
                        l.nf
                    ));
                }
                ap.iter_mut().for_each(|v| *v = 0.0);
                bp.iter_mut().for_each(|v| *v = BIG);
                ap[..am.len()].copy_from_slice(am);
                bp[..bm.len()].copy_from_slice(bm);
                Ok(())
            };
        pad(a.a_hard, a.b_hard, &mut p.a_hard, &mut p.b_hard)?;
        pad(a.a_cost, a.b_cost, &mut p.a_cost, &mut p.b_cost)?;
        let rc = cfg.corridor_margin;
        for f in 0..l.nf {
            let ax = p.a_hard[2 * f] * p.x0[0] + p.a_hard[2 * f + 1] * p.x0[1];
            p.corr_relax[f] = (ax - (p.b_hard[f] - rc)).max(0.0);
        }
        p.w_corr = if a.use_corr_cost { cfg.w_corridor } else { 0.0 };
        if a.others.len() != l.no * (l.h + 1) * 2 {
            return Err(format!(
                "others: expected {} values, got {}",
                l.no * (l.h + 1) * 2,
                a.others.len()
            ));
        }
        p.others.copy_from_slice(a.others);
        if a.nb_flags.len() > l.nsc {
            return Err("too many neighbour flags".into());
        }
        p.nb_flag[..a.nb_flags.len()].copy_from_slice(a.nb_flags);
        let broadcast = |src: &[f64], dst: &mut Vec<f64>, name: &str| -> Result<(), String> {
            if src.len() == 2 {
                for k in 0..=l.h {
                    dst[2 * k] = src[0];
                    dst[2 * k + 1] = src[1];
                }
            } else if src.len() == 2 * (l.h + 1) {
                dst.copy_from_slice(src);
            } else {
                return Err(format!(
                    "{name}: expected 2 or {} values, got {}",
                    2 * (l.h + 1),
                    src.len()
                ));
            }
            Ok(())
        };
        broadcast(a.tgt, &mut p.tgt, "tgt")?;
        broadcast(a.slot, &mut p.slot, "slot")?;
        p.w_search = a.w_search;
        p.w_slot = a.w_slot;
        p.leader = a.leader;
        if a.ref_.len() != 2 || a.trk_goal.len() != 2 {
            return Err("ref / trk_goal need 2 values".into());
        }
        p.ref_.copy_from_slice(a.ref_);
        p.trk_goal.copy_from_slice(a.trk_goal);
        p.s_ref = a.s_ref;
        p.w_tra = a.w_tra;
        p.w_view = if a.w_slot != 0.0 { 0.0 } else { cfg.w_view };
        if a.x_init.len() != 6 * (l.h + 1) || a.u_init.len() != 2 * l.h {
            return Err("X_init / U_init have the wrong size".into());
        }
        if l.hb > 0
            && (a.xb_init.is_some_and(|v| v.len() != 6 * (l.hb + 1))
                || a.ub_init.is_some_and(|v| v.len() != 2 * l.hb))
        {
            return Err("backup initial guess has the wrong size".into());
        }
        Ok(p)
    }

    pub fn solve(&mut self, args: &SolveArgs) -> Result<SolveResult, String> {
        let params = self.params_from(args)?;
        self.prob.set_params(params);
        let mut x = self
            .prob
            .initial_point(args.x_init, args.u_init, args.xb_init, args.ub_init);
        match self.engine {
            #[cfg(feature = "ipopt-c")]
            Engine::Ipopt => Ok(self.solve_from(&mut x)),
            #[cfg(not(feature = "ipopt-c"))]
            Engine::Ipopt => Err("built without the `ipopt-c` feature".into()),
            Engine::Ripopt(kind) => crate::native::solve_native(&self.prob, &self.options, kind, &mut x),
        }
    }

    /// Run IPOPT from `x` with the current parameters (x is overwritten by the final iterate).
    #[cfg(feature = "ipopt-c")]
    pub fn solve_from(&mut self, x: &mut Vec<f64>) -> SolveResult {
        let prob = &mut self.prob;
        let (n, m) = (prob.nx() as ipindex, prob.ng() as ipindex);
        let mut xl = vec![f64::NEG_INFINITY; n as usize];
        let mut xu = vec![f64::INFINITY; n as usize];
        let t0 = Instant::now();
        let mut c = Ctx {
            prob: prob as *const Problem,
            scratch: prob.scratch(),
            iters: 0,
            eval_s: 0.0,
        };
        let mut obj = f64::NAN;
        let status;
        unsafe {
            let ip = CreateIpoptProblem(
                n,
                xl.as_mut_ptr(),
                xu.as_mut_ptr(),
                m,
                prob.lbg.as_mut_ptr(),
                prob.ubg.as_mut_ptr(),
                prob.jac_row.len() as ipindex,
                prob.hess_row.len() as ipindex,
                0,
                cb_f,
                cb_g,
                cb_grad_f,
                cb_jac_g,
                cb_h,
            );
            assert!(!ip.is_null(), "CreateIpoptProblem failed");
            // CasADi falls back to MUMPS unless a linear solver is given; "sb" only hides the banner.
            let has_ls = self
                .options
                .iter()
                .any(|(k, _)| k.as_bytes() == b"linear_solver");
            if !has_ls {
                AddIpoptStrOption(ip, c"linear_solver".as_ptr(), c"mumps".as_ptr());
            }
            AddIpoptStrOption(ip, c"sb".as_ptr(), c"yes".as_ptr());
            for (k, v) in &self.options {
                let ok = match v {
                    OptValue::Int(i) => {
                        AddIpoptIntOption(ip, k.as_ptr(), *i)
                            || AddIpoptNumOption(ip, k.as_ptr(), *i as f64)
                    }
                    OptValue::Num(f) => {
                        AddIpoptNumOption(ip, k.as_ptr(), *f)
                            || (f.fract() == 0.0 && AddIpoptIntOption(ip, k.as_ptr(), *f as i32))
                    }
                    OptValue::Str(s) => AddIpoptStrOption(ip, k.as_ptr(), s.as_ptr()),
                };
                if !ok {
                    FreeIpoptProblem(ip);
                    panic!("IPOPT rejected option {:?}", k);
                }
            }
            SetIntermediateCallback(ip, cb_iter);
            status = IpoptSolve(
                ip,
                x.as_mut_ptr(),
                std::ptr::null_mut(),
                &mut obj,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                &mut c as *mut Ctx as UserDataPtr,
            );
            FreeIpoptProblem(ip);
        }
        SolveResult {
            x: x.clone(),
            status,
            success: casadi_success(status),
            iter_count: c.iters,
            obj,
            ipopt_s: t0.elapsed().as_secs_f64(),
            eval_s: c.eval_s,
        }
    }
}
