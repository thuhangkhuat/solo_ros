//! Rust port of the upstream parametric NMPC (`motion_planning_MPC/mpc_problem.py`).
//!
//! The NLP (variables, constraint rows and bounds, cost, exact derivatives, sparsity) is
//! built and evaluated here; it is solved by the IPOPT library that ships with the CasADi
//! wheel, with the options and success rule of CasADi's ipopt plugin. The Python adapter
//! (`src/uav3d/mpc_rust.py`) loads this library through the C ABI below.
//!
//! The exported functions take raw pointers by design (C ABI); their only caller is the
//! ctypes wrapper, which passes arrays of the sizes documented on each function.
#![allow(clippy::not_unsafe_ptr_arg_deref)]
// Index loops mirror the X[k], U[k] notation of mpc_problem.py.
#![allow(clippy::needless_range_loop)]
#[cfg(feature = "ipopt-c")]
pub mod ipopt;
pub mod native;
pub mod problem;
pub mod solver;

use problem::{MpcConfig, Problem};
use solver::{OptValue, SolveArgs, Solver};
use std::ffi::{CStr, CString};
use std::os::raw::{c_char, c_int};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::ptr;
use std::slice;

pub struct Handle {
    solver: Solver,
    error: CString,
}

impl Handle {
    fn fail(&mut self, msg: impl Into<String>) -> c_int {
        self.error = CString::new(msg.into().replace('\0', " ")).unwrap();
        -1
    }
}

/// Per-solve inputs; arrays are row-major float64. Null pointers with length 0 are allowed.
#[repr(C)]
pub struct SolveInput {
    pub x0: *const f64,     // 6
    pub a_hard: *const f64, // n_hard x 2
    pub b_hard: *const f64, // n_hard
    pub n_hard: c_int,
    pub a_cost: *const f64,
    pub b_cost: *const f64,
    pub n_cost: c_int,
    pub use_corr_cost: c_int,
    pub others: *const f64, // n_others x (H+1) x 2
    pub nb_flags: *const f64,
    pub n_flags: c_int,
    pub tgt_rows: c_int, // 1 (fixed point) or H+1
    pub tgt: *const f64,
    pub slot: *const f64,
    pub slot_rows: c_int,
    pub has_backup_init: c_int,
    pub w_search: f64,
    pub w_slot: f64,
    pub leader: f64,
    pub s_ref: f64,
    pub w_tra: f64,
    pub ref_: *const f64,     // 2
    pub trk_goal: *const f64, // 2
    pub x_init: *const f64,   // (H+1) x 6
    pub u_init: *const f64,   // H x 2
    pub xb_init: *const f64,  // (Hb+1) x 6, used if has_backup_init
    pub ub_init: *const f64,  // Hb x 2
}

#[repr(C)]
pub struct SolveOutput {
    pub x: *mut f64,  // (H+1) x 6
    pub u: *mut f64,  // H x 2
    pub xb: *mut f64, // (Hb+1) x 6
    pub ub: *mut f64, // Hb x 2
    pub status: c_int,
    pub success: c_int,
    pub iter_count: c_int,
    pub _reserved: c_int,
    pub obj: f64,
    pub ipopt_s: f64,
    pub eval_s: f64,
}

unsafe fn sl<'a>(p: *const f64, n: usize) -> &'a [f64] {
    if n == 0 || p.is_null() {
        &[]
    } else {
        slice::from_raw_parts(p, n)
    }
}

unsafe fn args_from<'a>(s: &Solver, i: &'a SolveInput) -> SolveArgs<'a> {
    let l = &s.prob.l;
    let (h, hb) = (l.h, l.hb);
    let bk = i.has_backup_init != 0 && hb > 0;
    SolveArgs {
        x0: sl(i.x0, 6),
        a_hard: sl(i.a_hard, 2 * i.n_hard.max(0) as usize),
        b_hard: sl(i.b_hard, i.n_hard.max(0) as usize),
        a_cost: sl(i.a_cost, 2 * i.n_cost.max(0) as usize),
        b_cost: sl(i.b_cost, i.n_cost.max(0) as usize),
        use_corr_cost: i.use_corr_cost != 0,
        others: sl(i.others, l.no * (h + 1) * 2),
        nb_flags: sl(i.nb_flags, i.n_flags.max(0) as usize),
        tgt: sl(i.tgt, 2 * i.tgt_rows.max(0) as usize),
        w_search: i.w_search,
        slot: sl(i.slot, 2 * i.slot_rows.max(0) as usize),
        w_slot: i.w_slot,
        leader: i.leader,
        ref_: sl(i.ref_, 2),
        trk_goal: sl(i.trk_goal, 2),
        s_ref: i.s_ref,
        w_tra: i.w_tra,
        x_init: sl(i.x_init, 6 * (h + 1)),
        u_init: sl(i.u_init, 2 * h),
        xb_init: if bk {
            Some(sl(i.xb_init, 6 * (hb + 1)))
        } else {
            None
        },
        ub_init: if bk {
            Some(sl(i.ub_init, 2 * hb))
        } else {
            None
        },
    }
}

fn guard<T>(f: impl FnOnce() -> T, fallback: T) -> T {
    catch_unwind(AssertUnwindSafe(f)).unwrap_or(fallback)
}

#[no_mangle]
pub extern "C" fn uav3d_mpc_abi_version() -> c_int {
    1
}

#[no_mangle]
pub extern "C" fn uav3d_mpc_config_size() -> c_int {
    std::mem::size_of::<MpcConfig>() as c_int
}

#[no_mangle]
pub extern "C" fn uav3d_mpc_new(cfg: *const MpcConfig) -> *mut Handle {
    guard(
        || {
            let cfg = unsafe { *cfg };
            match Problem::new(cfg) {
                Ok(p) => Box::into_raw(Box::new(Handle {
                    solver: Solver::new(p),
                    error: CString::default(),
                })),
                Err(_) => ptr::null_mut(),
            }
        },
        ptr::null_mut(),
    )
}

#[no_mangle]
pub extern "C" fn uav3d_mpc_free(h: *mut Handle) {
    if !h.is_null() {
        unsafe { drop(Box::from_raw(h)) };
    }
}

#[no_mangle]
pub extern "C" fn uav3d_mpc_last_error(h: *const Handle) -> *const c_char {
    unsafe { (*h).error.as_ptr() }
}

/// out[0..4] = nx, ng, nnz(Jacobian), nnz(upper-triangular Hessian)
#[no_mangle]
pub extern "C" fn uav3d_mpc_dims(h: *const Handle, out: *mut i64) {
    let p = unsafe { &(*h).solver.prob };
    let d = [
        p.nx() as i64,
        p.ng() as i64,
        p.jac_row.len() as i64,
        p.hess_row.len() as i64,
    ];
    unsafe { slice::from_raw_parts_mut(out, 4).copy_from_slice(&d) };
}

/// kind: 0 = integer, 1 = number, 2 = string. Checked against IPOPT's registered options.
#[no_mangle]
pub extern "C" fn uav3d_mpc_add_option(
    h: *mut Handle,
    name: *const c_char,
    kind: c_int,
    num: f64,
    text: *const c_char,
) -> c_int {
    let h = unsafe { &mut *h };
    let key = unsafe { CStr::from_ptr(name) }.to_owned();
    let value = match kind {
        0 => OptValue::Int(num as i32),
        1 => OptValue::Num(num),
        2 => OptValue::Str(unsafe { CStr::from_ptr(text) }.to_owned()),
        _ => return h.fail("unknown option kind"),
    };
    h.solver.options.retain(|(k, _)| *k != key);
    h.solver.options.push((key, value));
    0
}

/// Select the NLP engine: 0 = IPOPT library (default), 1 = ripopt + rmumps (pure Rust),
/// 2 = ripopt + the real MUMPS (only when built with the `mumps-ref` feature).
#[no_mangle]
pub extern "C" fn uav3d_mpc_set_engine(h: *mut Handle, code: c_int) -> c_int {
    use native::LinSolver;
    use solver::Engine;
    let h = unsafe { &mut *h };
    h.solver.engine = match code {
        #[cfg(feature = "ipopt-c")]
        0 => Engine::Ipopt,
        #[cfg(not(feature = "ipopt-c"))]
        0 => return h.fail("engine 0 needs the `ipopt-c` cargo feature"),
        1 => Engine::Ripopt(LinSolver::Rust),
        _ => return h.fail("unknown engine code"),
    };
    0
}

/// Set the parameters from `inp` (as `_solve` does) without solving; for tests.
#[no_mangle]
pub extern "C" fn uav3d_mpc_set_params(h: *mut Handle, inp: *const SolveInput) -> c_int {
    let h = unsafe { &mut *h };
    let r = guard(
        || {
            let args = unsafe { args_from(&h.solver, &*inp) };
            h.solver
                .params_from(&args)
                .map(|p| h.solver.prob.set_params(p))
        },
        Err("panic while setting parameters".into()),
    );
    match r {
        Ok(()) => 0,
        Err(e) => h.fail(e),
    }
}

/// The IPOPT starting point for `inp` (as `_solve` sets it); for tests.
#[no_mangle]
pub extern "C" fn uav3d_mpc_initial_point(
    h: *mut Handle,
    inp: *const SolveInput,
    x: *mut f64,
) -> c_int {
    if uav3d_mpc_set_params(h, inp) != 0 {
        return -1;
    }
    let h = unsafe { &mut *h };
    let args = unsafe { args_from(&h.solver, &*inp) };
    let v = h
        .solver
        .prob
        .initial_point(args.x_init, args.u_init, args.xb_init, args.ub_init);
    unsafe { slice::from_raw_parts_mut(x, v.len()).copy_from_slice(&v) };
    0
}

#[no_mangle]
pub extern "C" fn uav3d_mpc_bounds(h: *const Handle, lbg: *mut f64, ubg: *mut f64) {
    let p = unsafe { &(*h).solver.prob };
    unsafe {
        slice::from_raw_parts_mut(lbg, p.ng()).copy_from_slice(&p.lbg);
        slice::from_raw_parts_mut(ubg, p.ng()).copy_from_slice(&p.ubg);
    }
}

#[no_mangle]
pub extern "C" fn uav3d_mpc_structure(
    h: *const Handle,
    jr: *mut i32,
    jc: *mut i32,
    hr: *mut i32,
    hc: *mut i32,
) {
    let p = unsafe { &(*h).solver.prob };
    unsafe {
        slice::from_raw_parts_mut(jr, p.jac_row.len()).copy_from_slice(&p.jac_row);
        slice::from_raw_parts_mut(jc, p.jac_col.len()).copy_from_slice(&p.jac_col);
        slice::from_raw_parts_mut(hr, p.hess_row.len()).copy_from_slice(&p.hess_row);
        slice::from_raw_parts_mut(hc, p.hess_col.len()).copy_from_slice(&p.hess_col);
    }
}

/// Evaluate f, g, grad f, Jacobian and Lagrangian Hessian values at x with the current params.
#[no_mangle]
pub extern "C" fn uav3d_mpc_eval(
    h: *const Handle,
    x: *const f64,
    sigma: f64,
    lam: *const f64,
    f: *mut f64,
    g: *mut f64,
    grad: *mut f64,
    jac: *mut f64,
    hess: *mut f64,
) {
    let p = unsafe { &(*h).solver.prob };
    let (nx, ng) = (p.nx(), p.ng());
    unsafe {
        let x = slice::from_raw_parts(x, nx);
        *f = p.eval_f(x);
        p.eval_g(x, slice::from_raw_parts_mut(g, ng));
        p.eval_grad_f(x, slice::from_raw_parts_mut(grad, nx));
        p.eval_jac_g(x, slice::from_raw_parts_mut(jac, p.jac_row.len()));
        let mut s = p.scratch();
        p.eval_h(
            x,
            sigma,
            slice::from_raw_parts(lam, ng),
            slice::from_raw_parts_mut(hess, p.hess_row.len()),
            &mut s,
        );
    }
}

/// Solve one MPC step. Returns 0 if IPOPT ran (see out.success / out.status), -1 on bad input.
#[no_mangle]
pub extern "C" fn uav3d_mpc_solve(
    h: *mut Handle,
    inp: *const SolveInput,
    out: *mut SolveOutput,
) -> c_int {
    let h = unsafe { &mut *h };
    let r = guard(
        || {
            let args = unsafe { args_from(&h.solver, &*inp) };
            h.solver.solve(&args)
        },
        Err("panic inside the Rust MPC solve".into()),
    );
    match r {
        Ok(res) => {
            let o = unsafe { &mut *out };
            let l = &h.solver.prob.l;
            unsafe {
                h.solver.prob.unpack(
                    &res.x,
                    slice::from_raw_parts_mut(o.x, 6 * (l.h + 1)),
                    slice::from_raw_parts_mut(o.u, 2 * l.h),
                    if l.hb > 0 {
                        slice::from_raw_parts_mut(o.xb, 6 * (l.hb + 1))
                    } else {
                        &mut []
                    },
                    if l.hb > 0 {
                        slice::from_raw_parts_mut(o.ub, 2 * l.hb)
                    } else {
                        &mut []
                    },
                );
            }
            o.status = res.status;
            o.success = res.success as c_int;
            o.iter_count = res.iter_count;
            o.obj = res.obj;
            o.ipopt_s = res.ipopt_s;
            o.eval_s = res.eval_s;
            0
        }
        Err(e) => h.fail(e),
    }
}
