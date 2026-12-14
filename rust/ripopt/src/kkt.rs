//! Augmented (KKT) system: port of StdAugSystemSolver (triplet assembly in IPOPT's block
//! order), AugRestoSystemSolver (restoration-phase reduction to the original-size system)
//! and PDPerturbationHandler.
use crate::linsol::{LinearSolver, SymStatus};
use crate::nlp::{Hess, Jac};
use crate::vec::*;
use std::rc::Rc;

/// Inputs of AugSystemSolver::Solve (original-size system).
pub struct AugArgs<'a> {
    pub w: Option<&'a SymHess>,
    pub w_factor: f64,
    pub d_x: Option<&'a TV>,
    pub delta_x: f64,
    pub d_s: Option<&'a TV>,
    pub delta_s: f64,
    pub jc: &'a ScaledJac,
    pub d_c: Option<&'a TV>,
    pub delta_c: f64,
    pub jd: &'a ScaledJac,
    pub d_d: Option<&'a TV>,
    pub delta_d: f64,
}

#[derive(PartialEq, Clone, Debug)]
struct Signature {
    w: u64,
    w_factor: u64,
    d_x: u64,
    delta_x: u64,
    d_s: u64,
    delta_s: u64,
    jc: u64,
    d_c: u64,
    delta_c: u64,
    jd: u64,
    d_d: u64,
    delta_d: u64,
}

/// StdAugSystemSolver + TSymLinearSolver (triplet format, no extra scaling).
pub struct StdAug {
    pub solver: Box<dyn LinearSolver>,
    nx: usize,
    ns: usize,
    nc: usize,
    nd: usize,
    nnz_w: usize,
    nnz_jc: usize,
    nnz_jd: usize,
    have_structure: bool,
    sig: Option<Signature>,
    vals: Vec<f64>,
    new_matrix: bool,
}

impl StdAug {
    pub fn new(solver: Box<dyn LinearSolver>) -> Self {
        StdAug {
            solver,
            nx: 0,
            ns: 0,
            nc: 0,
            nd: 0,
            nnz_w: 0,
            nnz_jc: 0,
            nnz_jd: 0,
            have_structure: false,
            sig: None,
            vals: vec![],
            new_matrix: false,
        }
    }

    pub fn dim(&self) -> usize {
        self.nx + self.ns + self.nc + self.nd
    }

    fn init_structure(&mut self, w_pat: &Pattern, jc: &Pattern, jd: &Pattern) {
        let (nx, nc, nd) = (jc.ncols, jc.nrows, jd.nrows);
        let ns = nd;
        let mut irn: Vec<i32> = vec![];
        let mut jcn: Vec<i32> = vec![];
        let mut push = |i: usize, j: usize| {
            irn.push(i as i32 + 1);
            jcn.push(j as i32 + 1);
        };
        for k in 0..w_pat.nnz() {
            push(w_pat.rows[k], w_pat.cols[k]);
        }
        for i in 0..nx {
            push(i, i);
        }
        for i in 0..ns {
            push(nx + i, nx + i);
        }
        for k in 0..jc.nnz() {
            push(nx + ns + jc.rows[k], jc.cols[k]);
        }
        for i in 0..nc {
            push(nx + ns + i, nx + ns + i);
        }
        for k in 0..jd.nnz() {
            push(nx + ns + nc + jd.rows[k], jd.cols[k]);
        }
        for i in 0..nd {
            push(nx + ns + nc + i, nx + i);
        }
        for i in 0..nd {
            push(nx + ns + nc + i, nx + ns + nc + i);
        }
        self.nx = nx;
        self.ns = ns;
        self.nc = nc;
        self.nd = nd;
        self.nnz_w = w_pat.nnz();
        self.nnz_jc = jc.nnz();
        self.nnz_jd = jd.nnz();
        self.vals = vec![0.0; irn.len()];
        self.solver.set_structure(nx + ns + nc + nd, &irn, &jcn);
        self.have_structure = true;
    }

    /// Structure is fixed by the original problem's W, J_c, J_d patterns.
    pub fn ensure_structure(&mut self, w_pat: &Pattern, jc: &Pattern, jd: &Pattern) {
        if !self.have_structure {
            self.init_structure(w_pat, jc, jd);
        }
    }

    fn build_values(&mut self, a: &AugArgs) {
        let mut p = 0;
        // (0,0): W_factor*W, then diag(D_x + delta_x)
        match a.w {
            Some(w) if a.w_factor != 0.0 => {
                for k in 0..self.nnz_w {
                    self.vals[p + k] = if a.w_factor == 1.0 { w.vals[k] } else { w.vals[k] * a.w_factor };
                }
            }
            _ => self.vals[p..p + self.nnz_w].iter_mut().for_each(|v| *v = 0.0),
        }
        p += self.nnz_w;
        let diag = |out: &mut [f64], d: Option<&TV>, delta: f64, neg: bool| {
            for i in 0..out.len() {
                out[i] = match d {
                    Some(d) => {
                        if delta == 0.0 {
                            d[i]
                        } else if neg {
                            d[i] + (-delta)
                        } else {
                            d[i] + delta
                        }
                    }
                    None => {
                        if neg {
                            -delta
                        } else {
                            delta
                        }
                    }
                };
            }
        };
        diag(&mut self.vals[p..p + self.nx], a.d_x, a.delta_x, false);
        p += self.nx;
        diag(&mut self.vals[p..p + self.ns], a.d_s, a.delta_s, false);
        p += self.ns;
        a.jc.fill_values(&mut self.vals[p..p + self.nnz_jc]);
        p += self.nnz_jc;
        diag(&mut self.vals[p..p + self.nc], a.d_c, a.delta_c, true);
        p += self.nc;
        a.jd.fill_values(&mut self.vals[p..p + self.nnz_jd]);
        p += self.nnz_jd;
        self.vals[p..p + self.nd].iter_mut().for_each(|v| *v = -1.0);
        p += self.nd;
        diag(&mut self.vals[p..p + self.nd], a.d_d, a.delta_d, true);
    }

    /// StdAugSystemSolver::Solve with one right-hand side [x; s; c; d] (overwritten by the solution).
    pub fn solve(&mut self, a: &AugArgs, rhs: &mut [f64], check_neg: bool, n_neg: i32) -> SymStatus {
        let sig = Signature {
            w: a.w.map_or(0, |w| w.tag),
            w_factor: a.w_factor.to_bits(),
            d_x: a.d_x.map_or(0, |v| v.tag()),
            delta_x: a.delta_x.to_bits(),
            d_s: a.d_s.map_or(0, |v| v.tag()),
            delta_s: a.delta_s.to_bits(),
            jc: a.jc.tag,
            d_c: a.d_c.map_or(0, |v| v.tag()),
            delta_c: a.delta_c.to_bits(),
            jd: a.jd.tag,
            d_d: a.d_d.map_or(0, |v| v.tag()),
            delta_d: a.delta_d.to_bits(),
        };
        if self.sig.as_ref() != Some(&sig) {
            self.build_values(a);
            self.sig = Some(sig);
            self.new_matrix = true;
        }
        let new_matrix = std::mem::replace(&mut self.new_matrix, false);
        let vals = std::mem::take(&mut self.vals);
        let r = self.solver.multi_solve(new_matrix, &vals, rhs, check_neg, n_neg);
        self.vals = vals;
        r
    }

    pub fn number_of_neg_evals(&self) -> i32 {
        self.solver.number_of_neg_evals()
    }
    pub fn increase_quality(&mut self) -> bool {
        self.solver.increase_quality()
    }
}

/// Small dependency cache as in AugRestoSystemSolver (results keep their tag while the
/// inputs are unchanged, so the original solver sees an unchanged matrix).
#[derive(Default)]
pub struct RestoAugCache {
    sig_n_c: Option<(Vec<u64>, Option<V>)>,
    sig_p_c: Option<(Vec<u64>, Option<V>)>,
    sig_n_d: Option<(Vec<u64>, Option<V>)>,
    sig_p_d: Option<(Vec<u64>, Option<V>)>,
    d_xr: Option<(Vec<u64>, V)>,
    d_cr: Option<(Vec<u64>, V)>,
    d_dr: Option<(Vec<u64>, V)>,
}

fn sigma_tilde_inv(cache: &mut Option<(Vec<u64>, Option<V>)>, sigma: Option<&[f64]>, sigma_tag: u64, delta_x: f64, len: usize) -> Option<V> {
    let key = vec![sigma_tag, delta_x.to_bits()];
    if let Some((k, v)) = cache {
        if *k == key {
            return v.clone();
        }
    }
    let r = if sigma.is_some() || delta_x != 0.0 {
        let v: Vec<f64> = match sigma {
            Some(s) => {
                if delta_x != 0.0 {
                    s.iter().map(|v| 1.0 / (v + delta_x)).collect()
                } else {
                    s.iter().map(|v| 1.0 / v).collect()
                }
            }
            None => vec![1.0 / delta_x; len],
        };
        Some(mk(v))
    } else {
        None
    };
    *cache = Some((key, r.clone()));
    r
}

/// Restoration-phase augmented system (AugRestoSystemSolver::Solve).
pub struct RestoAugArgs<'a> {
    pub w: &'a Hess,
    pub w_factor: f64,
    pub d_x: Option<&'a TV>,
    pub delta_x: f64,
    pub d_s: Option<&'a TV>,
    pub delta_s: f64,
    pub jc: &'a Jac,
    pub delta_c: f64,
    pub jd: &'a Jac,
    pub delta_d: f64,
}

#[allow(clippy::too_many_arguments)]
pub fn resto_aug_solve(
    aug: &mut StdAug,
    cache: &mut RestoAugCache,
    a: &RestoAugArgs,
    nx: usize,
    nc: usize,
    nd: usize,
    rhs: &mut [f64], // [x'(nx+2nc+2nd); s(nd); c(nc); d(nd)], overwritten by the solution
    check_neg: bool,
    n_neg: i32,
) -> SymStatus {
    let ntot = nx + 2 * nc + 2 * nd;
    let (o_nc, o_pc, o_nd, o_pd) = (nx, nx + nc, nx + 2 * nc, nx + 2 * nc + nd);
    let dx_tag = a.d_x.map_or(0, |v| v.tag());
    let dxs = a.d_x.map(|v| &v[..]);
    let sig_n_c = sigma_tilde_inv(&mut cache.sig_n_c, dxs.map(|v| &v[o_nc..o_nc + nc]), dx_tag, a.delta_x, nc);
    let sig_p_c = sigma_tilde_inv(&mut cache.sig_p_c, dxs.map(|v| &v[o_pc..o_pc + nc]), dx_tag, a.delta_x, nc);
    let sig_n_d = sigma_tilde_inv(&mut cache.sig_n_d, dxs.map(|v| &v[o_nd..o_nd + nd]), dx_tag, a.delta_x, nd);
    let sig_p_d = sigma_tilde_inv(&mut cache.sig_p_d, dxs.map(|v| &v[o_pd..o_pd + nd]), dx_tag, a.delta_x, nd);
    let (h_orig, orig_w_factor, factor, wr_d) = match a.w {
        Hess::Resto { h, factor, dr2, .. } => (h.clone(), a.w_factor, *factor, dr2.clone()),
        Hess::Orig(_) => panic!("restoration system needs the restoration Hessian"),
    };
    // D_xR = factor*wr_d + D_x0
    let key = vec![dx_tag, factor.to_bits(), wr_d.tag()];
    let d_xr = match &cache.d_xr {
        Some((k, v)) if *k == key => v.clone(),
        _ => {
            let mut r = vec![0.0; nx];
            match dxs {
                Some(d) => add_two(&mut r, factor, &wr_d, 1.0, &d[..nx], 0.0),
                None => add_two(&mut r, factor, &wr_d, 0.0, &wr_d, 0.0),
            }
            let v = mk(r);
            cache.d_xr = Some((key, v.clone()));
            v
        }
    };
    let tagof = |v: &Option<V>| v.as_ref().map_or(0, |x| x.tag());
    let key = vec![tagof(&sig_n_c), tagof(&sig_p_c)];
    let d_cr = match &cache.d_cr {
        Some((k, v)) if *k == key => Some(v.clone()),
        _ => {
            if sig_n_c.is_some() || sig_p_c.is_some() {
                let z = vec![0.0; nc];
                let (f1, v1): (f64, &[f64]) = match &sig_n_c {
                    Some(v) => (-1.0, v),
                    None => (0.0, &z),
                };
                let (f2, v2): (f64, &[f64]) = match &sig_p_c {
                    Some(v) => (-1.0, v),
                    None => (0.0, &z),
                };
                let mut r = vec![0.0; nc];
                add_two(&mut r, f1, v1, f2, v2, 0.0);
                let v = mk(r);
                cache.d_cr = Some((key, v.clone()));
                Some(v)
            } else {
                None
            }
        }
    };
    let key = vec![tagof(&sig_n_d), tagof(&sig_p_d)];
    let d_dr = match &cache.d_dr {
        Some((k, v)) if *k == key => Some(v.clone()),
        _ => {
            if sig_n_d.is_some() || sig_p_d.is_some() {
                let mut r = vec![0.0; nd];
                if let Some(v) = &sig_n_d {
                    for i in 0..nd {
                        r[i] += -1.0 * v[i];
                    }
                }
                if let Some(v) = &sig_p_d {
                    for i in 0..nd {
                        r[i] += -v[i];
                    }
                }
                let v = mk(r);
                cache.d_dr = Some((key, v.clone()));
                Some(v)
            } else {
                None
            }
        }
    };
    // reduced right-hand sides
    let (rx, rest) = rhs.split_at_mut(ntot);
    let (rs, rest) = rest.split_at_mut(nd);
    let (rc, rd) = rest.split_at_mut(nc);
    let rhs_nc = rx[o_nc..o_nc + nc].to_vec();
    let rhs_pc = rx[o_pc..o_pc + nc].to_vec();
    let rhs_nd = rx[o_nd..o_nd + nd].to_vec();
    let rhs_pd = rx[o_pd..o_pd + nd].to_vec();
    let mut rc_r = rc.to_vec();
    if let Some(v) = &sig_n_c {
        for i in 0..nc {
            rc_r[i] += -1.0 * (v[i] * rhs_nc[i]);
        }
    }
    if let Some(v) = &sig_p_c {
        for i in 0..nc {
            rc_r[i] += v[i] * rhs_pc[i];
        }
    }
    let mut rd_r = rd.to_vec();
    if let Some(v) = &sig_n_d {
        for i in 0..nd {
            rd_r[i] += -1.0 * (v[i] * rhs_nd[i]);
        }
    }
    if let Some(v) = &sig_p_d {
        for i in 0..nd {
            rd_r[i] += -1.0 * -1.0 * (v[i] * rhs_pd[i]);
        }
    }
    let mut red = Vec::with_capacity(nx + nd + nc + nd);
    red.extend_from_slice(&rx[..nx]);
    red.extend_from_slice(rs);
    red.extend_from_slice(&rc_r);
    red.extend_from_slice(&rd_r);
    let args = AugArgs {
        w: Some(&h_orig),
        w_factor: orig_w_factor,
        d_x: Some(&d_xr),
        delta_x: a.delta_x,
        d_s: a.d_s,
        delta_s: a.delta_s,
        jc: a.jc.orig(),
        d_c: d_cr.as_deref(),
        delta_c: a.delta_c,
        jd: a.jd.orig(),
        d_d: d_dr.as_deref(),
        delta_d: a.delta_d,
    };
    let st = aug.solve(&args, &mut red, check_neg, n_neg);
    if st == SymStatus::Success {
        let (sx, rest) = red.split_at(nx);
        let (ss, rest) = rest.split_at(nd);
        let (sc, sd) = rest.split_at(nc);
        rx[..nx].copy_from_slice(sx);
        for i in 0..nc {
            rx[o_nc + i] = match &sig_n_c {
                Some(v) => (rhs_nc[i] + -1.0 * sc[i]) * v[i],
                None => 0.0,
            };
            rx[o_pc + i] = match &sig_p_c {
                Some(v) => (rhs_pc[i] + sc[i]) * v[i],
                None => 0.0,
            };
        }
        for i in 0..nd {
            rx[o_nd + i] = match &sig_n_d {
                Some(v) => (-1.0 * sd[i] + rhs_nd[i]) * v[i],
                None => 0.0,
            };
            rx[o_pd + i] = match &sig_p_d {
                Some(v) => (sd[i] + rhs_pd[i]) * v[i],
                None => 0.0,
            };
        }
        rs.copy_from_slice(ss);
        rc.copy_from_slice(sc);
        rd.copy_from_slice(sd);
    }
    st
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Degen {
    NotYetDetermined,
    NotDegenerate,
    Degenerate,
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Test {
    NoTest,
    C0X0,
    Cgt0X0,
    C0Xgt0,
    Cgt0Xgt0,
}

/// PDPerturbationHandler (options: first_hessian_perturbation 1e-4, perturb_inc_fact_first 100,
/// perturb_inc_fact 8, perturb_dec_fact 1/3, jacobian_regularization 1e-8*mu^0.25, perturb_always_cd no).
pub struct Perturb {
    hess_degenerate: Degen,
    jac_degenerate: Degen,
    degen_iters: i32,
    test_status: Test,
    pub dx_curr: f64,
    pub ds_curr: f64,
    pub dc_curr: f64,
    pub dd_curr: f64,
    dx_last: f64,
    ds_last: f64,
    dc_last: f64,
    dd_last: f64,
    pub info: String,
}

const DELTA_XS_MAX: f64 = 1e20;
const DELTA_XS_MIN: f64 = 1e-20;
const DELTA_XS_FIRST_INC: f64 = 100.0;
const DELTA_XS_INC: f64 = 8.0;
const DELTA_XS_DEC: f64 = 1.0 / 3.0;
const DELTA_XS_INIT: f64 = 1e-4;
const DELTA_CD_VAL: f64 = 1e-8;
const DELTA_CD_EXP: f64 = 0.25;
const DEGEN_ITERS_MAX: i32 = 3;

impl Default for Perturb {
    fn default() -> Self {
        Perturb {
            hess_degenerate: Degen::NotYetDetermined,
            jac_degenerate: Degen::NotYetDetermined,
            degen_iters: 0,
            test_status: Test::NoTest,
            dx_curr: 0.0,
            ds_curr: 0.0,
            dc_curr: 0.0,
            dd_curr: 0.0,
            dx_last: 0.0,
            ds_last: 0.0,
            dc_last: 0.0,
            dd_last: 0.0,
            info: String::new(),
        }
    }
}

pub type Deltas = (f64, f64, f64, f64);

impl Perturb {
    fn delta_cd(mu: f64) -> f64 {
        DELTA_CD_VAL * mu.powf(DELTA_CD_EXP)
    }

    pub fn current(&self) -> Deltas {
        (self.dx_curr, self.ds_curr, self.dc_curr, self.dd_curr)
    }

    pub fn consider_new_system(&mut self, mu: f64) -> Option<Deltas> {
        self.finalize_test();
        if self.dx_curr > 0.0 {
            self.dx_last = self.dx_curr;
        }
        if self.ds_curr > 0.0 {
            self.ds_last = self.ds_curr;
        }
        if self.dc_curr > 0.0 {
            self.dc_last = self.dc_curr;
        }
        if self.dd_curr > 0.0 {
            self.dd_last = self.dd_curr;
        }
        self.test_status = if self.hess_degenerate == Degen::NotYetDetermined || self.jac_degenerate == Degen::NotYetDetermined {
            Test::C0X0
        } else {
            Test::NoTest
        };
        let dc = if self.jac_degenerate == Degen::Degenerate {
            self.info.push('l');
            Self::delta_cd(mu)
        } else {
            0.0
        };
        self.dc_curr = dc;
        self.dd_curr = dc;
        let mut d = (0.0, 0.0, dc, dc);
        if self.hess_degenerate == Degen::Degenerate {
            self.dx_curr = 0.0;
            self.ds_curr = 0.0;
            d = self.get_deltas_for_wrong_inertia()?;
        }
        self.dx_curr = d.0;
        self.ds_curr = d.1;
        self.dc_curr = d.2;
        self.dd_curr = d.3;
        Some(d)
    }

    pub fn perturb_for_singularity(&mut self, mu: f64) -> Option<Deltas> {
        if self.hess_degenerate == Degen::NotYetDetermined || self.jac_degenerate == Degen::NotYetDetermined {
            match self.test_status {
                Test::C0X0 => {
                    if self.jac_degenerate == Degen::NotYetDetermined {
                        self.dc_curr = Self::delta_cd(mu);
                        self.dd_curr = self.dc_curr;
                        self.test_status = Test::Cgt0X0;
                    } else {
                        self.get_deltas_for_wrong_inertia()?;
                        self.test_status = Test::C0Xgt0;
                    }
                }
                Test::Cgt0X0 => {
                    self.dc_curr = 0.0;
                    self.dd_curr = 0.0;
                    self.get_deltas_for_wrong_inertia()?;
                    self.test_status = Test::C0Xgt0;
                }
                Test::C0Xgt0 => {
                    self.dc_curr = Self::delta_cd(mu);
                    self.dd_curr = self.dc_curr;
                    self.get_deltas_for_wrong_inertia()?;
                    self.test_status = Test::Cgt0Xgt0;
                }
                Test::Cgt0Xgt0 => {
                    self.get_deltas_for_wrong_inertia()?;
                }
                Test::NoTest => {}
            }
        } else if self.dc_curr > 0.0 {
            self.get_deltas_for_wrong_inertia()?;
        } else {
            self.dc_curr = Self::delta_cd(mu);
            self.dd_curr = self.dc_curr;
            self.info.push('L');
        }
        Some(self.current())
    }

    fn get_deltas_for_wrong_inertia(&mut self) -> Option<Deltas> {
        if self.dx_curr == 0.0 {
            self.dx_curr = if self.dx_last == 0.0 { DELTA_XS_INIT } else { DELTA_XS_MIN.max(self.dx_last * DELTA_XS_DEC) };
        } else if self.dx_last == 0.0 || 1e5 * self.dx_last < self.dx_curr {
            self.dx_curr *= DELTA_XS_FIRST_INC;
        } else {
            self.dx_curr *= DELTA_XS_INC;
        }
        if self.dx_curr > DELTA_XS_MAX {
            self.dx_last = 0.0;
            self.ds_last = 0.0;
            self.info.push_str("dx");
            return None;
        }
        self.ds_curr = self.dx_curr;
        Some(self.current())
    }

    pub fn perturb_for_wrong_inertia(&mut self, mu: f64) -> Option<Deltas> {
        self.finalize_test();
        let r = self.get_deltas_for_wrong_inertia();
        if r.is_none() && self.dc_curr == 0.0 {
            self.dc_curr = Self::delta_cd(mu);
            self.dd_curr = self.dc_curr;
            self.dx_curr = 0.0;
            self.ds_curr = 0.0;
            self.test_status = Test::NoTest;
            if self.hess_degenerate == Degen::Degenerate {
                self.hess_degenerate = Degen::NotYetDetermined;
            }
            return self.get_deltas_for_wrong_inertia();
        }
        r
    }

    fn finalize_test(&mut self) {
        match self.test_status {
            Test::NoTest => {}
            Test::C0X0 => {
                if self.hess_degenerate == Degen::NotYetDetermined && self.jac_degenerate == Degen::NotYetDetermined {
                    self.hess_degenerate = Degen::NotDegenerate;
                    self.jac_degenerate = Degen::NotDegenerate;
                } else if self.hess_degenerate == Degen::NotYetDetermined {
                    self.hess_degenerate = Degen::NotDegenerate;
                } else if self.jac_degenerate == Degen::NotYetDetermined {
                    self.jac_degenerate = Degen::NotDegenerate;
                }
            }
            Test::Cgt0X0 => {
                if self.hess_degenerate == Degen::NotYetDetermined {
                    self.hess_degenerate = Degen::NotDegenerate;
                }
                if self.jac_degenerate == Degen::NotYetDetermined {
                    self.degen_iters += 1;
                    if self.degen_iters >= DEGEN_ITERS_MAX {
                        self.jac_degenerate = Degen::Degenerate;
                    }
                }
            }
            Test::C0Xgt0 => {
                if self.jac_degenerate == Degen::NotYetDetermined {
                    self.jac_degenerate = Degen::NotDegenerate;
                }
                if self.hess_degenerate == Degen::NotYetDetermined {
                    self.degen_iters += 1;
                    if self.degen_iters >= DEGEN_ITERS_MAX {
                        self.hess_degenerate = Degen::Degenerate;
                    }
                }
            }
            Test::Cgt0Xgt0 => {
                self.degen_iters += 1;
                if self.degen_iters >= DEGEN_ITERS_MAX {
                    self.hess_degenerate = Degen::Degenerate;
                    self.jac_degenerate = Degen::Degenerate;
                }
            }
        }
    }
}

pub fn rc_tag<T>(v: &Rc<T>) -> usize {
    Rc::as_ptr(v) as *const u8 as usize
}
