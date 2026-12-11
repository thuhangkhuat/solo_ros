//! The original problem's algorithm hooks (DefaultIterateInitializer,
//! OptimalityErrorConvergenceCheck, MinC_1NrmRestorationPhase) and the restoration-phase
//! problem (RestoIpoptNLP, RestoIterateInitializer, RestoFilterConvergenceCheck,
//! RestoRestorationPhase).
use crate::alg::*;
use crate::nlp::*;
use crate::vec::*;
use std::rc::Rc;

fn cache_get<K: PartialEq, T: Clone>(c: &[(K, T)], k: &K) -> Option<T> {
    c.iter().find(|(t, _)| t == k).map(|(_, v)| v.clone())
}
fn cache_put<K, T>(c: &mut Vec<(K, T)>, k: K, v: T, cap: usize) {
    if c.len() >= cap {
        c.remove(0);
    }
    c.push((k, v));
}

/// RestoIterateInitializer::solve_quadratic: n = a + sqrt(a^2 + b) with
/// a = mu/(2 rho) - c/2, b = c mu/(2 rho); returns (n, p = c + n).
fn resto_np(cvec: &[f64], mu: f64, rho: f64) -> (Vec<f64>, Vec<f64>) {
    let k = mu / (2.0 * rho);
    let mut n = Vec::with_capacity(cvec.len());
    for &c in cvec {
        let a = k + -0.5 * c;
        let b = c * k;
        n.push((a * a + b).sqrt() + a);
    }
    let p = cvec.iter().zip(&n).map(|(c, n)| c + n).collect();
    (n, p)
}

// =========================================================================================
// Original problem
// =========================================================================================

impl<T: Tnlp> IpNlp for OrigNlp<T> {
    fn nx(&self) -> usize {
        self.n
    }
    fn nc(&self) -> usize {
        self.c_pos.len()
    }
    fn nd(&self) -> usize {
        self.d_pos.len()
    }
    fn x_l(&self) -> V {
        self.x_l.clone()
    }
    fn x_u(&self) -> V {
        self.x_u.clone()
    }
    fn d_l(&self) -> V {
        self.d_l.clone()
    }
    fn d_u(&self) -> V {
        self.d_u.clone()
    }
    fn px_l(&self) -> &[usize] {
        &self.px_l
    }
    fn px_u(&self) -> &[usize] {
        &self.px_u
    }
    fn pd_l(&self) -> &[usize] {
        &self.pd_l
    }
    fn pd_u(&self) -> &[usize] {
        &self.pd_u
    }
    fn adjust_bounds(&mut self, xl: V, xu: V, dl: V, du: V) {
        OrigNlp::adjust_bounds(self, xl, xu, dl, du)
    }
    fn depends_on_mu(&self) -> bool {
        false
    }
    fn f(&mut self, x: &V, _mu: f64) -> R<f64> {
        OrigNlp::f(self, x)
    }
    fn grad_f(&mut self, x: &V, _mu: f64) -> R<V> {
        OrigNlp::grad_f(self, x)
    }
    fn c(&mut self, x: &V) -> R<V> {
        OrigNlp::c(self, x)
    }
    fn d(&mut self, x: &V) -> R<V> {
        OrigNlp::d(self, x)
    }
    fn jac_c(&mut self, x: &V) -> R<Jac> {
        Ok(Jac::Orig(OrigNlp::jac_c(self, x)?))
    }
    fn jac_d(&mut self, x: &V) -> R<Jac> {
        Ok(Jac::Orig(OrigNlp::jac_d(self, x)?))
    }
    fn h(&mut self, x: &V, obj_factor: f64, yc: &V, yd: &V, _mu: f64) -> R<Hess> {
        Ok(Hess::Orig(OrigNlp::h(self, x, obj_factor, yc, yd)?))
    }
    fn obj_scale(&self) -> f64 {
        self.df
    }
    fn unapply_c(&self, c: &[f64]) -> Vec<f64> {
        OrigNlp::unapply_c(self, c)
    }
    fn unapply_d(&self, d: &[f64]) -> Vec<f64> {
        OrigNlp::unapply_d(self, d)
    }
    fn apply_d(&self, d: &[f64]) -> Vec<f64> {
        OrigNlp::apply_d(self, d)
    }
    fn is_resto(&self) -> bool {
        false
    }
    fn orig_dims(&self) -> (usize, usize, usize) {
        (self.n, self.c_pos.len(), self.d_pos.len())
    }
    fn intermediate(&mut self, mode: i32, iter: i32, obj: f64, inf_pr: f64, inf_du: f64, mu: f64) -> bool {
        self.tnlp.intermediate(mode, iter, obj, inf_pr, inf_du, mu)
    }
    fn patterns(&self) -> (Rc<Pattern>, Rc<Pattern>, Rc<Pattern>) {
        (self.h_pat.clone(), self.jc_pat.clone(), self.jd_pat.clone())
    }

    /// DefaultIterateInitializer::SetInitialIterates (constant bound multipliers, LS y).
    fn init_iterates(alg: &mut Alg<Self>) -> XR<()> {
        let n = &alg.nlp;
        let x0 = mk(n.x_start.clone());
        let curr = It {
            x: x0.clone(),
            s: zeros(n.nd()),
            yc: zeros(n.nc()),
            yd: zeros(n.nd()),
            zl: zeros(n.px_l.len()),
            zu: zeros(n.px_u.len()),
            vl: zeros(n.pd_l.len()),
            vu: zeros(n.pd_u.len()),
        };
        alg.curr = Some(curr.clone());
        let o = alg.o.clone();
        let new_x = Alg::<Self>::push_variables(o.bound_push, o.bound_frac, &x0, &n.x_l, &n.x_u, &n.px_l, &n.px_u);
        let mut t = curr;
        if new_x[..] != x0[..] {
            t.x = mk(new_x);
        }
        alg.trial = Some(t);
        let s = alg.trial_d()?;
        let n = &alg.nlp;
        let new_s = Alg::<Self>::push_variables(o.slack_bound_push, o.slack_bound_frac, &s, &n.d_l, &n.d_u, &n.pd_l, &n.pd_u);
        let mut t = alg.trial().clone();
        t.s = mk(new_s);
        let b = o.bound_mult_init_val;
        t.zl = filled(t.zl.len(), b);
        t.zu = filled(t.zu.len(), b);
        t.vl = filled(t.vl.len(), b);
        t.vu = filled(t.vu.len(), b);
        alg.trial = Some(t);
        alg.least_square_mults(o.constr_mult_init_max)?;
        alg.data_accept_trial();
        Ok(())
    }

    fn check_convergence(alg: &mut Alg<Self>, callback: bool) -> XR<Conv> {
        alg.opt_error_check(callback)
    }

    /// MinC_1NrmRestorationPhase::PerformRestoration
    fn perform_restoration(alg: &mut Alg<Self>) -> XR<bool> {
        let mut ro = alg.o.clone();
        ro.theta_max_fact = ro.resto_theta_max_fact;
        ro.constr_mult_init_max = 0.0;
        let aug = alg.aug.clone();
        let iter0 = alg.iter;
        let start_time = alg.start_time;
        let (status, resto_curr, resto_iter) = {
            let rnlp = RestoNlp::new(alg);
            let mut ra = Alg::new(rnlp, ro, aug);
            ra.iter = iter0 + 1;
            ra.start_time = start_time;
            let st = ra.optimize();
            let rc = match ra.curr.clone() {
                Some(c) => {
                    let x0 = ra.nlp.x_only(&c.x);
                    let n0 = ra.nlp.n_xl0;
                    Some(It {
                        x: x0,
                        s: c.s.clone(),
                        yc: c.yc.clone(),
                        yd: c.yd.clone(),
                        zl: mk(c.zl[..n0].to_vec()),
                        zu: c.zu.clone(),
                        vl: c.vl.clone(),
                        vu: c.vu.clone(),
                    })
                }
                None => None,
            };
            (st, rc, ra.iter)
        };
        if status != SolverReturn::Success {
            if let Some(rc) = &resto_curr {
                alg.trial = Some(rc.clone());
                alg.data_accept_trial();
            }
        }
        match status {
            SolverReturn::Success => {}
            SolverReturn::StopAtTinyStep | SolverReturn::StopAtAcceptablePoint => {
                let orig_primal_inf = alg.curr_primal_inf_max()?;
                let thr = 1e2 * alg.tol; // resto_failure_feasibility_threshold default
                if orig_primal_inf <= thr {
                    return Err(Exc::RestoConvergedToFeasible);
                }
                return Err(Exc::LocallyInfeasible);
            }
            SolverReturn::MaxIterExceeded => return Err(Exc::RestoMaxIter),
            SolverReturn::CpuTimeExceeded => return Err(Exc::RestoCpuTimeExceeded),
            SolverReturn::LocalInfeasibility => return Err(Exc::LocallyInfeasible),
            SolverReturn::RestorationFailure | SolverReturn::ErrorInStepComputation => return Err(Exc::RestoFailed),
            SolverReturn::UserRequestedStop => return Err(Exc::RestoUserStop),
            _ => return Ok(false),
        }
        // success: take x and s from the restoration phase, step the bound multipliers
        let rc = resto_curr.unwrap();
        let mut t = alg.curr().clone();
        t.x = rc.x.clone();
        t.s = rc.s.clone();
        alg.trial = Some(t);
        let mu = alg.mu;
        let c = alg.curr().clone();
        let zc = [c.zl.clone(), c.zu.clone(), c.vl.clone(), c.vu.clone()];
        let mut dz: Vec<V> = Vec::with_capacity(4);
        for (k, z) in zc.iter().enumerate() {
            let cs = alg.curr_slack_pub(k);
            let ts = alg.trial_slack_pub(k);
            let v: Vec<f64> = (0..z.len()).map(|i| (((cs[i] + -1.0 * ts[i]) * z[i]) + mu) / cs[i] + -1.0 * z[i]).collect();
            dz.push(mk(v));
        }
        let mut delta = c.clone();
        delta.zl = dz[0].clone();
        delta.zu = dz[1].clone();
        delta.vl = dz[2].clone();
        delta.vu = dz[3].clone();
        let alpha_dual = alg.dual_frac_to_the_bound(alg.tau, &delta);
        alg.set_trial_bound_mults_from_step(alpha_dual, &delta);
        let tr = alg.trial().clone();
        let bmax = amax(&tr.zl).max(amax(&tr.zu)).max(amax(&tr.vl)).max(amax(&tr.vu));
        if bmax > alg.o.bound_mult_reset_threshold {
            let mut t = tr;
            t.zl = filled(t.zl.len(), 1.0);
            t.zu = filled(t.zu.len(), 1.0);
            t.vl = filled(t.vl.len(), 1.0);
            t.vu = filled(t.vu.len(), 1.0);
            alg.trial = Some(t);
        }
        let thr = alg.o.constr_mult_reset_threshold;
        alg.least_square_mults(thr)?;
        alg.iter = resto_iter - 1;
        Ok(true)
    }
}

// =========================================================================================
// Restoration-phase problem
// =========================================================================================

/// RestoIpoptNLP: min rho*sum(n+p) + eta/2 ||D_R (x - x_ref)||^2
/// s.t. c(x) + n_c - p_c = 0, d_L <= d(x) + n_d - p_d <= d_U, n, p >= 0.
pub struct RestoNlp<'a, T: Tnlp> {
    pub orig: &'a mut Alg<OrigNlp<T>>,
    nx: usize,
    nc: usize,
    nd: usize,
    ntot: usize,
    pub n_xl0: usize,
    x_l: V,
    x_u: V,
    d_l: V,
    d_u: V,
    px_l: Vec<usize>,
    px_u: Vec<usize>,
    pd_l: Vec<usize>,
    pd_u: Vec<usize>,
    pub rho: f64,
    eta_factor: f64,
    x_ref: V,
    dr: Vec<f64>,
    dr2: V,
    x_only_cache: Vec<(u64, V)>,
    f_cache: Vec<((u64, u64), f64)>,
    grad_cache: Vec<((u64, u64), V)>,
    c_cache: Vec<(u64, V)>,
    d_cache: Vec<(u64, V)>,
    h_cache: Vec<((u64, u64, u64, u64, u64), Hess)>,
}

impl<'a, T: Tnlp> RestoNlp<'a, T> {
    pub fn new(orig: &'a mut Alg<OrigNlp<T>>) -> Self {
        let on = &orig.nlp;
        let (nx, nc, nd) = (on.n, on.c_pos.len(), on.d_pos.len());
        let ntot = nx + 2 * nc + 2 * nd;
        let n_xl0 = on.px_l.len();
        let mut xl = on.x_l.to_vec();
        xl.extend(std::iter::repeat(0.0).take(2 * nc + 2 * nd));
        let mut px_l = on.px_l.clone();
        px_l.extend(nx..ntot);
        let x_ref = orig.curr().x.clone();
        let dr: Vec<f64> = x_ref.iter().map(|v| 1.0 / 1f64.max(*v).max(-v)).collect();
        let dr2 = mk(dr.iter().map(|v| v * v).collect());
        let rho = orig.o.resto_penalty_parameter;
        let eta_factor = orig.o.resto_proximity_weight;
        let on = &orig.nlp;
        RestoNlp {
            nx,
            nc,
            nd,
            ntot,
            n_xl0,
            x_l: mk(xl),
            x_u: on.x_u.clone(),
            d_l: on.d_l.clone(),
            d_u: on.d_u.clone(),
            px_l,
            px_u: on.px_u.clone(),
            pd_l: on.pd_l.clone(),
            pd_u: on.pd_u.clone(),
            rho,
            eta_factor,
            x_ref,
            dr,
            dr2,
            x_only_cache: vec![],
            f_cache: vec![],
            grad_cache: vec![],
            c_cache: vec![],
            d_cache: vec![],
            h_cache: vec![],
            orig,
        }
    }

    fn eta(&self, mu: f64) -> f64 {
        self.eta_factor * mu.powf(0.5)
    }

    /// Component 0 of the compound x (a stable vector per resto iterate, so the original
    /// problem's evaluation caches are shared as in IPOPT).
    pub fn x_only(&mut self, x: &V) -> V {
        if let Some(v) = cache_get(&self.x_only_cache, &x.tag()) {
            return v;
        }
        let v = mk(x[..self.nx].to_vec());
        cache_put(&mut self.x_only_cache, x.tag(), v.clone(), 8);
        v
    }

    fn register_x_only(&mut self, x: &V, x0: V) {
        cache_put(&mut self.x_only_cache, x.tag(), x0, 8);
    }
}

impl<'a, T: Tnlp> IpNlp for RestoNlp<'a, T> {
    fn nx(&self) -> usize {
        self.ntot
    }
    fn nc(&self) -> usize {
        self.nc
    }
    fn nd(&self) -> usize {
        self.nd
    }
    fn x_l(&self) -> V {
        self.x_l.clone()
    }
    fn x_u(&self) -> V {
        self.x_u.clone()
    }
    fn d_l(&self) -> V {
        self.d_l.clone()
    }
    fn d_u(&self) -> V {
        self.d_u.clone()
    }
    fn px_l(&self) -> &[usize] {
        &self.px_l
    }
    fn px_u(&self) -> &[usize] {
        &self.px_u
    }
    fn pd_l(&self) -> &[usize] {
        &self.pd_l
    }
    fn pd_u(&self) -> &[usize] {
        &self.pd_u
    }
    /// RestoIpoptNLP::AdjustVariableBounds: the original problem gets the new bounds; the
    /// restoration problem only updates its n/p bounds (its references to the original
    /// x/d bounds keep pointing at the old vectors).
    fn adjust_bounds(&mut self, xl: V, xu: V, dl: V, du: V) {
        let n0 = self.n_xl0;
        self.orig.nlp.adjust_bounds(mk(xl[..n0].to_vec()), mk(xu.to_vec()), mk(dl.to_vec()), mk(du.to_vec()));
        let mut v = self.x_l[..n0].to_vec();
        v.extend_from_slice(&xl[n0..]);
        self.x_l = mk(v);
    }
    fn depends_on_mu(&self) -> bool {
        true
    }
    fn f(&mut self, x: &V, mu: f64) -> R<f64> {
        let key = (x.tag(), mu.to_bits());
        if let Some(v) = cache_get(&self.f_cache, &key) {
            return Ok(v);
        }
        let nx = self.nx;
        let s0 = sum(&x[..nx]);
        let mut total = s0;
        for (a, b) in [(nx, nx + self.nc), (nx + self.nc, nx + 2 * self.nc), (nx + 2 * self.nc, nx + 2 * self.nc + self.nd), (nx + 2 * self.nc + self.nd, self.ntot)] {
            total += sum(&x[a..b]);
        }
        let mut ret = self.rho * (total - s0);
        let diff: Vec<f64> = (0..nx).map(|i| (x[i] + -1.0 * self.x_ref[i]) * self.dr[i]).collect();
        let r2 = nrm2(&diff);
        ret += self.eta(mu) / 2.0 * r2 * r2;
        cache_put(&mut self.f_cache, key, ret, 4);
        Ok(ret)
    }
    fn grad_f(&mut self, x: &V, mu: f64) -> R<V> {
        let key = (x.tag(), mu.to_bits());
        if let Some(v) = cache_get(&self.grad_cache, &key) {
            return Ok(v);
        }
        let eta = self.eta(mu);
        let mut g = vec![self.rho; self.ntot];
        for i in 0..self.nx {
            g[i] = ((x[i] + -1.0 * self.x_ref[i]) * self.dr2[i]) * eta;
        }
        let g = mk(g);
        cache_put(&mut self.grad_cache, key, g.clone(), 2);
        Ok(g)
    }
    fn c(&mut self, x: &V) -> R<V> {
        if let Some(v) = cache_get(&self.c_cache, &x.tag()) {
            return Ok(v);
        }
        let x0 = self.x_only(x);
        let oc = self.orig.nlp.c(&x0)?;
        let (a, b) = (self.nx, self.nx + self.nc);
        let r: Vec<f64> = (0..self.nc).map(|i| (oc[i] + x[a + i]) + -1.0 * x[b + i]).collect();
        let r = mk(r);
        cache_put(&mut self.c_cache, x.tag(), r.clone(), 2);
        Ok(r)
    }
    fn d(&mut self, x: &V) -> R<V> {
        if let Some(v) = cache_get(&self.d_cache, &x.tag()) {
            return Ok(v);
        }
        let x0 = self.x_only(x);
        let od = self.orig.nlp.d(&x0)?;
        let (a, b) = (self.nx + 2 * self.nc, self.nx + 2 * self.nc + self.nd);
        let r: Vec<f64> = (0..self.nd).map(|i| (od[i] + x[a + i]) + -1.0 * x[b + i]).collect();
        let r = mk(r);
        cache_put(&mut self.d_cache, x.tag(), r.clone(), 2);
        Ok(r)
    }
    fn jac_c(&mut self, x: &V) -> R<Jac> {
        let x0 = self.x_only(x);
        let j = self.orig.nlp.jac_c(&x0)?;
        Ok(Jac::Resto { j, is_c: true, nx: self.nx, nc: self.nc, nd: self.nd })
    }
    fn jac_d(&mut self, x: &V) -> R<Jac> {
        let x0 = self.x_only(x);
        let j = self.orig.nlp.jac_d(&x0)?;
        Ok(Jac::Resto { j, is_c: false, nx: self.nx, nc: self.nc, nd: self.nd })
    }
    fn h(&mut self, x: &V, obj_factor: f64, yc: &V, yd: &V, mu: f64) -> R<Hess> {
        let key = (x.tag(), yc.tag(), yd.tag(), obj_factor.to_bits(), mu.to_bits());
        if let Some(v) = cache_get(&self.h_cache, &key) {
            return Ok(v);
        }
        let x0 = self.x_only(x);
        let h = self.orig.nlp.h(&x0, 0.0, yc, yd)?;
        let r = Hess::Resto { h, factor: obj_factor * self.eta(mu), dr2: self.dr2.clone(), ntot: self.ntot, tag: new_tag() };
        cache_put(&mut self.h_cache, key, r.clone(), 2);
        Ok(r)
    }
    fn obj_scale(&self) -> f64 {
        1.0
    }
    fn unapply_c(&self, c: &[f64]) -> Vec<f64> {
        c.to_vec()
    }
    fn unapply_d(&self, d: &[f64]) -> Vec<f64> {
        d.to_vec()
    }
    fn apply_d(&self, d: &[f64]) -> Vec<f64> {
        d.to_vec()
    }
    fn is_resto(&self) -> bool {
        true
    }
    fn orig_dims(&self) -> (usize, usize, usize) {
        (self.nx, self.nc, self.nd)
    }
    fn intermediate(&mut self, mode: i32, iter: i32, obj: f64, inf_pr: f64, inf_du: f64, mu: f64) -> bool {
        self.orig.nlp.tnlp.intermediate(mode, iter, obj, inf_pr, inf_du, mu)
    }
    fn patterns(&self) -> (Rc<Pattern>, Rc<Pattern>, Rc<Pattern>) {
        self.orig.nlp.patterns()
    }

    /// RestoIterateInitializer::SetInitialIterates
    fn init_iterates(ra: &mut Alg<Self>) -> XR<()> {
        let orig_c = ra.nlp.orig.curr_c()?;
        let orig_dms = ra.nlp.orig.curr_d_minus_s()?;
        let resto_mu = ra.nlp.orig.mu.max(amax(&orig_c)).max(amax(&orig_dms));
        ra.mu = resto_mu;
        let rho = ra.nlp.rho;
        let oc = ra.nlp.orig.curr().clone();
        let (ncv, pcv) = resto_np(&orig_c, resto_mu, rho);
        let (ndv, pdv) = resto_np(&orig_dms, resto_mu, rho);
        let mut x = oc.x.to_vec();
        x.extend_from_slice(&ncv);
        x.extend_from_slice(&pcv);
        x.extend_from_slice(&ndv);
        x.extend_from_slice(&pdv);
        let x = mk(x);
        let x0 = mk(oc.x.to_vec());
        ra.nlp.register_x_only(&x, x0);
        let mut zl: Vec<f64> = oc.zl.iter().map(|z| rho.min(*z)).collect();
        for v in [&ncv, &pcv, &ndv, &pdv] {
            zl.extend(v.iter().map(|n| resto_mu / n));
        }
        let it = It {
            x: x.clone(),
            s: mk(oc.s.to_vec()),
            yc: zeros(ra.nlp.nc),
            yd: zeros(ra.nlp.nd),
            zl: mk(zl),
            zu: mk(oc.zu.iter().map(|z| rho.min(*z)).collect()),
            vl: mk(oc.vl.iter().map(|z| rho.min(*z)).collect()),
            vu: mk(oc.vu.iter().map(|z| rho.min(*z)).collect()),
        };
        ra.curr = Some(it.clone());
        ra.trial = Some(it);
        let cmax = ra.o.constr_mult_init_max;
        ra.least_square_mults(cmax)?;
        ra.data_accept_trial();
        Ok(())
    }

    /// RestoConvergenceCheck / RestoFilterConvergenceCheck::CheckConvergence
    fn check_convergence(ra: &mut Alg<Self>, callback: bool) -> XR<Conv> {
        let c = ra.curr().clone();
        let x0 = ra.nlp.x_only(&c.x);
        let mut t = ra.nlp.orig.curr().clone();
        t.x = x0;
        t.s = c.s.clone();
        ra.nlp.orig.trial = Some(t);
        if callback {
            let inf_pr = ra.nlp.orig.trial_primal_inf_max()?;
            let inf_du = ra.curr_dual_infeasibility(Norm::Max)?;
            let f = ra.nlp.orig.trial_f()? / ra.nlp.orig.nlp.df;
            let (it, mu) = (ra.iter, ra.mu);
            if !ra.nlp.intermediate(1, it, f, inf_pr, inf_du, mu) {
                return Ok(Conv::UserStop);
            }
        }
        if ra.iter >= ra.o.max_iter {
            return Ok(Conv::MaxIterExceeded);
        }
        if ra.o.max_cpu_time < 1e19 && ra.start_time.elapsed().as_secs_f64() > ra.o.max_cpu_time {
            return Ok(Conv::CpuTimeExceeded);
        }
        if ra.successive_resto_iter > ra.o.max_resto_iter {
            return Ok(Conv::MaxIterExceeded);
        }
        ra.successive_resto_iter += 1;
        let orig = &mut *ra.nlp.orig;
        let orig_trial_theta = orig.trial_constraint_violation()?;
        let orig_curr_inf_pr = orig.curr_primal_inf_max()?;
        let orig_trial_inf_pr = orig.trial_primal_inf_max()?;
        let kappa = ra.o.required_infeasibility_reduction;
        let mut orig_inf_pr_max = (kappa * orig_curr_inf_pr).max(orig.tol.min(ra.o.constr_viol_tol));
        if kappa == 0.0 {
            orig_inf_pr_max = 0.0;
        }
        let mut status = if ra.first_resto_iter || orig_trial_inf_pr > orig_inf_pr_max {
            Conv::Continue
        } else {
            let orig_trial_barr = orig.trial_barrier_obj()?;
            if !orig.is_acceptable_to_current_filter(orig_trial_barr, orig_trial_theta)
                || !orig.is_acceptable_to_current_iterate(orig_trial_barr, orig_trial_theta, true)
            {
                Conv::Continue
            } else {
                Conv::Converged
            }
        };
        if status == Conv::Continue {
            status = ra.opt_error_check(false)?;
            if status == Conv::Converged || status == Conv::ConvergedToAcceptablePoint {
                let orig_tol = ra.nlp.orig.tol;
                if orig_trial_inf_pr <= 1e2 * ra.tol && ra.tol > 1e-1 * orig_tol {
                    ra.tol *= 1e-2;
                    status = Conv::Continue;
                    ra.info_string.push('!');
                } else if orig_trial_inf_pr <= 1e2 * ra.tol {
                    return Err(Exc::RestoConvergedToFeasible);
                } else {
                    return Err(Exc::LocallyInfeasible);
                }
            }
        }
        ra.first_resto_iter = false;
        Ok(status)
    }

    /// RestoRestorationPhase::PerformRestoration (restoration inside the restoration phase)
    fn perform_restoration(ra: &mut Alg<Self>) -> XR<bool> {
        let c = ra.curr().clone();
        let x0 = ra.nlp.x_only(&c.x);
        let mu = ra.mu;
        let rho = ra.nlp.rho;
        let cvec = ra.nlp.orig.nlp.c(&x0)?;
        let dd = ra.nlp.orig.nlp.d(&x0)?;
        let dvec: Vec<f64> = (0..dd.len()).map(|i| dd[i] + -1.0 * c.s[i]).collect();
        let (ncv, pcv) = resto_np(&cvec, mu, rho);
        let (ndv, pdv) = resto_np(&dvec, mu, rho);
        let mut x = x0.to_vec();
        x.extend_from_slice(&ncv);
        x.extend_from_slice(&pcv);
        x.extend_from_slice(&ndv);
        x.extend_from_slice(&pdv);
        let x = mk(x);
        ra.nlp.register_x_only(&x, x0);
        let mut t = c;
        t.x = x;
        ra.trial = Some(t);
        ra.info_string.push('R');
        Ok(true)
    }
}
