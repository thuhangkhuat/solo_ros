//! NLP layers: the user problem ([`Tnlp`], IPOPT's TNLP), its adapter to IPOPT's internal
//! form (TNLPAdapter + OrigIpoptNLP + GradientScaling), and the matrix objects the
//! algorithm sees. The restoration-phase NLP lives in `resto.rs`.
use crate::vec::*;
use std::rc::Rc;

pub const NLP_LOWER_INF: f64 = -1e19;
pub const NLP_UPPER_INF: f64 = 1e19;

/// The user problem, in IPOPT's TNLP form (0-based triplets; the Hessian holds one triangle).
pub trait Tnlp {
    /// (n, m, nnz_jac_g, nnz_h_lag)
    fn sizes(&self) -> (usize, usize, usize, usize);
    fn bounds(&self, x_l: &mut [f64], x_u: &mut [f64], g_l: &mut [f64], g_u: &mut [f64]);
    fn starting_point(&self, x: &mut [f64]);
    fn eval_f(&mut self, x: &[f64]) -> Option<f64>;
    fn eval_grad_f(&mut self, x: &[f64], g: &mut [f64]) -> bool;
    fn eval_g(&mut self, x: &[f64], g: &mut [f64]) -> bool;
    fn jac_structure(&self, rows: &mut [usize], cols: &mut [usize]);
    fn eval_jac_g(&mut self, x: &[f64], vals: &mut [f64]) -> bool;
    fn hess_structure(&self, rows: &mut [usize], cols: &mut [usize]);
    fn eval_h(&mut self, x: &[f64], obj_factor: f64, lambda: &[f64], vals: &mut [f64]) -> bool;
    /// Intermediate callback (mode 0 regular, 1 restoration). Return false to stop.
    fn intermediate(&mut self, _mode: i32, _iter: i32, _obj: f64, _inf_pr: f64, _inf_du: f64, _mu: f64) -> bool {
        true
    }
}

#[derive(Debug, Clone, Copy)]
pub struct EvalError;
pub type R<T> = Result<T, EvalError>;

/// Jacobian of c or d as the algorithm sees it.
#[derive(Clone, Debug)]
pub enum Jac {
    Orig(Rc<ScaledJac>),
    /// restoration: [J, I, -I, 0, 0] (c) or [J, 0, 0, I, -I] (d) over x' = [x, n_c, p_c, n_d, p_d]
    Resto { j: Rc<ScaledJac>, is_c: bool, nx: usize, nc: usize, nd: usize },
}

impl Jac {
    pub fn tag(&self) -> u64 {
        match self {
            Jac::Orig(j) => j.tag,
            Jac::Resto { j, .. } => j.tag,
        }
    }
    pub fn orig(&self) -> &Rc<ScaledJac> {
        match self {
            Jac::Orig(j) => j,
            Jac::Resto { j, .. } => j,
        }
    }
    /// y = beta*y + alpha*J*x
    pub fn mult(&self, alpha: f64, x: &[f64], beta: f64, y: &mut [f64]) {
        match self {
            Jac::Orig(j) => j.mult(alpha, x, beta, y),
            Jac::Resto { j, is_c, nx, nc, nd } => {
                // CompoundMatrix::MultVector: y = beta*y, then each block adds alpha*B*x_j
                if beta != 0.0 {
                    if beta != 1.0 {
                        y.iter_mut().for_each(|v| *v *= beta);
                    }
                } else {
                    y.iter_mut().for_each(|v| *v = 0.0);
                }
                j.mult(alpha, &x[..*nx], 1.0, y);
                let (a, b) = if *is_c { (*nx, *nx + *nc) } else { (*nx + 2 * *nc, *nx + 2 * *nc + *nd) };
                let len = if *is_c { *nc } else { *nd };
                for i in 0..len {
                    y[i] += alpha * x[a + i];
                }
                for i in 0..len {
                    y[i] += -alpha * x[b + i];
                }
            }
        }
    }
    /// y = beta*y + alpha*J^T*x
    pub fn tmult(&self, alpha: f64, x: &[f64], beta: f64, y: &mut [f64]) {
        match self {
            Jac::Orig(j) => j.tmult(alpha, x, beta, y),
            Jac::Resto { j, is_c, nx, nc, nd } => {
                let (nx, nc, nd) = (*nx, *nc, *nd);
                j.tmult(alpha, x, beta, &mut y[..nx]);
                let blocks = [(nx, nc), (nx + nc, nc), (nx + 2 * nc, nd), (nx + 2 * nc + nd, nd)];
                for (bi, &(off, len)) in blocks.iter().enumerate() {
                    let yb = &mut y[off..off + len];
                    if beta != 0.0 {
                        if beta != 1.0 {
                            yb.iter_mut().for_each(|v| *v *= beta);
                        }
                    } else {
                        yb.iter_mut().for_each(|v| *v = 0.0);
                    }
                    let factor = match (is_c, bi) {
                        (true, 0) | (false, 2) => 1.0,
                        (true, 1) | (false, 3) => -1.0,
                        _ => 0.0,
                    };
                    if factor != 0.0 {
                        for i in 0..len {
                            yb[i] += alpha * factor * x[i];
                        }
                    }
                }
            }
        }
    }
}

/// Hessian of the Lagrangian as the algorithm sees it.
#[derive(Clone, Debug)]
pub enum Hess {
    Orig(Rc<SymHess>),
    /// restoration: blockdiag(h_orig + factor*diag(dr2), 0, 0, 0, 0)
    Resto { h: Rc<SymHess>, factor: f64, dr2: V, ntot: usize, tag: u64 },
}

impl Hess {
    pub fn tag(&self) -> u64 {
        match self {
            Hess::Orig(h) => h.tag,
            Hess::Resto { tag, .. } => *tag,
        }
    }
    /// y = beta*y + alpha*W*x
    pub fn mult(&self, alpha: f64, x: &[f64], beta: f64, y: &mut [f64]) {
        match self {
            Hess::Orig(h) => sym_mult(&h.pat, &h.vals, alpha, x, beta, y),
            Hess::Resto { h, factor, dr2, .. } => {
                let nx = dr2.len();
                if beta != 0.0 {
                    if beta != 1.0 {
                        y.iter_mut().for_each(|v| *v *= beta);
                    }
                } else {
                    y.iter_mut().for_each(|v| *v = 0.0);
                }
                // SumSymMatrix: each term adds (alpha*factor_k)*term_k*x
                sym_mult(&h.pat, &h.vals, alpha, &x[..nx], 1.0, &mut y[..nx]);
                if *factor != 0.0 {
                    let a = alpha * factor;
                    for i in 0..nx {
                        y[i] += a * dr2[i] * x[i];
                    }
                }
            }
        }
    }
}

/// Options of the NLP layer.
#[derive(Clone, Debug)]
pub struct NlpOptions {
    pub bound_relax_factor: f64,
    pub constr_viol_tol: f64,
    pub nlp_scaling_max_gradient: f64,
    pub nlp_scaling_min_value: f64,
    pub obj_scaling_factor: f64,
}

/// TNLPAdapter + OrigIpoptNLP + gradient-based scaling.
pub struct OrigNlp<T: Tnlp> {
    pub tnlp: T,
    pub n: usize,
    pub m: usize,
    pub c_pos: Vec<usize>,
    pub d_pos: Vec<usize>,
    c_rhs: Vec<f64>,
    pub px_l: Vec<usize>,
    pub px_u: Vec<usize>,
    pub pd_l: Vec<usize>,
    pub pd_u: Vec<usize>,
    pub x_l: V,
    pub x_u: V,
    pub d_l: V,
    pub d_u: V,
    pub jc_pat: Rc<Pattern>,
    pub jd_pat: Rc<Pattern>,
    jc_map: Vec<usize>,
    jd_map: Vec<usize>,
    nnz_jac: usize,
    pub h_pat: Rc<Pattern>,
    pub df: f64,
    pub dc: Option<Rc<Vec<f64>>>,
    pub dd: Option<Rc<Vec<f64>>>,
    pub x_start: Vec<f64>,
    // evaluation caches (last x evaluated)
    g_cache: Option<(u64, Vec<f64>)>,
    jac_cache: Option<(u64, Vec<f64>)>,
    f_cache: Vec<(u64, f64)>,
    grad_cache: Vec<(u64, V)>,
    c_cache: Vec<(u64, V)>,
    d_cache: Vec<(u64, V)>,
    jc_cache: Vec<(u64, Rc<ScaledJac>)>,
    jd_cache: Vec<(u64, Rc<ScaledJac>)>,
    h_cache: Option<((u64, u64, u64, u64), Rc<SymHess>)>,
    full_lambda: Vec<f64>,
    pub n_evals: [usize; 7],
}

fn cache_get<T: Clone>(c: &[(u64, T)], tag: u64) -> Option<T> {
    c.iter().find(|(t, _)| *t == tag).map(|(_, v)| v.clone())
}
fn cache_put<T>(c: &mut Vec<(u64, T)>, tag: u64, v: T, cap: usize) {
    if c.len() >= cap {
        c.remove(0);
    }
    c.push((tag, v));
}

impl<T: Tnlp> OrigNlp<T> {
    pub fn new(tnlp: T, o: &NlpOptions) -> Result<Self, String> {
        let (n, m, nnz_jac, nnz_h) = tnlp.sizes();
        let (mut xl, mut xu, mut gl, mut gu) = (vec![0.0; n], vec![0.0; n], vec![0.0; m], vec![0.0; m]);
        tnlp.bounds(&mut xl, &mut xu, &mut gl, &mut gu);
        let mut px_l = vec![];
        let mut px_u = vec![];
        let (mut xlv, mut xuv) = (vec![], vec![]);
        for i in 0..n {
            if xl[i] == xu[i] {
                return Err("fixed variables (x_L == x_U) are not supported by this port".into());
            }
            if xl[i] > NLP_LOWER_INF {
                px_l.push(i);
                xlv.push(xl[i]);
            }
            if xu[i] < NLP_UPPER_INF {
                px_u.push(i);
                xuv.push(xu[i]);
            }
        }
        let mut c_pos = vec![];
        let mut d_pos = vec![];
        let mut c_rhs = vec![];
        let (mut pd_l, mut pd_u, mut dlv, mut duv) = (vec![], vec![], vec![], vec![]);
        for i in 0..m {
            if gl[i] == gu[i] {
                c_pos.push(i);
                c_rhs.push(gl[i]);
            } else {
                let k = d_pos.len();
                d_pos.push(i);
                if gl[i] > NLP_LOWER_INF {
                    pd_l.push(k);
                    dlv.push(gl[i]);
                }
                if gu[i] < NLP_UPPER_INF {
                    pd_u.push(k);
                    duv.push(gu[i]);
                }
            }
        }
        let (nc, nd) = (c_pos.len(), d_pos.len());
        if n < nc && n > 0 {
            return Err("too few degrees of freedom".into());
        }
        let mut row_kind = vec![(false, 0usize); m];
        for (k, &i) in c_pos.iter().enumerate() {
            row_kind[i] = (true, k);
        }
        for (k, &i) in d_pos.iter().enumerate() {
            row_kind[i] = (false, k);
        }
        let (mut jr, mut jcl) = (vec![0usize; nnz_jac], vec![0usize; nnz_jac]);
        tnlp.jac_structure(&mut jr, &mut jcl);
        let (mut cr, mut cc, mut cm, mut dr, mut dcl, mut dm) = (vec![], vec![], vec![], vec![], vec![], vec![]);
        for k in 0..nnz_jac {
            let (is_c, r) = row_kind[jr[k]];
            if is_c {
                cr.push(r);
                cc.push(jcl[k]);
                cm.push(k);
            } else {
                dr.push(r);
                dcl.push(jcl[k]);
                dm.push(k);
            }
        }
        let (mut hr, mut hc) = (vec![0usize; nnz_h], vec![0usize; nnz_h]);
        tnlp.hess_structure(&mut hr, &mut hc);
        let mut x_start = vec![0.0; n];
        tnlp.starting_point(&mut x_start);
        let mut nlp = OrigNlp {
            tnlp,
            n,
            m,
            c_pos,
            d_pos,
            c_rhs,
            px_l,
            px_u,
            pd_l,
            pd_u,
            x_l: mk(vec![]),
            x_u: mk(vec![]),
            d_l: mk(vec![]),
            d_u: mk(vec![]),
            jc_pat: Rc::new(Pattern { nrows: nc, ncols: n, rows: cr, cols: cc }),
            jd_pat: Rc::new(Pattern { nrows: nd, ncols: n, rows: dr, cols: dcl }),
            jc_map: cm,
            jd_map: dm,
            nnz_jac,
            h_pat: Rc::new(Pattern { nrows: n, ncols: n, rows: hr, cols: hc }),
            df: 1.0,
            dc: None,
            dd: None,
            x_start,
            g_cache: None,
            jac_cache: None,
            f_cache: vec![],
            grad_cache: vec![],
            c_cache: vec![],
            d_cache: vec![],
            jc_cache: vec![],
            jd_cache: vec![],
            h_cache: None,
            full_lambda: vec![0.0; m],
            n_evals: [0; 7],
        };
        nlp.determine_scaling(o);
        // OrigIpoptNLP::InitializeStructures: relax (unscaled) bounds, then scale them
        let relax = |b: &mut Vec<f64>, f: f64| {
            if o.bound_relax_factor > 0.0 {
                for v in b.iter_mut() {
                    let t = (f.abs() * v.abs()).max(f.abs()).min(o.constr_viol_tol);
                    *v += if f < 0.0 { -t } else { t };
                }
            }
        };
        relax(&mut xlv, -o.bound_relax_factor);
        relax(&mut xuv, o.bound_relax_factor);
        relax(&mut dlv, -o.bound_relax_factor);
        relax(&mut duv, o.bound_relax_factor);
        if let Some(dd) = &nlp.dd {
            for (k, &i) in nlp.pd_l.iter().enumerate() {
                dlv[k] *= dd[i];
            }
            for (k, &i) in nlp.pd_u.iter().enumerate() {
                duv[k] *= dd[i];
            }
        }
        nlp.x_l = mk(xlv);
        nlp.x_u = mk(xuv);
        nlp.d_l = mk(dlv);
        nlp.d_u = mk(duv);
        Ok(nlp)
    }

    /// GradientScaling::DetermineScalingParametersImpl at the user's starting point.
    fn determine_scaling(&mut self, o: &NlpOptions) {
        let x = self.x_start.clone();
        let mut g = vec![0.0; self.n];
        let mut df = 1.0;
        if self.tnlp.eval_grad_f(&x, &mut g) {
            let mg = amax(&g);
            if mg > o.nlp_scaling_max_gradient {
                df = o.nlp_scaling_max_gradient / mg;
            }
            df = df.max(o.nlp_scaling_min_value);
        }
        self.df = df * o.obj_scaling_factor;
        let mut vals = vec![0.0; self.nnz_jac];
        if (self.jc_pat.nrows > 0 || self.jd_pat.nrows > 0) && self.tnlp.eval_jac_g(&x, &mut vals) {
            let rowmax = |pat: &Pattern, map: &[usize]| -> Option<Rc<Vec<f64>>> {
                if pat.nrows == 0 {
                    return None;
                }
                let mut d = vec![f64::MIN_POSITIVE; pat.nrows];
                for k in 0..pat.rows.len() {
                    let a = vals[map[k]].abs();
                    if a > d[pat.rows[k]] {
                        d[pat.rows[k]] = a;
                    }
                }
                if amax(&d) > o.nlp_scaling_max_gradient {
                    for v in d.iter_mut() {
                        *v = (o.nlp_scaling_max_gradient * (1.0 / *v)).min(1.0);
                        if o.nlp_scaling_min_value > 0.0 {
                            *v = v.max(o.nlp_scaling_min_value);
                        }
                    }
                    Some(Rc::new(d))
                } else {
                    None
                }
            };
            self.dc = rowmax(&self.jc_pat, &self.jc_map);
            self.dd = rowmax(&self.jd_pat, &self.jd_map);
        }
    }

    pub fn adjust_bounds(&mut self, xl: V, xu: V, dl: V, du: V) {
        self.x_l = xl;
        self.x_u = xu;
        self.d_l = dl;
        self.d_u = du;
    }

    fn eval_g(&mut self, x: &V) -> R<()> {
        if self.g_cache.as_ref().is_none_or(|(t, _)| *t != x.tag()) {
            let mut g = vec![0.0; self.m];
            self.n_evals[2] += 1;
            if !self.tnlp.eval_g(x, &mut g) {
                return Err(EvalError);
            }
            self.g_cache = Some((x.tag(), g));
        }
        Ok(())
    }

    fn eval_jac(&mut self, x: &V) -> R<()> {
        if self.jac_cache.as_ref().is_none_or(|(t, _)| *t != x.tag()) {
            let mut v = vec![0.0; self.nnz_jac];
            self.n_evals[3] += 1;
            if !self.tnlp.eval_jac_g(x, &mut v) {
                return Err(EvalError);
            }
            self.jac_cache = Some((x.tag(), v));
        }
        Ok(())
    }

    pub fn f(&mut self, x: &V) -> R<f64> {
        if let Some(v) = cache_get(&self.f_cache, x.tag()) {
            return Ok(v);
        }
        self.n_evals[0] += 1;
        let f = self.tnlp.eval_f(x).ok_or(EvalError)?;
        if !f.is_finite() {
            return Err(EvalError);
        }
        let f = f * self.df;
        cache_put(&mut self.f_cache, x.tag(), f, 4);
        Ok(f)
    }

    pub fn grad_f(&mut self, x: &V) -> R<V> {
        if let Some(v) = cache_get(&self.grad_cache, x.tag()) {
            return Ok(v);
        }
        self.n_evals[1] += 1;
        let mut g = vec![0.0; self.n];
        if !self.tnlp.eval_grad_f(x, &mut g) || !nrm2(&g).is_finite() {
            return Err(EvalError);
        }
        if self.df != 1.0 {
            g.iter_mut().for_each(|v| *v *= self.df);
        }
        let g = mk(g);
        cache_put(&mut self.grad_cache, x.tag(), g.clone(), 2);
        Ok(g)
    }

    pub fn c(&mut self, x: &V) -> R<V> {
        if let Some(v) = cache_get(&self.c_cache, x.tag()) {
            return Ok(v);
        }
        self.eval_g(x)?;
        let g = &self.g_cache.as_ref().unwrap().1;
        let mut c: Vec<f64> = self.c_pos.iter().zip(&self.c_rhs).map(|(&i, r)| g[i] - r).collect();
        if !nrm2(&c).is_finite() {
            return Err(EvalError);
        }
        if let Some(dc) = &self.dc {
            for i in 0..c.len() {
                c[i] *= dc[i];
            }
        }
        let c = mk(c);
        cache_put(&mut self.c_cache, x.tag(), c.clone(), 2);
        Ok(c)
    }

    pub fn d(&mut self, x: &V) -> R<V> {
        if let Some(v) = cache_get(&self.d_cache, x.tag()) {
            return Ok(v);
        }
        self.eval_g(x)?;
        let g = &self.g_cache.as_ref().unwrap().1;
        let mut d: Vec<f64> = self.d_pos.iter().map(|&i| g[i]).collect();
        if !nrm2(&d).is_finite() {
            return Err(EvalError);
        }
        if let Some(dd) = &self.dd {
            for i in 0..d.len() {
                d[i] *= dd[i];
            }
        }
        let d = mk(d);
        cache_put(&mut self.d_cache, x.tag(), d.clone(), 2);
        Ok(d)
    }

    pub fn jac_c(&mut self, x: &V) -> R<Rc<ScaledJac>> {
        if let Some(v) = cache_get(&self.jc_cache, x.tag()) {
            return Ok(v);
        }
        self.eval_jac(x)?;
        let all = &self.jac_cache.as_ref().unwrap().1;
        let vals = self.jc_map.iter().map(|&k| all[k]).collect();
        let j = Rc::new(ScaledJac { tag: new_tag(), pat: self.jc_pat.clone(), vals, row_scale: self.dc.clone() });
        cache_put(&mut self.jc_cache, x.tag(), j.clone(), 2);
        Ok(j)
    }

    pub fn jac_d(&mut self, x: &V) -> R<Rc<ScaledJac>> {
        if let Some(v) = cache_get(&self.jd_cache, x.tag()) {
            return Ok(v);
        }
        self.eval_jac(x)?;
        let all = &self.jac_cache.as_ref().unwrap().1;
        let vals = self.jd_map.iter().map(|&k| all[k]).collect();
        let j = Rc::new(ScaledJac { tag: new_tag(), pat: self.jd_pat.clone(), vals, row_scale: self.dd.clone() });
        cache_put(&mut self.jd_cache, x.tag(), j.clone(), 2);
        Ok(j)
    }

    /// OrigIpoptNLP::h: TNLP Hessian at unscaled multipliers (dc*y_c, dd*y_d) and df*obj_factor.
    pub fn h(&mut self, x: &V, obj_factor: f64, yc: &V, yd: &V) -> R<Rc<SymHess>> {
        let key = (x.tag(), yc.tag(), yd.tag(), obj_factor.to_bits());
        if let Some((k, h)) = &self.h_cache {
            if *k == key {
                return Ok(h.clone());
            }
        }
        let nnz = self.h_pat.nnz();
        let mut vals = vec![0.0; nnz];
        let uyc: Vec<f64> = match &self.dc {
            Some(dc) => yc.iter().zip(dc.iter()).map(|(a, b)| a * b).collect(),
            None => yc.to_vec(),
        };
        let uyd: Vec<f64> = match &self.dd {
            Some(dd) => yd.iter().zip(dd.iter()).map(|(a, b)| a * b).collect(),
            None => yd.to_vec(),
        };
        let of = obj_factor * self.df;
        if !(of == 0.0 && asum(&uyc) == 0.0 && asum(&uyd) == 0.0) {
            self.full_lambda.iter_mut().for_each(|v| *v = 0.0);
            for (k, &i) in self.c_pos.iter().enumerate() {
                self.full_lambda[i] = uyc[k];
            }
            for (k, &i) in self.d_pos.iter().enumerate() {
                self.full_lambda[i] += uyd[k];
            }
            self.n_evals[4] += 1;
            let lam = std::mem::take(&mut self.full_lambda);
            let ok = self.tnlp.eval_h(x, of, &lam, &mut vals);
            self.full_lambda = lam;
            if !ok {
                return Err(EvalError);
            }
        }
        let h = Rc::new(SymHess { tag: new_tag(), pat: self.h_pat.clone(), vals });
        self.h_cache = Some((key, h.clone()));
        Ok(h)
    }

    pub fn unapply_c(&self, c: &[f64]) -> Vec<f64> {
        match &self.dc {
            Some(dc) => c.iter().zip(dc.iter()).map(|(a, b)| a / b).collect(),
            None => c.to_vec(),
        }
    }
    pub fn unapply_d(&self, d: &[f64]) -> Vec<f64> {
        match &self.dd {
            Some(dd) => d.iter().zip(dd.iter()).map(|(a, b)| a / b).collect(),
            None => d.to_vec(),
        }
    }
    pub fn apply_d(&self, d: &[f64]) -> Vec<f64> {
        match &self.dd {
            Some(dd) => d.iter().zip(dd.iter()).map(|(a, b)| a * b).collect(),
            None => d.to_vec(),
        }
    }
}
