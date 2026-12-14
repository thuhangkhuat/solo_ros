//! Dense vectors with change tags (IPOPT's TaggedObject) and the triplet-matrix kernels
//! (GenTMatrix, SymTMatrix, ScaledMatrix) with IPOPT's operation order.
use std::cell::Cell;
use std::ops::Deref;
use std::rc::Rc;

thread_local! { static NEXT_TAG: Cell<u64> = const { Cell::new(1) }; }

/// A fresh, never-reused tag (IPOPT bumps an object's tag on every change).
pub fn new_tag() -> u64 {
    NEXT_TAG.with(|c| {
        let t = c.get();
        c.set(t + 1);
        t
    })
}

#[derive(Debug)]
pub struct TV {
    tag: u64,
    v: Vec<f64>,
}

impl TV {
    pub fn tag(&self) -> u64 {
        self.tag
    }
}

impl Deref for TV {
    type Target = [f64];
    fn deref(&self) -> &[f64] {
        &self.v
    }
}

/// Immutable tagged vector (a new value always gets a new tag).
pub type V = Rc<TV>;

pub fn mk(v: Vec<f64>) -> V {
    Rc::new(TV { tag: new_tag(), v })
}

pub fn zeros(n: usize) -> V {
    mk(vec![0.0; n])
}

pub fn filled(n: usize, a: f64) -> V {
    mk(vec![a; n])
}

pub fn dot(a: &[f64], b: &[f64]) -> f64 {
    let mut s = 0.0;
    for i in 0..a.len() {
        s += a[i] * b[i];
    }
    s
}

pub fn asum(a: &[f64]) -> f64 {
    a.iter().map(|v| v.abs()).sum()
}

pub fn amax(a: &[f64]) -> f64 {
    let mut m = 0.0f64;
    for v in a {
        let x = v.abs();
        if x > m || x.is_nan() {
            m = x;
        }
    }
    m
}

pub fn nrm2(a: &[f64]) -> f64 {
    // reference dnrm2 (scaled sum of squares), as used by the netlib BLAS
    let mut scale = 0.0f64;
    let mut ssq = 1.0f64;
    for &x in a {
        if x != 0.0 {
            let ax = x.abs();
            if scale < ax {
                ssq = 1.0 + ssq * (scale / ax) * (scale / ax);
                scale = ax;
            } else {
                ssq += (ax / scale) * (ax / scale);
            }
        }
    }
    scale * ssq.sqrt()
}

pub fn sum(a: &[f64]) -> f64 {
    let mut s = 0.0;
    for v in a {
        s += v;
    }
    s
}

pub fn vmin(a: &[f64]) -> f64 {
    a.iter().cloned().fold(f64::INFINITY, f64::min)
}

pub fn vmax(a: &[f64]) -> f64 {
    a.iter().cloned().fold(f64::NEG_INFINITY, f64::max)
}

pub fn sum_logs(a: &[f64]) -> f64 {
    let mut s = 0.0;
    for v in a {
        s += v.ln();
    }
    s
}

/// DenseVector::FracToBound
pub fn frac_to_bound(x: &[f64], delta: &[f64], tau: f64) -> f64 {
    let mut alpha = 1.0f64;
    for i in 0..x.len() {
        if delta[i] < 0.0 {
            alpha = alpha.min(-tau / delta[i] * x[i]);
        }
    }
    alpha
}

/// y = c*y + a*v1 + b*v2 (DenseVector::AddTwoVectors; terms with a zero factor are skipped)
pub fn add_two(y: &mut [f64], a: f64, v1: &[f64], b: f64, v2: &[f64], c: f64) {
    for i in 0..y.len() {
        let mut t = if c == 0.0 { 0.0 } else { c * y[i] };
        if a != 0.0 {
            t = if c == 0.0 { a * v1[i] } else { t + a * v1[i] };
        }
        if b != 0.0 {
            t = if c == 0.0 && a == 0.0 { b * v2[i] } else { t + b * v2[i] };
        }
        y[i] = t;
    }
}

/// y = c*y + a*v (AddOneVector)
pub fn add_one(y: &mut [f64], a: f64, v: &[f64], c: f64) {
    for i in 0..y.len() {
        y[i] = if c == 0.0 { a * v[i] } else { c * y[i] + a * v[i] };
    }
}

pub fn axpy(y: &mut [f64], a: f64, x: &[f64]) {
    for i in 0..y.len() {
        y[i] += a * x[i];
    }
}

fn scal_or_zero(y: &mut [f64], beta: f64) {
    if beta != 0.0 {
        if beta != 1.0 {
            for v in y.iter_mut() {
                *v *= beta;
            }
        }
    } else {
        y.iter_mut().for_each(|v| *v = 0.0);
    }
}

/// Triplet sparsity pattern (0-based).
#[derive(Clone, Debug)]
pub struct Pattern {
    pub nrows: usize,
    pub ncols: usize,
    pub rows: Vec<usize>,
    pub cols: Vec<usize>,
}

impl Pattern {
    pub fn nnz(&self) -> usize {
        self.rows.len()
    }
}

/// GenTMatrix::MultVector: y = beta*y + alpha*A*x
pub fn gen_mult(p: &Pattern, vals: &[f64], alpha: f64, x: &[f64], beta: f64, y: &mut [f64]) {
    scal_or_zero(y, beta);
    for k in 0..p.rows.len() {
        y[p.rows[k]] += alpha * vals[k] * x[p.cols[k]];
    }
}

/// GenTMatrix::TransMultVector: y = beta*y + alpha*A^T*x
pub fn gen_tmult(p: &Pattern, vals: &[f64], alpha: f64, x: &[f64], beta: f64, y: &mut [f64]) {
    scal_or_zero(y, beta);
    for k in 0..p.rows.len() {
        y[p.cols[k]] += alpha * vals[k] * x[p.rows[k]];
    }
}

/// SymTMatrix::MultVector (one triangle stored)
pub fn sym_mult(p: &Pattern, vals: &[f64], alpha: f64, x: &[f64], beta: f64, y: &mut [f64]) {
    scal_or_zero(y, beta);
    for k in 0..p.rows.len() {
        let (i, j) = (p.rows[k], p.cols[k]);
        y[i] += alpha * vals[k] * x[j];
        if i != j {
            y[j] += alpha * vals[k] * x[i];
        }
    }
}

/// Jacobian block of the scaled NLP: unscaled triplet values and an optional row scaling
/// (IPOPT's ScaledMatrix around a GenTMatrix; there is never a column scaling here).
#[derive(Debug)]
pub struct ScaledJac {
    pub tag: u64,
    pub pat: Rc<Pattern>,
    pub vals: Vec<f64>,
    pub row_scale: Option<Rc<Vec<f64>>>,
}

impl ScaledJac {
    pub fn mult(&self, alpha: f64, x: &[f64], beta: f64, y: &mut [f64]) {
        match &self.row_scale {
            None => gen_mult(&self.pat, &self.vals, alpha, x, beta, y),
            Some(rs) => {
                scal_or_zero(y, beta);
                let mut t = vec![0.0; y.len()];
                gen_mult(&self.pat, &self.vals, 1.0, x, 0.0, &mut t);
                for i in 0..t.len() {
                    t[i] *= rs[i];
                }
                axpy(y, alpha, &t);
            }
        }
    }
    pub fn tmult(&self, alpha: f64, x: &[f64], beta: f64, y: &mut [f64]) {
        match &self.row_scale {
            None => gen_tmult(&self.pat, &self.vals, alpha, x, beta, y),
            Some(rs) => {
                scal_or_zero(y, beta);
                let xs: Vec<f64> = x.iter().zip(rs.iter()).map(|(a, b)| a * b).collect();
                let mut t = vec![0.0; y.len()];
                gen_tmult(&self.pat, &self.vals, 1.0, &xs, 0.0, &mut t);
                axpy(y, alpha, &t);
            }
        }
    }
    /// TripletHelper::FillValues for a ScaledMatrix
    pub fn fill_values(&self, out: &mut [f64]) {
        out.copy_from_slice(&self.vals);
        if let Some(rs) = &self.row_scale {
            for k in 0..out.len() {
                out[k] *= rs[self.pat.rows[k]];
            }
        }
    }
}

/// Hessian of the (scaled) Lagrangian in the TNLP's triplet structure.
#[derive(Debug)]
pub struct SymHess {
    pub tag: u64,
    pub pat: Rc<Pattern>,
    pub vals: Vec<f64>,
}
