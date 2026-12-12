//! `rmumps`: a Rust port of the MUMPS 5.8.2 code path that IPOPT's MumpsSolverInterface
//! drives on one process: symmetric indefinite matrices (SYM=2), MC64-based symmetric
//! scaling and 2x2 pairing computed at analysis (ICNTL(6)=7, ICNTL(8)=77, KEEP(52)=-2),
//! constrained AMF ordering (KEEP(95)=3), GINP94 symbolic factorization, tree
//! amalgamation and reordering, multifrontal LDL^T with threshold 1x1/2x2 pivoting and
//! delayed pivots, and the forward/backward solve.
//!
//! The port keeps MUMPS's algorithms and their order of operations. Branches that IPOPT's
//! configuration can reach but that this port does not implement return
//! [`UNSUPPORTED`] instead of silently doing something else.
pub mod ana_o;
pub mod fac;
pub mod mc64;
pub mod ordering;
pub mod tree;

/// INFO(1) returned when a MUMPS branch outside the ported path would be needed.
pub const UNSUPPORTED: i32 = -9990;

/// Result of the analysis phase.
#[derive(Clone, Debug)]
pub struct Analysis {
    pub tree: tree::Tree,
    /// ROWSCA = COLSCA (1-based)
    pub scaling: Vec<f64>,
    /// KEEP(93), KEEP(94) after SET_CONSTRAINTS
    pub keep93: i32,
    pub keep94: i32,
    pub arrow: fac::Arrow,
}

pub struct Mumps {
    n: usize,
    irn: Vec<i32>,
    jcn: Vec<i32>,
    pivtol: f64,
    keep265: i32,
    pub analysis: Option<Analysis>,
    pub factors: Option<fac::Factors>,
    store: fac::Factors,
    work: fac::Work,
}

impl Default for Mumps {
    fn default() -> Self {
        Self::new()
    }
}

impl Mumps {
    pub fn new() -> Self {
        Mumps { n: 0, irn: vec![0], jcn: vec![0], pivtol: 0.0, keep265: 0, analysis: None, factors: None, store: fac::Factors::default(), work: fac::Work::default() }
    }

    /// Store the 1-based triplet structure (lower or upper entries, duplicates allowed).
    pub fn set_structure(&mut self, n: usize, irn: &[i32], jcn: &[i32]) {
        self.n = n;
        self.irn = std::iter::once(0).chain(irn.iter().copied()).collect();
        self.jcn = std::iter::once(0).chain(jcn.iter().copied()).collect();
        self.analysis = None;
        self.factors = None;
    }

    /// JOB=1. Returns INFO(1).
    pub fn analyze(&mut self, a: &[f64], pivtol: f64) -> i32 {
        self.pivtol = pivtol;
        match self.analyze_inner(a) {
            Ok(an) => {
                self.analysis = Some(an);
                0
            }
            Err(e) => {
                self.analysis = None;
                e
            }
        }
    }

    fn analyze_inner(&mut self, a_vals: &[f64]) -> Result<Analysis, i32> {
        let n = self.n;
        let a: Vec<f64> = std::iter::once(0.0).chain(a_vals.iter().copied()).collect();
        // DMUMPS_ANA_DRIVER resets KEEP(264), KEEP(265)
        self.keep265 = 0;
        let o = ana_o::ana_o(n, &self.irn, &self.jcn, &a);
        if o.info1 < 0 {
            return Err(o.info1);
        }
        if o.keep95 != 3 {
            return Err(UNSUPPORTED);
        }
        let rowsca = o.rowsca.clone().ok_or(UNSUPPORTED)?;
        let nz = self.irn.len() - 1;
        let liw = 2 * nz + n + 1;
        // DMUMPS_ANA_F
        let (_g0, nbqd) = ordering::ana_gnew(n, &self.irn, &self.jcn, liw, &mut self.keep265);
        if nbqd > 0 {
            return Err(UNSUPPORTED); // KEEP(95) would be reset to 1
        }
        let mut piv = o.piv.clone();
        let (mut k93, mut k94) = (o.keep93, o.keep94);
        let mut constraint = ordering::set_constraints(n, &mut piv, &o.zerodiag, &rowsca, &mut k93, &mut k94);
        let g = ordering::ldlt_compress(n, &self.irn, &self.jcn, &piv, k93, k94, liw);
        let ncmp = g.n;
        let mut nv = vec![0i32; ncmp + 1];
        for i in 1..=ncmp {
            nv[i] = if i <= (k93 / 2) as usize { 2 } else { 1 };
        }
        let amf = ordering::cst_amf(g, 2 * n, &nv, &mut constraint);
        if amf.ncmpa < 0 {
            return Err(-9999);
        }
        let ikeep1 = ordering::expand_permutation(n, ncmp, k94, k93, &piv, &amf.last);
        // KEEP(106) = 2: symbolic factorization by GINP94 on the uncompressed graph
        let (g2, _) = ordering::ana_gnew(n, &self.irn, &self.jcn, liw, &mut self.keep265);
        let (colcount, parent) = ordering::wrap_ginp94(&g2, &ikeep1);
        let nemin = 5; // KEEP(1); CNTL(4) < 0 keeps NEMIN = KEEP(1)
        let l = tree::ana_lnew(n, &parent, &colcount, nemin);
        let mut t = tree::build_steps(n, &l);
        tree::reorder_tree(&mut t);
        tree::sort_perm(&mut t);
        let arrow = fac::build_arrow(n, &self.irn, &self.jcn, &t);
        Ok(Analysis { tree: t, scaling: rowsca, keep93: k93, keep94: k94, arrow })
    }

    /// JOB=2. Returns (INFO(1), INFOG(12)).
    pub fn factor(&mut self, a_vals: &[f64]) -> (i32, i32) {
        let mut f = self.factors.take().unwrap_or_else(|| std::mem::take(&mut self.store));
        let Some(an) = self.analysis.as_ref() else { return (UNSUPPORTED, 0) };
        let a: Vec<f64> = std::iter::once(0.0).chain(a_vals.iter().copied()).collect();
        match fac::factor(&an.tree, &an.arrow, &an.scaling, &self.irn, &self.jcn, &a, self.pivtol, &mut f, &mut self.work) {
            Ok(()) => {
                let neg = f.nneg;
                self.factors = Some(f);
                (0, neg)
            }
            Err(e) => {
                self.store = f;
                (e, 0)
            }
        }
    }

    /// JOB=3 in place. Returns INFO(1).
    pub fn solve(&mut self, rhs: &mut [f64]) -> i32 {
        match (self.factors.as_ref(), self.analysis.as_ref()) {
            (Some(f), Some(an)) => {
                fac::solve(f, &an.scaling, rhs);
                0
            }
            _ => UNSUPPORTED,
        }
    }
}
