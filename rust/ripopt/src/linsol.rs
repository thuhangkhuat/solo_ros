//! Sparse symmetric linear solver layer: port of IPOPT's TSymLinearSolver (triplet format,
//! no linear_system_scaling) and MumpsSolverInterface. The numerical MUMPS calls (job 1/2/3)
//! go through [`MumpsBackend`], implemented by the pure-Rust `rmumps` crate or, for
//! validation, by the real MUMPS library.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SymStatus {
    Success,
    Singular,
    WrongInertia,
    CallAgain,
    FatalError,
}

/// What IPOPT's MumpsSolverInterface asks of MUMPS (SYM=2, PAR=1, ICNTL(6)=7, ICNTL(7)=7,
/// ICNTL(8)=77, ICNTL(10)=0, ICNTL(13)=1, ICNTL(14)=1000).
pub trait MumpsBackend {
    /// Store the (1-based) triplet structure; duplicates are summed by the factorization.
    fn set_structure(&mut self, n: usize, irn: &[i32], jcn: &[i32]);
    /// JOB=1 with CNTL(1)=pivtol. Returns INFO(1).
    fn analyze(&mut self, a: &[f64], pivtol: f64) -> i32;
    /// JOB=2. Returns INFO(1) and INFOG(12) (number of negative pivots).
    fn factor(&mut self, a: &[f64]) -> (i32, i32);
    /// JOB=3, in place. Returns INFO(1).
    fn solve(&mut self, rhs: &mut [f64]) -> i32;
}

/// Port of MumpsSolverInterface (IPOPT 3.14.19). Note IPOPT only writes CNTL(1) at the
/// symbolic factorization, so IncreaseQuality() raises `pivtol` and forces a refactorization
/// but the factorization keeps the analysis-time threshold; that behaviour is kept.
pub struct MumpsInterface<B: MumpsBackend> {
    pub backend: B,
    pivtol: f64,
    pivtolmax: f64,
    pivtol_changed: bool,
    refactorize: bool,
    have_symbolic: bool,
    negevals: i32,
    pub n_factorizations: usize,
}

impl<B: MumpsBackend> MumpsInterface<B> {
    pub fn new(backend: B, pivtol: f64, pivtolmax: f64) -> Self {
        MumpsInterface {
            backend,
            pivtol,
            pivtolmax: pivtolmax.max(pivtol),
            pivtol_changed: false,
            refactorize: false,
            have_symbolic: false,
            negevals: -1,
            n_factorizations: 0,
        }
    }

    pub fn multi_solve(
        &mut self,
        new_matrix: bool,
        a: &[f64],
        rhs: &mut [f64],
        check_neg: bool,
        n_neg: i32,
    ) -> SymStatus {
        if self.pivtol_changed {
            self.pivtol_changed = false;
            if !new_matrix {
                self.refactorize = true;
                return SymStatus::CallAgain;
            }
        }
        if new_matrix || self.refactorize {
            if !self.have_symbolic {
                let info = self.backend.analyze(a, self.pivtol);
                if info == -6 {
                    return SymStatus::Singular;
                }
                if info < 0 {
                    return SymStatus::FatalError;
                }
                self.have_symbolic = true;
            }
            let r = self.factorization(a, check_neg, n_neg);
            if r != SymStatus::Success {
                return r;
            }
            self.refactorize = false;
        }
        if self.backend.solve(rhs) < 0 {
            return SymStatus::FatalError;
        }
        SymStatus::Success
    }

    fn factorization(&mut self, a: &[f64], check_neg: bool, n_neg: i32) -> SymStatus {
        self.n_factorizations += 1;
        let (info, neg) = self.backend.factor(a);
        if info == -10 {
            return SymStatus::Singular;
        }
        self.negevals = neg;
        if info < 0 {
            return SymStatus::FatalError;
        }
        if check_neg && n_neg != self.negevals {
            return SymStatus::WrongInertia;
        }
        SymStatus::Success
    }

    pub fn number_of_neg_evals(&self) -> i32 {
        self.negevals
    }

    pub fn increase_quality(&mut self) -> bool {
        if self.pivtol == self.pivtolmax {
            return false;
        }
        self.pivtol_changed = true;
        self.pivtol = self.pivtolmax.min(self.pivtol.powf(0.5));
        true
    }
}

/// Object-safe face of the linear solver for the KKT layer.
pub trait LinearSolver {
    fn set_structure(&mut self, n: usize, irn: &[i32], jcn: &[i32]);
    /// Values of the triplet matrix (`new_matrix` mirrors TSymLinearSolver's tag test).
    fn multi_solve(&mut self, new_matrix: bool, a: &[f64], rhs: &mut [f64], check_neg: bool, n_neg: i32) -> SymStatus;
    fn number_of_neg_evals(&self) -> i32;
    fn increase_quality(&mut self) -> bool;
    fn n_factorizations(&self) -> usize;
}

impl<B: MumpsBackend> LinearSolver for MumpsInterface<B> {
    fn set_structure(&mut self, n: usize, irn: &[i32], jcn: &[i32]) {
        self.backend.set_structure(n, irn, jcn);
        self.have_symbolic = false;
    }
    fn multi_solve(&mut self, new_matrix: bool, a: &[f64], rhs: &mut [f64], check_neg: bool, n_neg: i32) -> SymStatus {
        // TSymLinearSolver::MultiSolve: on CALL_AGAIN the values are handed over again and
        // MUMPS is called once more (now with refactorize set).
        loop {
            let r = MumpsInterface::multi_solve(self, new_matrix, a, rhs, check_neg, n_neg);
            if r != SymStatus::CallAgain {
                return r;
            }
        }
    }
    fn number_of_neg_evals(&self) -> i32 {
        MumpsInterface::number_of_neg_evals(self)
    }
    fn increase_quality(&mut self) -> bool {
        MumpsInterface::increase_quality(self)
    }
    fn n_factorizations(&self) -> usize {
        self.n_factorizations
    }
}
