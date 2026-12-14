//! IPOPT's algorithm objects for the configuration CasADi/upstream uses (exact Hessian,
//! monotone mu, filter line search with SOC/watchdog/soft restoration, PD full-space solver,
//! optimality-error convergence test). One generic [`Alg`] runs both the original problem
//! and the restoration-phase problem, as IpoptAlgorithm does with its two builders.
use crate::kkt::*;
use crate::linsol::SymStatus;
use crate::nlp::*;
use crate::vec::*;
use std::cell::RefCell;
use std::rc::Rc;
use std::time::Instant;

/// IteratesVector
#[derive(Clone, Debug)]
pub struct It {
    pub x: V,
    pub s: V,
    pub yc: V,
    pub yd: V,
    pub zl: V,
    pub zu: V,
    pub vl: V,
    pub vu: V,
}

impl It {
    pub fn comps(&self) -> [&V; 8] {
        [&self.x, &self.s, &self.yc, &self.yd, &self.zl, &self.zu, &self.vl, &self.vu]
    }
    pub fn amax(&self) -> f64 {
        self.comps().iter().map(|v| amax(v)).fold(0.0, f64::max)
    }
}

/// Plain (mutable) iterates vector used inside the linear-system solves.
#[derive(Clone, Debug, Default)]
pub struct Iv {
    pub x: Vec<f64>,
    pub s: Vec<f64>,
    pub yc: Vec<f64>,
    pub yd: Vec<f64>,
    pub zl: Vec<f64>,
    pub zu: Vec<f64>,
    pub vl: Vec<f64>,
    pub vu: Vec<f64>,
}

impl Iv {
    fn comps(&self) -> [&Vec<f64>; 8] {
        [&self.x, &self.s, &self.yc, &self.yd, &self.zl, &self.zu, &self.vl, &self.vu]
    }
    fn comps_mut(&mut self) -> [&mut Vec<f64>; 8] {
        [&mut self.x, &mut self.s, &mut self.yc, &mut self.yd, &mut self.zl, &mut self.zu, &mut self.vl, &mut self.vu]
    }
    fn zeros_like(it: &It) -> Iv {
        Iv {
            x: vec![0.0; it.x.len()],
            s: vec![0.0; it.s.len()],
            yc: vec![0.0; it.yc.len()],
            yd: vec![0.0; it.yd.len()],
            zl: vec![0.0; it.zl.len()],
            zu: vec![0.0; it.zu.len()],
            vl: vec![0.0; it.vl.len()],
            vu: vec![0.0; it.vu.len()],
        }
    }
    fn amax(&self) -> f64 {
        self.comps().iter().map(|v| amax(v)).fold(0.0, f64::max)
    }
    pub fn into_it(self) -> It {
        It {
            x: mk(self.x),
            s: mk(self.s),
            yc: mk(self.yc),
            yd: mk(self.yd),
            zl: mk(self.zl),
            zu: mk(self.zu),
            vl: mk(self.vl),
            vu: mk(self.vu),
        }
    }
    #[allow(dead_code)]
    fn from_it(it: &It) -> Iv {
        Iv {
            x: it.x.to_vec(),
            s: it.s.to_vec(),
            yc: it.yc.to_vec(),
            yd: it.yd.to_vec(),
            zl: it.zl.to_vec(),
            zu: it.zu.to_vec(),
            vl: it.vl.to_vec(),
            vu: it.vu.to_vec(),
        }
    }
}

/// Exceptions thrown inside IpoptAlgorithm::Optimize.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Exc {
    TinyStep,
    AcceptablePoint,
    LocallyInfeasible,
    RestoConvergedToFeasible,
    RestoFailed,
    RestoMaxIter,
    RestoCpuTimeExceeded,
    RestoUserStop,
    StepComputationFailed,
    EvalError,
    FeasibilityProblemSolved,
    InternalAbort,
}

impl From<EvalError> for Exc {
    fn from(_: EvalError) -> Exc {
        Exc::EvalError
    }
}

pub type XR<T> = Result<T, Exc>;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SolverReturn {
    Success,
    MaxIterExceeded,
    CpuTimeExceeded,
    StopAtTinyStep,
    StopAtAcceptablePoint,
    LocalInfeasibility,
    UserRequestedStop,
    FeasiblePointFound,
    DivergingIterates,
    RestorationFailure,
    ErrorInStepComputation,
    InvalidNumberDetected,
    InternalError,
}

impl SolverReturn {
    /// ApplicationReturnStatus code and name (IpReturnCodes_inc.h).
    pub fn app_status(self) -> (i32, &'static str) {
        match self {
            SolverReturn::Success => (0, "Solve_Succeeded"),
            SolverReturn::StopAtAcceptablePoint => (1, "Solved_To_Acceptable_Level"),
            SolverReturn::LocalInfeasibility => (2, "Infeasible_Problem_Detected"),
            SolverReturn::StopAtTinyStep => (3, "Search_Direction_Becomes_Too_Small"),
            SolverReturn::DivergingIterates => (4, "Diverging_Iterates"),
            SolverReturn::UserRequestedStop => (5, "User_Requested_Stop"),
            SolverReturn::FeasiblePointFound => (6, "Feasible_Point_Found"),
            SolverReturn::MaxIterExceeded => (-1, "Maximum_Iterations_Exceeded"),
            SolverReturn::CpuTimeExceeded => (-4, "Maximum_CpuTime_Exceeded"),
            SolverReturn::RestorationFailure => (-2, "Restoration_Failed"),
            SolverReturn::ErrorInStepComputation => (-3, "Error_In_Step_Computation"),
            SolverReturn::InvalidNumberDetected => (-13, "Invalid_Number_Detected"),
            SolverReturn::InternalError => (-199, "Internal_Error"),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Conv {
    Continue,
    Converged,
    ConvergedToAcceptablePoint,
    MaxIterExceeded,
    CpuTimeExceeded,
    Diverging,
    UserStop,
}

/// Algorithmic options (IPOPT defaults, overridden by the user options that upstream sets).
#[derive(Clone, Debug)]
pub struct Options {
    pub tol: f64,
    pub max_iter: i32,
    pub max_cpu_time: f64,
    pub acceptable_tol: f64,
    pub acceptable_iter: i32,
    pub acceptable_dual_inf_tol: f64,
    pub acceptable_constr_viol_tol: f64,
    pub acceptable_compl_inf_tol: f64,
    pub acceptable_obj_change_tol: f64,
    pub dual_inf_tol: f64,
    pub constr_viol_tol: f64,
    pub compl_inf_tol: f64,
    pub diverging_iterates_tol: f64,
    pub mu_target: f64,
    pub s_max: f64,
    pub kappa_d: f64,
    pub slack_move: f64,
    pub mu_init: f64,
    pub barrier_tol_factor: f64,
    pub mu_linear_decrease_factor: f64,
    pub mu_superlinear_decrease_power: f64,
    pub mu_allow_fast_monotone_decrease: bool,
    pub tau_min: f64,
    pub bound_push: f64,
    pub bound_frac: f64,
    pub slack_bound_push: f64,
    pub slack_bound_frac: f64,
    pub bound_mult_init_val: f64,
    pub constr_mult_init_max: f64,
    pub kappa_sigma: f64,
    pub alpha_red_factor: f64,
    pub tiny_step_tol: f64,
    pub tiny_step_y_tol: f64,
    pub watchdog_shortened_iter_trigger: i32,
    pub watchdog_trial_iter_max: i32,
    pub soft_resto_pderror_reduction_factor: f64,
    pub max_soft_resto_iters: i32,
    pub theta_max_fact: f64,
    pub resto_theta_max_fact: f64,
    pub theta_min_fact: f64,
    pub eta_phi: f64,
    pub delta: f64,
    pub s_phi: f64,
    pub s_theta: f64,
    pub gamma_phi: f64,
    pub gamma_theta: f64,
    pub alpha_min_frac: f64,
    pub max_soc: i32,
    pub kappa_soc: f64,
    pub obj_max_inc: f64,
    pub max_filter_resets: i32,
    pub filter_reset_trigger: i32,
    pub min_refinement_steps: i32,
    pub max_refinement_steps: i32,
    pub residual_ratio_max: f64,
    pub residual_ratio_singular: f64,
    pub residual_improvement_factor: f64,
    pub required_infeasibility_reduction: f64,
    pub max_resto_iter: i32,
    pub resto_penalty_parameter: f64,
    pub resto_proximity_weight: f64,
    pub bound_mult_reset_threshold: f64,
    pub constr_mult_reset_threshold: f64,
    pub mumps_pivtol: f64,
    pub mumps_pivtolmax: f64,
    pub nlp: NlpOptions,
}

impl Default for Options {
    fn default() -> Self {
        Options {
            tol: 1e-8,
            max_iter: 3000,
            max_cpu_time: 1e20,
            acceptable_tol: 1e-6,
            acceptable_iter: 15,
            acceptable_dual_inf_tol: 1e10,
            acceptable_constr_viol_tol: 1e-2,
            acceptable_compl_inf_tol: 1e-2,
            acceptable_obj_change_tol: 1e20,
            dual_inf_tol: 1.0,
            constr_viol_tol: 1e-4,
            compl_inf_tol: 1e-4,
            diverging_iterates_tol: 1e20,
            mu_target: 0.0,
            s_max: 100.0,
            kappa_d: 1e-5,
            slack_move: f64::EPSILON.powf(0.75),
            mu_init: 0.1,
            barrier_tol_factor: 10.0,
            mu_linear_decrease_factor: 0.2,
            mu_superlinear_decrease_power: 1.5,
            mu_allow_fast_monotone_decrease: true,
            tau_min: 0.99,
            bound_push: 0.01,
            bound_frac: 0.01,
            slack_bound_push: 0.01,
            slack_bound_frac: 0.01,
            bound_mult_init_val: 1.0,
            constr_mult_init_max: 1000.0,
            kappa_sigma: 1e10,
            alpha_red_factor: 0.5,
            tiny_step_tol: 10.0 * f64::EPSILON,
            tiny_step_y_tol: 1e-2,
            watchdog_shortened_iter_trigger: 10,
            watchdog_trial_iter_max: 3,
            soft_resto_pderror_reduction_factor: 0.9999,
            max_soft_resto_iters: 10,
            theta_max_fact: 1e4,
            resto_theta_max_fact: 1e8,
            theta_min_fact: 1e-4,
            eta_phi: 1e-8,
            delta: 1.0,
            s_phi: 2.3,
            s_theta: 1.1,
            gamma_phi: 1e-8,
            gamma_theta: 1e-5,
            alpha_min_frac: 0.05,
            max_soc: 4,
            kappa_soc: 0.99,
            obj_max_inc: 5.0,
            max_filter_resets: 5,
            filter_reset_trigger: 5,
            min_refinement_steps: 1,
            max_refinement_steps: 10,
            residual_ratio_max: 1e-10,
            residual_ratio_singular: 1e-5,
            residual_improvement_factor: 0.999999999,
            required_infeasibility_reduction: 0.9,
            max_resto_iter: 3_000_000,
            resto_penalty_parameter: 1e3,
            resto_proximity_weight: 1.0,
            bound_mult_reset_threshold: 1e3,
            constr_mult_reset_threshold: 0.0,
            mumps_pivtol: 1e-6,
            mumps_pivtolmax: 0.1,
            nlp: NlpOptions {
                bound_relax_factor: 1e-8,
                constr_viol_tol: 1e-4,
                nlp_scaling_max_gradient: 100.0,
                nlp_scaling_min_value: 1e-8,
                obj_scaling_factor: 1.0,
            },
        }
    }
}

/// The problem seen by the algorithm (IpoptNLP), plus the hooks in which the original and
/// the restoration-phase algorithms differ (iterate initializer, convergence check,
/// restoration phase object).
pub trait IpNlp: Sized {
    fn nx(&self) -> usize;
    fn nc(&self) -> usize;
    fn nd(&self) -> usize;
    fn x_l(&self) -> V;
    fn x_u(&self) -> V;
    fn d_l(&self) -> V;
    fn d_u(&self) -> V;
    fn px_l(&self) -> &[usize];
    fn px_u(&self) -> &[usize];
    fn pd_l(&self) -> &[usize];
    fn pd_u(&self) -> &[usize];
    fn adjust_bounds(&mut self, xl: V, xu: V, dl: V, du: V);
    fn depends_on_mu(&self) -> bool;
    fn f(&mut self, x: &V, mu: f64) -> R<f64>;
    fn grad_f(&mut self, x: &V, mu: f64) -> R<V>;
    fn c(&mut self, x: &V) -> R<V>;
    fn d(&mut self, x: &V) -> R<V>;
    fn jac_c(&mut self, x: &V) -> R<Jac>;
    fn jac_d(&mut self, x: &V) -> R<Jac>;
    fn h(&mut self, x: &V, obj_factor: f64, yc: &V, yd: &V, mu: f64) -> R<Hess>;
    /// df of the gradient-based scaling (1 for the restoration NLP)
    fn obj_scale(&self) -> f64;
    fn unapply_c(&self, c: &[f64]) -> Vec<f64>;
    fn unapply_d(&self, d: &[f64]) -> Vec<f64>;
    fn apply_d(&self, d: &[f64]) -> Vec<f64>;
    fn is_resto(&self) -> bool;
    /// (nx, nc, nd) of the original problem (for the restoration-phase KKT reduction)
    fn orig_dims(&self) -> (usize, usize, usize);
    /// TNLP intermediate callback; false requests a stop
    fn intermediate(&mut self, mode: i32, iter: i32, obj: f64, inf_pr: f64, inf_du: f64, mu: f64) -> bool;
    fn patterns(&self) -> (Rc<Pattern>, Rc<Pattern>, Rc<Pattern>);
    fn init_iterates(alg: &mut Alg<Self>) -> XR<()>;
    fn check_convergence(alg: &mut Alg<Self>, callback: bool) -> XR<Conv>;
    fn perform_restoration(alg: &mut Alg<Self>) -> XR<bool>;
}

pub struct Filter {
    entries: Vec<(f64, f64, i32)>,
}

impl Filter {
    fn acceptable(&self, phi: f64, theta: f64) -> bool {
        self.entries.iter().all(|&(p, t, _)| phi <= p || theta <= t)
    }
    fn add(&mut self, phi: f64, theta: f64, iter: i32) {
        self.entries.retain(|&(p, t, _)| !(phi <= p && theta <= t));
        self.entries.push((phi, theta, iter));
    }
    fn clear(&mut self) {
        self.entries.clear();
    }
}

/// BacktrackingLineSearch + FilterLSAcceptor state.
pub struct Ls {
    rigorous: bool,
    skipped_line_search: bool,
    tiny_step_last_iteration: bool,
    fallback_activated: bool,
    in_soft_resto_phase: bool,
    soft_resto_counter: i32,
    count_successive_shortened_steps: i32,
    acceptable_iterate: Option<It>,
    last_mu: f64,
    in_watchdog: bool,
    watchdog_iterate: Option<It>,
    watchdog_delta: Option<It>,
    watchdog_shortened_iter: i32,
    watchdog_trial_iter: i32,
    watchdog_alpha_primal_test: f64,
    // filter acceptor
    theta_max: f64,
    theta_min: f64,
    pub filter: Filter,
    pub reference_theta: f64,
    pub reference_barr: f64,
    reference_grad_barr_t_delta: f64,
    watchdog_theta: f64,
    watchdog_barr: f64,
    watchdog_grad_barr_t_delta: f64,
    last_rejection_due_to_filter: bool,
    count_successive_filter_rejections: i32,
    n_filter_resets: i32,
}

impl Default for Ls {
    fn default() -> Self {
        Ls {
            rigorous: true,
            skipped_line_search: false,
            tiny_step_last_iteration: false,
            fallback_activated: false,
            in_soft_resto_phase: false,
            soft_resto_counter: 0,
            count_successive_shortened_steps: 0,
            acceptable_iterate: None,
            last_mu: -1.0,
            in_watchdog: false,
            watchdog_iterate: None,
            watchdog_delta: None,
            watchdog_shortened_iter: 0,
            watchdog_trial_iter: 0,
            watchdog_alpha_primal_test: 0.0,
            theta_max: -1.0,
            theta_min: -1.0,
            filter: Filter { entries: vec![] },
            reference_theta: 0.0,
            reference_barr: 0.0,
            reference_grad_barr_t_delta: 0.0,
            watchdog_theta: 0.0,
            watchdog_barr: 0.0,
            watchdog_grad_barr_t_delta: 0.0,
            last_rejection_due_to_filter: false,
            count_successive_filter_rejections: 0,
            n_filter_resets: 0,
        }
    }
}

#[derive(Clone, Copy, PartialEq)]
pub enum Norm {
    One,
    Max,
}

fn norm_of(t: Norm, vs: &[&[f64]]) -> f64 {
    match t {
        Norm::One => {
            let mut r = 0.0;
            for v in vs {
                r += asum(v);
            }
            r
        }
        Norm::Max => {
            let mut r = 0.0f64;
            for v in vs {
                r = r.max(amax(v));
            }
            r
        }
    }
}

fn expand_add(y: &mut [f64], pos: &[usize], alpha: f64, x: &[f64]) {
    for i in 0..pos.len() {
        y[pos[i]] += alpha * x[i];
    }
}

/// Px^T x
fn gather(pos: &[usize], x: &[f64]) -> Vec<f64> {
    pos.iter().map(|&p| x[p]).collect()
}

pub struct Alg<N: IpNlp> {
    pub nlp: N,
    pub o: Options,
    pub aug: Rc<RefCell<StdAug>>,
    resto_aug: RestoAugCache,
    // IpoptData
    pub curr: Option<It>,
    pub trial: Option<It>,
    pub delta: Option<It>,
    pub w: Option<Hess>,
    pub mu: f64,
    pub tau: f64,
    pub tol: f64,
    pub iter: i32,
    pub start_time: Instant,
    tiny_step_flag: bool,
    pub info_alpha_primal: f64,
    pub info_alpha_dual: f64,
    pub info_regu_x: f64,
    pub info_ls_count: i32,
    pub info_char: char,
    pub info_string: String,
    // calculated-quantities caches
    slack_curr: [Option<(u64, V)>; 4],
    slack_trial: [Option<(u64, V)>; 4],
    n_adjusted: [i32; 4],
    dampind: Option<[V; 4]>,
    sigma_cache: Option<(Vec<u64>, V, V)>,
    // PDFullSpaceSolver + perturbation handler
    pub pert: Perturb,
    augsys_improved: bool,
    pd_deps: Option<Vec<u64>>,
    // MonotoneMuUpdate
    mu_initialized: bool,
    first_iter_resto: bool,
    // OptimalityErrorConvergenceCheck (+ RestoConvergenceCheck)
    acceptable_counter: i32,
    curr_obj_val: f64,
    last_obj_val: f64,
    last_obj_val_iter: i32,
    pub first_resto_iter: bool,
    pub successive_resto_iter: i32,
    pub ls: Ls,
    pub n_restorations: i32,
}

impl<N: IpNlp> Alg<N> {
    pub fn new(nlp: N, o: Options, aug: Rc<RefCell<StdAug>>) -> Self {
        let resto = nlp.is_resto();
        let tau = o.tau_min.max(1.0 - o.mu_init);
        Alg {
            nlp,
            aug,
            resto_aug: RestoAugCache::default(),
            curr: None,
            trial: None,
            delta: None,
            w: None,
            mu: o.mu_init,
            tau,
            tol: o.tol,
            iter: 0,
            start_time: Instant::now(),
            tiny_step_flag: false,
            info_alpha_primal: 0.0,
            info_alpha_dual: 0.0,
            info_regu_x: 0.0,
            info_ls_count: 0,
            info_char: ' ',
            info_string: String::new(),
            slack_curr: Default::default(),
            slack_trial: Default::default(),
            n_adjusted: [0; 4],
            dampind: None,
            sigma_cache: None,
            pert: Perturb::default(),
            augsys_improved: false,
            pd_deps: None,
            mu_initialized: false,
            first_iter_resto: resto,
            acceptable_counter: 0,
            curr_obj_val: -1e50,
            last_obj_val: 0.0,
            last_obj_val_iter: -1,
            first_resto_iter: true,
            successive_resto_iter: 0,
            ls: Ls::default(),
            n_restorations: 0,
            o,
        }
    }

    pub fn into_nlp(self) -> N {
        self.nlp
    }

    pub fn curr(&self) -> &It {
        self.curr.as_ref().unwrap()
    }
    pub fn trial(&self) -> &It {
        self.trial.as_ref().unwrap()
    }

    pub fn set_trial(&mut self, t: It) {
        self.trial = Some(t);
    }

    /// IpoptData::AcceptTrialPoint
    pub fn data_accept_trial(&mut self) {
        self.curr = self.trial.take();
    }

    // ---------------------------------------------------------------- slacks
    fn slack_parts(&self, k: usize, it: &It) -> (V, V, Vec<usize>, V, bool) {
        match k {
            0 => (it.x.clone(), self.nlp.x_l(), self.nlp.px_l().to_vec(), it.zl.clone(), true),
            1 => (it.x.clone(), self.nlp.x_u(), self.nlp.px_u().to_vec(), it.zu.clone(), false),
            2 => (it.s.clone(), self.nlp.d_l(), self.nlp.pd_l().to_vec(), it.vl.clone(), true),
            _ => (it.s.clone(), self.nlp.d_u(), self.nlp.pd_u().to_vec(), it.vu.clone(), false),
        }
    }

    /// CalculateSafeSlack
    fn safe_slack(&self, slack: &mut Vec<f64>, bound: &[f64], mult: &[f64]) -> i32 {
        if slack.is_empty() {
            return 0;
        }
        let mu = self.mu;
        let mut s_min = f64::EPSILON * 1f64.min(mu);
        if s_min == 0.0 {
            s_min = f64::MIN_POSITIVE;
        }
        if vmin(slack) >= s_min {
            return 0;
        }
        let mut count = 0;
        for i in 0..slack.len() {
            let flagged = slack[i] < s_min;
            let s = slack[i].max(0.0);
            let mut t = if flagged {
                count += 1;
                ((mu / mult[i]).max(s_min) - s) + s
            } else {
                s
            };
            let t_max = 1f64.max(bound[i].abs()) * self.o.slack_move + s;
            t = t.min(t_max);
            slack[i] = t;
        }
        count
    }

    fn calc_slack(&self, k: usize, it: &It) -> (Vec<f64>, i32) {
        let (v, b, p, _, lower) = self.slack_parts(k, it);
        let mut s: Vec<f64> = (0..b.len()).map(|i| if lower { v[p[i]] - b[i] } else { b[i] - v[p[i]] }).collect();
        let (_, _, _, m, _) = self.slack_parts(k, self.curr());
        let n = self.safe_slack(&mut s, &b, &m);
        (s, n)
    }

    pub fn curr_slack(&mut self, k: usize) -> V {
        let it = self.curr().clone();
        let tag = if k < 2 { it.x.tag() } else { it.s.tag() };
        if let Some((t, v)) = &self.slack_curr[k] {
            if *t == tag {
                return v.clone();
            }
        }
        let v = match &self.slack_trial[k] {
            Some((t, v)) if *t == tag => v.clone(),
            _ => {
                let (s, n) = self.calc_slack(k, &it);
                self.n_adjusted[k] = n;
                mk(s)
            }
        };
        self.slack_curr[k] = Some((tag, v.clone()));
        v
    }

    pub fn trial_slack(&mut self, k: usize) -> V {
        self.n_adjusted[k] = 0;
        let it = self.trial().clone();
        let tag = if k < 2 { it.x.tag() } else { it.s.tag() };
        if let Some((t, v)) = &self.slack_trial[k] {
            if *t == tag {
                return v.clone();
            }
        }
        let v = match &self.slack_curr[k] {
            Some((t, v)) if *t == tag => v.clone(),
            _ => {
                let (s, n) = self.calc_slack(k, &it);
                self.n_adjusted[k] = n;
                mk(s)
            }
        };
        self.slack_trial[k] = Some((tag, v.clone()));
        v
    }

    fn curr_slacks(&mut self) -> [V; 4] {
        [self.curr_slack(0), self.curr_slack(1), self.curr_slack(2), self.curr_slack(3)]
    }
    fn trial_slacks(&mut self) -> [V; 4] {
        [self.trial_slack(0), self.trial_slack(1), self.trial_slack(2), self.trial_slack(3)]
    }

    fn mults(it: &It) -> [V; 4] {
        [it.zl.clone(), it.zu.clone(), it.vl.clone(), it.vu.clone()]
    }

    fn dampind(&mut self) -> [V; 4] {
        if self.dampind.is_none() {
            let nx = self.nlp.nx();
            let ns = self.nlp.nd();
            let mut tx = vec![0.0; nx];
            expand_add(&mut tx, self.nlp.px_l(), 1.0, &vec![1.0; self.nlp.px_l().len()]);
            expand_add(&mut tx, self.nlp.px_u(), -1.0, &vec![1.0; self.nlp.px_u().len()]);
            let mut ts = vec![0.0; ns];
            expand_add(&mut ts, self.nlp.pd_l(), 1.0, &vec![1.0; self.nlp.pd_l().len()]);
            expand_add(&mut ts, self.nlp.pd_u(), -1.0, &vec![1.0; self.nlp.pd_u().len()]);
            let neg = |v: Vec<f64>| v.into_iter().map(|a| -a).collect::<Vec<_>>();
            self.dampind = Some([
                mk(gather(self.nlp.px_l(), &tx)),
                mk(neg(gather(self.nlp.px_u(), &tx))),
                mk(gather(self.nlp.pd_l(), &ts)),
                mk(neg(gather(self.nlp.pd_u(), &ts))),
            ]);
        }
        self.dampind.clone().unwrap()
    }

    // ---------------------------------------------------------------- evaluations
    pub fn curr_f(&mut self) -> XR<f64> {
        let x = self.curr().x.clone();
        Ok(self.nlp.f(&x, self.mu)?)
    }
    pub fn trial_f(&mut self) -> XR<f64> {
        let x = self.trial().x.clone();
        Ok(self.nlp.f(&x, self.mu)?)
    }
    pub fn curr_grad_f(&mut self) -> XR<V> {
        let x = self.curr().x.clone();
        Ok(self.nlp.grad_f(&x, self.mu)?)
    }
    pub fn curr_c(&mut self) -> XR<V> {
        let x = self.curr().x.clone();
        Ok(self.nlp.c(&x)?)
    }
    pub fn trial_c(&mut self) -> XR<V> {
        let x = self.trial().x.clone();
        Ok(self.nlp.c(&x)?)
    }
    pub fn curr_d(&mut self) -> XR<V> {
        let x = self.curr().x.clone();
        Ok(self.nlp.d(&x)?)
    }
    pub fn trial_d(&mut self) -> XR<V> {
        let x = self.trial().x.clone();
        Ok(self.nlp.d(&x)?)
    }
    pub fn curr_d_minus_s(&mut self) -> XR<Vec<f64>> {
        let d = self.curr_d()?;
        let s = self.curr().s.clone();
        Ok(d.iter().zip(s.iter()).map(|(a, b)| a - b).collect())
    }
    pub fn trial_d_minus_s(&mut self) -> XR<Vec<f64>> {
        let d = self.trial_d()?;
        let s = self.trial().s.clone();
        Ok(d.iter().zip(s.iter()).map(|(a, b)| a - b).collect())
    }
    pub fn curr_jac_c(&mut self) -> XR<Jac> {
        let x = self.curr().x.clone();
        Ok(self.nlp.jac_c(&x)?)
    }
    pub fn curr_jac_d(&mut self) -> XR<Jac> {
        let x = self.curr().x.clone();
        Ok(self.nlp.jac_d(&x)?)
    }

    fn barrier_term(&mut self, mu: f64, sl: &[V; 4]) -> f64 {
        let mut r = 0.0;
        for s in sl {
            r += sum_logs(s);
        }
        r *= -mu;
        if self.o.kappa_d > 0.0 {
            let di = self.dampind();
            for k in 0..4 {
                let t: Vec<f64> = sl[k].iter().zip(di[k].iter()).map(|(a, b)| a * b).collect();
                r += self.o.kappa_d * mu * asum(&t);
            }
        }
        r
    }

    pub fn curr_barrier_obj(&mut self) -> XR<f64> {
        let f = self.curr_f()?;
        let sl = self.curr_slacks();
        Ok(f + self.barrier_term(self.mu, &sl))
    }

    pub fn trial_barrier_obj(&mut self) -> XR<f64> {
        let f = self.trial_f()?;
        let sl = self.trial_slacks();
        Ok(f + self.barrier_term(self.mu, &sl))
    }

    fn curr_grad_barrier_obj_x(&mut self) -> XR<Vec<f64>> {
        let mu = self.mu;
        let mut t = self.curr_grad_f()?.to_vec();
        let sl = self.curr_slack(0);
        let su = self.curr_slack(1);
        let (pl, pu) = (self.nlp.px_l().to_vec(), self.nlp.px_u().to_vec());
        for i in 0..pl.len() {
            t[pl[i]] += -mu / sl[i];
        }
        for i in 0..pu.len() {
            t[pu[i]] += mu / su[i];
        }
        if self.o.kappa_d > 0.0 {
            let di = self.dampind();
            expand_add(&mut t, &pl, self.o.kappa_d * mu, &di[0]);
            expand_add(&mut t, &pu, -self.o.kappa_d * mu, &di[1]);
        }
        Ok(t)
    }

    fn curr_grad_barrier_obj_s(&mut self) -> Vec<f64> {
        let mu = self.mu;
        let ns = self.nlp.nd();
        let sl = self.curr_slack(2);
        let su = self.curr_slack(3);
        let (pl, pu) = (self.nlp.pd_l().to_vec(), self.nlp.pd_u().to_vec());
        let mut t = vec![0.0; ns];
        for i in 0..pl.len() {
            t[pl[i]] += -mu / sl[i];
        }
        for i in 0..pu.len() {
            t[pu[i]] += mu / su[i];
        }
        if self.o.kappa_d > 0.0 {
            let di = self.dampind();
            expand_add(&mut t, &pl, self.o.kappa_d * mu, &di[2]);
            expand_add(&mut t, &pu, -self.o.kappa_d * mu, &di[3]);
        }
        t
    }

    fn grad_lag_x_of(&mut self, it: &It) -> XR<Vec<f64>> {
        let g = self.nlp.grad_f(&it.x, self.mu)?;
        let jc = self.nlp.jac_c(&it.x)?;
        let jd = self.nlp.jac_d(&it.x)?;
        let nx = self.nlp.nx();
        let mut a = vec![0.0; nx];
        jc.tmult(1.0, &it.yc, 0.0, &mut a);
        let mut b = vec![0.0; nx];
        jd.tmult(1.0, &it.yd, 0.0, &mut b);
        let mut t = g.to_vec();
        add_two(&mut t, 1.0, &a, 1.0, &b, 1.0);
        expand_add(&mut t, &self.nlp.px_l().to_vec(), -1.0, &it.zl);
        expand_add(&mut t, &self.nlp.px_u().to_vec(), 1.0, &it.zu);
        Ok(t)
    }

    fn grad_lag_s_of(&self, it: &It) -> Vec<f64> {
        let mut t = vec![0.0; self.nlp.nd()];
        expand_add(&mut t, self.nlp.pd_u(), 1.0, &it.vu);
        expand_add(&mut t, self.nlp.pd_l(), -1.0, &it.vl);
        axpy(&mut t, -1.0, &it.yd);
        t
    }

    fn curr_grad_lag_with_damping(&mut self) -> XR<(Vec<f64>, Vec<f64>)> {
        let it = self.curr().clone();
        let mut gx = self.grad_lag_x_of(&it)?;
        let mut gs = self.grad_lag_s_of(&it);
        if self.o.kappa_d > 0.0 {
            let mu = self.mu;
            let di = self.dampind();
            let kd = self.o.kappa_d;
            expand_add(&mut gx, &self.nlp.px_l().to_vec(), kd * mu, &di[0]);
            expand_add(&mut gx, &self.nlp.px_u().to_vec(), -kd * mu, &di[1]);
            expand_add(&mut gs, &self.nlp.pd_l().to_vec(), kd * mu, &di[2]);
            expand_add(&mut gs, &self.nlp.pd_u().to_vec(), -kd * mu, &di[3]);
        }
        Ok((gx, gs))
    }

    fn compl(sl: &[V; 4], m: &[V; 4]) -> [Vec<f64>; 4] {
        let f = |k: usize| sl[k].iter().zip(m[k].iter()).map(|(a, b)| a * b).collect::<Vec<f64>>();
        [f(0), f(1), f(2), f(3)]
    }

    fn curr_relaxed_compl(&mut self) -> [Vec<f64>; 4] {
        let sl = self.curr_slacks();
        let m = Self::mults(self.curr());
        let mu = self.mu;
        let mut c = Self::compl(&sl, &m);
        for v in c.iter_mut() {
            v.iter_mut().for_each(|a| *a += -mu);
        }
        c
    }

    fn complementarity_of(c: &[Vec<f64>; 4], mu: f64, t: Norm) -> f64 {
        if mu == 0.0 {
            norm_of(t, &[&c[0], &c[1], &c[2], &c[3]])
        } else {
            let s: Vec<Vec<f64>> = c.iter().map(|v| v.iter().map(|a| a + -mu).collect()).collect();
            norm_of(t, &[&s[0], &s[1], &s[2], &s[3]])
        }
    }

    pub fn curr_complementarity(&mut self, mu: f64, t: Norm) -> f64 {
        let sl = self.curr_slacks();
        let m = Self::mults(self.curr());
        Self::complementarity_of(&Self::compl(&sl, &m), mu, t)
    }

    fn trial_complementarity(&mut self, mu: f64, t: Norm) -> f64 {
        let sl = self.trial_slacks();
        let m = Self::mults(self.trial());
        Self::complementarity_of(&Self::compl(&sl, &m), mu, t)
    }

    pub fn curr_primal_infeasibility(&mut self, t: Norm) -> XR<f64> {
        let c = self.curr_c()?;
        let dms = self.curr_d_minus_s()?;
        Ok(norm_of(t, &[&c, &dms]))
    }
    pub fn trial_primal_infeasibility(&mut self, t: Norm) -> XR<f64> {
        let c = self.trial_c()?;
        let dms = self.trial_d_minus_s()?;
        Ok(norm_of(t, &[&c, &dms]))
    }
    pub fn curr_constraint_violation(&mut self) -> XR<f64> {
        self.curr_primal_infeasibility(Norm::One)
    }
    pub fn trial_constraint_violation(&mut self) -> XR<f64> {
        self.trial_primal_infeasibility(Norm::One)
    }

    pub fn curr_dual_infeasibility(&mut self, t: Norm) -> XR<f64> {
        let it = self.curr().clone();
        let gx = self.grad_lag_x_of(&it)?;
        let gs = self.grad_lag_s_of(&it);
        Ok(norm_of(t, &[&gx, &gs]))
    }
    fn trial_dual_infeasibility(&mut self, t: Norm) -> XR<f64> {
        let it = self.trial().clone();
        let gx = self.grad_lag_x_of(&it)?;
        let gs = self.grad_lag_s_of(&it);
        Ok(norm_of(t, &[&gx, &gs]))
    }

    fn unscaled_dual_infeasibility_max(&mut self) -> XR<f64> {
        let it = self.curr().clone();
        let gx = self.grad_lag_x_of(&it)?;
        let gs = self.grad_lag_s_of(&it);
        let df = self.nlp.obj_scale();
        let un = 1.0 / df;
        let gx: Vec<f64> = if un != 1.0 { gx.iter().map(|v| v * un).collect() } else { gx };
        let mut gs = self.nlp.apply_d(&gs);
        if un != 1.0 {
            gs.iter_mut().for_each(|v| *v *= un);
        }
        Ok(norm_of(Norm::Max, &[&gx, &gs]))
    }

    pub fn curr_nlp_constraint_violation_max(&mut self) -> XR<f64> {
        let c = self.curr_c()?;
        let d = self.curr_d()?;
        let (dl, du) = (self.nlp.d_l(), self.nlp.d_u());
        let vl: Vec<f64> = (0..dl.len()).map(|i| (dl[i] + -d[self.nlp.pd_l()[i]]).max(0.0)).collect();
        let vu: Vec<f64> = (0..du.len()).map(|i| (du[i] + -d[self.nlp.pd_u()[i]]).min(0.0)).collect();
        Ok(norm_of(Norm::Max, &[&c, &vl, &vu]))
    }

    fn unscaled_nlp_constraint_violation_of(&mut self, x: &V) -> XR<f64> {
        let c = self.nlp.c(x)?;
        let c = self.nlp.unapply_c(&c);
        let d = self.nlp.d(x)?;
        let (dl, du) = (self.nlp.d_l(), self.nlp.d_u());
        let viol = |b: &[f64], p: &[usize], lower: bool, nlp: &N| -> Vec<f64> {
            if b.is_empty() {
                return vec![];
            }
            let mut dv: Vec<f64> = d.iter().map(|v| -v).collect();
            expand_add(&mut dv, p, 1.0, b);
            let dv = nlp.unapply_d(&dv);
            gather(p, &dv).into_iter().map(|v| if lower { v.max(0.0) } else { v.min(0.0) }).collect()
        };
        let vl = viol(&dl, &self.nlp.pd_l().to_vec(), true, &self.nlp);
        let vu = viol(&du, &self.nlp.pd_u().to_vec(), false, &self.nlp);
        Ok(norm_of(Norm::Max, &[&c, &vl, &vu]))
    }

    pub fn unscaled_curr_nlp_constraint_violation_max(&mut self) -> XR<f64> {
        let x = self.curr().x.clone();
        self.unscaled_nlp_constraint_violation_of(&x)
    }

    fn unscaled_curr_complementarity_max(&mut self) -> f64 {
        let c = self.curr_complementarity(self.o.mu_target, Norm::Max);
        (c / self.nlp.obj_scale()).abs()
    }

    fn error_scaling(&self, it: &It) -> (f64, f64) {
        let s_max = self.o.s_max;
        let n = (it.zl.len() + it.zu.len() + it.vl.len() + it.vu.len()) as f64;
        let s_c = if n == 0.0 {
            1.0
        } else {
            let a = asum(&it.zl) + asum(&it.zu) + asum(&it.vl) + asum(&it.vu);
            s_max.max(a / n) / s_max
        };
        let n = n + (it.yc.len() + it.yd.len()) as f64;
        let s_d = if n == 0.0 {
            1.0
        } else {
            let a = asum(&it.yc) + asum(&it.yd) + asum(&it.zl) + asum(&it.zu) + asum(&it.vl) + asum(&it.vu);
            s_max.max(a / n) / s_max
        };
        (s_d, s_c)
    }

    pub fn curr_nlp_error(&mut self) -> XR<f64> {
        let it = self.curr().clone();
        let (s_d, s_c) = self.error_scaling(&it);
        let mut r = self.curr_dual_infeasibility(Norm::Max)? / s_d;
        r = r.max(self.curr_nlp_constraint_violation_max()?);
        r = r.max(self.curr_complementarity(self.o.mu_target, Norm::Max) / s_c);
        Ok(r)
    }

    pub fn curr_barrier_error(&mut self) -> XR<f64> {
        let it = self.curr().clone();
        let (s_d, s_c) = self.error_scaling(&it);
        let mut r = self.curr_dual_infeasibility(Norm::Max)? / s_d;
        r = r.max(self.curr_primal_infeasibility(Norm::Max)?);
        r = r.max(self.curr_complementarity(self.mu, Norm::Max) / s_c);
        Ok(r)
    }

    fn pd_system_error(&mut self, mu: f64, trial: bool) -> XR<f64> {
        let it = if trial { self.trial().clone() } else { self.curr().clone() };
        let n_dual = (it.x.len() + it.s.len()) as f64;
        let dual = if trial { self.trial_dual_infeasibility(Norm::One)? } else { self.curr_dual_infeasibility(Norm::One)? } / n_dual;
        let n_primal = it.yc.len() + it.yd.len();
        let primal = if n_primal > 0 {
            (if trial { self.trial_primal_infeasibility(Norm::One)? } else { self.curr_primal_infeasibility(Norm::One)? }) / n_primal as f64
        } else {
            0.0
        };
        let n_cmpl = it.zl.len() + it.zu.len() + it.vl.len() + it.vu.len();
        let cmpl = if n_cmpl > 0 {
            (if trial { self.trial_complementarity(mu, Norm::One) } else { self.curr_complementarity(mu, Norm::One) }) / n_cmpl as f64
        } else {
            0.0
        };
        Ok(dual + primal + cmpl)
    }

    fn calc_frac_to_bound(&self, sl: &[f64], pl: &[usize], su: &[f64], pu: &[usize], delta: &[f64], tau: f64) -> f64 {
        let al = if sl.is_empty() { 1.0 } else { frac_to_bound(sl, &gather(pl, delta), tau) };
        let au = if su.is_empty() {
            1.0
        } else {
            let t: Vec<f64> = pu.iter().map(|&p| -1.0 * delta[p]).collect();
            frac_to_bound(su, &t, tau)
        };
        al.min(au)
    }

    pub fn primal_frac_to_the_bound(&mut self, tau: f64, dx: &[f64], ds: &[f64]) -> f64 {
        let sl = self.curr_slacks();
        let a = self.calc_frac_to_bound(&sl[0], self.nlp.px_l(), &sl[1], self.nlp.px_u(), dx, tau);
        let b = self.calc_frac_to_bound(&sl[2], self.nlp.pd_l(), &sl[3], self.nlp.pd_u(), ds, tau);
        a.min(b)
    }

    pub fn dual_frac_to_the_bound(&self, tau: f64, d: &It) -> f64 {
        let c = self.curr();
        let mut r = frac_to_bound(&c.zl, &d.zl, tau);
        r = r.min(frac_to_bound(&c.zu, &d.zu, tau));
        r = r.min(frac_to_bound(&c.vl, &d.vl, tau));
        r.min(frac_to_bound(&c.vu, &d.vu, tau))
    }

    fn curr_sigma(&mut self) -> (V, V) {
        let sl = self.curr_slacks();
        let c = self.curr().clone();
        let mut sx = vec![0.0; self.nlp.nx()];
        let mut ss = vec![0.0; self.nlp.nd()];
        let (pxl, pxu, pdl, pdu) = (self.nlp.px_l().to_vec(), self.nlp.px_u().to_vec(), self.nlp.pd_l().to_vec(), self.nlp.pd_u().to_vec());
        for i in 0..pxl.len() {
            sx[pxl[i]] += c.zl[i] / sl[0][i];
        }
        for i in 0..pxu.len() {
            sx[pxu[i]] += c.zu[i] / sl[1][i];
        }
        for i in 0..pdl.len() {
            ss[pdl[i]] += c.vl[i] / sl[2][i];
        }
        for i in 0..pdu.len() {
            ss[pdu[i]] += c.vu[i] / sl[3][i];
        }
        // cache by dependencies so the KKT matrix keeps its tag while nothing changed
        let key = vec![c.x.tag(), c.zl.tag(), c.zu.tag(), c.s.tag(), c.vl.tag(), c.vu.tag(), sl[0].tag(), sl[1].tag(), sl[2].tag(), sl[3].tag()];
        if let Some((k, a, b)) = &self.sigma_cache {
            if *k == key {
                return (a.clone(), b.clone());
            }
        }
        let r = (mk(sx), mk(ss));
        self.sigma_cache = Some((key, r.0.clone(), r.1.clone()));
        r
    }

    fn curr_grad_barr_t_delta(&mut self) -> XR<f64> {
        let d = self.delta.clone().unwrap();
        let gx = self.curr_grad_barrier_obj_x()?;
        let gs = self.curr_grad_barrier_obj_s();
        Ok(dot(&gx, &d.x) + dot(&gs, &d.s))
    }

    pub fn is_square(&self) -> bool {
        self.nlp.nx() == self.nlp.nc()
    }
}

// ======================================================================================
// PDFullSpaceSolver, search direction, mu update, convergence test
// ======================================================================================

impl Iv {
    fn scal(&mut self, a: f64) {
        for v in self.comps_mut() {
            v.iter_mut().for_each(|x| *x *= a);
        }
    }
    fn axpy_iv(&mut self, a: f64, o: &Iv) {
        let oc = o.comps();
        for (k, v) in self.comps_mut().into_iter().enumerate() {
            axpy(v, a, oc[k]);
        }
    }
    /// self = c*self + a*o (IteratesVector::AddOneVector)
    fn add_one_iv(&mut self, a: f64, o: &Iv, c: f64) {
        let oc = o.comps();
        for (k, v) in self.comps_mut().into_iter().enumerate() {
            add_one(v, a, oc[k], c);
        }
    }
}

/// Everything the linear-system solves depend on (taken from the current iterate).
struct PdCtx {
    w: Hess,
    jc: Jac,
    jd: Jac,
    z: [V; 4],
    sl: [V; 4],
    sigma_x: V,
    sigma_s: V,
}

impl<N: IpNlp> Alg<N> {
    fn pd_ctx(&mut self) -> XR<PdCtx> {
        let jc = self.curr_jac_c()?;
        let jd = self.curr_jac_d()?;
        let sl = self.curr_slacks();
        let (sigma_x, sigma_s) = self.curr_sigma();
        let z = Self::mults(self.curr());
        Ok(PdCtx { w: self.w.clone().expect("W not set"), jc, jd, z, sl, sigma_x, sigma_s })
    }

    /// AugSystemSolver::Solve on [x; s; c; d] for the current problem (original or restoration).
    fn aug_solve(&mut self, ctx: &PdCtx, d: Deltas, rhs: &mut [f64], check: bool, n_neg: i32) -> SymStatus {
        let mut aug = self.aug.borrow_mut();
        if self.nlp.is_resto() {
            let args = RestoAugArgs {
                w: &ctx.w,
                w_factor: 1.0,
                d_x: Some(&ctx.sigma_x),
                delta_x: d.0,
                d_s: Some(&ctx.sigma_s),
                delta_s: d.1,
                jc: &ctx.jc,
                delta_c: d.2,
                jd: &ctx.jd,
                delta_d: d.3,
            };
            let (nx0, nc, nd) = self.nlp.orig_dims();
            resto_aug_solve(&mut aug, &mut self.resto_aug, &args, nx0, nc, nd, rhs, check, n_neg)
        } else {
            let w = match &ctx.w {
                Hess::Orig(h) => h.clone(),
                _ => unreachable!(),
            };
            let args = AugArgs {
                w: Some(&w),
                w_factor: 1.0,
                d_x: Some(&ctx.sigma_x),
                delta_x: d.0,
                d_s: Some(&ctx.sigma_s),
                delta_s: d.1,
                jc: ctx.jc.orig(),
                d_c: None,
                delta_c: d.2,
                jd: ctx.jd.orig(),
                d_d: None,
                delta_d: d.3,
            };
            aug.solve(&args, rhs, check, n_neg)
        }
    }

    fn info(&mut self, s: &str) {
        self.info_string.push_str(s);
    }

    #[allow(clippy::too_many_arguments)]
    fn solve_once(&mut self, ctx: &PdCtx, pretend_singular: bool, alpha: f64, beta: f64, rhs: &Iv, res: &mut Iv) -> bool {
        let (pxl, pxu, pdl, pdu) = (self.nlp.px_l().to_vec(), self.nlp.px_u().to_vec(), self.nlp.pd_l().to_vec(), self.nlp.pd_u().to_vec());
        let mut aug_x = rhs.x.clone();
        for i in 0..pxl.len() {
            aug_x[pxl[i]] += rhs.zl[i] / ctx.sl[0][i];
        }
        for i in 0..pxu.len() {
            aug_x[pxu[i]] -= rhs.zu[i] / ctx.sl[1][i];
        }
        let mut aug_s = rhs.s.clone();
        for i in 0..pdl.len() {
            aug_s[pdl[i]] += rhs.vl[i] / ctx.sl[2][i];
        }
        for i in 0..pdu.len() {
            aug_s[pdu[i]] -= rhs.vu[i] / ctx.sl[3][i];
        }
        let (nx, ns, nc, nd) = (aug_x.len(), aug_s.len(), rhs.yc.len(), rhs.yd.len());
        let mut full = Vec::with_capacity(nx + ns + nc + nd);
        full.extend_from_slice(&aug_x);
        full.extend_from_slice(&aug_s);
        full.extend_from_slice(&rhs.yc);
        full.extend_from_slice(&rhs.yd);

        let deps = vec![
            ctx.w.tag(),
            ctx.jc.tag(),
            ctx.jd.tag(),
            ctx.z[0].tag(),
            ctx.z[1].tag(),
            ctx.z[2].tag(),
            ctx.z[3].tag(),
            ctx.sl[0].tag(),
            ctx.sl[1].tag(),
            ctx.sl[2].tag(),
            ctx.sl[3].tag(),
            ctx.sigma_x.tag(),
            ctx.sigma_s.tag(),
        ];
        let uptodate = self.pd_deps.as_ref() == Some(&deps);
        if !uptodate {
            self.pd_deps = Some(deps);
            self.augsys_improved = false;
        }
        let mut sol;
        let mu = self.mu;
        if uptodate && !pretend_singular {
            let d = self.pert.current();
            sol = full.clone();
            if self.aug_solve(ctx, d, &mut sol, false, 0) != SymStatus::Success {
                return false;
            }
        } else {
            let n_evals = (nc + nd) as i32;
            let mut d = self.pert.consider_new_system(mu).unwrap_or(self.pert.current());
            let mut pretend = pretend_singular;
            loop {
                let st;
                sol = full.clone();
                if pretend {
                    st = SymStatus::Singular;
                    pretend = false;
                } else {
                    st = self.aug_solve(ctx, d, &mut sol, true, n_evals);
                }
                match st {
                    SymStatus::Success => break,
                    SymStatus::FatalError | SymStatus::CallAgain => return false,
                    SymStatus::Singular if n_evals > 0 => match self.pert.perturb_for_singularity(mu) {
                        Some(x) => d = x,
                        None => return false,
                    },
                    SymStatus::WrongInertia if self.aug.borrow().number_of_neg_evals() < n_evals => {
                        let mut assume_singular = true;
                        if !self.augsys_improved {
                            self.augsys_improved = self.aug.borrow_mut().increase_quality();
                            if self.augsys_improved {
                                self.info("q");
                                assume_singular = false;
                            }
                        }
                        if assume_singular {
                            match self.pert.perturb_for_singularity(mu) {
                                Some(x) => d = x,
                                None => return false,
                            }
                            self.info("a");
                        }
                    }
                    _ => match self.pert.perturb_for_wrong_inertia(mu) {
                        Some(x) => d = x,
                        None => return false,
                    },
                }
            }
            self.info_regu_x = d.0;
        }
        // back-substitution for the bound multipliers
        let (sx, rest) = sol.split_at(nx);
        let (ss, rest) = rest.split_at(ns);
        let (syc, syd) = rest.split_at(nc);
        let bs = |r: &[f64], z: &[f64], s: &[f64], p: &[usize], d: &[f64], minus: bool| -> Vec<f64> {
            (0..r.len())
                .map(|i| if minus { (r[i] - z[i] * d[p[i]]) / s[i] } else { (r[i] + z[i] * d[p[i]]) / s[i] })
                .collect()
        };
        let solv = Iv {
            x: sx.to_vec(),
            s: ss.to_vec(),
            yc: syc.to_vec(),
            yd: syd.to_vec(),
            zl: bs(&rhs.zl, &ctx.z[0], &ctx.sl[0], &pxl, sx, true),
            zu: bs(&rhs.zu, &ctx.z[1], &ctx.sl[1], &pxu, sx, false),
            vl: bs(&rhs.vl, &ctx.z[2], &ctx.sl[2], &pdl, ss, true),
            vu: bs(&rhs.vu, &ctx.z[3], &ctx.sl[3], &pdu, ss, false),
        };
        res.add_one_iv(alpha, &solv, beta);
        true
    }

    fn residuals(&self, ctx: &PdCtx, rhs: &Iv, res: &Iv) -> Iv {
        let (dx, ds, dc, dd) = self.pert.current();
        let mut r = Iv::default();
        let (pxl, pxu, pdl, pdu) = (self.nlp.px_l(), self.nlp.px_u(), self.nlp.pd_l(), self.nlp.pd_u());
        r.x = vec![0.0; res.x.len()];
        ctx.w.mult(1.0, &res.x, 0.0, &mut r.x);
        ctx.jc.tmult(1.0, &res.yc, 1.0, &mut r.x);
        ctx.jd.tmult(1.0, &res.yd, 1.0, &mut r.x);
        expand_add(&mut r.x, pxl, -1.0, &res.zl);
        expand_add(&mut r.x, pxu, 1.0, &res.zu);
        add_two(&mut r.x, dx, &res.x, -1.0, &rhs.x, 1.0);
        r.s = vec![0.0; res.s.len()];
        expand_add(&mut r.s, pdu, 1.0, &res.vu);
        expand_add(&mut r.s, pdl, -1.0, &res.vl);
        add_two(&mut r.s, -1.0, &res.yd, -1.0, &rhs.s, 1.0);
        if ds != 0.0 {
            axpy(&mut r.s, ds, &res.s);
        }
        r.yc = vec![0.0; res.yc.len()];
        ctx.jc.mult(1.0, &res.x, 0.0, &mut r.yc);
        add_two(&mut r.yc, -dc, &res.yc, -1.0, &rhs.yc, 1.0);
        r.yd = vec![0.0; res.yd.len()];
        ctx.jd.mult(1.0, &res.x, 0.0, &mut r.yd);
        add_two(&mut r.yd, -1.0, &res.s, -1.0, &rhs.yd, 1.0);
        if dd != 0.0 {
            axpy(&mut r.yd, -dd, &res.yd);
        }
        let cmp = |rz: &[f64], sl: &[f64], z: &[f64], p: &[usize], d: &[f64], a: f64, rr: &[f64]| -> Vec<f64> {
            let mut out: Vec<f64> = (0..rz.len()).map(|i| rz[i] * sl[i]).collect();
            let tmp: Vec<f64> = (0..rz.len()).map(|i| d[p[i]] * z[i]).collect();
            add_two(&mut out, a, &tmp, -1.0, rr, 1.0);
            out
        };
        r.zl = cmp(&res.zl, &ctx.sl[0], &ctx.z[0], pxl, &res.x, 1.0, &rhs.zl);
        r.zu = cmp(&res.zu, &ctx.sl[1], &ctx.z[1], pxu, &res.x, -1.0, &rhs.zu);
        r.vl = cmp(&res.vl, &ctx.sl[2], &ctx.z[2], pdl, &res.s, 1.0, &rhs.vl);
        r.vu = cmp(&res.vu, &ctx.sl[3], &ctx.z[3], pdu, &res.s, -1.0, &rhs.vu);
        r
    }

    fn residual_ratio(rhs: &Iv, res: &Iv, resid: &Iv) -> f64 {
        let nrm_rhs = rhs.amax();
        let nrm_res = res.amax();
        let nrm_resid = resid.amax();
        if nrm_rhs + nrm_res == 0.0 {
            nrm_resid
        } else {
            nrm_resid / (nrm_res.min(1e6 * nrm_rhs) + nrm_rhs)
        }
    }

    /// PDFullSpaceSolver::Solve: res = alpha*K^{-1}rhs + beta*res
    #[allow(unused_assignments)] // resolve_better mirrors the C++ control flow
    pub fn pd_solve(&mut self, alpha: f64, beta: f64, rhs: &Iv, res: &mut Iv, allow_inexact: bool) -> XR<bool> {
        let ctx = self.pd_ctx()?;
        let copy_res = if beta != 0.0 { Some(res.clone()) } else { None };
        let mut resolve_better = false;
        let mut pretend_singular = false;
        let mut pretend_singular_last = false;
        loop {
            let ok = self.solve_once(&ctx, pretend_singular, 1.0, 0.0, rhs, res);
            resolve_better = false;
            pretend_singular = false;
            if !ok {
                return Ok(false);
            }
            if allow_inexact {
                break;
            }
            let mut resid = self.residuals(&ctx, rhs, res);
            let mut ratio = Self::residual_ratio(rhs, res, &resid);
            let mut ratio_old = ratio;
            let mut n_ref = 0;
            let mut quit = false;
            while !quit && (n_ref < self.o.min_refinement_steps || ratio > self.o.residual_ratio_max) {
                let _ = self.solve_once(&ctx, false, -1.0, 1.0, &resid, res);
                resid = self.residuals(&ctx, rhs, res);
                ratio = Self::residual_ratio(rhs, res, &resid);
                n_ref += 1;
                if ratio > self.o.residual_ratio_max
                    && n_ref > self.o.min_refinement_steps
                    && (n_ref > self.o.max_refinement_steps || ratio > self.o.residual_improvement_factor * ratio_old)
                {
                    quit = true;
                    resolve_better = false;
                    if !pretend_singular_last {
                        if !self.augsys_improved {
                            self.augsys_improved = self.aug.borrow_mut().increase_quality();
                            if self.augsys_improved {
                                self.info("q");
                                resolve_better = true;
                            } else {
                                pretend_singular = true;
                            }
                        } else {
                            pretend_singular = true;
                        }
                        pretend_singular_last = pretend_singular;
                        if pretend_singular {
                            if ratio < self.o.residual_ratio_singular {
                                pretend_singular = false;
                                self.info("S");
                            } else {
                                self.info("s");
                            }
                        }
                    } else {
                        pretend_singular = false;
                    }
                }
                ratio_old = ratio;
            }
            if !resolve_better && !pretend_singular {
                break;
            }
        }
        if alpha != 0.0 {
            res.scal(alpha);
        }
        if let Some(c) = copy_res {
            res.axpy_iv(beta, &c);
        }
        Ok(true)
    }

    fn compute_search_direction(&mut self) -> XR<bool> {
        let (gx, gs) = self.curr_grad_lag_with_damping()?;
        let c = self.curr_c()?.to_vec();
        let dms = self.curr_d_minus_s()?;
        let rc = self.curr_relaxed_compl();
        let [a, b, cc, d] = rc;
        let rhs = Iv { x: gx, s: gs, yc: c, yd: dms, zl: a, zu: b, vl: cc, vu: d };
        let mut delta = Iv::zeros_like(self.curr());
        let ok = self.pd_solve(-1.0, 0.0, &rhs, &mut delta, false)?;
        if ok {
            self.delta = Some(delta.into_it());
        }
        Ok(ok)
    }

    fn update_hessian(&mut self) -> XR<()> {
        let c = self.curr().clone();
        self.w = Some(self.nlp.h(&c.x, 1.0, &c.yc, &c.yd, self.mu)?);
        Ok(())
    }

    /// MonotoneMuUpdate::UpdateBarrierParameter
    fn update_barrier_parameter(&mut self) -> XR<bool> {
        let mut mu = self.mu;
        let mut sub_problem_error = self.curr_barrier_error()?;
        let mut kappa_eps_mu = self.o.barrier_tol_factor * mu;
        let mut done = false;
        let mut tiny_step_flag = self.tiny_step_flag;
        self.tiny_step_flag = false;
        while (sub_problem_error <= kappa_eps_mu || tiny_step_flag) && !done && !self.first_iter_resto {
            let compl_inf_tol = (self.nlp.obj_scale() * self.o.compl_inf_tol).abs();
            let mut new_mu = (self.o.mu_linear_decrease_factor * mu).min(mu.powf(self.o.mu_superlinear_decrease_power));
            new_mu = new_mu.max(self.o.mu_target).max(self.tol.min(compl_inf_tol) / (self.o.barrier_tol_factor + 1.0));
            let new_tau = self.o.tau_min.max(1.0 - new_mu);
            let mu_changed = mu != new_mu;
            if !mu_changed && tiny_step_flag {
                return Err(Exc::TinyStep);
            }
            self.mu = new_mu;
            self.tau = new_tau;
            mu = new_mu;
            if self.mu_initialized && !self.o.mu_allow_fast_monotone_decrease {
                done = true;
            } else if !mu_changed {
                done = true;
            } else {
                sub_problem_error = self.curr_barrier_error()?;
                kappa_eps_mu = self.o.barrier_tol_factor * mu;
                done = sub_problem_error > kappa_eps_mu;
            }
            if done && mu_changed {
                self.ls_reset();
            }
            tiny_step_flag = false;
        }
        self.first_iter_resto = false;
        self.mu_initialized = true;
        Ok(true)
    }

    fn current_is_acceptable(&mut self) -> XR<bool> {
        let overall_error = self.curr_nlp_error()?;
        let dual_inf = self.unscaled_dual_infeasibility_max()?;
        let constr_viol = self.unscaled_curr_nlp_constraint_violation_max()?;
        let compl_inf = self.unscaled_curr_complementarity_max();
        if self.iter != self.last_obj_val_iter {
            self.last_obj_val = self.curr_obj_val;
            self.curr_obj_val = self.curr_f()?;
            self.last_obj_val_iter = self.iter;
        }
        let o = &self.o;
        Ok(overall_error <= o.acceptable_tol
            && dual_inf <= o.acceptable_dual_inf_tol
            && constr_viol <= o.acceptable_constr_viol_tol
            && compl_inf <= o.acceptable_compl_inf_tol
            && (self.curr_obj_val - self.last_obj_val).abs() / 1f64.max(self.curr_obj_val.abs()) <= o.acceptable_obj_change_tol)
    }

    /// OptimalityErrorConvergenceCheck::CheckConvergence
    pub fn opt_error_check(&mut self, callback: bool) -> XR<Conv> {
        if callback {
            let inf_pr = self.curr_primal_infeasibility(Norm::Max)?;
            let inf_du = self.curr_dual_infeasibility(Norm::Max)?;
            let f = self.curr_f()? / self.nlp.obj_scale();
            let (it, mu) = (self.iter, self.mu);
            if !self.nlp.intermediate(0, it, f, inf_pr, inf_du, mu) {
                return Ok(Conv::UserStop);
            }
        }
        let overall_error = self.curr_nlp_error()?;
        let dual_inf = self.unscaled_dual_infeasibility_max()?;
        let constr_viol = self.unscaled_curr_nlp_constraint_violation_max()?;
        let compl_inf = self.unscaled_curr_complementarity_max();
        if overall_error <= self.tol && dual_inf <= self.o.dual_inf_tol && constr_viol <= self.o.constr_viol_tol && compl_inf <= self.o.compl_inf_tol {
            return Ok(Conv::Converged);
        }
        if self.o.acceptable_iter > 0 && self.current_is_acceptable()? {
            self.info("A");
            self.acceptable_counter += 1;
            if self.acceptable_counter >= self.o.acceptable_iter {
                return Ok(Conv::ConvergedToAcceptablePoint);
            }
        } else {
            self.acceptable_counter = 0;
        }
        if amax(&self.curr().x) > self.o.diverging_iterates_tol {
            return Ok(Conv::Diverging);
        }
        if self.iter >= self.o.max_iter {
            return Ok(Conv::MaxIterExceeded);
        }
        if self.o.max_cpu_time < 1e19 && self.start_time.elapsed().as_secs_f64() > self.o.max_cpu_time {
            return Ok(Conv::CpuTimeExceeded);
        }
        Ok(Conv::Continue)
    }

    // ==================================================================================
    // Iterate initialization helpers (DefaultIterateInitializer)
    // ==================================================================================

    /// DefaultIterateInitializer::push_variables
    pub fn push_variables(bound_push: f64, bound_frac: f64, x: &[f64], xl: &[f64], xu: &[f64], pl: &[usize], pu: &[usize]) -> Vec<f64> {
        let mut my_x = x.to_vec();
        if bound_push > 0.0 || bound_frac > 0.0 {
            my_x = Self::push_variables(0.0, 0.0, x, xl, xu, pl, pu);
        }
        let n = x.len();
        let tiny = 100.0 * f64::MIN_POSITIVE;
        let (tmp_l, tmp_u): (Vec<f64>, Vec<f64>);
        if bound_frac > 0.0 {
            // q_l = bound_frac*(Px_L^T Px_U (x_U - Px_U^T Px_L x_L)) - tiny on the two-sided entries
            let mut t = vec![0.0; n];
            expand_add(&mut t, pl, 1.0, xl);
            let mut tu = gather(pu, &t);
            add_one(&mut tu, 1.0, xu, -1.0);
            let mut t = vec![0.0; n];
            expand_add(&mut t, pu, 1.0, &tu);
            let mut q_l = gather(pl, &t);
            add_one(&mut q_l, -1.0, &vec![tiny; pl.len()], bound_frac);
            let mut p_l: Vec<f64> = xl.iter().map(|v| (bound_push * v).abs().max(bound_push)).collect();
            for i in 0..p_l.len() {
                let ql = 1.0 / q_l[i];
                let pr = 1.0 / p_l[i];
                p_l[i] = 1.0 / pr.max(ql);
            }
            let mut t = vec![0.0; n];
            expand_add(&mut t, pu, 1.0, xu);
            let mut tl = gather(pl, &t);
            axpy(&mut tl, -1.0, xl);
            let mut t = vec![0.0; n];
            expand_add(&mut t, pl, 1.0, &tl);
            let mut q_u = gather(pu, &t);
            add_one(&mut q_u, -1.0, &vec![tiny; pu.len()], bound_frac);
            let mut p_u: Vec<f64> = xu.iter().map(|v| (bound_push * v).abs().max(bound_push)).collect();
            for i in 0..p_u.len() {
                let qu = 1.0 / q_u[i];
                let pr = 1.0 / p_u[i];
                p_u[i] = 1.0 / pr.max(qu);
                p_u[i] += tiny;
            }
            let mut a: Vec<f64> = pl.iter().map(|&p| -my_x[p]).collect();
            add_two(&mut a, 1.0, xl, 1.0, &p_l, 1.0);
            tmp_l = a.into_iter().map(|v| v.max(0.0)).collect();
            let mut b: Vec<f64> = pu.iter().map(|&p| my_x[p]).collect();
            add_two(&mut b, -1.0, xu, 1.0, &p_u, 1.0);
            tmp_u = b.into_iter().map(|v| v.max(0.0)).collect();
        } else {
            tmp_l = (0..pl.len()).map(|i| (xl[i] + -1.0 * my_x[pl[i]]).max(0.0)).collect();
            tmp_u = (0..pu.len()).map(|i| (-1.0 * xu[i] + my_x[pu[i]]).max(0.0)).collect();
        }
        let nrm_l = amax(&tmp_l);
        let nrm_u = amax(&tmp_u);
        let mut delta = vec![0.0; n];
        if nrm_l > 0.0 {
            expand_add(&mut delta, pl, 1.0, &tmp_l);
        }
        if nrm_u > 0.0 {
            expand_add(&mut delta, pu, -1.0, &tmp_u);
        }
        if nrm_l > 0.0 || nrm_u > 0.0 {
            axpy(&mut delta, 1.0, &my_x);
            delta
        } else {
            my_x
        }
    }

    /// LeastSquareMultipliers::CalculateMultipliers (with the shared augmented-system solver)
    fn ls_multipliers(&mut self) -> XR<Option<(Vec<f64>, Vec<f64>)>> {
        let c = self.curr().clone();
        let jc = self.curr_jac_c()?;
        let jd = self.curr_jac_d()?;
        let g = self.curr_grad_f()?;
        let mut rx: Vec<f64> = g.iter().map(|v| -1.0 * v).collect();
        expand_add(&mut rx, &self.nlp.px_l().to_vec(), 1.0, &c.zl);
        expand_add(&mut rx, &self.nlp.px_u().to_vec(), -1.0, &c.zu);
        let mut rs = vec![0.0; self.nlp.nd()];
        expand_add(&mut rs, &self.nlp.pd_l().to_vec(), 1.0, &c.vl);
        expand_add(&mut rs, &self.nlp.pd_u().to_vec(), -1.0, &c.vu);
        let (nx, ns, nc, nd) = (rx.len(), rs.len(), self.nlp.nc(), self.nlp.nd());
        let mut full = rx;
        full.extend_from_slice(&rs);
        full.extend(std::iter::repeat(0.0).take(nc + nd));
        let n_evals = (nc + nd) as i32;
        let st = {
            let mut aug = self.aug.borrow_mut();
            let args = AugArgs {
                w: None,
                w_factor: 0.0,
                d_x: None,
                delta_x: 1.0,
                d_s: None,
                delta_s: 1.0,
                jc: jc.orig(),
                d_c: None,
                delta_c: 0.0,
                jd: jd.orig(),
                d_d: None,
                delta_d: 0.0,
            };
            aug.solve(&args, &mut full, true, n_evals)
        };
        if st != SymStatus::Success {
            return Ok(None);
        }
        let yc = full[nx + ns..nx + ns + nc].to_vec();
        let yd = full[nx + ns + nc..].to_vec();
        Ok(Some((yc, yd)))
    }

    /// DefaultIterateInitializer::least_square_mults (on the trial point)
    pub fn least_square_mults(&mut self, constr_mult_init_max: f64) -> XR<()> {
        let mut t = self.trial().clone();
        let (nc, nd) = (t.yc.len(), t.yd.len());
        if nc == t.x.len() {
            t.yc = zeros(nc);
            t.yd = zeros(nd);
            self.info("s");
        } else if constr_mult_init_max > 0.0 && nc + nd > 0 && !self.nlp.is_resto() {
            // CopyTrialToCurrent
            self.curr = self.trial.clone();
            match self.ls_multipliers()? {
                None => {
                    t.yc = zeros(nc);
                    t.yd = zeros(nd);
                }
                Some((yc, yd)) => {
                    if amax(&yc).max(amax(&yd)) > constr_mult_init_max {
                        t.yc = zeros(nc);
                        t.yd = zeros(nd);
                    } else {
                        t.yc = mk(yc);
                        t.yd = mk(yd);
                        self.info("y");
                    }
                }
            }
        } else {
            t.yc = zeros(nc);
            t.yd = zeros(nd);
        }
        self.trial = Some(t);
        Ok(())
    }

    // ==================================================================================
    // Line search (BacktrackingLineSearch + FilterLSAcceptor)
    // ==================================================================================

    fn ls_reset(&mut self) {
        self.ls.in_soft_resto_phase = false;
        self.ls.soft_resto_counter = 0;
        self.acc_reset();
    }

    fn acc_reset(&mut self) {
        self.ls.last_rejection_due_to_filter = false;
        self.ls.count_successive_filter_rejections = 0;
        self.ls.filter.clear();
    }

    fn set_trial_primal_from_step(&mut self, alpha: f64, dx: &[f64], ds: &[f64]) {
        let c = self.curr().clone();
        let mut x = vec![0.0; dx.len()];
        add_two(&mut x, 1.0, &c.x, alpha, dx, 0.0);
        let mut s = vec![0.0; ds.len()];
        add_two(&mut s, 1.0, &c.s, alpha, ds, 0.0);
        let mut t = match &self.trial {
            Some(t) => t.clone(),
            None => c.clone(),
        };
        t.x = mk(x);
        t.s = mk(s);
        self.trial = Some(t);
    }

    fn step_of(cur: &[f64], alpha: f64, d: &[f64]) -> V {
        let mut v = vec![0.0; d.len()];
        add_two(&mut v, 1.0, cur, alpha, d, 0.0);
        mk(v)
    }

    pub fn set_trial_bound_mults_from_step(&mut self, alpha: f64, d: &It) {
        let c = self.curr().clone();
        let mut t = self.trial().clone();
        t.zl = Self::step_of(&c.zl, alpha, &d.zl);
        t.zu = Self::step_of(&c.zu, alpha, &d.zu);
        t.vl = Self::step_of(&c.vl, alpha, &d.vl);
        t.vu = Self::step_of(&c.vu, alpha, &d.vu);
        self.trial = Some(t);
    }

    fn perform_dual_step(&mut self, alpha_primal: f64, alpha_dual: f64, d: &It) {
        self.set_trial_bound_mults_from_step(alpha_dual, d);
        let alpha_y = alpha_primal; // alpha_for_y = primal
        let c = self.curr().clone();
        let mut t = self.trial().clone();
        t.yc = Self::step_of(&c.yc, alpha_y, &d.yc);
        t.yd = Self::step_of(&c.yd, alpha_y, &d.yd);
        self.trial = Some(t);
        self.info_alpha_primal = alpha_primal;
        self.info_alpha_dual = alpha_dual;
    }

    fn init_this_line_search(&mut self, in_watchdog: bool) -> XR<()> {
        if !in_watchdog {
            self.ls.reference_theta = self.curr_constraint_violation()?;
            self.ls.reference_barr = self.curr_barrier_obj()?;
            self.ls.reference_grad_barr_t_delta = self.curr_grad_barr_t_delta()?;
        } else {
            self.ls.reference_theta = self.ls.watchdog_theta;
            self.ls.reference_barr = self.ls.watchdog_barr;
            self.ls.reference_grad_barr_t_delta = self.ls.watchdog_grad_barr_t_delta;
        }
        Ok(())
    }

    fn is_ftype(&mut self, alpha_primal_test: f64) -> bool {
        let eps = f64::EPSILON;
        let l = &mut self.ls;
        if l.reference_theta == 0.0 && l.reference_grad_barr_t_delta > 0.0 && l.reference_grad_barr_t_delta < 100.0 * eps {
            l.reference_grad_barr_t_delta = -eps;
        }
        l.reference_grad_barr_t_delta < 0.0
            && alpha_primal_test * (-l.reference_grad_barr_t_delta).powf(self.o.s_phi) > self.o.delta * l.reference_theta.powf(self.o.s_theta)
    }

    fn augment_filter(&mut self) {
        let phi = self.ls.reference_barr - self.o.gamma_phi * self.ls.reference_theta;
        let theta = (1.0 - self.o.gamma_theta) * self.ls.reference_theta;
        let it = self.iter;
        self.ls.filter.add(phi, theta, it);
    }

    fn armijo_holds(&mut self, alpha_primal_test: f64) -> XR<bool> {
        let tb = self.trial_barrier_obj()?;
        Ok(compare_le(tb - self.ls.reference_barr, self.o.eta_phi * alpha_primal_test * self.ls.reference_grad_barr_t_delta, self.ls.reference_barr))
    }

    pub fn is_acceptable_to_current_iterate(&self, trial_barr: f64, trial_theta: f64, called_from_resto: bool) -> bool {
        let l = &self.ls;
        if !called_from_resto && trial_barr > l.reference_barr {
            let mut basval = 1.0;
            if l.reference_barr.abs() > 10.0 {
                basval = l.reference_barr.abs().log10();
            }
            if (trial_barr - l.reference_barr).log10() > self.o.obj_max_inc + basval {
                return false;
            }
        }
        compare_le(trial_theta, (1.0 - self.o.gamma_theta) * l.reference_theta, l.reference_theta)
            || compare_le(trial_barr - l.reference_barr, -self.o.gamma_phi * l.reference_theta, l.reference_barr)
    }

    pub fn is_acceptable_to_current_filter(&self, trial_barr: f64, trial_theta: f64) -> bool {
        self.ls.filter.acceptable(trial_barr, trial_theta)
    }

    fn check_acceptability_of_trial_point(&mut self, alpha_primal_test: f64) -> XR<bool> {
        let trial_theta = self.trial_constraint_violation()?;
        if self.ls.theta_max < 0.0 {
            self.ls.theta_max = self.o.theta_max_fact * 1f64.max(self.ls.reference_theta);
        }
        if self.ls.theta_min < 0.0 {
            self.ls.theta_min = self.o.theta_min_fact * 1f64.max(self.ls.reference_theta);
        }
        if self.ls.theta_max > 0.0 && trial_theta > self.ls.theta_max {
            self.info("Tmax");
            return Ok(false);
        }
        let trial_barr = self.trial_barrier_obj()?;
        let accept = if alpha_primal_test > 0.0 && self.is_ftype(alpha_primal_test) && self.ls.reference_theta <= self.ls.theta_min {
            self.armijo_holds(alpha_primal_test)?
        } else {
            self.is_acceptable_to_current_iterate(trial_barr, trial_theta, false)
        };
        if !accept {
            self.ls.last_rejection_due_to_filter = false;
            return Ok(false);
        }
        if !self.is_acceptable_to_current_filter(trial_barr, trial_theta) {
            self.ls.last_rejection_due_to_filter = true;
            return Ok(false);
        }
        if self.o.max_filter_resets > 0 {
            if self.ls.n_filter_resets < self.o.max_filter_resets {
                if self.ls.last_rejection_due_to_filter {
                    self.ls.count_successive_filter_rejections += 1;
                    if self.ls.count_successive_filter_rejections >= self.o.filter_reset_trigger {
                        self.info("F+");
                        // (IPOPT 3.14.19 never increments n_filter_resets_; kept as is)
                        self.acc_reset();
                    }
                } else {
                    self.ls.count_successive_filter_rejections = 0;
                }
            } else {
                self.info("F-");
            }
        }
        self.ls.last_rejection_due_to_filter = false;
        Ok(true)
    }

    fn calculate_alpha_min(&mut self) -> XR<f64> {
        let gbd = self.curr_grad_barr_t_delta()?;
        let curr_theta = self.curr_constraint_violation()?;
        let mut alpha_min = self.o.gamma_theta;
        if gbd < 0.0 {
            alpha_min = self.o.gamma_theta.min(self.o.gamma_phi * curr_theta / (-gbd));
            if curr_theta <= self.ls.theta_min {
                alpha_min = alpha_min.min(self.o.delta * curr_theta.powf(self.o.s_theta) / (-gbd).powf(self.o.s_phi));
            }
        }
        Ok(self.o.alpha_min_frac * alpha_min)
    }

    fn try_second_order_correction(&mut self, alpha_primal_test: f64, alpha_primal: &mut f64, actual_delta: &mut It) -> XR<bool> {
        if self.o.max_soc == 0 {
            return Ok(false);
        }
        let mut accept = false;
        let mut count_soc = 0;
        let mut theta_soc_old = 0.0;
        let mut theta_trial = self.trial_constraint_violation()?;
        let mut alpha_primal_soc = *alpha_primal;
        let mut c_soc = self.curr_c()?.to_vec();
        let mut dms_soc = self.curr_d_minus_s()?;
        while count_soc < self.o.max_soc && !accept && (count_soc == 0 || theta_trial <= self.o.kappa_soc * theta_soc_old) {
            theta_soc_old = theta_trial;
            let tc = self.trial_c()?;
            add_one(&mut c_soc, 1.0, &tc, alpha_primal_soc);
            let tdms = self.trial_d_minus_s()?;
            add_one(&mut dms_soc, 1.0, &tdms, alpha_primal_soc);
            let (gx, gs) = self.curr_grad_lag_with_damping()?;
            let [a, b, c, d] = self.curr_relaxed_compl();
            let rhs = Iv { x: gx, s: gs, yc: c_soc.clone(), yd: dms_soc.clone(), zl: a, zu: b, vl: c, vu: d };
            let mut delta_soc = Iv::zeros_like(self.curr());
            if !self.pd_solve(-1.0, 0.0, &rhs, &mut delta_soc, true)? {
                return Ok(false);
            }
            alpha_primal_soc = self.primal_frac_to_the_bound(self.tau, &delta_soc.x, &delta_soc.s);
            self.set_trial_primal_from_step(alpha_primal_soc, &delta_soc.x, &delta_soc.s);
            match self.check_acceptability_of_trial_point(alpha_primal_test) {
                Ok(a) => accept = a,
                Err(Exc::EvalError) => {
                    self.info("e");
                    break;
                }
                Err(e) => return Err(e),
            }
            if accept {
                *alpha_primal = alpha_primal_soc;
                *actual_delta = delta_soc.into_it();
            } else {
                count_soc += 1;
                theta_trial = self.trial_constraint_violation()?;
            }
        }
        Ok(accept)
    }

    fn update_for_next_iteration(&mut self, alpha_primal_test: f64) -> XR<char> {
        if !self.is_ftype(alpha_primal_test) || !self.armijo_holds(alpha_primal_test)? {
            self.augment_filter();
            Ok('h')
        } else {
            Ok('f')
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn do_backtracking_line_search(
        &mut self,
        skip_first_trial_point: bool,
        alpha_primal: &mut f64,
        n_steps: &mut i32,
        evaluation_error: &mut bool,
        actual_delta: &mut It,
    ) -> XR<bool> {
        *evaluation_error = false;
        let mut accept = false;
        let alpha_primal_max = self.primal_frac_to_the_bound(self.tau, &actual_delta.x.clone(), &actual_delta.s.clone());
        let mut alpha_min = alpha_primal_max;
        if !self.ls.in_watchdog {
            alpha_min = self.calculate_alpha_min()?;
        }
        *alpha_primal = alpha_primal_max;
        let mut alpha_primal_test = *alpha_primal;
        if self.ls.in_watchdog {
            alpha_primal_test = self.ls.watchdog_alpha_primal_test;
        }
        if skip_first_trial_point {
            *alpha_primal *= self.o.alpha_red_factor;
        }
        let mut soc_taken = false;
        while *alpha_primal > alpha_min || *n_steps == 0 {
            let (dx, ds) = (actual_delta.x.clone(), actual_delta.s.clone());
            self.set_trial_primal_from_step(*alpha_primal, &dx, &ds);
            alpha_primal_test = *alpha_primal;
            match self.check_acceptability_of_trial_point(alpha_primal_test) {
                Ok(a) => accept = a,
                Err(Exc::EvalError) => {
                    self.info("e");
                    accept = false;
                    *evaluation_error = true;
                }
                Err(e) => return Err(e),
            }
            if accept {
                break;
            }
            if self.ls.in_watchdog {
                break;
            }
            if !*evaluation_error {
                let theta_curr = self.curr_constraint_violation()?;
                let theta_trial = self.trial_constraint_violation()?;
                if *alpha_primal == alpha_primal_max && theta_curr <= theta_trial {
                    accept = self.try_second_order_correction(alpha_primal_test, alpha_primal, actual_delta)?;
                }
                if accept {
                    soc_taken = true;
                    break;
                }
            }
            *alpha_primal *= self.o.alpha_red_factor;
            *n_steps += 1;
        }
        let mut ch = '?';
        if !accept && self.ls.in_watchdog {
            ch = 'w';
        } else if accept {
            ch = self.update_for_next_iteration(alpha_primal_test)?;
        }
        if soc_taken {
            ch = ch.to_ascii_uppercase();
        }
        self.info_char = ch;
        self.info_ls_count = *n_steps + 1;
        Ok(accept)
    }

    fn start_watchdog(&mut self) -> XR<()> {
        self.ls.in_watchdog = true;
        self.ls.watchdog_iterate = Some(self.curr().clone());
        self.ls.watchdog_delta = self.delta.clone();
        self.ls.watchdog_trial_iter = 0;
        let d = self.delta.clone().unwrap();
        self.ls.watchdog_alpha_primal_test = self.primal_frac_to_the_bound(self.tau, &d.x, &d.s);
        self.ls.watchdog_theta = self.curr_constraint_violation()?;
        self.ls.watchdog_barr = self.curr_barrier_obj()?;
        self.ls.watchdog_grad_barr_t_delta = self.curr_grad_barr_t_delta()?;
        Ok(())
    }

    fn stop_watchdog(&mut self) -> Option<It> {
        self.info("w");
        self.ls.in_watchdog = false;
        self.trial = self.ls.watchdog_iterate.take();
        self.data_accept_trial();
        let actual_delta = self.ls.watchdog_delta.take();
        self.ls.watchdog_shortened_iter = 0;
        self.ls.reference_theta = self.ls.watchdog_theta;
        self.ls.reference_barr = self.ls.watchdog_barr;
        self.ls.reference_grad_barr_t_delta = self.ls.watchdog_grad_barr_t_delta;
        actual_delta
    }

    fn try_soft_resto_step(&mut self, actual_delta: &It, satisfies_original: &mut bool) -> XR<bool> {
        if self.o.soft_resto_pderror_reduction_factor == 0.0 {
            return Ok(false);
        }
        *satisfies_original = false;
        let ap = self.primal_frac_to_the_bound(self.tau, &actual_delta.x, &actual_delta.s);
        let ad = self.dual_frac_to_the_bound(self.tau, actual_delta);
        let alpha = ap.min(ad);
        let mut done = false;
        let mut count = 3;
        while !done && count > 0 {
            self.set_trial_primal_from_step(alpha, &actual_delta.x, &actual_delta.s);
            self.perform_dual_step(alpha, alpha, actual_delta);
            let r = self.trial_barrier_obj().and_then(|_| self.trial_constraint_violation());
            match r {
                Ok(_) => done = true,
                Err(Exc::EvalError) => {
                    self.info("e");
                    count -= 1;
                }
                Err(e) => return Err(e),
            }
        }
        if !done {
            return Ok(false);
        }
        if self.check_acceptability_of_trial_point(0.0)? {
            *satisfies_original = true;
            return Ok(true);
        }
        let mu = self.mu;
        let trial_pderror = match self.pd_system_error(mu, true) {
            Ok(v) => v,
            Err(Exc::EvalError) => {
                self.info("e");
                return Ok(false);
            }
            Err(e) => return Err(e),
        };
        let curr_pderror = match self.pd_system_error(mu, false) {
            Ok(v) => v,
            Err(Exc::EvalError) => {
                self.info("e");
                return Ok(false);
            }
            Err(e) => return Err(e),
        };
        Ok(trial_pderror <= self.o.soft_resto_pderror_reduction_factor * curr_pderror)
    }

    fn detect_tiny_step(&mut self) -> XR<bool> {
        if self.o.tiny_step_tol == 0.0 {
            return Ok(false);
        }
        let c = self.curr().clone();
        let d = self.delta.clone().unwrap();
        let mx = (0..c.x.len()).map(|i| d.x[i] / (c.x[i].abs() + 1.0)).fold(0.0f64, |m, v| m.max(v.abs()));
        if mx > self.o.tiny_step_tol {
            return Ok(false);
        }
        let ms = (0..c.s.len()).map(|i| d.s[i] / (c.s[i].abs() + 1.0)).fold(0.0f64, |m, v| m.max(v.abs()));
        if ms > self.o.tiny_step_tol {
            return Ok(false);
        }
        if self.curr_constraint_violation()? > 1e-4 {
            return Ok(false);
        }
        Ok(true)
    }

    fn restore_acceptable_point(&mut self) -> bool {
        match self.ls.acceptable_iterate.clone() {
            None => false,
            Some(it) => {
                self.trial = Some(it);
                self.data_accept_trial();
                true
            }
        }
    }

    fn activate_fallback(&mut self) -> bool {
        if self.nlp.nc() + self.nlp.nd() == 0 {
            return false;
        }
        self.ls.fallback_activated = true;
        self.ls.rigorous = true;
        true
    }

    /// BacktrackingLineSearch::FindAcceptableTrialPoint
    fn find_acceptable_trial_point(&mut self) -> XR<()> {
        let curr_mu = self.mu;
        if self.ls.last_mu != curr_mu {
            self.ls.in_watchdog = false;
            self.ls.watchdog_iterate = None;
            self.ls.watchdog_delta = None;
            self.ls.watchdog_shortened_iter = 0;
            self.ls.last_mu = curr_mu;
        }
        if self.current_is_acceptable()? {
            self.ls.acceptable_iterate = Some(self.curr().clone());
        }
        self.ls.skipped_line_search = false;
        let mut goto_resto = false;
        let mut actual_delta: It;
        if self.ls.fallback_activated {
            goto_resto = true;
            self.ls.fallback_activated = false;
            let z = Iv::zeros_like(self.curr()).into_it();
            self.delta = Some(z.clone());
            actual_delta = z;
        } else {
            actual_delta = self.delta.clone().unwrap();
        }
        let in_wd = self.ls.in_watchdog;
        self.init_this_line_search(in_wd)?;
        let mut accept = false;
        let mut n_steps = 0;
        let mut alpha_primal = 0.0;
        let mut tiny_step = !goto_resto && self.detect_tiny_step()?;
        if self.ls.in_watchdog && (goto_resto || tiny_step) {
            if let Some(d) = self.stop_watchdog() {
                actual_delta = d;
            }
            goto_resto = false;
            tiny_step = false;
        }
        if self.o.watchdog_shortened_iter_trigger > 0
            && !self.ls.in_watchdog
            && !goto_resto
            && !tiny_step
            && !self.ls.in_soft_resto_phase
            && self.ls.watchdog_shortened_iter >= self.o.watchdog_shortened_iter_trigger
        {
            self.start_watchdog()?;
        }
        if tiny_step {
            let d = self.delta.clone().unwrap();
            alpha_primal = self.primal_frac_to_the_bound(self.tau, &d.x, &d.s);
            self.set_trial_primal_from_step(alpha_primal, &d.x, &d.s);
            match self.trial_barrier_obj().and_then(|_| self.trial_constraint_violation()) {
                Ok(_) => {}
                Err(Exc::EvalError) => tiny_step = false,
                Err(e) => return Err(e),
            }
            if tiny_step {
                self.info_ls_count = 0;
                if self.ls.tiny_step_last_iteration {
                    self.info_char = 'T';
                    self.tiny_step_flag = true;
                }
            } else {
                self.info_char = 't';
            }
            let dyn_ = amax(&d.yc).max(amax(&d.yd));
            self.ls.tiny_step_last_iteration = dyn_ < self.o.tiny_step_y_tol;
            accept = true;
        } else {
            self.ls.tiny_step_last_iteration = false;
        }
        if !goto_resto && !tiny_step {
            if self.ls.in_soft_resto_phase {
                self.ls.soft_resto_counter += 1;
                if self.ls.soft_resto_counter > self.o.max_soft_resto_iters {
                    accept = false;
                } else {
                    let mut sat = false;
                    accept = self.try_soft_resto_step(&actual_delta, &mut sat)?;
                    if accept {
                        self.info_char = 's';
                        if sat {
                            self.ls.in_soft_resto_phase = false;
                            self.ls.soft_resto_counter = 0;
                            self.info_char = 'S';
                        }
                    }
                }
            } else {
                let mut done = false;
                let mut skip_first = false;
                let mut eval_err = false;
                while !done {
                    accept = self.do_backtracking_line_search(skip_first, &mut alpha_primal, &mut n_steps, &mut eval_err, &mut actual_delta)?;
                    if self.ls.in_watchdog {
                        if accept {
                            self.ls.in_watchdog = false;
                            self.info("W");
                            done = true;
                        } else {
                            self.ls.watchdog_trial_iter += 1;
                            if eval_err || self.ls.watchdog_trial_iter > self.o.watchdog_trial_iter_max {
                                if let Some(d) = self.stop_watchdog() {
                                    actual_delta = d;
                                }
                                skip_first = true;
                            } else {
                                done = true;
                                accept = true;
                            }
                        }
                    } else {
                        done = true;
                    }
                }
            }
        }
        if !accept {
            if !self.ls.rigorous {
                self.ls.skipped_line_search = true;
            } else {
                if !self.ls.in_soft_resto_phase && !goto_resto {
                    self.augment_filter(); // PrepareRestoPhaseStart
                    let mut sat = false;
                    accept = self.try_soft_resto_step(&actual_delta, &mut sat)?;
                    if accept {
                        if sat {
                            self.info_char = 'S';
                        } else {
                            self.ls.in_soft_resto_phase = true;
                            self.info_char = 's';
                        }
                    }
                }
                if !accept {
                    if !self.ls.in_soft_resto_phase {
                        self.augment_filter();
                    }
                    if self.current_is_acceptable()? {
                        return Err(Exc::AcceptablePoint);
                    }
                    if self.curr_constraint_violation()? <= 1e-2 * self.tol
                        && self.unscaled_curr_nlp_constraint_violation_max()? <= 1e-1 * self.o.constr_viol_tol
                    {
                        if self.restore_acceptable_point() {
                            return Err(Exc::AcceptablePoint);
                        }
                        return Err(Exc::StepComputationFailed);
                    }
                    self.info_alpha_primal = alpha_primal;
                    self.info_alpha_dual = 0.0;
                    self.info_char = 'R';
                    self.info_ls_count = n_steps + 1;
                    self.n_restorations += 1;
                    let ok = N::perform_restoration(self)?;
                    if !ok {
                        if self.restore_acceptable_point() {
                            return Err(Exc::AcceptablePoint);
                        }
                        return Err(Exc::RestoFailed);
                    }
                    self.ls.count_successive_shortened_steps = 0;
                    self.ls.in_soft_resto_phase = false;
                    self.ls.soft_resto_counter = 0;
                    self.ls.watchdog_shortened_iter = 0;
                }
            }
        } else if !self.ls.in_soft_resto_phase || tiny_step {
            let alpha_dual_max = self.dual_frac_to_the_bound(self.tau, &actual_delta);
            self.perform_dual_step(alpha_primal, alpha_dual_max, &actual_delta);
            if n_steps == 0 {
                self.ls.count_successive_shortened_steps = 0;
                self.ls.watchdog_shortened_iter = 0;
            } else {
                self.ls.count_successive_shortened_steps += 1;
                self.ls.watchdog_shortened_iter += 1;
            }
        }
        Ok(())
    }

    // ==================================================================================
    // IpoptAlgorithm
    // ==================================================================================

    fn correct_bound_multiplier(&self, z: &V, slack: &V, compl: &[f64]) -> (V, f64) {
        let ks = self.o.kappa_sigma;
        if ks < 1.0 || z.is_empty() {
            return (z.clone(), 0.0);
        }
        let mu = self.mu;
        if amax(compl) <= ks * mu && vmin(compl) >= 1.0 / ks * mu {
            return (z.clone(), 0.0);
        }
        let one_over_s: Vec<f64> = slack.iter().map(|v| 1.0 / v).collect();
        let mut step = vec![0.0; z.len()];
        add_two(&mut step, ks * mu, &one_over_s, -1.0, z, 0.0);
        let up = 0f64.max(-vmin(&step));
        let mut new_z = z.clone();
        if up > 0.0 {
            let st: Vec<f64> = step.iter().map(|v| v.min(0.0)).collect();
            let mut t = vec![0.0; z.len()];
            add_two(&mut t, 1.0, z, 1.0, &st, 0.0);
            new_z = mk(t);
        }
        add_two(&mut step, 1.0 / ks * mu, &one_over_s, -1.0, &new_z, 0.0);
        let low = 0f64.max(vmax(&step));
        if low > 0.0 {
            let st: Vec<f64> = step.iter().map(|v| v.max(0.0)).collect();
            let mut t = vec![0.0; z.len()];
            add_two(&mut t, 1.0, &new_z, 1.0, &st, 0.0);
            new_z = mk(t);
        }
        (new_z, up.max(low))
    }

    /// IpoptAlgorithm::AcceptTrialPoint
    fn accept_trial_point(&mut self) {
        if self.ls.skipped_line_search {
            return;
        }
        let adjusted: i32 = self.n_adjusted.iter().sum();
        if adjusted > 0 {
            self.n_adjusted = [0; 4];
            let t = self.trial().clone();
            let sl = self.trial_slacks();
            let nb = |v: &[f64], p: &[usize], s: &[f64], a: f64| -> V {
                let mut r = gather(p, v);
                axpy(&mut r, a, s);
                mk(r)
            };
            let xl = nb(&t.x, self.nlp.px_l(), &sl[0], -1.0);
            let xu = nb(&t.x, self.nlp.px_u(), &sl[1], 1.0);
            let dl = nb(&t.s, self.nlp.pd_l(), &sl[2], -1.0);
            let du = nb(&t.s, self.nlp.pd_u(), &sl[3], 1.0);
            self.nlp.adjust_bounds(xl, xu, dl, du);
        }
        let sl = self.trial_slacks();
        let t = self.trial().clone();
        let m = Self::mults(&t);
        let cpl = Self::compl(&sl, &m);
        let mut corrected = false;
        let mut new = Vec::with_capacity(4);
        for k in 0..4 {
            let (z, c) = self.correct_bound_multiplier(&m[k], &sl[k], &cpl[k]);
            if c > 0.0 {
                corrected = true;
            }
            new.push(z);
        }
        let mut t = t;
        t.zl = new[0].clone();
        t.zu = new[1].clone();
        t.vl = new[2].clone();
        t.vu = new[3].clone();
        self.trial = Some(t);
        if corrected {
            self.info("z");
        }
        self.data_accept_trial();
    }

    fn optimize_inner(&mut self) -> XR<SolverReturn> {
        N::init_iterates(self)?;
        let mut conv = N::check_convergence(self, true)?;
        while conv == Conv::Continue {
            self.update_hessian()?;
            self.info_string.clear();
            self.pert.info.clear();
            let mut emergency = !self.update_barrier_parameter()?;
            if !emergency {
                emergency = !self.compute_search_direction()?;
            }
            if emergency && !self.activate_fallback() {
                return Err(Exc::StepComputationFailed);
            }
            self.find_acceptable_trial_point()?;
            self.accept_trial_point();
            self.iter += 1;
            conv = N::check_convergence(self, true)?;
        }
        let r = match conv {
            Conv::Converged => SolverReturn::Success,
            Conv::ConvergedToAcceptablePoint => SolverReturn::StopAtAcceptablePoint,
            Conv::MaxIterExceeded => {
                if self.ls.in_watchdog {
                    self.stop_watchdog();
                }
                SolverReturn::MaxIterExceeded
            }
            Conv::CpuTimeExceeded => {
                if self.ls.in_watchdog {
                    self.stop_watchdog();
                }
                SolverReturn::CpuTimeExceeded
            }
            Conv::Diverging => SolverReturn::DivergingIterates,
            Conv::UserStop => SolverReturn::UserRequestedStop,
            Conv::Continue => SolverReturn::InternalError,
        };
        Ok(r)
    }

    /// IpoptAlgorithm::Optimize (exception -> SolverReturn mapping)
    pub fn optimize(&mut self) -> SolverReturn {
        match self.optimize_inner() {
            Ok(r) => r,
            Err(e) => match e {
                Exc::TinyStep => SolverReturn::StopAtTinyStep,
                Exc::AcceptablePoint => SolverReturn::StopAtAcceptablePoint,
                Exc::LocallyInfeasible => SolverReturn::LocalInfeasibility,
                Exc::RestoConvergedToFeasible => {
                    if self.is_square() {
                        SolverReturn::FeasiblePointFound
                    } else {
                        SolverReturn::RestorationFailure
                    }
                }
                Exc::RestoFailed => SolverReturn::RestorationFailure,
                Exc::RestoMaxIter => SolverReturn::MaxIterExceeded,
                Exc::RestoCpuTimeExceeded => SolverReturn::CpuTimeExceeded,
                Exc::RestoUserStop => SolverReturn::UserRequestedStop,
                Exc::StepComputationFailed => SolverReturn::ErrorInStepComputation,
                Exc::EvalError => SolverReturn::InvalidNumberDetected,
                Exc::FeasibilityProblemSolved => SolverReturn::FeasiblePointFound,
                Exc::InternalAbort => SolverReturn::InternalError,
            },
        }
    }

    // accessors used by the restoration phase
    pub fn trial_primal_inf_max(&mut self) -> XR<f64> {
        self.trial_primal_infeasibility(Norm::Max)
    }
    pub fn curr_primal_inf_max(&mut self) -> XR<f64> {
        self.curr_primal_infeasibility(Norm::Max)
    }
    pub fn curr_slack_pub(&mut self, k: usize) -> V {
        self.curr_slack(k)
    }
    pub fn trial_slack_pub(&mut self, k: usize) -> V {
        self.trial_slack(k)
    }
}

pub fn compare_le(lhs: f64, rhs: f64, basval: f64) -> bool {
    lhs - rhs <= 10.0 * f64::EPSILON * basval.abs()
}
