//! The upstream parametric NMPC (motion_planning_MPC/mpc_problem.py), written out by hand.
//!
//! The NLP is the one CasADi's `Opti` hands to IPOPT for `MPCProblem`, term by term:
//!
//! * decision vector `[X, U, S, Sc, Sb, Xb, Ub]`, each matrix column-major (CasADi order);
//! * constraint rows in the order of the `subject_to` calls, in Opti's canonical form
//!   (variable part in `g`, parameter-only side moved into `lbg`/`ubg`);
//! * the same cost terms, with exact gradients and an exact Lagrangian Hessian;
//! * the same Jacobian (column-major) and upper-triangular Hessian sparsity as CasADi.
//!
//! `fmax` derivatives follow CasADi (calculus.hpp): at a tie each argument gets 1/2.

pub const BIG: f64 = 1e6;

/// Build-time constants (mpc_problem.py reads them from `_MPC_CFG()`); `ad`/`bd` are the
/// exact-discretised dynamics from upstream `dynamics.model(dt, D_FRAC, ACCEL_TAU, 2)`.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct MpcConfig {
    pub horizon: i32,
    pub backup_horizon: i32, // 0 when CONTINGENCY is off
    pub n_others: i32,
    pub n_faces: i32,
    pub terminal_stop: i32,
    pub speed_recovery: i32, // 0 = fixed VMAX, 1 = solo_ros SPEED_RECOVERY
    pub dt: f64,
    pub robot_radius: f64,
    pub corridor_margin: f64,
    pub vmax: f64,
    pub umax: f64,
    pub w_u: f64,
    pub w_gui: f64,
    pub w_corridor: f64,
    pub standoff_distance: f64,
    pub corridor_barrier_eps: f64,
    pub collision_avoid_distance: f64,
    pub w_collision_avoid: f64,
    pub uav_safe_distance: f64,
    pub w_uav_slack: f64,
    pub world_bounds: [f64; 4],
    pub w_bounds_slack: f64,
    pub corridor_recover_accel_ratio: f64,
    pub corridor_recover_hold: f64,
    pub w_backup: f64,
    pub w_leader_slack: f64,
    pub cbf_box_ratio: f64,
    pub viewing_radius: f64,
    pub dt_cbf_gamma: f64,
    pub cost_length_scale: f64,
    pub cost_accel_scale: f64,
    pub ad: [f64; 36], // 6x6 row-major
    pub bd: [f64; 12], // 6x2 row-major
    pub w_view: f64,   // solo_ros W_view (0 when unused)
    pub gate_inactive_nb: i32, // 0 = upstream d2, 1 = solo_ros active_distance gating
    pub _pad: i32,
}

/// Index layout of the decision vector.
#[derive(Clone, Debug)]
pub struct Layout {
    pub h: usize,
    pub hb: usize,
    pub no: usize,
    pub nsc: usize,
    pub nf: usize,
    pub ox: usize,
    pub ou: usize,
    pub os: usize,
    pub osc: usize,
    pub osb: usize,
    pub oxb: usize,
    pub oub: usize,
    pub nx: usize,
}

impl Layout {
    fn new(h: usize, hb: usize, no: usize, nf: usize) -> Self {
        let nsc = no.max(1);
        let ox = 0;
        let ou = ox + 6 * (h + 1);
        let os = ou + 2 * h;
        let osc = os + 4 * h;
        let osb = osc + nsc * h;
        let oxb = osb + h;
        let oub = oxb + if hb > 0 { 6 * (hb + 1) } else { 0 };
        let nx = oub + 2 * hb;
        Layout {
            h,
            hb,
            no,
            nsc,
            nf,
            ox,
            ou,
            os,
            osc,
            osb,
            oxb,
            oub,
            nx,
        }
    }
    #[inline]
    pub fn x(&self, k: usize, c: usize) -> usize {
        self.ox + c * (self.h + 1) + k
    }
    #[inline]
    pub fn u(&self, k: usize, c: usize) -> usize {
        self.ou + c * self.h + k
    }
    #[inline]
    pub fn s(&self, k: usize, d: usize) -> usize {
        self.os + d * self.h + k
    }
    #[inline]
    pub fn sc(&self, k: usize, j: usize) -> usize {
        self.osc + j * self.h + k
    }
    #[inline]
    pub fn sb(&self, k: usize) -> usize {
        self.osb + k
    }
    #[inline]
    pub fn xb(&self, k: usize, c: usize) -> usize {
        self.oxb + c * (self.hb + 1) + k
    }
    #[inline]
    pub fn ub(&self, k: usize, c: usize) -> usize {
        self.oub + c * self.hb + k
    }
}

/// One constraint row, in Opti's order.
#[derive(Clone, Copy, Debug)]
pub enum Row {
    Init(usize),         // X[0,c] == x0[c]
    Dyn(usize, usize),   // X[k+1,c] - (X[k] Ad' + U[k] Bd')[c] == 0
    Corr(usize, usize),  // A_hard[f] . X[k,:2] <= b - Rc + allow_k        (k = 1..H)
    TermStop(usize),     // X[H,c] == 0                                     (TERMINAL_STOP)
    BInit(usize),        // Xb[0,c] == x0[c]
    BLink(usize),        // Ub[0,c] - U[0,c] == 0
    BDyn(usize, usize),  // Xb dynamics
    BVmax(usize),        // |Xb[k+1, v]|^2 <= VMAX^2
    BUmax(usize),        // |Ub[k]|^2 <= UMAX^2
    BCorr(usize, usize), // corridor on Xb[k]                               (k = 1..Hb)
    BTerm(usize),        // Xb[Hb,c] == 0, c = 2..5
    Nb(usize, usize),    // (Dsafe^2 flag_j - Sc[k,j]) - |X[k+1,:2] - o_j[k+1]|^2 <= 0
    ScPos(usize),        // vec(Sc)[i] >= 0
    BndXLo(usize),       // (bx0 + R - Sb[k]) - X[k+1,0] <= 0
    BndXHi(usize),       // X[k+1,0] - (bx1 - R + Sb[k]) <= 0
    BndYLo(usize),
    BndYHi(usize),
    SbPos(usize),      // Sb[k] >= 0
    Cbf(usize, usize), // -((S[k,d] + relax) + (h_d(X[k+1], t[k+1]) - (1-gam) h_d(X[k], t[k]))) <= 0
    SPos(usize),       // vec(S)[i] >= 0
    Vmax(usize),       // |X[k+1, v]|^2 <= VMAX^2
    Umax(usize),       // |U[k]|^2 <= UMAX^2
}

/// Per-solve parameters (the `opti.parameter`s of mpc_problem.py), already padded/broadcast.
#[derive(Clone, Debug)]
pub struct Params {
    pub x0: [f64; 6],
    pub a_hard: Vec<f64>, // nf x 2 row-major
    pub b_hard: Vec<f64>,
    pub corr_relax: Vec<f64>,
    pub a_cost: Vec<f64>,
    pub b_cost: Vec<f64>,
    pub w_corr: f64,
    pub others: Vec<f64>,  // no x (H+1) x 2
    pub nb_flag: Vec<f64>, // nsc
    pub tgt: Vec<f64>,     // (H+1) x 2
    pub w_search: f64,
    pub slot: Vec<f64>, // (H+1) x 2
    pub w_slot: f64,
    pub leader: f64,
    pub ref_: [f64; 2],
    pub trk_goal: [f64; 2],
    pub s_ref: f64,
    pub w_tra: f64,
    pub w_view: f64,
}

impl Params {
    pub fn zeros(l: &Layout) -> Self {
        Params {
            x0: [0.0; 6],
            a_hard: vec![0.0; 2 * l.nf],
            b_hard: vec![BIG; l.nf],
            corr_relax: vec![0.0; l.nf],
            a_cost: vec![0.0; 2 * l.nf],
            b_cost: vec![BIG; l.nf],
            w_corr: 0.0,
            others: vec![0.0; l.no * (l.h + 1) * 2],
            nb_flag: vec![0.0; l.nsc],
            tgt: vec![0.0; (l.h + 1) * 2],
            w_search: 0.0,
            slot: vec![0.0; (l.h + 1) * 2],
            w_slot: 0.0,
            leader: 0.0,
            ref_: [0.0; 2],
            trk_goal: [0.0; 2],
            s_ref: 0.0,
            w_tra: 0.0,
            w_view: 0.0,
        }
    }
}

/// fmax(x, y) and its CasADi partial derivatives (d/dx, d/dy).
#[inline]
fn fmax_der(x: f64, y: f64) -> (f64, f64, f64) {
    let a = if y <= x { 1.0 } else { 0.0 };
    let b = if x <= y { 1.0 } else { 0.0 };
    let c = a + b;
    (x.max(y), a / c, b / c)
}

pub struct Problem {
    pub cfg: MpcConfig,
    pub l: Layout,
    pub rows: Vec<Row>,
    pub p: Params,
    /// s_i of the corridor recovery rule for step i = 0..max(H, Hb)
    recover: Vec<f64>,
    ad_nz: [Vec<(usize, f64)>; 6], // per output state c: (r, Ad[c][r]) with Ad[c][r] != 0
    bd_nz: [Vec<(usize, f64)>; 6],
    // Jacobian, CasADi (column-major) order
    pub jac_row: Vec<i32>,
    pub jac_col: Vec<i32>,
    jac_perm: Vec<usize>, // generation index -> CCS position
    // Hessian (upper triangle, column-major), as CasADi passes it to IPOPT
    pub hess_row: Vec<i32>,
    pub hess_col: Vec<i32>,
    hess_diag_idx: Vec<Option<usize>>,
    hess_off_idx: Vec<usize>, // per k: (px(k), py(k))
    // bounds of the current parameters
    pub lbg: Vec<f64>,
    pub ubg: Vec<f64>,
}

/// Scratch buffers used while IPOPT evaluates the Hessian.
pub struct Scratch {
    pub diag: Vec<f64>,
    pub off: Vec<f64>,
}

impl Problem {
    pub fn new(cfg: MpcConfig) -> Result<Self, String> {
        if cfg.horizon < 1 || cfg.backup_horizon < 0 || cfg.n_others < 0 || cfg.n_faces < 0 {
            return Err(format!("invalid dimensions {cfg:?}"));
        }
        let (h, hb, no, nf) = (
            cfg.horizon as usize,
            cfg.backup_horizon as usize,
            cfg.n_others as usize,
            cfg.n_faces as usize,
        );
        let l = Layout::new(h, hb, no, nf);

        let a_rec = cfg.corridor_recover_accel_ratio * cfg.umax;
        let recover = (0..=h.max(hb))
            .map(|i| {
                let m = (i as f64 * cfg.dt - cfg.corridor_recover_hold).max(0.0);
                0.5 * a_rec * (m * m)
            })
            .collect();
        let mut ad_nz: [Vec<(usize, f64)>; 6] = Default::default();
        let mut bd_nz: [Vec<(usize, f64)>; 6] = Default::default();
        for c in 0..6 {
            for r in 0..6 {
                let v = cfg.ad[c * 6 + r];
                if v != 0.0 {
                    ad_nz[c].push((r, v));
                }
            }
            for r in 0..2 {
                let v = cfg.bd[c * 2 + r];
                if v != 0.0 {
                    bd_nz[c].push((r, v));
                }
            }
        }

        // ── constraint rows, in mpc_problem.py order ──
        let mut rows = Vec::new();
        for c in 0..6 {
            rows.push(Row::Init(c));
        }
        for k in 0..h {
            for c in 0..6 {
                rows.push(Row::Dyn(k, c));
            }
        }
        for k in 1..=h {
            for f in 0..nf {
                rows.push(Row::Corr(k, f));
            }
        }
        if cfg.terminal_stop != 0 {
            for c in 2..6 {
                rows.push(Row::TermStop(c));
            }
        }
        if hb > 0 {
            for c in 0..6 {
                rows.push(Row::BInit(c));
            }
            for c in 0..2 {
                rows.push(Row::BLink(c));
            }
            for k in 0..hb {
                for c in 0..6 {
                    rows.push(Row::BDyn(k, c));
                }
                rows.push(Row::BVmax(k));
                rows.push(Row::BUmax(k));
            }
            for k in 1..=hb {
                for f in 0..nf {
                    rows.push(Row::BCorr(k, f));
                }
            }
            for c in 2..6 {
                rows.push(Row::BTerm(c));
            }
        }
        for k in 0..h {
            for j in 0..no {
                rows.push(Row::Nb(k, j));
            }
        }
        for i in 0..h * l.nsc {
            rows.push(Row::ScPos(i));
        }
        for k in 0..h {
            rows.push(Row::BndXLo(k));
            rows.push(Row::BndXHi(k));
            rows.push(Row::BndYLo(k));
            rows.push(Row::BndYHi(k));
        }
        for k in 0..h {
            rows.push(Row::SbPos(k));
        }
        for k in 0..h {
            for d in 0..4 {
                rows.push(Row::Cbf(k, d));
            }
        }
        for i in 0..4 * h {
            rows.push(Row::SPos(i));
        }
        for k in 0..h {
            rows.push(Row::Vmax(k));
            rows.push(Row::Umax(k));
        }

        let p = Params::zeros(&l);
        let ng = rows.len();
        let mut prob = Problem {
            cfg,
            l,
            rows,
            p,
            recover,
            ad_nz,
            bd_nz,
            jac_row: vec![],
            jac_col: vec![],
            jac_perm: vec![],
            hess_row: vec![],
            hess_col: vec![],
            hess_diag_idx: vec![],
            hess_off_idx: vec![],
            lbg: vec![0.0; ng],
            ubg: vec![0.0; ng],
        };
        prob.build_jacobian_structure();
        prob.build_hessian_structure();
        Ok(prob)
    }

    pub fn nx(&self) -> usize {
        self.l.nx
    }
    pub fn ng(&self) -> usize {
        self.rows.len()
    }

    // ───────────────────────── parameters / bounds ─────────────────────────

    /// Set the parameters and refresh the (parameter dependent) constraint bounds.
    pub fn set_params(&mut self, p: Params) {
        self.p = p;
        self.update_bounds();
    }

    fn update_bounds(&mut self) {
        let (cfg, p) = (&self.cfg, &self.p);
        let rc = cfg.corridor_margin;
        let inf = f64::INFINITY;
        let mut speed_limits = vec![cfg.vmax; self.l.h.max(self.l.hb)];
        if cfg.speed_recovery != 0 && !speed_limits.is_empty() {
            let mut st = p.x0;
            let mut vx_dir = 0.0;
            let mut vy_dir = 0.0;
            for &(r, a) in &self.ad_nz[2] {
                vx_dir += st[r] * a;
            }
            for &(r, a) in &self.ad_nz[3] {
                vy_dir += st[r] * a;
            }
            let norm = (vx_dir * vx_dir + vy_dir * vy_dir).sqrt().max(1e-12);
            let ctrl = [-cfg.umax * vx_dir / norm, -cfg.umax * vy_dir / norm];
            for lim in &mut speed_limits {
                let mut next = [0.0; 6];
                for c in 0..6 {
                    let mut acc = 0.0;
                    for &(r, a) in &self.ad_nz[c] {
                        acc += st[r] * a;
                    }
                    for &(r, b) in &self.bd_nz[c] {
                        acc += ctrl[r] * b;
                    }
                    next[c] = acc;
                }
                st = next;
                let speed = (st[2] * st[2] + st[3] * st[3]).sqrt();
                if speed <= cfg.vmax {
                    break;
                }
                *lim = speed + 1e-6;
            }
        }
        for (i, row) in self.rows.iter().enumerate() {
            let (lo, hi) = match *row {
                Row::Init(c) | Row::BInit(c) => (p.x0[c], p.x0[c]),
                Row::Dyn(..) | Row::BDyn(..) | Row::TermStop(_) | Row::BTerm(_) | Row::BLink(_) => {
                    (0.0, 0.0)
                }
                Row::Corr(k, f) | Row::BCorr(k, f) => {
                    let allow = (p.corr_relax[f] - self.recover[k]).max(0.0);
                    (-inf, (p.b_hard[f] - rc) + allow)
                }
                Row::BVmax(k) | Row::Vmax(k) => {
                    let lim = speed_limits[k];
                    (-inf, lim * lim)
                }
                Row::BUmax(_) | Row::Umax(_) => (-inf, cfg.umax * cfg.umax),
                Row::Nb(..)
                | Row::BndXLo(_)
                | Row::BndXHi(_)
                | Row::BndYLo(_)
                | Row::BndYHi(_)
                | Row::Cbf(..) => (-inf, 0.0),
                Row::ScPos(_) | Row::SbPos(_) | Row::SPos(_) => (0.0, inf),
            };
            self.lbg[i] = lo;
            self.ubg[i] = hi;
        }
    }

    // ───────────────────────── objective ─────────────────────────

    pub fn eval_f(&self, x: &[f64]) -> f64 {
        let (c, l, p) = (&self.cfg, &self.l, &self.p);
        let (h, ls, us) = (l.h, c.cost_length_scale, c.cost_accel_scale);
        let ls2 = ls * ls;
        let mut cost = 0.0;
        // control effort
        for i in 0..h {
            let (a, b) = (x[l.u(i, 0)] / us, x[l.u(i, 1)] / us);
            cost += c.w_u * (a * a + b * b);
        }
        // tracking: guide to the next waypoint, or keep the standoff distance
        let (px, py) = (x[l.x(h, 0)], x[l.x(h, 1)]);
        let (er0, er1) = (px - p.ref_[0], py - p.ref_[1]);
        let (eg0, eg1) = (px - p.trk_goal[0], py - p.trk_goal[1]);
        let d_ref = (er0 * er0 + er1 * er1) / ls2;
        let d_goal = (eg0 * eg0 + eg1 * eg1) / ls2;
        let st = (c.standoff_distance / ls) * (c.standoff_distance / ls);
        cost += c.w_gui * p.s_ref * (d_ref * d_ref);
        cost += p.w_tra * (1.0 - p.s_ref) * ((d_goal - st) * (d_goal - st));
        // view centring (W_view, solo_ros)
        if p.w_view != 0.0 {
            for k in 1..=h {
                let (px, py) = (x[l.x(k, 0)], x[l.x(k, 1)]);
                let (e0, e1) = (px - p.tgt[2 * k], py - p.tgt[2 * k + 1]);
                cost += p.w_view * (e0 * e0 + e1 * e1) / ls2;
            }
        }
        // corridor barrier
        let rc = c.corridor_margin;
        let eps = c.corridor_barrier_eps;
        for i in 0..h {
            let (px, py) = (x[l.x(i, 0)], x[l.x(i, 1)]);
            let mut s = 0.0;
            for f in 0..l.nf {
                let dist = (p.b_cost[f] - (p.a_cost[2 * f] * px + p.a_cost[2 * f + 1] * py)) - rc;
                s += ls / (dist.max(0.0) + eps);
            }
            cost += p.w_corr * s;
        }
        // soft collision margin to every other UAV
        let d_safe = c.collision_avoid_distance;
        for k in 0..=h {
            let (px, py) = (x[l.x(k, 0)], x[l.x(k, 1)]);
            for j in 0..l.no {
                let o = &p.others[(j * (h + 1) + k) * 2..];
                let (e0, e1) = (px - o[0], py - o[1]);
                let d = (e0 * e0 + e1 * e1 + 1e-6).sqrt();
                let v = (d_safe - d).max(0.0) / ls;
                cost += c.w_collision_avoid * v * v;
            }
        }
        // SEARCH pull towards the target / satellite pull towards the slot
        for k in 0..=h {
            let (px, py) = (x[l.x(k, 0)], x[l.x(k, 1)]);
            let (t0, t1) = (px - p.tgt[0], py - p.tgt[1]);
            cost += p.w_search * (t0 * t0 + t1 * t1) / ls2;
            let (s0, s1) = (px - p.slot[2 * k], py - p.slot[2 * k + 1]);
            cost += p.w_slot * (s0 * s0 + s1 * s1) / ls2;
        }
        // leader CBF slack
        let mut s3 = 0.0;
        for i in 0..4 * h {
            let s = x[l.os + i] / ls;
            s3 += s * s * s;
        }
        cost += c.w_leader_slack * s3;
        // UAV-UAV and map-bounds slacks
        let (mut lin, mut quad) = (0.0, 0.0);
        for i in 0..l.nsc * h {
            let s = x[l.osc + i] / ls2;
            lin += s;
            quad += s * s;
        }
        cost += c.w_uav_slack * (lin + quad);
        let (mut lin, mut quad) = (0.0, 0.0);
        for i in 0..h {
            let s = x[l.osb + i] / ls;
            lin += s;
            quad += s * s;
        }
        cost += c.w_bounds_slack * (lin + quad);
        // backup branch effort
        for i in 1..l.hb {
            let (a, b) = (x[l.ub(i, 0)] / us, x[l.ub(i, 1)] / us);
            cost += c.w_backup * c.w_u * (a * a + b * b);
        }
        cost
    }

    pub fn eval_grad_f(&self, x: &[f64], g: &mut [f64]) {
        let (c, l, p) = (&self.cfg, &self.l, &self.p);
        let (h, ls, us) = (l.h, c.cost_length_scale, c.cost_accel_scale);
        let ls2 = ls * ls;
        g.iter_mut().for_each(|v| *v = 0.0);
        for i in 0..h {
            for a in 0..2 {
                g[l.u(i, a)] += 2.0 * c.w_u * x[l.u(i, a)] / (us * us);
            }
        }
        // tracking
        {
            let (ix, iy) = (l.x(h, 0), l.x(h, 1));
            let (px, py) = (x[ix], x[iy]);
            let (er0, er1) = (px - p.ref_[0], py - p.ref_[1]);
            let (eg0, eg1) = (px - p.trk_goal[0], py - p.trk_goal[1]);
            let d_ref = (er0 * er0 + er1 * er1) / ls2;
            let d_goal = (eg0 * eg0 + eg1 * eg1) / ls2;
            let st = (c.standoff_distance / ls) * (c.standoff_distance / ls);
            let c1 = c.w_gui * p.s_ref;
            let c2 = p.w_tra * (1.0 - p.s_ref);
            let k1 = 4.0 * c1 * d_ref / ls2;
            let k2 = 4.0 * c2 * (d_goal - st) / ls2;
            g[ix] += k1 * er0 + k2 * eg0;
            g[iy] += k1 * er1 + k2 * eg1;
        }
        // view centring (W_view, solo_ros)
        if p.w_view != 0.0 {
            for k in 1..=h {
                let (ix, iy) = (l.x(k, 0), l.x(k, 1));
                g[ix] += 2.0 * p.w_view * (x[ix] - p.tgt[2 * k]) / ls2;
                g[iy] += 2.0 * p.w_view * (x[iy] - p.tgt[2 * k + 1]) / ls2;
            }
        }
        // corridor barrier
        let rc = c.corridor_margin;
        let eps = c.corridor_barrier_eps;
        for i in 0..h {
            let (ix, iy) = (l.x(i, 0), l.x(i, 1));
            let (px, py) = (x[ix], x[iy]);
            for f in 0..l.nf {
                let (a0, a1) = (p.a_cost[2 * f], p.a_cost[2 * f + 1]);
                let dist = (p.b_cost[f] - (a0 * px + a1 * py)) - rc;
                let (z, ind, _) = fmax_der(dist, 0.0);
                let q = p.w_corr * ls * ind / ((z + eps) * (z + eps));
                g[ix] += q * a0;
                g[iy] += q * a1;
            }
        }
        // collision margin
        let d_safe = c.collision_avoid_distance;
        for k in 0..=h {
            let (ix, iy) = (l.x(k, 0), l.x(k, 1));
            let (px, py) = (x[ix], x[iy]);
            for j in 0..l.no {
                let o = &p.others[(j * (h + 1) + k) * 2..];
                let (e0, e1) = (px - o[0], py - o[1]);
                let r = (e0 * e0 + e1 * e1 + 1e-6).sqrt();
                let (m, _, ind) = fmax_der(0.0, d_safe - r);
                let v = m / ls;
                let q = -2.0 * c.w_collision_avoid * v * (ind / ls) / r;
                g[ix] += q * e0;
                g[iy] += q * e1;
            }
        }
        // search / slot
        for k in 0..=h {
            let (ix, iy) = (l.x(k, 0), l.x(k, 1));
            let (px, py) = (x[ix], x[iy]);
            g[ix] += 2.0 * p.w_search * (px - p.tgt[0]) / ls2
                + 2.0 * p.w_slot * (px - p.slot[2 * k]) / ls2;
            g[iy] += 2.0 * p.w_search * (py - p.tgt[1]) / ls2
                + 2.0 * p.w_slot * (py - p.slot[2 * k + 1]) / ls2;
        }
        // slacks
        let ls3 = ls2 * ls;
        for i in 0..4 * h {
            let s = x[l.os + i];
            g[l.os + i] += 3.0 * c.w_leader_slack * s * s / ls3;
        }
        for i in 0..l.nsc * h {
            let s = x[l.osc + i];
            g[l.osc + i] += c.w_uav_slack * (1.0 / ls2 + 2.0 * s / (ls2 * ls2));
        }
        for i in 0..h {
            let s = x[l.osb + i];
            g[l.osb + i] += c.w_bounds_slack * (1.0 / ls + 2.0 * s / ls2);
        }
        for i in 1..l.hb {
            for a in 0..2 {
                g[l.ub(i, a)] += 2.0 * c.w_backup * c.w_u * x[l.ub(i, a)] / (us * us);
            }
        }
    }

    // ───────────────────────── constraints ─────────────────────────

    #[inline]
    fn dyn_value(
        &self,
        xs: impl Fn(usize) -> f64,
        us: impl Fn(usize) -> f64,
        next: f64,
        c: usize,
    ) -> f64 {
        let mut acc = 0.0;
        for &(r, a) in &self.ad_nz[c] {
            acc += xs(r) * a;
        }
        let mut accb = 0.0;
        for &(r, b) in &self.bd_nz[c] {
            accb += us(r) * b;
        }
        next - (acc + accb)
    }

    #[inline]
    fn h_box(&self, d: usize, xv: f64, t: f64) -> f64 {
        let lc = self.cfg.cbf_box_ratio * self.cfg.viewing_radius;
        if d.is_multiple_of(2) {
            lc - (xv - t)
        } else {
            lc - (t - xv)
        }
    }

    pub fn eval_g(&self, x: &[f64], g: &mut [f64]) {
        let (c, l, p) = (&self.cfg, &self.l, &self.p);
        let h = l.h;
        let r = c.robot_radius;
        let [bx0, by0, bx1, by1] = c.world_bounds;
        let dsafe2 = c.uav_safe_distance * c.uav_safe_distance;
        let relax = BIG * (1.0 - p.leader);
        let gam1 = 1.0 - c.dt_cbf_gamma;
        for (i, row) in self.rows.iter().enumerate() {
            g[i] = match *row {
                Row::Init(cc) => x[l.x(0, cc)],
                Row::Dyn(k, cc) => {
                    self.dyn_value(|r| x[l.x(k, r)], |r| x[l.u(k, r)], x[l.x(k + 1, cc)], cc)
                }
                Row::Corr(k, f) => {
                    p.a_hard[2 * f] * x[l.x(k, 0)] + p.a_hard[2 * f + 1] * x[l.x(k, 1)]
                }
                Row::TermStop(cc) => x[l.x(h, cc)],
                Row::BInit(cc) => x[l.xb(0, cc)],
                Row::BLink(cc) => x[l.ub(0, cc)] - x[l.u(0, cc)],
                Row::BDyn(k, cc) => {
                    self.dyn_value(|r| x[l.xb(k, r)], |r| x[l.ub(k, r)], x[l.xb(k + 1, cc)], cc)
                }
                Row::BVmax(k) => {
                    let (a, b) = (x[l.xb(k + 1, 2)], x[l.xb(k + 1, 3)]);
                    a * a + b * b
                }
                Row::BUmax(k) => {
                    let (a, b) = (x[l.ub(k, 0)], x[l.ub(k, 1)]);
                    a * a + b * b
                }
                Row::BCorr(k, f) => {
                    p.a_hard[2 * f] * x[l.xb(k, 0)] + p.a_hard[2 * f + 1] * x[l.xb(k, 1)]
                }
                Row::BTerm(cc) => x[l.xb(l.hb, cc)],
                Row::Nb(k, j) => {
                    let o = &p.others[(j * (h + 1) + k + 1) * 2..];
                    let (e0, e1) = (x[l.x(k + 1, 0)] - o[0], x[l.x(k + 1, 1)] - o[1]);
                    let d2 = e0 * e0 + e1 * e1;
                    let f = p.nb_flag[j];
                    let active_d2 = if c.gate_inactive_nb != 0 {
                        f * d2 + (1.0 - f) * dsafe2
                    } else {
                        d2
                    };
                    (dsafe2 * f - x[l.sc(k, j)]) - active_d2
                }
                Row::ScPos(i) => x[l.osc + i],
                Row::BndXLo(k) => ((bx0 + r) - x[l.sb(k)]) - x[l.x(k + 1, 0)],
                Row::BndXHi(k) => x[l.x(k + 1, 0)] - ((bx1 - r) + x[l.sb(k)]),
                Row::BndYLo(k) => ((by0 + r) - x[l.sb(k)]) - x[l.x(k + 1, 1)],
                Row::BndYHi(k) => x[l.x(k + 1, 1)] - ((by1 - r) + x[l.sb(k)]),
                Row::SbPos(k) => x[l.sb(k)],
                Row::Cbf(k, d) => {
                    let a = d / 2;
                    let hn = self.h_box(d, x[l.x(k + 1, a)], p.tgt[2 * (k + 1) + a]);
                    let hc = self.h_box(d, x[l.x(k, a)], p.tgt[2 * k + a]);
                    -((x[l.s(k, d)] + relax) + (hn - gam1 * hc))
                }
                Row::SPos(i) => x[l.os + i],
                Row::Vmax(k) => {
                    let (a, b) = (x[l.x(k + 1, 2)], x[l.x(k + 1, 3)]);
                    a * a + b * b
                }
                Row::Umax(k) => {
                    let (a, b) = (x[l.u(k, 0)], x[l.u(k, 1)]);
                    a * a + b * b
                }
            };
        }
    }

    /// Emit the Jacobian entries (column, value) of one row; the structure is
    /// the set of emitted columns (independent of x and of parameter values).
    fn jac_row_entries(&self, row: Row, x: &[f64], emit: &mut impl FnMut(usize, f64)) {
        let (c, l, p) = (&self.cfg, &self.l, &self.p);
        let h = l.h;
        let gam1 = 1.0 - c.dt_cbf_gamma;
        match row {
            Row::Init(cc) => emit(l.x(0, cc), 1.0),
            Row::Dyn(k, cc) => {
                emit(l.x(k + 1, cc), 1.0);
                for &(r, a) in &self.ad_nz[cc] {
                    emit(l.x(k, r), -a);
                }
                for &(r, b) in &self.bd_nz[cc] {
                    emit(l.u(k, r), -b);
                }
            }
            Row::Corr(k, f) => {
                emit(l.x(k, 0), p.a_hard[2 * f]);
                emit(l.x(k, 1), p.a_hard[2 * f + 1]);
            }
            Row::TermStop(cc) => emit(l.x(h, cc), 1.0),
            Row::BInit(cc) => emit(l.xb(0, cc), 1.0),
            Row::BLink(cc) => {
                emit(l.ub(0, cc), 1.0);
                emit(l.u(0, cc), -1.0);
            }
            Row::BDyn(k, cc) => {
                emit(l.xb(k + 1, cc), 1.0);
                for &(r, a) in &self.ad_nz[cc] {
                    emit(l.xb(k, r), -a);
                }
                for &(r, b) in &self.bd_nz[cc] {
                    emit(l.ub(k, r), -b);
                }
            }
            Row::BVmax(k) => {
                emit(l.xb(k + 1, 2), 2.0 * x[l.xb(k + 1, 2)]);
                emit(l.xb(k + 1, 3), 2.0 * x[l.xb(k + 1, 3)]);
            }
            Row::BUmax(k) => {
                emit(l.ub(k, 0), 2.0 * x[l.ub(k, 0)]);
                emit(l.ub(k, 1), 2.0 * x[l.ub(k, 1)]);
            }
            Row::BCorr(k, f) => {
                emit(l.xb(k, 0), p.a_hard[2 * f]);
                emit(l.xb(k, 1), p.a_hard[2 * f + 1]);
            }
            Row::BTerm(cc) => emit(l.xb(l.hb, cc), 1.0),
            Row::Nb(k, j) => {
                let o = &p.others[(j * (h + 1) + k + 1) * 2..];
                let scale = if c.gate_inactive_nb != 0 {
                    p.nb_flag[j]
                } else {
                    1.0
                };
                emit(l.sc(k, j), -1.0);
                emit(l.x(k + 1, 0), -2.0 * scale * (x[l.x(k + 1, 0)] - o[0]));
                emit(l.x(k + 1, 1), -2.0 * scale * (x[l.x(k + 1, 1)] - o[1]));
            }
            Row::ScPos(i) => emit(l.osc + i, 1.0),
            Row::BndXLo(k) => {
                emit(l.sb(k), -1.0);
                emit(l.x(k + 1, 0), -1.0);
            }
            Row::BndXHi(k) => {
                emit(l.x(k + 1, 0), 1.0);
                emit(l.sb(k), -1.0);
            }
            Row::BndYLo(k) => {
                emit(l.sb(k), -1.0);
                emit(l.x(k + 1, 1), -1.0);
            }
            Row::BndYHi(k) => {
                emit(l.x(k + 1, 1), 1.0);
                emit(l.sb(k), -1.0);
            }
            Row::SbPos(k) => emit(l.sb(k), 1.0),
            Row::Cbf(k, d) => {
                let a = d / 2;
                let dh = if d.is_multiple_of(2) { -1.0 } else { 1.0 }; // dh_d/dx
                emit(l.s(k, d), -1.0);
                emit(l.x(k + 1, a), -dh);
                if gam1 != 0.0 {
                    emit(l.x(k, a), gam1 * dh);
                }
            }
            Row::SPos(i) => emit(l.os + i, 1.0),
            Row::Vmax(k) => {
                emit(l.x(k + 1, 2), 2.0 * x[l.x(k + 1, 2)]);
                emit(l.x(k + 1, 3), 2.0 * x[l.x(k + 1, 3)]);
            }
            Row::Umax(k) => {
                emit(l.u(k, 0), 2.0 * x[l.u(k, 0)]);
                emit(l.u(k, 1), 2.0 * x[l.u(k, 1)]);
            }
        }
    }

    fn build_jacobian_structure(&mut self) {
        let x = vec![0.0; self.l.nx];
        let mut entries: Vec<(usize, usize, usize)> = Vec::new(); // (col, row, gen)
        let rows = self.rows.clone();
        for (i, row) in rows.iter().enumerate() {
            self.jac_row_entries(*row, &x, &mut |col, _| {
                let gen = entries.len();
                entries.push((col, i, gen));
            });
        }
        entries.sort_unstable_by_key(|&(col, row, _)| (col, row));
        self.jac_perm = vec![0; entries.len()];
        self.jac_row = Vec::with_capacity(entries.len());
        self.jac_col = Vec::with_capacity(entries.len());
        for (pos, &(col, row, gen)) in entries.iter().enumerate() {
            self.jac_perm[gen] = pos;
            self.jac_row.push(row as i32);
            self.jac_col.push(col as i32);
        }
    }

    pub fn eval_jac_g(&self, x: &[f64], vals: &mut [f64]) {
        let mut gen = 0usize;
        let perm = &self.jac_perm;
        for row in &self.rows {
            self.jac_row_entries(*row, x, &mut |_, v| {
                vals[perm[gen]] = v;
                gen += 1;
            });
        }
    }

    // ───────────────────────── Hessian of the Lagrangian ─────────────────────────

    fn build_hessian_structure(&mut self) {
        let l = self.l.clone();
        let mut diag = vec![false; l.nx];
        for k in 0..=l.h {
            diag[l.x(k, 0)] = true;
            diag[l.x(k, 1)] = true;
        }
        for k in 1..=l.h {
            diag[l.x(k, 2)] = true;
            diag[l.x(k, 3)] = true;
        }
        diag[l.ou..l.oxb].fill(true); // U, S, Sc, Sb
        for k in 1..=l.hb {
            diag[l.xb(k, 2)] = true;
            diag[l.xb(k, 3)] = true;
        }
        diag[l.oub..l.nx].fill(true);
        let mut py_of = vec![usize::MAX; l.nx];
        for k in 0..=l.h {
            py_of[l.x(k, 1)] = k;
        }
        self.hess_diag_idx = vec![None; l.nx];
        self.hess_off_idx = vec![0; l.h + 1];
        for col in 0..l.nx {
            if py_of[col] != usize::MAX {
                let k = py_of[col];
                self.hess_off_idx[k] = self.hess_row.len();
                self.hess_row.push(l.x(k, 0) as i32);
                self.hess_col.push(col as i32);
            }
            if diag[col] {
                self.hess_diag_idx[col] = Some(self.hess_row.len());
                self.hess_row.push(col as i32);
                self.hess_col.push(col as i32);
            }
        }
    }

    pub fn scratch(&self) -> Scratch {
        Scratch {
            diag: vec![0.0; self.l.nx],
            off: vec![0.0; self.l.h + 1],
        }
    }

    /// sigma * Hess(f) + sum_i lambda_i Hess(g_i), upper triangle in CasADi order.
    pub fn eval_h(&self, x: &[f64], sigma: f64, lam: &[f64], vals: &mut [f64], sc: &mut Scratch) {
        let (c, l, p) = (&self.cfg, &self.l, &self.p);
        let (h, ls, us) = (l.h, c.cost_length_scale, c.cost_accel_scale);
        let ls2 = ls * ls;
        let ls4 = ls2 * ls2;
        let d = &mut sc.diag;
        let off = &mut sc.off;
        d.iter_mut().for_each(|v| *v = 0.0);
        off.iter_mut().for_each(|v| *v = 0.0);

        // ── objective ──
        let cu = 2.0 * c.w_u / (us * us);
        for i in 0..h {
            d[l.u(i, 0)] += sigma * cu;
            d[l.u(i, 1)] += sigma * cu;
        }
        {
            let (ix, iy) = (l.x(h, 0), l.x(h, 1));
            let (px, py) = (x[ix], x[iy]);
            let (er0, er1) = (px - p.ref_[0], py - p.ref_[1]);
            let (eg0, eg1) = (px - p.trk_goal[0], py - p.trk_goal[1]);
            let d_ref = (er0 * er0 + er1 * er1) / ls2;
            let d_goal = (eg0 * eg0 + eg1 * eg1) / ls2;
            let st = (c.standoff_distance / ls) * (c.standoff_distance / ls);
            let c1 = sigma * c.w_gui * p.s_ref;
            let c2 = sigma * p.w_tra * (1.0 - p.s_ref);
            let (q1, r1) = (8.0 * c1 / ls4, 4.0 * c1 * d_ref / ls2);
            let (q2, r2) = (8.0 * c2 / ls4, 4.0 * c2 * (d_goal - st) / ls2);
            d[ix] += q1 * er0 * er0 + r1 + q2 * eg0 * eg0 + r2;
            d[iy] += q1 * er1 * er1 + r1 + q2 * eg1 * eg1 + r2;
            off[h] += q1 * er0 * er1 + q2 * eg0 * eg1;
        }
        let rc = c.corridor_margin;
        let eps = c.corridor_barrier_eps;
        for i in 0..h {
            let (ix, iy) = (l.x(i, 0), l.x(i, 1));
            let (px, py) = (x[ix], x[iy]);
            for f in 0..l.nf {
                let (a0, a1) = (p.a_cost[2 * f], p.a_cost[2 * f + 1]);
                let dist = (p.b_cost[f] - (a0 * px + a1 * py)) - rc;
                let (z, ind, _) = fmax_der(dist, 0.0);
                let ze = z + eps;
                let q = sigma * 2.0 * p.w_corr * ls * ind * ind / (ze * ze * ze);
                d[ix] += q * a0 * a0;
                d[iy] += q * a1 * a1;
                off[i] += q * a0 * a1;
            }
        }
        let d_safe = c.collision_avoid_distance;
        for k in 0..=h {
            let (ix, iy) = (l.x(k, 0), l.x(k, 1));
            let (px, py) = (x[ix], x[iy]);
            for j in 0..l.no {
                let o = &p.others[(j * (h + 1) + k) * 2..];
                let (e0, e1) = (px - o[0], py - o[1]);
                let r = (e0 * e0 + e1 * e1 + 1e-6).sqrt();
                let (m, _, ind) = fmax_der(0.0, d_safe - r);
                let v = m / ls;
                let g = ind / ls; // |dv/dp| scale: dv/dp = -g e / r
                let w2 = sigma * 2.0 * c.w_collision_avoid;
                // 2W [ g^2 e e^T / r^2  -  v g (I / r - e e^T / r^3) ]
                let a = g * g / (r * r) + v * g / (r * r * r);
                let b = v * g / r;
                d[ix] += w2 * (a * e0 * e0 - b);
                d[iy] += w2 * (a * e1 * e1 - b);
                off[k] += w2 * a * e0 * e1;
            }
        }
        let cs = sigma * 2.0 * (p.w_search + p.w_slot) / ls2;
        for k in 0..=h {
            d[l.x(k, 0)] += cs;
            d[l.x(k, 1)] += cs;
        }
        if p.w_view != 0.0 {
            let cv = sigma * 2.0 * p.w_view / ls2;
            for k in 1..=h {
                d[l.x(k, 0)] += cv;
                d[l.x(k, 1)] += cv;
            }
        }
        let ls3 = ls2 * ls;
        for i in 0..4 * h {
            d[l.os + i] += sigma * 6.0 * c.w_leader_slack * x[l.os + i] / ls3;
        }
        for i in 0..l.nsc * h {
            d[l.osc + i] += sigma * 2.0 * c.w_uav_slack / ls4;
        }
        for i in 0..h {
            d[l.osb + i] += sigma * 2.0 * c.w_bounds_slack / ls2;
        }
        let cb = 2.0 * c.w_backup * c.w_u / (us * us);
        for i in 1..l.hb {
            d[l.ub(i, 0)] += sigma * cb;
            d[l.ub(i, 1)] += sigma * cb;
        }

        // ── constraints (only the quadratic rows have curvature) ──
        for (i, row) in self.rows.iter().enumerate() {
            let lm = lam[i];
            match *row {
                Row::BVmax(k) => {
                    d[l.xb(k + 1, 2)] += 2.0 * lm;
                    d[l.xb(k + 1, 3)] += 2.0 * lm;
                }
                Row::BUmax(k) => {
                    d[l.ub(k, 0)] += 2.0 * lm;
                    d[l.ub(k, 1)] += 2.0 * lm;
                }
                Row::Nb(k, j) => {
                    let scale = if c.gate_inactive_nb != 0 {
                        p.nb_flag[j]
                    } else {
                        1.0
                    };
                    d[l.x(k + 1, 0)] -= 2.0 * scale * lm;
                    d[l.x(k + 1, 1)] -= 2.0 * scale * lm;
                }
                Row::Vmax(k) => {
                    d[l.x(k + 1, 2)] += 2.0 * lm;
                    d[l.x(k + 1, 3)] += 2.0 * lm;
                }
                Row::Umax(k) => {
                    d[l.u(k, 0)] += 2.0 * lm;
                    d[l.u(k, 1)] += 2.0 * lm;
                }
                _ => {}
            }
        }

        for (col, idx) in self.hess_diag_idx.iter().enumerate() {
            if let Some(idx) = idx {
                vals[*idx] = d[col];
            }
        }
        for (idx, v) in self.hess_off_idx.iter().zip(off.iter()) {
            vals[*idx] = *v;
        }
    }

    // ───────────────────────── initial point / solution layout ─────────────────────────

    /// IPOPT start: X_init, U_init (row-major), S = Sc = Sb = 0, backup init or tile(x0)/0.
    pub fn initial_point(
        &self,
        x_init: &[f64],
        u_init: &[f64],
        xb_init: Option<&[f64]>,
        ub_init: Option<&[f64]>,
    ) -> Vec<f64> {
        let l = &self.l;
        let mut x = vec![0.0; l.nx];
        for k in 0..=l.h {
            for c in 0..6 {
                x[l.x(k, c)] = x_init[k * 6 + c];
            }
        }
        for k in 0..l.h {
            for c in 0..2 {
                x[l.u(k, c)] = u_init[k * 2 + c];
            }
        }
        if l.hb > 0 {
            for k in 0..=l.hb {
                for c in 0..6 {
                    x[l.xb(k, c)] = match xb_init {
                        Some(v) => v[k * 6 + c],
                        None => self.p.x0[c],
                    };
                }
            }
            for k in 0..l.hb {
                for c in 0..2 {
                    x[l.ub(k, c)] = match ub_init {
                        Some(v) => v[k * 2 + c],
                        None => 0.0,
                    };
                }
            }
        }
        x
    }

    /// Copy the solution back into row-major X (H+1 x 6), U (H x 2), Xb, Ub.
    pub fn unpack(
        &self,
        x: &[f64],
        xo: &mut [f64],
        uo: &mut [f64],
        xbo: &mut [f64],
        ubo: &mut [f64],
    ) {
        let l = &self.l;
        for k in 0..=l.h {
            for c in 0..6 {
                xo[k * 6 + c] = x[l.x(k, c)];
            }
        }
        for k in 0..l.h {
            for c in 0..2 {
                uo[k * 2 + c] = x[l.u(k, c)];
            }
        }
        if l.hb > 0 {
            for k in 0..=l.hb {
                for c in 0..6 {
                    xbo[k * 6 + c] = x[l.xb(k, c)];
                }
            }
            for k in 0..l.hb {
                for c in 0..2 {
                    ubo[k * 2 + c] = x[l.ub(k, c)];
                }
            }
        }
    }
}
