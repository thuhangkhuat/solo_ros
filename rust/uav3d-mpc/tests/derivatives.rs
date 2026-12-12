//! Finite-difference check of the hand-written derivatives, independent of CasADi.
#![allow(clippy::needless_range_loop)]
use uav3d_mpc::problem::{MpcConfig, Params, Problem};

fn config(n_others: i32, n_faces: i32, hb: i32) -> MpcConfig {
    // scen1-like constants; Ad/Bd: exact ZOH of p' = v, v' = a, a' = (u - a)/tau (dt = 0.1, tau = 0.2)
    let (dt, tau) = (0.1f64, 0.2f64);
    let e = (-dt / tau).exp();
    let a1 = [
        1.0,
        dt,
        tau * dt - tau * tau * (1.0 - e),
        0.0,
        1.0,
        tau * (1.0 - e),
        0.0,
        0.0,
        e,
    ];
    let b1 = [dt * dt / 2.0 - a1[2], dt - a1[5], 1.0 - e];
    let mut ad = [0.0; 36];
    let mut bd = [0.0; 12];
    for i in 0..3 {
        for j in 0..3 {
            for k in 0..2 {
                ad[(2 * i + k) * 6 + 2 * j + k] = a1[3 * i + j];
            }
        }
    }
    for i in 0..3 {
        for k in 0..2 {
            bd[(2 * i + k) * 2 + k] = b1[i];
        }
    }
    MpcConfig {
        horizon: 6,
        backup_horizon: hb,
        n_others,
        n_faces,
        terminal_stop: 1,
        speed_recovery: 0,
        dt,
        robot_radius: 0.5,
        corridor_margin: 0.77,
        vmax: 10.0,
        umax: 5.0,
        w_u: 0.4,
        w_gui: 1.0,
        w_corridor: 1.0,
        standoff_distance: 20.0,
        corridor_barrier_eps: 1.0,
        collision_avoid_distance: 7.5,
        w_collision_avoid: 5.0,
        uav_safe_distance: 3.0,
        w_uav_slack: 1e4,
        world_bounds: [0.0, 0.0, 1000.0, 1000.0],
        w_bounds_slack: 1e4,
        corridor_recover_accel_ratio: 0.5,
        corridor_recover_hold: 0.3,
        w_backup: 0.1,
        w_leader_slack: 1e3,
        cbf_box_ratio: 0.5,
        viewing_radius: 25.0,
        dt_cbf_gamma: 0.5,
        cost_length_scale: 10.0,
        cost_accel_scale: 2.0,
        ad,
        bd,
        w_view: 0.0,
        gate_inactive_nb: 0,
        _pad: 0,
    }
}

struct Lcg(u64);
impl Lcg {
    fn next(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((self.0 >> 11) as f64) / ((1u64 << 53) as f64) * 2.0 - 1.0
    }
}

fn problem(n_others: i32, hb: i32, rng: &mut Lcg) -> Problem {
    let mut p = Problem::new(config(n_others, 5, hb)).unwrap();
    let l = p.l.clone();
    let mut q = Params::zeros(&l);
    q.x0 = [100.0, 200.0, 1.0, -2.0, 0.5, 0.2];
    for f in 0..3 {
        let th = 2.1 * f as f64;
        q.a_hard[2 * f] = th.cos();
        q.a_hard[2 * f + 1] = th.sin();
        q.b_hard[f] = q.a_hard[2 * f] * 100.0 + q.a_hard[2 * f + 1] * 200.0 + 4.0;
        q.a_cost[2 * f] = q.a_hard[2 * f];
        q.a_cost[2 * f + 1] = q.a_hard[2 * f + 1];
        q.b_cost[f] = q.b_hard[f] - 1.0 + rng.next();
    }
    q.w_corr = 1.0;
    for v in q.others.iter_mut().enumerate() {
        *v.1 = if v.0 % 2 == 0 { 103.0 } else { 198.0 } + 3.0 * rng.next();
    }
    for f in q.nb_flag.iter_mut() {
        *f = 1.0;
    }
    for (i, v) in q.tgt.iter_mut().enumerate() {
        *v = if i % 2 == 0 { 110.0 } else { 205.0 } + rng.next();
    }
    for (i, v) in q.slot.iter_mut().enumerate() {
        *v = if i % 2 == 0 { 95.0 } else { 190.0 } + rng.next();
    }
    q.w_search = 0.7;
    q.w_slot = 0.4;
    q.leader = 1.0;
    q.ref_ = [120.0, 210.0];
    q.trk_goal = [111.0, 206.0];
    q.s_ref = 0.3;
    q.w_tra = 1.0;
    p.set_params(q);
    p
}

fn point(p: &Problem, rng: &mut Lcg) -> Vec<f64> {
    let l = &p.l;
    let mut x: Vec<f64> = (0..l.nx).map(|_| rng.next()).collect();
    for k in 0..=l.h {
        x[l.x(k, 0)] = 100.0 + 2.0 * rng.next();
        x[l.x(k, 1)] = 200.0 + 2.0 * rng.next();
    }
    for i in l.os..l.osb + l.h {
        x[i] = 0.5 + 0.4 * rng.next();
    } // slacks away from 0
    x
}

fn check(n_others: i32, hb: i32) {
    let mut rng = Lcg(42 + n_others as u64);
    let p = problem(n_others, hb, &mut rng);
    let (nx, ng) = (p.nx(), p.ng());
    let x = point(&p, &mut rng);
    let lam: Vec<f64> = (0..ng).map(|_| rng.next()).collect();
    let sigma = 0.8;
    let h = 1e-6;
    // gradient
    let mut g = vec![0.0; nx];
    p.eval_grad_f(&x, &mut g);
    for i in 0..nx {
        let (mut xp, mut xm) = (x.clone(), x.clone());
        xp[i] += h;
        xm[i] -= h;
        let fd = (p.eval_f(&xp) - p.eval_f(&xm)) / (2.0 * h);
        assert!(
            (fd - g[i]).abs() <= 1e-5 * (1.0 + g[i].abs()),
            "grad[{i}] {fd} vs {}",
            g[i]
        );
    }
    // Jacobian (dense comparison)
    let mut jv = vec![0.0; p.jac_row.len()];
    p.eval_jac_g(&x, &mut jv);
    let mut jd = vec![0.0; ng * nx];
    for (e, v) in jv.iter().enumerate() {
        jd[p.jac_row[e] as usize * nx + p.jac_col[e] as usize] += v;
    }
    let (mut gp, mut gm) = (vec![0.0; ng], vec![0.0; ng]);
    for i in 0..nx {
        let (mut xp, mut xm) = (x.clone(), x.clone());
        xp[i] += h;
        xm[i] -= h;
        p.eval_g(&xp, &mut gp);
        p.eval_g(&xm, &mut gm);
        for r in 0..ng {
            let fd = (gp[r] - gm[r]) / (2.0 * h);
            assert!(
                (fd - jd[r * nx + i]).abs() <= 1e-5 * (1.0 + fd.abs()),
                "jac[{r},{i}] {fd} vs {}",
                jd[r * nx + i]
            );
        }
    }
    // Hessian of the Lagrangian vs FD of its gradient (sigma grad f + J' lam)
    let lag_grad = |x: &[f64]| -> Vec<f64> {
        let mut gf = vec![0.0; nx];
        p.eval_grad_f(x, &mut gf);
        let mut jv = vec![0.0; p.jac_row.len()];
        p.eval_jac_g(x, &mut jv);
        let mut out: Vec<f64> = gf.iter().map(|v| sigma * v).collect();
        for (e, v) in jv.iter().enumerate() {
            out[p.jac_col[e] as usize] += lam[p.jac_row[e] as usize] * v;
        }
        out
    };
    let mut hv = vec![0.0; p.hess_row.len()];
    let mut s = p.scratch();
    p.eval_h(&x, sigma, &lam, &mut hv, &mut s);
    let mut hd = vec![0.0; nx * nx];
    for (e, v) in hv.iter().enumerate() {
        let (r, c) = (p.hess_row[e] as usize, p.hess_col[e] as usize);
        assert!(r <= c, "Hessian entries must be upper triangular");
        hd[r * nx + c] = *v;
        hd[c * nx + r] = *v;
    }
    for i in 0..nx {
        let (mut xp, mut xm) = (x.clone(), x.clone());
        xp[i] += h;
        xm[i] -= h;
        let (a, b) = (lag_grad(&xp), lag_grad(&xm));
        for r in 0..nx {
            let fd = (a[r] - b[r]) / (2.0 * h);
            let an = hd[r * nx + i];
            assert!(
                (fd - an).abs() <= 2e-4 * (1.0 + fd.abs()),
                "hess[{r},{i}] {fd} vs {an}"
            );
        }
    }
}

#[test]
fn derivatives_match_finite_differences_with_neighbours_and_backup() {
    check(3, 8);
}

#[test]
fn derivatives_match_finite_differences_alone_without_backup() {
    check(0, 0);
}
