//! Hock-Schittkowski 71 (the IPOPT tutorial problem), solved with ripopt + rmumps.
use ripopt::{MumpsBackend, MumpsInterface, Options, SolverReturn, Tnlp};

struct Rm(rmumps::Mumps);
impl MumpsBackend for Rm {
    fn set_structure(&mut self, n: usize, irn: &[i32], jcn: &[i32]) {
        self.0.set_structure(n, irn, jcn)
    }
    fn analyze(&mut self, a: &[f64], pivtol: f64) -> i32 {
        self.0.analyze(a, pivtol)
    }
    fn factor(&mut self, a: &[f64]) -> (i32, i32) {
        self.0.factor(a)
    }
    fn solve(&mut self, rhs: &mut [f64]) -> i32 {
        self.0.solve(rhs)
    }
}

struct Hs071;
impl Tnlp for Hs071 {
    fn sizes(&self) -> (usize, usize, usize, usize) {
        (4, 2, 8, 10)
    }
    fn bounds(&self, xl: &mut [f64], xu: &mut [f64], gl: &mut [f64], gu: &mut [f64]) {
        xl.fill(1.0);
        xu.fill(5.0);
        gl.copy_from_slice(&[25.0, 40.0]);
        gu.copy_from_slice(&[2e19, 40.0]);
    }
    fn starting_point(&self, x: &mut [f64]) {
        x.copy_from_slice(&[1.0, 5.0, 5.0, 1.0]);
    }
    fn eval_f(&mut self, x: &[f64]) -> Option<f64> {
        Some(x[0] * x[3] * (x[0] + x[1] + x[2]) + x[2])
    }
    fn eval_grad_f(&mut self, x: &[f64], g: &mut [f64]) -> bool {
        g[0] = x[0] * x[3] + x[3] * (x[0] + x[1] + x[2]);
        g[1] = x[0] * x[3];
        g[2] = x[0] * x[3] + 1.0;
        g[3] = x[0] * (x[0] + x[1] + x[2]);
        true
    }
    fn eval_g(&mut self, x: &[f64], g: &mut [f64]) -> bool {
        g[0] = x[0] * x[1] * x[2] * x[3];
        g[1] = x.iter().map(|v| v * v).sum();
        true
    }
    fn jac_structure(&self, r: &mut [usize], c: &mut [usize]) {
        for k in 0..8 {
            r[k] = k / 4;
            c[k] = k % 4;
        }
    }
    fn eval_jac_g(&mut self, x: &[f64], v: &mut [f64]) -> bool {
        v[..4].copy_from_slice(&[x[1] * x[2] * x[3], x[0] * x[2] * x[3], x[0] * x[1] * x[3], x[0] * x[1] * x[2]]);
        for k in 0..4 {
            v[4 + k] = 2.0 * x[k];
        }
        true
    }
    fn hess_structure(&self, r: &mut [usize], c: &mut [usize]) {
        let mut k = 0;
        for i in 0..4 {
            for j in 0..=i {
                r[k] = i;
                c[k] = j;
                k += 1;
            }
        }
    }
    fn eval_h(&mut self, x: &[f64], s: f64, l: &[f64], v: &mut [f64]) -> bool {
        v.copy_from_slice(&[
            s * 2.0 * x[3] + l[1] * 2.0,
            s * x[3] + l[0] * x[2] * x[3],
            l[1] * 2.0,
            s * x[3] + l[0] * x[1] * x[3],
            l[0] * x[0] * x[3],
            l[1] * 2.0,
            s * (2.0 * x[0] + x[1] + x[2]) + l[0] * x[1] * x[2],
            s * x[0] + l[0] * x[0] * x[2],
            s * x[0] + l[0] * x[0] * x[1],
            l[1] * 2.0,
        ]);
        true
    }
}

#[test]
fn hs071_converges_like_ipopt() {
    let o = Options::default();
    let ls = Box::new(MumpsInterface::new(Rm(rmumps::Mumps::new()), o.mumps_pivtol, o.mumps_pivtolmax));
    let (out, _) = ripopt::solve(Hs071, o, ls).unwrap();
    assert_eq!(out.status, SolverReturn::Success);
    let want = [1.0, 4.74299963, 3.82114998, 1.37940829];
    for (a, b) in out.x.iter().zip(want) {
        assert!((a - b).abs() < 1e-6, "{:?}", out.x);
    }
    assert!((out.obj - 17.0140173).abs() < 1e-6, "{}", out.obj);
    // IPOPT 3.14 with MUMPS reports 8 iterations for this start point
    assert_eq!(out.iter_count, 8);
}
