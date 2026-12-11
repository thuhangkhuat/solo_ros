//! Factor and solve small symmetric indefinite KKT systems [H A^T; A -dI] and check the
//! residual and the inertia (the number of negative pivots must equal the rows of A).
//! d = 0 as in the KKT matrices IPOPT hands MUMPS, so the run uses compressed ordering
//! with 2x2 pairing (KEEP(95)=3), the path this port implements.

struct Lcg(u64);
impl Lcg {
    fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((self.0 >> 11) as f64) / ((1u64 << 53) as f64) - 0.5
    }
}

fn kkt(nh: usize, m: usize, seed: u64) -> (usize, Vec<i32>, Vec<i32>, Vec<f64>) {
    let mut r = Lcg(seed);
    let (mut irn, mut jcn, mut a) = (vec![], vec![], vec![]);
    for i in 0..nh {
        irn.push(i as i32 + 1);
        jcn.push(i as i32 + 1);
        a.push(4.0 + r.next()); // SPD, diagonally dominant H
        if i + 1 < nh {
            irn.push(i as i32 + 2);
            jcn.push(i as i32 + 1);
            a.push(r.next());
        }
    }
    for k in 0..m {
        let row = (nh + k) as i32 + 1;
        for j in [k, (3 * k + 1) % nh, (5 * k + 2) % nh] {
            irn.push(row);
            jcn.push(j as i32 + 1);
            a.push(1.0 + r.next());
        }
        irn.push(row);
        jcn.push(row);
        a.push(0.0); // structurally present, numerically zero, as in IPOPT's KKT matrix
    }
    (nh + m, irn, jcn, a)
}

#[test]
fn factor_and_solve_kkt() {
    for (nh, m, seed) in [(12, 5, 1), (40, 17, 2), (90, 33, 3)] {
        let (n, irn, jcn, a) = kkt(nh, m, seed);
        let mut s = rmumps::Mumps::new();
        s.set_structure(n, &irn, &jcn);
        let info = s.analyze(&a, 1e-6);
        assert_eq!(info, 0, "analyze nh={nh} m={m}");
        let (info, neg) = s.factor(&a);
        assert_eq!(info, 0);
        assert_eq!(neg as usize, m, "inertia");
        let b: Vec<f64> = (0..n).map(|i| (i as f64).sin()).collect();
        let mut x = b.clone();
        assert_eq!(s.solve(&mut x), 0);
        let mut res = b.clone();
        for k in 0..a.len() {
            let (i, j) = (irn[k] as usize - 1, jcn[k] as usize - 1);
            res[i] -= a[k] * x[j];
            if i != j {
                res[j] -= a[k] * x[i];
            }
        }
        let rmax = res.iter().fold(0.0f64, |acc, v| acc.max(v.abs()));
        assert!(rmax < 1e-9, "residual {rmax}");
    }
}
