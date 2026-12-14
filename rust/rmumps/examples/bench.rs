//! Replays `RMUMPS_DUMP` call sequences on rmumps only and reports per-phase time.
//! Usage: cargo run --release --example bench -- [REPEAT] dump/*.bin
use std::io::Read;
use std::time::Instant;

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let rep: usize = args[1].parse().unwrap();
    let (mut ta, mut tf, mut ts, mut nf, mut ns) = (0.0, 0.0, 0.0, 0usize, 0usize);
    for _ in 0..rep {
        for path in &args[2..] {
            let mut b = Vec::new();
            std::fs::File::open(path).unwrap().read_to_end(&mut b).unwrap();
            let mut p = 0usize;
            let i32s = |p: &mut usize, n: usize| -> Vec<i32> {
                let v = (0..n).map(|k| i32::from_le_bytes(b[*p + 4 * k..*p + 4 * k + 4].try_into().unwrap())).collect();
                *p += 4 * n;
                v
            };
            let f64s = |p: &mut usize, n: usize| -> Vec<f64> {
                let v = (0..n).map(|k| f64::from_le_bytes(b[*p + 8 * k..*p + 8 * k + 8].try_into().unwrap())).collect();
                *p += 8 * n;
                v
            };
            let (mut n, mut nz) = (0, 0);
            let mut m = rmumps::Mumps::new();
            while p < b.len() {
                let t = b[p];
                p += 1;
                match t {
                    b'S' => {
                        let h = i32s(&mut p, 2);
                        n = h[0] as usize;
                        nz = h[1] as usize;
                        let irn = i32s(&mut p, nz);
                        let jcn = i32s(&mut p, nz);
                        m.set_structure(n, &irn, &jcn);
                    }
                    b'A' => {
                        let piv = f64s(&mut p, 1)[0];
                        let a = f64s(&mut p, nz);
                        i32s(&mut p, 1);
                        let t0 = Instant::now();
                        m.analyze(&a, piv);
                        ta += t0.elapsed().as_secs_f64();
                    }
                    b'F' => {
                        let a = f64s(&mut p, nz);
                        i32s(&mut p, 2);
                        let t0 = Instant::now();
                        m.factor(&a);
                        tf += t0.elapsed().as_secs_f64();
                        nf += 1;
                    }
                    b'X' => {
                        let mut x = f64s(&mut p, n);
                        f64s(&mut p, n);
                        i32s(&mut p, 1);
                        let t0 = Instant::now();
                        m.solve(&mut x);
                        ts += t0.elapsed().as_secs_f64();
                        ns += 1;
                    }
                    _ => panic!(),
                }
            }
        }
    }
    println!("analyze {:.3}s factor {:.3}s ({:.1} us each) solve {:.3}s ({:.1} us each)", ta, tf, tf / nf as f64 * 1e6, ts, ts / ns as f64 * 1e6);
}
