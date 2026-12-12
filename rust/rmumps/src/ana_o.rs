//! DMUMPS_ANA_O (dana_aux.F) for the symmetric-indefinite case (KEEP(50)=2) with
//! ICNTL(6)=7, ICNTL(8)=77, ICNTL(12)=0, plus DMUMPS_SUPPRESS_DUPPLI_VAL and
//! DMUMPS_SYM_MWM (dana_LDLT_preprocess.F). 1-based arrays.
use crate::mc64;

/// Fortran `exponent(x)`: e such that |x| = f * 2^e with f in [0.5, 1); 0 for x = 0.
pub fn fexponent(x: f64) -> i32 {
    let x = x.abs();
    if x == 0.0 {
        return 0;
    }
    if !x.is_finite() {
        return i32::MAX;
    }
    let bits = x.to_bits();
    let e = ((bits >> 52) & 0x7ff) as i32;
    if e == 0 {
        // subnormal: normalise
        let y = x * f64::from_bits(((1023 + 64) as u64) << 52);
        let e2 = ((y.to_bits() >> 52) & 0x7ff) as i32;
        return e2 - 1022 - 64;
    }
    e - 1022
}

/// What ANA_O leaves behind for the ordering phase.
pub struct AnaO {
    /// KEEP(23) on exit (MTRANS)
    pub mtrans: i32,
    pub keep95: i32,
    pub keep93: i32,
    pub keep94: i32,
    /// UNS_PERM / PIV (PIV_OUT of SYM_MWM when used)
    pub piv: Vec<i32>,
    /// IKEEPALLOC(1:N): ZERODIAG exponent sums (0 = structurally missing diagonal)
    pub zerodiag: Vec<i32>,
    /// ROWSCA (= COLSCA) when scaling was computed (KEEP(52) = -2)
    pub rowsca: Option<Vec<f64>>,
    /// INFO(1) (0 or a negative error)
    pub info1: i32,
}

/// DMUMPS_SUPPRESS_DUPPLI_VAL: sum duplicate row entries inside each column.
fn suppress_duppli_val(n: usize, nz: &mut usize, ip: &mut [i64], irn: &mut [i32], a: &mut [f64]) {
    let mut flag = vec![0usize; n + 1];
    let mut posi = vec![0usize; n + 1];
    let mut wr_pos = 1usize;
    for col in 1..=n {
        let beg_col = wr_pos;
        for k in ip[col] as usize..ip[col + 1] as usize {
            let row = irn[k] as usize;
            if flag[row] != col {
                irn[wr_pos] = row as i32;
                a[wr_pos] = a[k];
                flag[row] = col;
                posi[row] = wr_pos;
                wr_pos += 1;
            } else {
                let sv = posi[row];
                a[sv] += a[k];
            }
        }
        ip[col] = beg_col as i64;
    }
    ip[n + 1] = wr_pos as i64;
    *nz = wr_pos - 1;
}

/// DMUMPS_METRIC2x2 with T = STRUCT (ICNTL_SYM_MWM(1) = 0).
fn metric2x2(cur_el: usize, cur_el_path: usize, set1: &[i32], set2: &[i32], flag: &mut [i32], flagon: bool) -> f64 {
    if !flagon {
        for &x in set1 {
            flag[x as usize] = cur_el as i32;
        }
    }
    let mut inter = 0i32;
    for &x in set2 {
        if flag[x as usize] == cur_el as i32 {
            inter += 1;
            flag[x as usize] = cur_el_path as i32;
        }
    }
    let merge = set1.len() as i32 + set2.len() as i32 - inter;
    inter as f64 / merge as f64
}

/// DMUMPS_SYM_MWM with ICNTL(1)=0 (structural metric), ICNTL(2)=1 (sum).
/// Returns (PIV_OUT, NUMTOT, NUM1, NUM2).
fn sym_mwm(n: usize, ip: &[i64], irn: &[i32], cperm: &[i32], diag: &[i32]) -> (Vec<i32>, i32, i32, i32) {
    let mut num1 = 0i32;
    let mut num2 = 0i32;
    let mut numtot = 0i32;
    let mut nlast = n;
    let mut marked = vec![1i32; n + 1];
    let mut flag = vec![0i32; n + 1];
    let mut weight = vec![0.0f64; n + 3];
    let mut piv_out = vec![0i32; n + 1];
    let initscore = 0.0f64; // TUP = SUM
    let set = |i: usize| &irn[ip[i] as usize..ip[i + 1] as usize];
    for cur_el in 1..=n {
        if marked[cur_el] <= 0 {
            continue;
        }
        if cperm[cur_el] < 0 {
            marked[cur_el] = -1;
            continue;
        }
        let mut path_length = 2usize;
        let mut cur_el_path = cperm[cur_el] as usize;
        if cur_el_path == cur_el {
            marked[cur_el] = -1;
            continue;
        }
        marked[cur_el] = 0;
        weight[1] = initscore;
        weight[2] = initscore;
        let cur_val = metric2x2(cur_el, cur_el_path, set(cur_el), set(cur_el_path), &mut flag, false);
        weight[path_length + 1] = weight[1] + cur_val;
        loop {
            if cur_el_path == cur_el {
                break;
            }
            path_length += 1;
            marked[cur_el_path] = 0;
            let next = cperm[cur_el_path] as usize;
            let cur_val = metric2x2(cur_el_path, next, set(cur_el_path), set(next), &mut flag, true);
            weight[path_length + 1] = weight[path_length - 1] + cur_val;
            cur_el_path = next;
        }
        if path_length % 2 == 1 {
            let mut p = if weight[path_length + 1] >= weight[path_length] { cperm[cur_el] as usize } else { cur_el };
            for _ in 1..=(path_length - 1) / 2 {
                num2 += 1;
                piv_out[num2 as usize] = p as i32;
                p = cperm[p] as usize;
                num2 += 1;
                piv_out[num2 as usize] = p as i32;
                p = cperm[p] as usize;
            }
            numtot += path_length as i32 - 1;
        } else {
            // MAX_CARD_DIAG = .TRUE.
            let mut best_beg;
            let p0 = cperm[cur_el] as usize;
            'search: {
                if diag[cur_el] != 0 {
                    best_beg = p0;
                    break 'search;
                }
                // (the Fortran loop does not advance CUR_EL_PATH)
                for _ in 1..=path_length / 2 {
                    let next = cperm[p0] as usize;
                    if diag[p0] != 0 {
                        best_beg = next;
                        break 'search;
                    }
                }
                best_beg = cur_el;
                let mut best_score = weight[path_length - 1];
                let mut p = cperm[cur_el] as usize;
                for i in 1..path_length / 2 {
                    let tmp = (weight[path_length] + weight[2 * i - 1]) - weight[2 * i];
                    if tmp > best_score {
                        best_score = tmp;
                        best_beg = p;
                    }
                    p = cperm[p] as usize;
                    let tmp = (weight[path_length + 1] + weight[2 * i]) - weight[2 * i + 1];
                    if tmp > best_score {
                        best_score = tmp;
                        best_beg = p;
                    }
                    p = cperm[p] as usize;
                }
            }
            // label 1000
            let mut p = best_beg;
            for _ in 1..path_length / 2 {
                num2 += 1;
                piv_out[num2 as usize] = p as i32;
                p = cperm[p] as usize;
                num2 += 1;
                piv_out[num2 as usize] = p as i32;
                p = cperm[p] as usize;
            }
            numtot += path_length as i32 - 2;
            marked[p] = -1;
        }
    }
    for i in 1..=n {
        if marked[i] < 0 {
            if diag[i] == 0 {
                piv_out[nlast] = i as i32;
                nlast -= 1;
            } else {
                num1 += 1;
                piv_out[(num2 + num1) as usize] = i as i32;
                numtot += 1;
            }
        }
    }
    (piv_out, numtot, num1, num2)
}

/// DMUMPS_ANA_O for SYM=2, MTRANS=KEEP(23)=7 on entry, KEEP(95)=ICNTL(12)=0,
/// KEEP(52)=77. `irn`/`jcn` are 1-based triplets (index 0 unused), `a` the values.
pub fn ana_o(n: usize, irn: &[i32], jcn: &[i32], a: &[f64]) -> AnaO {
    let nz = irn.len() - 1;
    let mut mtrans = 7i32;
    let mut keep95 = 0i32;
    let scalingloc = true; // KEEP(52)=77 and MTRANS in {5,6,7} and A provided
    let mut out = AnaO { mtrans: 0, keep95: 1, keep93: 0, keep94: 0, piv: vec![0; n + 1], zerodiag: vec![0; n + 1], rowsca: None, info1: 0 };
    // zero-free-diagonal pre-check (K50=2, ICNTL(8)=77 != -2, MTRANS=7)
    {
        let zd = &mut out.zerodiag;
        let mut nzer_diag = n as i64;
        let mut rz_diag = 0i64;
        for k in 1..=nz {
            let (i, j) = (irn[k], jcn[k]);
            if i != j {
                continue;
            }
            if j as usize <= n && j >= 1 && zd[i as usize] == 0 {
                zd[i as usize] = 1;
                if a[k].abs() == 0.0 {
                    rz_diag += 1;
                }
                nzer_diag -= 1;
            }
        }
        if nzer_diag + rz_diag < 1.max(n as i64 / 10) {
            out.mtrans = 0;
            out.keep95 = 1;
            return out;
        }
    }
    let mtransloc = 5; // K50 != 0 and MTRANS = 7
    if n == 1 {
        out.mtrans = 0;
        out.keep95 = 1;
        return out;
    }
    let nztot = 2 * nz + n;
    let mut ipq8 = vec![0i64; n + 1];
    let mut nzreal = 0usize;
    let zd = &mut out.zerodiag;
    for v in zd.iter_mut() {
        *v = 0;
    }
    let mut nzer_diag = n as i64;
    let mut rz_diag = 0i64;
    for k in 1..=nz {
        let (i, j) = (irn[k], jcn[k]);
        if j as usize <= n && j >= 1 && i as usize <= n && i >= 1 {
            let (iu, ju) = (i as usize, j as usize);
            ipq8[ju] += 1;
            nzreal += 1;
            if i != j {
                ipq8[iu] += 1;
                nzreal += 1;
            } else if zd[iu] == 0 {
                zd[iu] = 1;
                let absak = a[k].abs();
                if absak == 0.0 {
                    rz_diag += 1;
                }
                zd[iu] = fexponent(absak);
                if zd[iu] == 0 {
                    zd[iu] = 1;
                }
                nzer_diag -= 1;
            } else {
                let absak = a[k].abs();
                zd[iu] += fexponent(absak);
                if zd[iu] == 0 {
                    zd[iu] = 1;
                }
            }
        }
    }
    for i in 1..=n {
        if zd[i] == 0 {
            ipq8[i] += 1;
            nzreal += 1;
        }
    }
    let mut ipe = vec![0i64; n + 2];
    ipe[1] = 1;
    for j in 1..=n {
        ipe[j + 1] = ipe[j] + ipq8[j];
    }
    for j in 1..=n {
        ipq8[j] = ipe[j];
    }
    let mut iw = vec![0i32; nztot + 1];
    let mut s2 = vec![0.0f64; nztot + 1];
    let mut themax = 0.0f64;
    let mut themin = f64::MAX;
    for k in 1..=nz {
        let (i, j) = (irn[k], jcn[k]);
        if j as usize <= n && j >= 1 && i as usize <= n && i >= 1 {
            let (iu, ju) = (i as usize, j as usize);
            let kpos = ipq8[ju] as usize;
            iw[kpos] = i;
            s2[kpos] = a[k].abs();
            ipq8[ju] += 1;
            if a[k].abs() > themax {
                themax = a[k].abs();
            } else if a[k].abs() < themin && a[k].abs() > 0.0 {
                themin = a[k].abs();
            }
            if i != j {
                let kpos = ipq8[iu] as usize;
                iw[kpos] = j;
                s2[kpos] = a[k].abs();
                ipq8[iu] += 1;
            }
        }
    }
    for i in 1..=n {
        if zd[i] == 0 {
            let kpos = ipq8[i] as usize;
            iw[kpos] = i as i32;
            s2[kpos] = 0.0;
            ipq8[i] += 1;
        }
    }
    let mut cntl64_2 = f64::MAX;
    if themax != 0.0 {
        cntl64_2 = (themax / themin).ln() * (n as f64) - themin.ln() + 1.0;
    }
    suppress_duppli_val(n, &mut nzreal, &mut ipe, &mut iw, &mut s2);
    let _ = mtransloc;
    let res = mc64::mtrans_job5(n, &ipe, &iw, &mut s2, 0.0, cntl64_2);
    let mut perm = res.perm;
    let numnz = res.num;
    let mut ker = Vec::new();
    for i in 1..=n {
        if zd[i] == 0 && perm[i] == i as i32 {
            perm[i] = -(i as i32);
            ker.push(i);
        }
    }
    if numnz < n {
        out.info1 = -6;
        return out;
    }
    // K50 != 0 branch
    let mut ident;
    let mut rowsca = vec![0.0f64; n + 1];
    {
        let maxdbl = f64::MAX.ln();
        let (mut u, mut v) = (res.u, res.v);
        for j in 1..=n {
            if u[j] + v[j] > maxdbl {
                u[j] = 0.0;
                v[j] = 0.0;
            }
        }
        for j in 1..=n {
            if perm[j] > 0 {
                rowsca[j] = ((u[j] + v[j]) / 2.0).exp();
                if rowsca[j] == 0.0 {
                    rowsca[j] = 1.0;
                }
            }
        }
        for &i in &ker {
            let mut colnorm = 0.0f64;
            for k in ipe[i]..ipe[i + 1] {
                if perm[iw[k as usize] as usize] > 0 {
                    // the Fortran reads S2(J) with J = N+1 (DO-loop index after the loop)
                    colnorm = colnorm.max(s2[n + 1]);
                }
            }
            let colnorm = colnorm.exp();
            rowsca[i] = 1.0 / colnorm;
        }
    }
    let _ = scalingloc;
    out.rowsca = Some(rowsca);
    // MTRANS = 7 or KEEP(95) = 0
    if nzer_diag + rz_diag < n as i64 / 10 && keep95 == 0 {
        mtrans = 0;
        keep95 = 1;
    } else {
        if keep95 == 0 {
            keep95 = 3;
        }
        if mtrans == 7 {
            mtrans = 5;
        }
    }
    if mtrans != 0 {
        let (piv_out, _numtot, num1, num2) = sym_mwm(n, &ipe, &iw, &perm, zd);
        ident = false;
        if num1 as usize == n {
            ident = true;
        } else if (n as i32 - num2 - num1) > n as i32 / 10 {
            ident = true;
            keep95 = 1;
        } else {
            perm[1..=n].copy_from_slice(&piv_out[1..=n]);
        }
        out.keep93 = num2;
        out.keep94 = num1;
        if ident {
            mtrans = 0;
        }
    }
    if mtrans == 0 {
        keep95 = 1;
    }
    out.piv = perm;
    out.mtrans = mtrans;
    out.keep95 = keep95;
    out
}
