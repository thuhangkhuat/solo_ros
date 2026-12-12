//! Maximum-product transversal with scaling (MC64 job 5) as implemented in MUMPS 5.8.2
//! `dana_mtrans.F` (DMUMPS_MTRANSW, DMUMPS_MTRANSD/E/F/X) and the job-5 part of
//! `DMUMPS_MTRANS_DRIVER` (dana_aux.F). Arrays are 1-based (index 0 unused) to keep the
//! port line-by-line comparable with the Fortran.

/// DMUMPS_MTRANSD: move I up the heap Q (positions in L). IWAY=2 is a min-heap.
fn mtransd(i: usize, n: usize, q: &mut [i32], d: &[f64], l: &mut [i32], iway: i32) {
    let mut pos = l[i] as usize;
    if pos > 1 {
        let di = d[i];
        for _ in 1..=n {
            let posk = pos / 2;
            let qk = q[posk] as usize;
            if iway == 1 {
                if di <= d[qk] {
                    break;
                }
            } else if di >= d[qk] {
                break;
            }
            q[pos] = qk as i32;
            l[qk] = pos as i32;
            pos = posk;
            if pos <= 1 {
                break;
            }
        }
    }
    q[pos] = i as i32;
    l[i] = pos as i32;
}

/// DMUMPS_MTRANSE: delete the root of the heap.
fn mtranse(qlen: &mut usize, n: usize, q: &mut [i32], d: &[f64], l: &mut [i32], iway: i32) {
    let i = q[*qlen] as usize;
    let di = d[i];
    *qlen -= 1;
    let mut pos = 1usize;
    for _ in 1..=n {
        let mut posk = 2 * pos;
        if posk > *qlen {
            break;
        }
        let mut dk = d[q[posk] as usize];
        if posk < *qlen {
            let dr = d[q[posk + 1] as usize];
            if (iway == 1 && dk < dr) || (iway != 1 && dk > dr) {
                posk += 1;
                dk = dr;
            }
        }
        if (iway == 1 && di >= dk) || (iway != 1 && di <= dk) {
            break;
        }
        q[pos] = q[posk];
        l[q[pos] as usize] = pos as i32;
        pos = posk;
    }
    q[pos] = i as i32;
    l[i] = pos as i32;
}

/// DMUMPS_MTRANSF: delete the entry at position POS0 of the heap.
fn mtransf(pos0: usize, qlen: &mut usize, n: usize, q: &mut [i32], d: &[f64], l: &mut [i32], iway: i32) {
    if *qlen == pos0 {
        *qlen -= 1;
        return;
    }
    let i = q[*qlen] as usize;
    let di = d[i];
    *qlen -= 1;
    let mut pos = pos0;
    // sift up
    if pos > 1 {
        for _ in 1..=n {
            let posk = pos / 2;
            let qk = q[posk] as usize;
            if (iway == 1 && di <= d[qk]) || (iway != 1 && di >= d[qk]) {
                break;
            }
            q[pos] = qk as i32;
            l[qk] = pos as i32;
            pos = posk;
            if pos <= 1 {
                break;
            }
        }
    }
    q[pos] = i as i32;
    l[i] = pos as i32;
    if pos != pos0 {
        return;
    }
    // sift down
    for _ in 1..=n {
        let mut posk = 2 * pos;
        if posk > *qlen {
            break;
        }
        let mut dk = d[q[posk] as usize];
        if posk < *qlen {
            let dr = d[q[posk + 1] as usize];
            if (iway == 1 && dk < dr) || (iway != 1 && dk > dr) {
                posk += 1;
                dk = dr;
            }
        }
        if (iway == 1 && di >= dk) || (iway != 1 && di <= dk) {
            break;
        }
        let qk = q[posk] as usize;
        q[pos] = qk as i32;
        l[qk] = pos as i32;
        pos = posk;
    }
    q[pos] = i as i32;
    l[i] = pos as i32;
}

/// DMUMPS_MTRANSX: complete a partial matching to a (negative-encoded) permutation.
fn mtransx(m: usize, n: usize, iperm: &mut [i32], rw: &mut [i32], cw: &mut [i32]) {
    let sig = -1i32;
    for j in 1..=n {
        cw[j] = 0;
    }
    let mut k = 0usize;
    for i in 1..=m {
        if iperm[i] == 0 {
            k += 1;
            rw[k] = i as i32;
        } else {
            let j = iperm[i] as usize;
            cw[j] = i as i32;
        }
    }
    k = 0;
    for j in 1..=n {
        if cw[j] != 0 {
            continue;
        }
        k += 1;
        let i = rw[k] as usize;
        iperm[i] = j as i32 * sig;
    }
    for j in n + 1..=m {
        k += 1;
        let i = rw[k] as usize;
        iperm[i] = j as i32 * sig;
    }
}

/// DMUMPS_MTRANSW (shortest augmenting paths, Dijkstra with binary heap).
/// `u` holds RLX in u[1] and RINF3 in u[2] on entry, the row duals on exit;
/// `d` holds the column duals on exit. Returns NUM (cardinality of the matching).
#[allow(clippy::too_many_arguments)]
fn mtransw(m: usize, n: usize, ip: &[i64], irn: &[i32], a: &[f64], iperm: &mut [i32], lord: bool, u: &mut [f64], d: &mut [f64], rinf: f64) -> usize {
    let mut jperm = vec![0i64; n + 1];
    let mut out = vec![0i64; n + 1];
    let mut pr = vec![0i64; n + 1];
    let mut l = vec![0i64; m + 1];
    let mut l32 = vec![0i32; m.max(n) + 1];
    let mut q = vec![0i32; m + 1];
    let rlx = u[1];
    let rinf3 = u[2];
    let mut num = 0usize;
    for i in 1..=n {
        jperm[i] = 0;
        pr[i] = ip[i];
        d[i] = rinf;
    }
    for i in 1..=m {
        u[i] = rinf3;
        iperm[i] = 0;
        l[i] = 0;
    }
    for j in 1..=n {
        if (ip[j + 1] - ip[j]) as i64 > (n / 10) as i64 && n > 50 {
            continue;
        }
        for k in ip[j]..ip[j + 1] {
            let i = irn[k as usize] as usize;
            if a[k as usize] > u[i] {
                continue;
            }
            u[i] = a[k as usize];
            iperm[i] = j as i32;
            l[i] = k;
        }
    }
    for i in 1..=m {
        let j = iperm[i];
        if j == 0 {
            continue;
        }
        let j = j as usize;
        if jperm[j] == 0 {
            jperm[j] = l[i];
            d[j] = u[i];
            num += 1;
        } else if d[j] > u[i] {
            let k = jperm[j];
            let ii = irn[k as usize] as usize;
            iperm[ii] = 0;
            jperm[j] = l[i];
            d[j] = u[i];
        } else {
            iperm[i] = 0;
        }
    }
    if num != n {
        for i in 1..=m {
            d[i] = 0.0;
        }
        'col95: for j in 1..=n {
            if jperm[j] != 0 {
                continue;
            }
            let k1 = ip[j];
            let k2 = ip[j + 1] - 1;
            if k1 > k2 {
                continue;
            }
            let mut vj = rinf;
            let mut i0 = 0usize;
            let mut k0 = 0i64;
            for k in k1..=k2 {
                let i = irn[k as usize] as usize;
                let di = a[k as usize] - u[i];
                if di > vj {
                    continue;
                }
                if !(di < vj || di == rinf) && (iperm[i] != 0 || iperm[i0] == 0) {
                    continue;
                }
                vj = di;
                i0 = i;
                k0 = k;
            }
            d[j] = vj;
            let mut k = k0;
            let mut i = i0;
            let mut matched = iperm[i] == 0;
            if !matched {
                let mut found = None;
                'k60: for kk0 in k0..=k2 {
                    let ii = irn[kk0 as usize] as usize;
                    if a[kk0 as usize] - u[ii] > vj {
                        continue;
                    }
                    let jj = iperm[ii] as usize;
                    let kk1 = pr[jj];
                    let kk2 = ip[jj + 1] - 1;
                    if kk1 > kk2 {
                        continue;
                    }
                    for kk in kk1..=kk2 {
                        let i2 = irn[kk as usize] as usize;
                        if iperm[i2] > 0 {
                            continue;
                        }
                        if a[kk as usize] - u[i2] <= d[jj] {
                            found = Some((kk0, ii, jj, kk, i2));
                            break 'k60;
                        }
                    }
                    pr[jj] = kk2 + 1;
                }
                match found {
                    None => continue 'col95,
                    Some((kk0, ii, jj, kk, i2)) => {
                        // label 80
                        jperm[jj] = kk;
                        iperm[i2] = jj as i32;
                        pr[jj] = kk + 1;
                        k = kk0;
                        i = ii;
                        matched = true;
                    }
                }
            }
            if matched {
                // label 90
                num += 1;
                jperm[j] = k;
                iperm[i] = j as i32;
                pr[j] = k + 1;
            }
        }
    }
    if num != n {
        for i in 1..=m {
            d[i] = rinf;
            q[i] = 0;
        }
        for jord in 1..=n {
            if jperm[jord] != 0 {
                continue;
            }
            let mut dmin = rinf;
            let mut qlen = 0usize;
            let mut low = m + 1;
            let mut up = m + 1;
            let mut csp = rinf;
            let mut isp = 0i64;
            let mut jsp = 0usize;
            let mut j = jord;
            pr[j] = -1;
            for k in ip[j]..ip[j + 1] {
                let i = irn[k as usize] as usize;
                let dnew = a[k as usize] - u[i];
                if dnew >= csp {
                    continue;
                }
                if iperm[i] == 0 {
                    csp = dnew;
                    isp = k;
                    jsp = j;
                } else {
                    if dnew < dmin {
                        dmin = dnew;
                    }
                    d[i] = dnew;
                    qlen += 1;
                    l[qlen] = k;
                }
            }
            let q0n = qlen;
            qlen = 0;
            for ik in 1..=q0n {
                let k = l[ik];
                let i = irn[k as usize] as usize;
                if csp <= d[i] {
                    d[i] = rinf;
                    continue;
                }
                if d[i] <= dmin {
                    low -= 1;
                    l32[low] = i as i32;
                    q[i] = low as i32;
                } else {
                    qlen += 1;
                    q[i] = qlen as i32;
                    mtransd(i, m, &mut l32, d, &mut q, 2);
                }
                let jj = iperm[i] as usize;
                out[jj] = k;
                pr[jj] = j as i64;
            }
            'jdum: for _jdum in 1..=num {
                if low == up {
                    if qlen == 0 {
                        break 'jdum;
                    }
                    let mut i = l32[1] as usize;
                    if d[i] < rinf {
                        dmin = d[i] * (1.0 + rlx);
                    }
                    if dmin >= csp {
                        break 'jdum;
                    }
                    loop {
                        // label 152
                        mtranse(&mut qlen, m, &mut l32, d, &mut q, 2);
                        low -= 1;
                        l32[low] = i as i32;
                        q[i] = low as i32;
                        if qlen == 0 {
                            break;
                        }
                        i = l32[1] as usize;
                        if d[i] > dmin {
                            break;
                        }
                    }
                }
                // label 153
                let q0 = l32[up - 1] as usize;
                let dq0 = d[q0];
                if dq0 >= csp {
                    break 'jdum;
                }
                if dmin >= csp {
                    break 'jdum;
                }
                up -= 1;
                j = iperm[q0] as usize;
                let vj = dq0 - a[jperm[j] as usize] + u[q0];
                let mut k1 = ip[j + 1] - 1;
                if lord {
                    if csp != rinf {
                        let di = csp - vj;
                        if a[k1 as usize] >= di {
                            let mut k0 = jperm[j];
                            if k0 < k1 - 6 {
                                loop {
                                    let k = (k0 + k1) / 2;
                                    if a[k as usize] >= di {
                                        k1 = k;
                                    } else {
                                        k0 = k;
                                    }
                                    if k0 >= k1 - 6 {
                                        break;
                                    }
                                }
                            }
                            for k in k0 + 1..=k1 {
                                if a[k as usize] < di {
                                    continue;
                                }
                                k1 = k - 1;
                                break;
                            }
                        }
                    }
                    if k1 == jperm[j] {
                        k1 -= 1;
                    }
                }
                let k0 = ip[j];
                let mut di = csp - vj;
                for k in k0..=k1 {
                    let i = irn[k as usize] as usize;
                    if q[i] as usize >= low {
                        continue;
                    }
                    let mut dnew = a[k as usize] - u[i];
                    if dnew >= di {
                        continue;
                    }
                    dnew += vj;
                    if dnew > d[i] {
                        continue;
                    }
                    if iperm[i] == 0 {
                        csp = dnew;
                        isp = k;
                        jsp = j;
                        di = csp - vj;
                    } else {
                        if dnew >= d[i] {
                            continue;
                        }
                        d[i] = dnew;
                        if dnew <= dmin {
                            if q[i] != 0 {
                                mtransf(q[i] as usize, &mut qlen, m, &mut l32, d, &mut q, 2);
                            }
                            low -= 1;
                            l32[low] = i as i32;
                            q[i] = low as i32;
                        } else {
                            if q[i] == 0 {
                                qlen += 1;
                                q[i] = qlen as i32;
                            }
                            mtransd(i, m, &mut l32, d, &mut q, 2);
                        }
                        let jj = iperm[i] as usize;
                        out[jj] = k;
                        pr[jj] = j as i64;
                    }
                }
            }
            // label 160
            if csp != rinf {
                num += 1;
                let i = irn[isp as usize] as usize;
                let mut j = jsp;
                iperm[i] = j as i32;
                jperm[j] = isp;
                for _ in 1..=num {
                    let jj = pr[j];
                    if jj == -1 {
                        break;
                    }
                    let jj = jj as usize;
                    let k = out[j];
                    let i = irn[k as usize] as usize;
                    iperm[i] = jj as i32;
                    jperm[jj] = k;
                    j = jj;
                }
                for jj in up..=m {
                    let i = l32[jj] as usize;
                    u[i] = u[i] + d[i] - csp;
                }
            }
            // label 190
            for jj in up..=m {
                let i = l32[jj] as usize;
                d[i] = rinf;
                q[i] = 0;
            }
            for jj in low..up {
                let i = l32[jj] as usize;
                d[i] = rinf;
                q[i] = 0;
            }
            for jj in 1..=qlen {
                let i = l32[jj] as usize;
                d[i] = rinf;
                q[i] = 0;
            }
        }
    }
    // label 1000
    for j in 1..=n {
        let k = jperm[j];
        if k != 0 {
            d[j] = a[k as usize] - u[irn[k as usize] as usize];
        } else {
            d[j] = 0.0;
        }
    }
    for i in 1..=m {
        if iperm[i] == 0 {
            u[i] = 0.0;
        }
    }
    if !(m == n && num == n) {
        let mut rw = vec![0i32; m + 1];
        mtransx(m, n, iperm, &mut q[..], &mut rw);
        let _ = rw;
    }
    num
}

/// Output of [`mtrans_job5`].
pub struct Mc64 {
    /// PERM(I): column matched to row I (negative for unmatched rows after MTRANSX)
    pub perm: Vec<i32>,
    pub num: usize,
    /// DW(1:N) row duals, DW(N+1:2N) column duals (log-scaling), 1-based
    pub u: Vec<f64>,
    pub v: Vec<f64>,
    /// INFO64(1) warning code (WARN1+WARN2+WARN4)
    pub warn: i32,
}

/// Job-5 part of DMUMPS_MTRANS_DRIVER for a square N x N pattern in CSC (1-based `ip`,
/// `irn`), with `a` holding |A| on entry (overwritten by the log-costs).
/// `cntl1` = CNTL(1) (0 for MUMPS), `rinf` = CNTL(2).
pub fn mtrans_job5(n: usize, ip: &[i64], irn: &[i32], a: &mut [f64], cntl1: f64, rinf: f64) -> Mc64 {
    let m = n;
    let rinf2 = f64::MAX / (2.0 * n as f64);
    let mut rinf3 = 1.0f64;
    let mut colmax = vec![0.0f64; n + 1];
    for j in 1..=n {
        let mut fact = 0.0f64;
        for k in ip[j]..ip[j + 1] {
            if a[k as usize] > fact {
                fact = a[k as usize];
            }
        }
        colmax[j] = fact;
        if fact != 0.0 {
            let fact = fact.ln();
            if fact > rinf3 {
                rinf3 = fact;
            }
            for k in ip[j]..ip[j + 1] {
                let k = k as usize;
                if a[k] != 0.0 {
                    a[k] = fact - a[k].ln();
                    if a[k] > rinf3 {
                        rinf3 = a[k];
                    }
                } else {
                    a[k] = fact + rinf;
                }
            }
        } else {
            for k in ip[j]..ip[j + 1] {
                a[k as usize] = 1.0;
            }
        }
    }
    let mut u = vec![0.0f64; m + 1];
    let mut d = vec![0.0f64; m.max(n) + 1];
    u[1] = cntl1.max(0.0);
    rinf3 += 1.0;
    if m >= 2 {
        u[2] = rinf3;
    }
    let mut perm = vec![0i32; m + 1];
    let num = mtransw(m, n, ip, irn, a, &mut perm, false, &mut u, &mut d, rinf2);
    if num == n {
        for j in 1..=n {
            if colmax[j] != 0.0 {
                d[j] -= colmax[j].ln();
            } else {
                d[j] = 0.0;
            }
        }
    }
    let mut warn = 0;
    let fact = 0.5 * rinf2.ln();
    if u[1..=m].iter().any(|&x| x >= fact) || d[1..=n].iter().any(|&x| x >= fact) {
        warn += 2;
    }
    if num < n {
        warn += 1;
    }
    if cntl1 < 0.0 {
        warn += 4;
    }
    d.truncate(n + 1);
    Mc64 { perm, num, u, v: d, warn }
}
