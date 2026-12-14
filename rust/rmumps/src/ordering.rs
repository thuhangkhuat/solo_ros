//! Graph construction and ordering for the symmetric constrained-AMF path of MUMPS 5.8.2:
//! DMUMPS_ANA_GNEW, DMUMPS_SET_CONSTRAINTS, DMUMPS_LDLT_COMPRESS,
//! DMUMPS_EXPAND_PERMUTATION (dana_aux.F, dana_LDLT_preprocess.F), MUMPS_CST_AMF
//! (ana_orderings.F) and MUMPS_WRAP_GINP94 (ana_AMDMF.F). 1-based arrays.
use crate::ana_o::fexponent;

/// Adjacency graph as produced by GNEW / LDLT_COMPRESS.
pub struct Graph {
    pub n: usize,
    /// IPE(1:N+1)
    pub ipe: Vec<i64>,
    /// LEN(1:N)
    pub len: Vec<i32>,
    /// IW(1:LIW)
    pub iw: Vec<i32>,
    /// IWFR (first free position)
    pub iwfr: i64,
}

/// DMUMPS_ANA_GNEW for SYM != 0 and KEEP(264) = 0. `keep265` is in/out.
/// Returns the graph and NBQD (number of quasi-dense rows).
pub fn ana_gnew(n: usize, irn: &[i32], icn: &[i32], liw: usize, keep265: &mut i32) -> (Graph, i32) {
    let nz = irn.len() - 1;
    let mut ipe = vec![0i64; n + 2];
    let mut len = vec![0i32; n + 1];
    let mut iw = vec![0i32; liw + 1];
    let mut iq = vec![0i64; n + 1];
    let mut flag = vec![0usize; n + 1];
    let inr = |i: i32, j: i32| i >= 1 && j >= 1 && i as usize <= n && j as usize <= n;
    for k in 1..=nz {
        let (i, j) = (irn[k], icn[k]);
        if inr(i, j) && i != j {
            ipe[i as usize] += 1;
            ipe[j as usize] += 1;
        }
    }
    iq[1] = 1;
    for i in 1..n {
        iq[i + 1] = ipe[i] + iq[i];
    }
    let last = (ipe[n] + iq[n] - 1).max(iq[n]);
    for i in 1..=n {
        flag[i] = 0;
        ipe[i] = iq[i];
    }
    for p in 1..=last as usize {
        iw[p] = 0;
    }
    let mut iwfr;
    if *keep265 == 1 {
        for k in 1..=nz {
            let (i, j) = (irn[k], icn[k]);
            if i != j && j >= 1 && i as usize <= n {
                let (iu, ju) = (i as usize, j as usize);
                iw[iq[ju] as usize] = i;
                iq[ju] += 1;
                iw[iq[iu] as usize] = j;
                iq[iu] += 1;
            }
        }
    } else {
        for k in 1..=nz {
            let (i, j) = (irn[k], icn[k]);
            if i != j {
                if i < j {
                    if i >= 1 && j as usize <= n {
                        iw[iq[i as usize] as usize] = -j;
                        iq[i as usize] += 1;
                    }
                } else if j >= 1 && i as usize <= n {
                    iw[iq[j as usize] as usize] = -i;
                    iq[j as usize] += 1;
                }
            }
        }
    }
    if *keep265 == 0 {
        let mut ndup = 0i64;
        for i in 1..=n {
            let k1 = ipe[i];
            let k2 = iq[i] - 1;
            if k1 > k2 {
                len[i] = 0;
            } else {
                for k8 in k1..=k2 {
                    let j = -iw[k8 as usize];
                    if j <= 0 {
                        break;
                    }
                    let ju = j as usize;
                    if flag[ju] == i {
                        ndup += 1;
                        iw[k8 as usize] = 0;
                    } else {
                        let l = iq[ju];
                        iw[l as usize] = i as i32;
                        iq[ju] = l + 1;
                        iw[k8 as usize] = j;
                        flag[ju] = i;
                    }
                }
                len[i] = (iq[i] - ipe[i]) as i32;
            }
        }
        if ndup != 0 {
            iwfr = 1i64;
            for i in 1..=n {
                if len[i] == 0 {
                    ipe[i] = iwfr;
                    continue;
                }
                let k1 = ipe[i];
                let k2 = k1 + len[i] as i64 - 1;
                let l = iwfr;
                ipe[i] = iwfr;
                for k8 in k1..=k2 {
                    if iw[k8 as usize] != 0 {
                        iw[iwfr as usize] = iw[k8 as usize];
                        iwfr += 1;
                    }
                }
                len[i] = (iwfr - l) as i32;
            }
        } else {
            *keep265 = 1;
        }
        ipe[n + 1] = ipe[n] + len[n] as i64;
        iwfr = ipe[n + 1];
    } else {
        ipe[1] = 1;
        for i in 1..=n {
            len[i] = (iq[i] - ipe[i]) as i32;
        }
        for i in 1..=n {
            ipe[i + 1] = ipe[i] + len[i] as i64;
        }
        iwfr = ipe[n + 1];
    }
    // symmetry = 100 for SYM != 0
    let avg_dens = ((iwfr - 1) as f64 / n as f64).round() as i32;
    let thresh = avg_dens * 50 - avg_dens / 10 + 1;
    let mut nbqd = 0;
    if n > 2 {
        for i in 1..=n {
            let j = len[i].max(1);
            if j > thresh {
                nbqd += 1;
            }
        }
    }
    (Graph { n, ipe, len, iw, iwfr }, nbqd)
}

/// DMUMPS_SET_CONSTRAINTS. Updates PIV, KEEP(93), KEEP(94); returns CONSTRAINT (NFSIZ).
pub fn set_constraints(n: usize, piv: &mut [i32], ikeep: &[i32], rowsca: &[f64], keep93: &mut i32, keep94: &mut i32) -> Vec<i32> {
    let mut frere = vec![0i32; n + 1];
    let mut fils = vec![0i32; n + 1];
    let mut nfsiz = vec![0i32; n + 1];
    let mut ncst = 0usize;
    let mut nlocked = 0usize;
    let mut p11 = *keep93 as usize;
    let mut i = *keep93 - 1;
    while i >= 1 {
        let iu = i as usize;
        let p1 = piv[iu] as usize;
        let p2 = piv[iu + 1] as usize;
        let k1 = ikeep[p1];
        let v1 = if k1 != 0 { k1 + 2 * fexponent(rowsca[p1]) >= -3 } else { false };
        let k2 = ikeep[p2];
        let v2 = if k2 != 0 { k2 + fexponent(rowsca[p2] * rowsca[p2]) >= -3 } else { false };
        if v1 && v2 {
            piv[p11] = p1 as i32;
            p11 -= 1;
            piv[p11] = p2 as i32;
            p11 -= 1;
        } else if v1 {
            ncst += 1;
            frere[ncst] = p1 as i32;
            ncst += 1;
            frere[ncst] = p2 as i32;
        } else if v2 {
            ncst += 1;
            frere[ncst] = p2 as i32;
            ncst += 1;
            frere[ncst] = p1 as i32;
        } else {
            nlocked += 1;
            fils[nlocked] = p1 as i32;
            nlocked += 1;
            fils[nlocked] = p2 as i32;
        }
        i -= 2;
    }
    for i in 1..=nlocked {
        piv[i] = fils[i];
    }
    *keep94 = *keep94 + *keep93 - nlocked as i32;
    *keep93 = nlocked as i32;
    for i in 1..=ncst {
        nlocked += 1;
        piv[nlocked] = frere[i];
    }
    let k93 = *keep93 as usize;
    let k94 = *keep94 as usize;
    for i in 1..=k93 / 2 {
        nfsiz[i] = 0;
    }
    let mut i = k93 / 2 + 1;
    while i <= k93 / 2 + ncst {
        nfsiz[i] = i as i32 + 1;
        nfsiz[i + 1] = -1;
        i += 2;
    }
    for i in k93 / 2 + ncst + 1..=k93 / 2 + k94 {
        nfsiz[i] = 0;
    }
    nfsiz
}

/// DMUMPS_LDLT_COMPRESS. Returns the compressed graph (NCMP nodes).
pub fn ldlt_compress(n: usize, irn: &[i32], icn: &[i32], piv: &[i32], keep93: i32, keep94: i32, liw: usize) -> Graph {
    let nz = irn.len() - 1;
    let n22 = keep93 as usize;
    let n11 = keep94 as usize;
    let ncmp = n22 / 2 + n11;
    let mut ipe = vec![0i64; ncmp + 2];
    let mut len = vec![0i32; ncmp + 1];
    let mut iq = vec![0i64; ncmp + 1];
    let mut flag = vec![0usize; ncmp + 1];
    let mut icmp = vec![0i32; n + 1];
    let mut iw = vec![0i32; liw + 1];
    let mut k = 1usize;
    for i in 1..=n22 / 2 {
        icmp[piv[k] as usize] = i as i32;
        k += 1;
        icmp[piv[k] as usize] = i as i32;
        k += 1;
    }
    let mut k = n22 / 2 + 1;
    for i in n22 + 1..=n22 + n11 {
        icmp[piv[i] as usize] = k as i32;
        k += 1;
    }
    for i in n11 + n22 + 1..=n {
        icmp[piv[i] as usize] = 0;
    }
    for k8 in 1..=nz {
        let (i, j) = (irn[k8], icn[k8]);
        if i as usize > n || j as usize > n || i < 1 || j < 1 {
            continue;
        }
        let (i, j) = (icmp[i as usize], icmp[j as usize]);
        if i != 0 && j != 0 && i != j {
            ipe[i as usize] += 1;
            ipe[j as usize] += 1;
        }
    }
    iq[1] = 1;
    for i in 1..ncmp {
        iq[i + 1] = ipe[i] + iq[i];
    }
    let last = (ipe[ncmp] + iq[ncmp] - 1).max(iq[ncmp]);
    for i in 1..=ncmp {
        flag[i] = 0;
        ipe[i] = iq[i];
    }
    for p in 1..=last as usize {
        iw[p] = 0;
    }
    for k8 in 1..=nz {
        let (i, j) = (irn[k8], icn[k8]);
        if i as usize > n || j as usize > n || i < 1 || j < 1 {
            continue;
        }
        let (i, j) = (icmp[i as usize], icmp[j as usize]);
        if i != j {
            if i < j {
                if i >= 1 && j as usize <= n {
                    iw[iq[i as usize] as usize] = -j;
                    iq[i as usize] += 1;
                }
            } else if j >= 1 && i as usize <= n {
                iw[iq[j as usize] as usize] = -i;
                iq[j as usize] += 1;
            }
        }
    }
    let mut ndup = 0i64;
    for i in 1..=ncmp {
        let k1 = ipe[i];
        let k2 = iq[i] - 1;
        if k1 > k2 {
            len[i] = 0;
        } else {
            for k8 in k1..=k2 {
                let j = -iw[k8 as usize];
                if j <= 0 {
                    break;
                }
                let ju = j as usize;
                let l = iq[ju];
                iq[ju] = l + 1;
                if flag[ju] == i {
                    ndup += 1;
                    iw[l as usize] = 0;
                    iw[k8 as usize] = 0;
                } else {
                    iw[l as usize] = i as i32;
                    iw[k8 as usize] = j;
                    flag[ju] = i;
                }
            }
            len[i] = (iq[i] - ipe[i]) as i32;
        }
    }
    let mut iwfr;
    if ndup != 0 {
        iwfr = 1i64;
        for i in 1..=ncmp {
            let k1 = ipe[i];
            if len[i] == 0 {
                ipe[i] = iwfr;
                continue;
            }
            let k2 = k1 + len[i] as i64 - 1;
            let l = iwfr;
            ipe[i] = iwfr;
            for k8 in k1..=k2 {
                if iw[k8 as usize] != 0 {
                    iw[iwfr as usize] = iw[k8 as usize];
                    iwfr += 1;
                }
            }
            len[i] = (iwfr - l) as i32;
        }
    }
    ipe[ncmp + 1] = ipe[ncmp] + len[ncmp] as i64;
    iwfr = ipe[ncmp + 1];
    Graph { n: ncmp, ipe, len, iw, iwfr }
}

/// DMUMPS_EXPAND_PERMUTATION: returns INVPERM(1:N) (position of each variable).
pub fn expand_permutation(n: usize, ncmp: usize, n11: i32, n22: i32, piv: &[i32], perm: &[i32]) -> Vec<i32> {
    let mut invperm = vec![0i32; n + 1];
    let n2 = (n22 / 2) as usize;
    let mut exp_pos = 1i32;
    for cmp_pos in 1..=ncmp {
        let j = perm[cmp_pos] as usize;
        if j <= n2 {
            let k = 2 * j - 1;
            invperm[piv[k] as usize] = exp_pos;
            exp_pos += 1;
            invperm[piv[k + 1] as usize] = exp_pos;
            exp_pos += 1;
        } else {
            let k = n2 + j;
            invperm[piv[k] as usize] = exp_pos;
            exp_pos += 1;
        }
    }
    for k in (n22 + n11) as usize + 1..=n {
        invperm[piv[k] as usize] = exp_pos;
        exp_pos += 1;
    }
    invperm
}

/// Result of MUMPS_CST_AMF.
pub struct AmfOut {
    /// ELEN on exit: inverse permutation (position of each node)
    pub elen: Vec<i32>,
    /// LAST on exit: permutation (node at each position)
    pub last: Vec<i32>,
    pub parent: Vec<i32>,
    pub nv: Vec<i32>,
    pub ncmpa: i32,
}

#[inline]
fn bucket(wf: i32, n: i32, pas: i32, nbbuck: i32) -> usize {
    if wf > n {
        (((wf - n) / pas) + n).min(nbbuck) as usize
    } else {
        wf as usize
    }
}

/// MUMPS_CST_AMF: approximate minimum fill ordering with ordering constraints.
/// `g` is consumed (IW is used as workspace of length IWLEN = g.iw.len()-1).
#[allow(unused_assignments)] // NEL updates kept from the Fortran
pub fn cst_amf(mut g: Graph, nbbuck: usize, nv_in: &[i32], constraint: &mut [i32]) -> AmfOut {
    let n = g.n;
    let ni = n as i32;
    let nbb = nbbuck as i32;
    let iwlen = (g.iw.len() - 1) as i64;
    let iw = &mut g.iw;
    let len = &mut g.len;
    let mut pe = vec![0i64; n + 1];
    pe[1..=n].copy_from_slice(&g.ipe[1..=n]);
    let mut pfree = g.iwfr;
    let mut nv = nv_in.to_vec();
    let mut elen = vec![0i32; n + 1];
    let mut last = vec![0i32; n + 1];
    let mut degree = vec![0i32; n + 1];
    let mut wf = vec![0i32; n + 1];
    let mut next = vec![0i32; n + 1];
    let mut w = vec![0i32; n + 1];
    let mut head = vec![0i32; nbbuck + 2];
    let mut theson = vec![0i32; n + 1];
    let idummy = i32::MAX - 1;
    let dummy = idummy as f64;
    let n2 = -nbb - 1;
    let pas = (ni / 8).max(1);
    let mut wflg = 2i32;
    let maxint_n = i32::MAX - ni;
    let mut ncmpa = 0i32;
    let mut nel = 0i32;
    let hmod = (nbb - 1).max(1) as i64;
    let mut dmax = 0i32;
    let mut mem = pfree - 1;
    let mut maxmem = mem;
    let mut mindeg = 0usize;
    let mut nbflag = 0i32;
    let mut lastd = 0usize;
    for i in 1..=n {
        theson[i] = 0;
        last[i] = 0;
        w[i] = 1;
        elen[i] = 0;
    }
    let mut totel = 0i32;
    for i in 1..=n {
        if len[i] < 0 {
            degree[i] = n2;
            nbflag += 1;
            if len[i] == -ni - 1 {
                len[i] = 0;
                pe[i] = 0;
            } else {
                len[i] = -len[i];
            }
        } else {
            totel += nv[i];
            degree[i] = 0;
            for p in pe[i]..pe[i] + len[i] as i64 {
                degree[i] += nv[iw[p as usize] as usize];
            }
        }
    }
    let nreal = ni - nbflag;
    for i in 1..=n {
        let mut deg = degree[i];
        if deg == n2 {
            let degu = nbbuck + 1;
            if lastd == 0 {
                lastd = i;
                head[degu] = i as i32;
                next[i] = 0;
                last[i] = 0;
            } else {
                next[lastd] = i as i32;
                last[i] = lastd as i32;
                lastd = i;
                next[i] = 0;
            }
            continue;
        }
        if deg > 0 {
            wf[i] = deg;
            if deg > ni {
                deg = (((deg - ni) / pas) + ni).min(nbb);
            }
            let inext = head[deg as usize];
            if inext != 0 {
                last[inext as usize] = i as i32;
            }
            next[i] = inext;
            head[deg as usize] = i as i32;
        } else {
            nel += nv[i];
            elen[i] = -nel;
            pe[i] = 0;
            w[i] = 0;
        }
    }
    // remove I from its degree list
    macro_rules! remove_from_deg_list {
        ($i:expr) => {{
            let i = $i;
            let ilast = last[i];
            let inext = next[i];
            if inext != 0 {
                last[inext as usize] = ilast;
            }
            if ilast != 0 {
                next[ilast as usize] = inext;
            } else {
                let deg = bucket(wf[i], ni, pas, nbb);
                head[deg] = inext;
            }
        }};
    }
    while nel < totel {
        let mut deg = mindeg;
        let mut me = 0i32;
        while deg <= nbbuck {
            me = head[deg];
            if me > 0 {
                break;
            }
            deg += 1;
        }
        mindeg = deg;
        if me <= 0 {
            panic!("MUMPS_CST_AMF: internal error (no pivot found)");
        }
        let mut me = me as usize;
        if deg > n {
            let mut j = next[me];
            let mut k = wf[me];
            if constraint[me] < 0 {
                k = -1;
            }
            while j > 0 {
                let ju = j as usize;
                if constraint[ju] >= 0 && (wf[ju] < k || k < 0) {
                    me = ju;
                    k = wf[me];
                }
                j = next[ju];
            }
            let ilast = last[me];
            let inext = next[me];
            if inext != 0 {
                last[inext as usize] = ilast;
            }
            if ilast != 0 {
                next[ilast as usize] = inext;
            } else {
                head[deg] = inext;
            }
        } else {
            if constraint[me] < 0 {
                // labels 56/57
                loop {
                    if next[me] != 0 {
                        me = next[me] as usize;
                        if constraint[me] >= 0 {
                            break;
                        }
                    } else {
                        let mut found = false;
                        loop {
                            deg += 1;
                            let h = head[deg];
                            if h > 0 {
                                me = h as usize;
                                if constraint[me] >= 0 {
                                    found = true;
                                }
                                break;
                            }
                        }
                        if found {
                            break;
                        }
                    }
                }
            }
            // label 59
            let prev = last[me];
            let inext = next[me];
            if prev != 0 {
                next[prev as usize] = inext;
            } else {
                head[deg] = inext;
            }
            if inext != 0 {
                last[inext as usize] = prev;
            }
        }
        let mut toto = me as i32;
        while toto != 0 {
            let j = constraint[toto as usize];
            if j > 0 {
                constraint[j as usize] = 0;
            }
            toto = theson[toto as usize];
        }
        let elenme = elen[me];
        elen[me] = -(nel + 1);
        let mut nvpiv = nv[me];
        nel += nvpiv;
        nv[me] = -nvpiv;
        let mut degme = 0i32;
        let mut pme1: i64;
        let pme2: i64;
        let newmem: i64;
        if elenme == 0 {
            pme1 = pe[me];
            let mut p2 = pme1 - 1;
            for p in pme1..pme1 + len[me] as i64 {
                let i = iw[p as usize] as usize;
                let nvi = nv[i];
                if nvi > 0 {
                    degme += nvi;
                    nv[i] = -nvi;
                    p2 += 1;
                    iw[p2 as usize] = i as i32;
                    if degree[i] != n2 {
                        remove_from_deg_list!(i);
                    }
                }
            }
            pme2 = p2;
            newmem = 0;
        } else {
            let mut p = pe[me];
            pme1 = pfree;
            let slenme = len[me] - elenme;
            let mut knt1_updated = 0i32;
            for knt1 in 1..=elenme + 1 {
                knt1_updated += 1;
                let e: usize;
                let mut pj: i64;
                let ln: i32;
                if knt1 > elenme {
                    e = me;
                    pj = p;
                    ln = slenme;
                } else {
                    e = iw[p as usize] as usize;
                    p += 1;
                    pj = pe[e];
                    ln = len[e];
                }
                let mut knt2_updated = 0i32;
                for _knt2 in 1..=ln {
                    knt2_updated += 1;
                    let i = iw[pj as usize] as usize;
                    pj += 1;
                    let nvi = nv[i];
                    if nvi > 0 {
                        if pfree > iwlen {
                            // compress IW
                            pe[me] = p;
                            len[me] -= knt1_updated;
                            knt1_updated = 0;
                            if len[me] == 0 {
                                pe[me] = 0;
                            }
                            pe[e] = pj;
                            len[e] = ln - knt2_updated;
                            knt2_updated = 0;
                            if len[e] == 0 {
                                pe[e] = 0;
                            }
                            ncmpa += 1;
                            for j in 1..=n {
                                let pn = pe[j];
                                if pn > 0 {
                                    pe[j] = iw[pn as usize] as i64;
                                    iw[pn as usize] = -(j as i32);
                                }
                            }
                            let mut pdst = 1i64;
                            let mut psrc = 1i64;
                            let pend = pme1 - 1;
                            while psrc <= pend {
                                let j = -iw[psrc as usize];
                                psrc += 1;
                                if j > 0 {
                                    let ju = j as usize;
                                    iw[pdst as usize] = pe[ju] as i32;
                                    pe[ju] = pdst;
                                    pdst += 1;
                                    let lenj = len[ju] as i64;
                                    for knt3 in 0..=lenj - 2 {
                                        iw[(pdst + knt3) as usize] = iw[(psrc + knt3) as usize];
                                    }
                                    pdst += lenj - 1;
                                    psrc += lenj - 1;
                                }
                            }
                            let p1 = pdst;
                            for psrc in pme1..pfree {
                                iw[pdst as usize] = iw[psrc as usize];
                                pdst += 1;
                            }
                            pme1 = p1;
                            pfree = pdst;
                            pj = pe[e];
                            p = pe[me];
                        }
                        degme += nvi;
                        nv[i] = -nvi;
                        iw[pfree as usize] = i as i32;
                        pfree += 1;
                        if degree[i] != n2 {
                            remove_from_deg_list!(i);
                        }
                    }
                }
                if e != me {
                    pe[e] = -(me as i64);
                    w[e] = 0;
                }
            }
            pme2 = pfree - 1;
            newmem = pfree - pme1;
            mem += newmem;
            maxmem = maxmem.max(mem);
        }
        degree[me] = degme;
        pe[me] = pme1;
        len[me] = (pme2 - pme1 + 1) as i32;
        if wflg > maxint_n {
            for x in 1..=n {
                if w[x] != 0 {
                    w[x] = 1;
                }
            }
            wflg = 2;
        }
        for pme in pme1..=pme2 {
            let i = iw[pme as usize] as usize;
            let eln = elen[i];
            if eln > 0 {
                let nvi = -nv[i];
                let wnvi = wflg - nvi;
                for p in pe[i]..pe[i] + eln as i64 {
                    let e = iw[p as usize] as usize;
                    let mut we = w[e];
                    if we >= wflg {
                        we -= nvi;
                    } else if we != 0 {
                        we = degree[e] + wnvi;
                        wf[e] = 0;
                    }
                    w[e] = we;
                }
            }
        }
        for pme in pme1..=pme2 {
            let i = iw[pme as usize] as usize;
            let p1 = pe[i];
            let p2 = p1 + elen[i] as i64 - 1;
            let mut pn = p1;
            let mut hash = 0i64;
            let mut deg = 0i32;
            let mut wf3 = 0i32;
            let mut wf4 = 0i32;
            let nvi = -nv[i];
            for p in p1..=p2 {
                let e = iw[p as usize] as usize;
                let dext = w[e] - wflg;
                if dext > 0 {
                    if wf[e] == 0 {
                        wf[e] = dext.wrapping_mul((2 * degree[e]).wrapping_sub(dext).wrapping_sub(1));
                    }
                    wf4 = wf4.wrapping_add(wf[e]);
                    deg += dext;
                    iw[pn as usize] = e as i32;
                    pn += 1;
                    hash += e as i64;
                } else if dext == 0 {
                    pe[e] = -(me as i64);
                    w[e] = 0;
                }
            }
            elen[i] = (pn - p1 + 1) as i32;
            let p3 = pn;
            for p in p2 + 1..p1 + len[i] as i64 {
                let j = iw[p as usize] as usize;
                let nvj = nv[j];
                if nvj > 0 {
                    deg += nvj;
                    wf3 += nvj;
                    iw[pn as usize] = j as i32;
                    pn += 1;
                    hash += j as i64;
                }
            }
            if degree[i] == n2 {
                deg = n2;
            }
            if deg == 0 {
                let mut toto = i as i32;
                while toto != 0 {
                    let j = constraint[toto as usize];
                    if j > 0 {
                        constraint[j as usize] = 0;
                    }
                    toto = theson[toto as usize];
                }
                pe[i] = -(me as i64);
                let nvi = -nv[i];
                degme -= nvi;
                nvpiv += nvi;
                nel += nvi;
                nv[i] = 0;
                elen[i] = 0;
            } else {
                if degree[i] != n2 {
                    if degree[i] < deg {
                        wf4 = 0;
                        wf3 = 0;
                    } else {
                        degree[i] = deg;
                    }
                }
                wf[i] = wf4.wrapping_add((2i32.wrapping_mul(nvi)).wrapping_mul(wf3));
                iw[pn as usize] = iw[p3 as usize];
                iw[p3 as usize] = iw[p1 as usize];
                iw[p1 as usize] = me as i32;
                len[i] = (pn - p1 + 1) as i32;
                if deg != n2 {
                    let hash = (hash % hmod) + 1;
                    let j = head[hash as usize];
                    if j <= 0 {
                        next[i] = -j;
                        head[hash as usize] = -(i as i32);
                    } else {
                        next[i] = last[j as usize];
                        last[j as usize] = i as i32;
                    }
                    last[i] = hash as i32;
                }
            }
        }
        degree[me] = degme;
        dmax = dmax.max(degme);
        wflg += dmax;
        if wflg > maxint_n {
            for x in 1..=n {
                if w[x] != 0 {
                    w[x] = 1;
                }
            }
            wflg = 2;
        }
        for pme in pme1..=pme2 {
            let i0 = iw[pme as usize] as usize;
            if nv[i0] < 0 && degree[i0] != n2 {
                let hash = last[i0] as usize;
                let j = head[hash];
                if j == 0 {
                    continue;
                }
                let mut i: usize;
                if j < 0 {
                    i = (-j) as usize;
                    head[hash] = 0;
                } else {
                    i = last[j as usize] as usize;
                    last[j as usize] = 0;
                }
                if i == 0 {
                    continue;
                }
                // label 200
                loop {
                    if next[i] == 0 {
                        break;
                    }
                    let ln = len[i];
                    let eln = elen[i];
                    for p in pe[i] + 1..pe[i] + ln as i64 {
                        w[iw[p as usize] as usize] = wflg;
                    }
                    let mut jlast = i;
                    let mut j = next[i];
                    while j != 0 {
                        let ju = j as usize;
                        // constraint compatibility (labels 220-225)
                        let ok = if constraint[ju] < 0 && constraint[i] < 0 {
                            false
                        } else if constraint[i] >= 0 {
                            if constraint[ju] < 0 {
                                let mut toto = i as i32;
                                let mut f = false;
                                while toto != 0 {
                                    if constraint[toto as usize] == j {
                                        f = true;
                                        break;
                                    }
                                    toto = theson[toto as usize];
                                }
                                f
                            } else {
                                true
                            }
                        } else {
                            let mut f = false;
                            if constraint[ju] >= 0 {
                                let mut toto = j;
                                while toto != 0 {
                                    if constraint[toto as usize] == i as i32 {
                                        f = true;
                                        break;
                                    }
                                    toto = theson[toto as usize];
                                }
                            }
                            f
                        };
                        let mut same = ok && len[ju] == ln && elen[ju] == eln;
                        if same {
                            for p in pe[ju] + 1..pe[ju] + ln as i64 {
                                if w[iw[p as usize] as usize] != wflg {
                                    same = false;
                                    break;
                                }
                            }
                        }
                        if same {
                            let mut toto = i;
                            while theson[toto] != 0 {
                                toto = theson[toto] as usize;
                            }
                            theson[toto] = j;
                            if constraint[i] < 0 {
                                constraint[i] = 0;
                            }
                            pe[ju] = -(i as i64);
                            wf[i] = wf[i].max(wf[ju]);
                            nv[i] += nv[ju];
                            nv[ju] = 0;
                            elen[ju] = 0;
                            j = next[ju];
                            next[jlast] = j;
                        } else {
                            jlast = ju;
                            j = next[ju];
                        }
                    }
                    wflg += 1;
                    i = next[i] as usize;
                    if i == 0 {
                        break;
                    }
                }
            }
        }
        let mut p = pme1;
        let nleft = totel - nel;
        for pme in pme1..=pme2 {
            let i = iw[pme as usize] as usize;
            let nvi = -nv[i];
            if nvi > 0 {
                nv[i] = nvi;
                if degree[i] != n2 {
                    let rmf: f64;
                    if degree[i] + degme > nleft {
                        let deg = degree[i];
                        let rmf1 = deg as f64 * ((deg - 1) + 2 * degme) as f64 - wf[i] as f64;
                        degree[i] = nleft - nvi;
                        let deg = degree[i];
                        let r = deg as f64 * (deg - 1) as f64 - (degme - nvi) as f64 * (degme - nvi - 1) as f64;
                        rmf = r.min(rmf1);
                    } else {
                        let deg = degree[i];
                        degree[i] = degree[i] + degme - nvi;
                        rmf = deg as f64 * ((deg - 1) + 2 * degme) as f64 - wf[i] as f64;
                    }
                    let rmf = rmf / (nvi + 1) as f64;
                    if rmf < dummy {
                        wf[i] = rmf.round() as i32;
                    } else if rmf / (n as f64) < dummy {
                        wf[i] = (rmf / n as f64).round() as i32;
                    } else {
                        wf[i] = idummy;
                    }
                    wf[i] = wf[i].max(1);
                    let deg = bucket(wf[i], ni, pas, nbb);
                    let inext = head[deg];
                    if inext != 0 {
                        last[inext as usize] = i as i32;
                    }
                    next[i] = inext;
                    last[i] = 0;
                    head[deg] = i as i32;
                    mindeg = mindeg.min(deg);
                }
                iw[p as usize] = i as i32;
                p += 1;
            }
        }
        nv[me] = nvpiv + degme;
        len[me] = (p - pme1) as i32;
        if len[me] == 0 {
            pe[me] = 0;
            w[me] = 0;
        }
        if newmem != 0 {
            pfree = p;
            mem = mem - newmem + len[me] as i64;
        }
    }
    let _ = maxmem;
    if nbflag > 0 {
        let mut deg = mindeg;
        let mut me = 0i32;
        while deg <= nbbuck + 1 {
            me = head[deg];
            if me > 0 {
                break;
            }
            deg += 1;
        }
        let me = me as usize;
        let nelme = -(nel + 1);
        for x in 1..=n {
            if pe[x] > 0 && elen[x] < 0 {
                pe[x] = -(me as i64);
            } else if degree[x] == n2 {
                nel += nv[x]; // kept from the Fortran; NEL is not read again
                pe[x] = -(me as i64);
                elen[x] = 0;
                nv[x] = 0;
            }
        }
        elen[me] = nelme;
        nv[me] = ni - nreal;
        pe[me] = 0;
    }
    for i in 1..=n {
        if elen[i] == 0 {
            let mut j = (-pe[i]) as usize;
            while elen[j] >= 0 {
                j = (-pe[j]) as usize;
            }
            let e = j;
            let mut k = -elen[e];
            let mut j = i;
            while elen[j] >= 0 {
                let jnext = (-pe[j]) as usize;
                pe[j] = -(e as i64);
                if elen[j] == 0 {
                    elen[j] = k;
                    k += 1;
                }
                j = jnext;
            }
            elen[e] = -k;
        }
    }
    // IF (.TRUE.) branch: compress positions (TOTEL may exceed N)
    for v in last.iter_mut() {
        *v = 0;
    }
    let extra = (totel - ni).max(0) as usize;
    let mut deg2 = vec![0i32; extra + 1];
    for i in 1..=n {
        let k = elen[i].unsigned_abs() as usize;
        if k <= n {
            last[k] = i as i32;
        } else {
            deg2[k - n] = i as i32;
        }
    }
    let mut ii = 1usize;
    for k in 1..=n {
        if last[k] != 0 {
            last[ii] = last[k];
            elen[last[k] as usize] = ii as i32;
            ii += 1;
        }
    }
    for k in n + 1..=totel as usize {
        if deg2[k - n] != 0 {
            last[ii] = deg2[k - n];
            elen[deg2[k - n] as usize] = ii as i32;
            ii += 1;
        }
    }
    let parent = pe.iter().map(|&p| p as i32).collect();
    AmfOut { elen, last, parent, nv, ncmpa }
}

/// MUMPS_WRAP_GINP94 (no Schur, no blocks, KEEP(378)=1): elimination tree, postorder and
/// column counts for the ordering `perm` (perm(i) = position of i). Returns
/// (COLCOUNT, PARENT) where PARENT is negated as on exit of COLCOUNTS.
pub fn wrap_ginp94(g: &Graph, perm: &[i32]) -> (Vec<i32>, Vec<i32>) {
    let n = g.n;
    let mut invp = vec![0i32; n + 1];
    for i in 1..=n {
        invp[perm[i] as usize] = i as i32;
    }
    // MUMPS_GINP94_ELIM_TREE
    let mut parent = vec![0i32; n + 1];
    let mut ancestor = vec![0i32; n + 1];
    for jpos in 1..=n {
        let j = invp[jpos];
        let ju = j as usize;
        for idx in g.ipe[ju]..g.ipe[ju + 1] {
            let i = g.iw[idx as usize];
            if perm[i as usize] >= jpos as i32 {
                continue;
            }
            // add_node(j, i)
            if i == 0 {
                continue;
            }
            let mut k = i as usize;
            loop {
                let r = ancestor[k];
                if r == j {
                    break;
                }
                ancestor[k] = j;
                if r == 0 {
                    parent[k] = j;
                    break;
                }
                k = r as usize;
            }
        }
    }
    // MUMPS_GINP94_POSTORDER
    let mut porder = vec![0i32; n + 1];
    {
        let mut son = vec![0i32; n + 1];
        let mut brother = vec![0i32; n + 1];
        let mut stack = vec![0i32; n + 1];
        for i in (1..=n).rev() {
            let father = parent[i];
            if father != 0 {
                brother[i] = son[father as usize];
                son[father as usize] = i as i32;
            }
        }
        let mut hp = 0usize;
        let mut pp = 1usize;
        for t in 1..=n {
            if parent[t] != 0 {
                continue;
            }
            hp += 1;
            stack[hp] = t as i32;
            let mut head = t;
            loop {
                if son[head] == 0 {
                    porder[pp] = head as i32;
                    pp += 1;
                    hp -= 1;
                    if parent[head] != 0 {
                        son[parent[head] as usize] = brother[head];
                    }
                    if hp == 0 {
                        break;
                    }
                    head = stack[hp] as usize;
                } else {
                    hp += 1;
                    stack[hp] = son[head];
                    head = son[head] as usize;
                }
            }
        }
    }
    // MUMPS_GINP94_COLCOUNTS (KEEP378 = 1, no blocks, no Schur)
    let mut cc = vec![0i32; n + 1];
    let mut fst_desc = vec![-1i32; n + 1];
    let mut iporder = vec![0i32; n + 1];
    let mut prev_p = vec![0i32; n + 1];
    let mut prev_nbr = vec![0i32; n + 1];
    let mut setpath = vec![0i32; n + 1];
    for j in 1..=n {
        iporder[porder[j] as usize] = j as i32;
    }
    for i in 1..=n {
        let mut curr = porder[i] as usize;
        let fd = curr as i32;
        if fst_desc[curr] == -1 {
            cc[curr] = 1;
        }
        loop {
            if fst_desc[curr] > 0 {
                break;
            }
            fst_desc[curr] = fd;
            if parent[curr] == 0 {
                break;
            }
            curr = parent[curr] as usize;
        }
    }
    for j in 1..=n {
        setpath[j] = j as i32;
    }
    for jidx in 1..=n {
        let j = porder[jidx].unsigned_abs() as usize;
        if parent[j] != 0 {
            let pj = parent[j] as usize;
            if cc[pj] < 0 {
                porder[iporder[pj] as usize] = -(pj as i32);
            }
            cc[pj] -= 1;
        }
        for idx in g.ipe[j]..g.ipe[j + 1] {
            let i = g.iw[idx as usize] as usize;
            if iporder[i] <= jidx as i32 {
                continue;
            }
            let rf = if prev_nbr[i] == 0 { 0 } else { iporder[prev_nbr[i] as usize] };
            if iporder[fst_desc[j] as usize] > rf {
                porder[iporder[j] as usize] = -(j as i32);
                cc[j] += 1;
                let p_leaf = prev_p[i];
                if p_leaf != 0 {
                    // setfind with path compression
                    let mut q = p_leaf as usize;
                    while setpath[q] != q as i32 {
                        q = setpath[q] as usize;
                    }
                    let mut c = p_leaf as usize;
                    while c != q {
                        let tmp = setpath[c] as usize;
                        setpath[c] = q as i32;
                        c = tmp;
                    }
                    cc[q] -= 1;
                }
                prev_p[i] = j as i32;
            }
            prev_nbr[i] = j as i32;
        }
        if parent[j] != 0 {
            setpath[j] = parent[j];
        }
    }
    for jj in 1..n {
        let j = porder[jj].unsigned_abs() as usize;
        if parent[j] != 0 {
            let pj = parent[j] as usize;
            cc[pj] += cc[j];
        }
    }
    // KEEP378 == 1: merge chains into supernodes
    {
        let mut i = 1usize;
        while i < n {
            porder[i] = porder[i].abs();
            let pi = porder[i] as usize;
            let mut j = i + 1;
            let mut pj = porder[j];
            if parent[pi] != 0 {
                while pj > 0 {
                    j += 1;
                    if parent[porder[j - 1].unsigned_abs() as usize] == 0 {
                        break;
                    }
                    if j > n {
                        break;
                    }
                    pj = porder[j];
                }
            }
            let pi_ = porder[i] as usize;
            let last_ = porder[j - 1].unsigned_abs() as usize;
            parent[pi_] = parent[last_];
            for k in i + 1..j {
                let pk = porder[k].unsigned_abs() as usize;
                parent[pk] = -porder[i];
                cc[pk] = 0;
            }
            i = j;
        }
        porder[n] = porder[n].abs();
        for i in 1..n {
            let f = parent[i].unsigned_abs() as usize;
            if f == 0 {
                continue;
            }
            if cc[f] == 0 {
                parent[i] = parent[f];
            }
        }
    }
    for i in 1..=n {
        if parent[i] > 0 {
            parent[i] = -parent[i];
        }
    }
    (cc, parent)
}
