//! Assembly tree construction of MUMPS 5.8.2 for the sequential symmetric path:
//! DMUMPS_ANA_LNEW (amalgamation), DMUMPS_ANA_R, the step arrays built by
//! DMUMPS_ANA_DRIVER, DMUMPS_REORDER_TREE (KEEP(70)=0), DMUMPS_FUSION_SORT and
//! DMUMPS_SORT_PERM. 1-based arrays.

/// MUMPS_GET_FLOPS_COST for KEEP50 != 0, LEVEL = 1.
fn flops_cost_sym(nfront: i32, npiv: i32) -> f64 {
    let (nf, np) = (nfront as f64, npiv as f64);
    np * (nf * nf + nf - (nf * np + (npiv + 1) as f64)) + (np * (npiv + 1) as f64 * (2 * npiv + 1) as f64) / 6.0
}

/// Output of LNEW: the amalgamated tree in MUMPS's FILS/FRERE/NFSIZ encoding.
pub struct Lnew {
    pub fils: Vec<i32>,
    pub frere: Vec<i32>,
    pub nfsiz: Vec<i32>,
    pub nsteps: usize,
}

/// DMUMPS_ANA_LNEW. `ipe` = -parent (0 for roots), `nv` = column counts (0 for
/// variables merged into a supernode).
pub fn ana_lnew(n: usize, ipe: &[i32], nv_in: &[i32], nemin: i32) -> Lnew {
    let (keep60, keep197, nslaves) = (0, 1, 1);
    let (keep191, keep192, keep193) = (50i32, 900i32, 50i32);
    let _ = (keep191, nslaves);
    let allow_tiny = true; // KEEP(250) = 1
    let mut nv = nv_in.to_vec();
    let mut cumul = vec![0i32; n + 1];
    let mut ips = vec![0i32; n + 1];
    let mut ne = vec![0i32; n + 1];
    let mut na = vec![0i32; n + 2];
    let mut nd = vec![0i32; n + 1];
    let mut subord = vec![0i32; n + 1];
    let mut namalg = vec![0i32; n + 1];
    let mut node = vec![1i32; n + 1];
    let mut fils = vec![0i32; n + 1];
    let mut frere = vec![0i32; n + 1];
    let mut nfsiz = vec![0i32; n + 1];
    frere[1..=n].copy_from_slice(&ipe[1..=n]);
    let mut nr = n + 1;
    let mut maxnode = 1i32;
    for i in 1..=n {
        let iff = -frere[i];
        if nv[i] == 0 {
            let ifu = iff as usize;
            if subord[ifu] != 0 {
                subord[i] = subord[ifu];
            }
            subord[ifu] = i as i32;
            node[ifu] += 1;
            maxnode = maxnode.max(node[ifu]);
        } else if iff != 0 {
            let ifu = iff as usize;
            let is = -ips[ifu];
            if is > 0 {
                frere[i] = is;
            }
            ips[ifu] = -(i as i32);
        } else {
            nr -= 1;
            ne[nr] = i as i32;
        }
    }
    maxnode = ((maxnode as f64) * (nemin as f64) / 100.0) as i32;
    maxnode = maxnode.max(2000);
    for i in 1..=n {
        fils[i] = ips[i];
    }
    let mut is = 1usize;
    let mut i: i32 = 0;
    let mut iperm = 1i32;
    let mut il = n;
    for _k in 1..=n {
        let mut ok: bool;
        if i <= 0 {
            if nr > n {
                break;
            }
            i = ne[nr];
            ne[nr] = 0;
            nr += 1;
            il = n;
            na[n] = 0;
        }
        for _l in 1..=n {
            let iu = i as usize;
            if ips[iu] >= 0 {
                break;
            }
            let ison = -ips[iu];
            ips[iu] = 0;
            i = ison;
            il -= 1;
            na[il] = 0;
        }
        let iu = i as usize;
        let dadi = -ipe[iu];
        let mut amalgamated = false;
        if dadi != 0 && keep60 == 0 {
            let du = dadi as usize;
            let mut accu = 2.0 * node[iu] as f64 * (nv[du] - nv[iu] + node[iu]) as f64;
            let size_dadi = (nv[du] + node[iu]) as f64 * (nv[du] + node[iu]) as f64;
            let percent_fill = 100.0 * accu / size_dadi;
            accu += cumul[iu] as f64;
            ok = (node[iu] <= maxnode && node[du] <= maxnode) || (node[iu] <= nemin && node[du] > maxnode) || (node[du] <= nemin && node[iu] > maxnode);
            ok = ok && percent_fill < nemin as f64;
            if keep197 == 1 {
                ok = ok || (node[iu] <= 2 * nemin && node[du] < 4 * nemin);
            }
            ok = ok && (accu / size_dadi <= nemin as f64);
            if ok {
                let flops_son = flops_cost_sym(nv[iu], node[iu]);
                let flops_father = flops_cost_sym(nv[du], node[du]);
                let d = (nv[iu] - node[iu]) as f64;
                let flops_avant = flops_father + flops_son + (200.0 * d * d).max(10000.0);
                let flops_apres = flops_cost_sym(nv[du] + node[iu], node[du] + node[iu]);
                if flops_apres > flops_avant * (1.0 + (nemin.max(8) - 8) as f64 / 100.0) {
                    ok = false;
                }
            }
            // (NV(I) > KEEP191*NV(DADI) .AND. NSLAVES > 1 ...) never holds sequentially
            if allow_tiny && node[iu] * keep192.max(1) <= nv[du] - namalg[du] && namalg[du] < (nv[du] - namalg[du]) / keep193.max(1) {
                ok = true;
                namalg[du] += node[iu];
            }
            if dadi == -frere[iu] && -fils[du] == i {
                ok = ok || (nv[iu] - node[iu] == nv[du]);
            }
            if ok {
                cumul[du] += accu.round() as i32;
                namalg[du] += namalg[iu];
                let mut inn = du;
                while subord[inn] != 0 {
                    inn = subord[inn] as usize;
                }
                subord[inn] = i;
                nv[iu] = 0;
                let ifson = -fils[du];
                // relink the sons of I as sons of DADI
                let mut goto78 = false;
                let mut done90 = false;
                if ifson == i {
                    if fils[iu] < 0 {
                        fils[du] = fils[iu];
                        goto78 = true;
                    } else {
                        fils[du] = if frere[iu] > 0 { -frere[iu] } else { 0 };
                        done90 = true;
                    }
                }
                if !goto78 && !done90 {
                    let mut inn = ifson;
                    let mut ins;
                    loop {
                        ins = inn;
                        inn = frere[inn as usize];
                        if inn == i {
                            break;
                        }
                    }
                    if fils[iu] < 0 {
                        frere[ins as usize] = -fils[iu];
                        goto78 = true;
                    } else {
                        frere[ins as usize] = frere[iu];
                        done90 = true;
                    }
                }
                if goto78 && !done90 {
                    let mut inn = -fils[iu];
                    let mut ino;
                    loop {
                        ino = inn;
                        inn = frere[inn as usize];
                        if inn <= 0 {
                            break;
                        }
                    }
                    frere[ino as usize] = frere[iu];
                }
                // label 90
                node[du] += node[iu];
                nv[du] += node[iu];
                na[il + 1] += na[il];
                amalgamated = true;
            }
        } else if dadi == 0 {
            // ScaLAPACK root candidate bookkeeping: not needed sequentially
        }
        if !amalgamated {
            ne[is] += node[iu];
            if il < n {
                na[il + 1] += 1;
            }
            na[is] = na[il];
            nd[is] = nv[iu];
            node[iu] = is as i32;
            ips[iu] = iperm;
            iperm += 1;
            let mut inn = iu;
            while subord[inn] != 0 {
                inn = subord[inn] as usize;
                node[inn] = is as i32;
                ips[inn] = iperm;
                iperm += 1;
            }
            // label 778: IF (NA(IS).LE.0) GO TO 110 -- both paths reach 110
            is += 1;
        }
        // label 120
        let ib = frere[i as usize];
        if ib >= 0 {
            if ib > 0 {
                na[il] = 0;
            }
            i = ib;
        } else {
            i = -ib;
            il += 1;
        }
    }
    let nsteps = is - 1;
    for i in 1..=n {
        if nv[i] == 0 {
            frere[i] = n as i32 + 1;
            nfsiz[i] = 0;
        } else {
            nfsiz[i] = nd[node[i] as usize];
            if subord[i] != 0 {
                let inos = -fils[i];
                let mut ino = i;
                while subord[ino] != 0 {
                    let s = subord[ino] as usize;
                    fils[ino] = s as i32;
                    ino = s;
                }
                fils[ino] = -inos;
            }
        }
    }
    Lnew { fils, frere, nfsiz, nsteps }
}

/// The tree in the per-step form used by the factorization (after REORDER_TREE).
#[derive(Clone, Debug)]
pub struct Tree {
    pub n: usize,
    pub nsteps: usize,
    /// FILS(1:N): variables of a node chained from its principal variable; the last
    /// one holds -(first son) or 0
    pub fils: Vec<i32>,
    /// STEP(1:N): step of a principal variable (>0), -step for the others
    pub step: Vec<i32>,
    /// FRERE_STEPS: next sibling (>0) or -father (<0) or 0 for a root
    pub frere_steps: Vec<i32>,
    /// NE_STEPS: number of sons
    pub ne_steps: Vec<i32>,
    /// ND_STEPS: front size estimated at analysis
    pub nd_steps: Vec<i32>,
    /// DAD_STEPS: father (principal variable) or 0
    pub dad_steps: Vec<i32>,
    /// NA: NBLEAF, NBROOT, leaves, roots
    pub na: Vec<i32>,
    /// SYM_PERM: elimination order position of each variable
    pub sym_perm: Vec<i32>,
}

/// DMUMPS_ANA_R followed by the NA / step-array construction of DMUMPS_ANA_DRIVER.
pub fn build_steps(n: usize, l: &Lnew) -> Tree {
    let fils = &l.fils;
    let frere = &l.frere;
    // DMUMPS_ANA_R
    let mut nstk = vec![0i32; n + 1];
    let mut na_r = vec![0i32; n + 1];
    let mut nbroot = 0i32;
    let mut ileaf = 1usize;
    for i in 1..=n {
        if frere[i] == n as i32 + 1 {
            continue;
        }
        if frere[i] == 0 {
            nbroot += 1;
        }
        let mut inn = i as i32;
        loop {
            inn = fils[inn as usize];
            if inn <= 0 {
                break;
            }
        }
        if inn == 0 {
            na_r[ileaf] = i as i32;
            ileaf += 1;
            continue;
        }
        let mut ison = -inn;
        loop {
            nstk[i] += 1;
            ison = frere[ison as usize];
            if ison <= 0 {
                break;
            }
        }
    }
    let nbleaf_r = (ileaf - 1) as i32;
    if n > 1 {
        if nbleaf_r > n as i32 - 2 {
            if nbleaf_r == n as i32 - 1 {
                na_r[n - 1] = -na_r[n - 1] - 1;
                na_r[n] = nbroot;
            } else {
                na_r[n] = -na_r[n] - 1;
            }
        } else {
            na_r[n - 1] = nbleaf_r;
            na_r[n] = nbroot;
        }
    }
    // driver: NA
    let (nbleaf, nbroot) = if n == 1 {
        (1, 1)
    } else if na_r[n] < 0 {
        (n as i32, n as i32)
    } else if na_r[n - 1] < 0 {
        (n as i32 - 1, na_r[n])
    } else {
        (na_r[n - 1], na_r[n])
    };
    let lna = (2 + nbleaf + nbroot) as usize;
    let mut na = vec![0i32; lna + 1];
    na[1] = nbleaf;
    na[2] = nbroot;
    let mut leaf = 3usize;
    if n == 1 {
        na[leaf] = 1;
        leaf += 1;
    } else if na_r[n] < 0 {
        na[leaf] = -na_r[n] - 1;
        leaf += 1;
        for i in 1..nbleaf as usize {
            na[leaf] = na_r[i];
            leaf += 1;
        }
    } else if na_r[n - 1] < 0 {
        na[leaf] = -na_r[n - 1] - 1;
        leaf += 1;
        for i in 1..nbleaf as usize {
            na[leaf] = na_r[i];
            leaf += 1;
        }
    } else {
        for i in 1..=nbleaf as usize {
            na[leaf] = na_r[i];
            leaf += 1;
        }
    }
    let mut step = vec![0i32; n + 1];
    let mut istep = 0i32;
    for i in 1..=n {
        if frere[i] != n as i32 + 1 {
            istep += 1;
            step[i] = istep;
            let mut inn = fils[i];
            while inn > 0 {
                step[inn as usize] = -istep;
                inn = fils[inn as usize];
            }
            if frere[i] == 0 {
                na[leaf] = i as i32;
                leaf += 1;
            }
        }
    }
    let nsteps = istep as usize;
    assert_eq!(nsteps, l.nsteps, "rmumps: step count mismatch");
    let mut frere_steps = vec![0i32; nsteps + 1];
    let mut ne_steps = vec![0i32; nsteps + 1];
    let mut nd_steps = vec![0i32; nsteps + 1];
    let mut dad_steps = vec![0i32; nsteps + 1];
    for i in 1..=n {
        if frere[i] != n as i32 + 1 {
            let s = step[i] as usize;
            frere_steps[s] = frere[i];
            ne_steps[s] = nstk[i];
            nd_steps[s] = l.nfsiz[i];
        }
    }
    for i in 1..=n {
        if step[i] <= 0 {
            continue;
        }
        if frere[i] == 0 {
            dad_steps[step[i] as usize] = 0;
        }
        let mut ifs = fils[i];
        while ifs > 0 {
            ifs = fils[ifs as usize];
        }
        ifs = -ifs;
        while ifs > 0 {
            dad_steps[step[ifs as usize] as usize] = i as i32;
            ifs = frere[ifs as usize];
        }
    }
    Tree { n, nsteps, fils: fils.clone(), step, frere_steps, ne_steps, nd_steps, dad_steps, na, sym_perm: vec![0; n + 1] }
}

/// DMUMPS_FUSION_SORT (recursive merge sort on parallel arrays).
fn fusion_sort(tab: &mut [i32], tab1: &mut [i64], tab2: &mut [i64], perm: i32, result: &mut [i32], temp1: &mut [i64], temp2: &mut [i64]) {
    let dim = tab.len();
    if dim == 1 {
        result[0] = tab[0];
        temp1[0] = tab1[0];
        temp2[0] = tab2[0];
        return;
    }
    let i = dim / 2;
    {
        let (ta, tb) = tab.split_at_mut(i);
        let (t1a, t1b) = tab1.split_at_mut(i);
        let (t2a, t2b) = tab2.split_at_mut(i);
        let (ra, rb) = result.split_at_mut(i);
        let (e1a, e1b) = temp1.split_at_mut(i);
        let (e2a, e2b) = temp2.split_at_mut(i);
        fusion_sort(ta, t1a, t2a, perm, ra, e1a, e2a);
        fusion_sort(tb, t1b, t2b, perm, rb, e1b, e2b);
    }
    let (mut i1, mut i2, mut j) = (0usize, i, 0usize);
    while i1 < i && i2 < dim {
        if perm == 3 {
            if temp1[i1] <= temp1[i2] {
                tab[j] = result[i1];
                tab1[j] = temp1[i1];
                i1 += 1;
            } else {
                tab[j] = result[i2];
                tab1[j] = temp1[i2];
                i2 += 1;
            }
            j += 1;
            continue;
        }
        if perm == 4 || perm == 5 {
            if temp1[i1] >= temp1[i2] {
                tab[j] = result[i1];
                tab1[j] = temp1[i1];
                i1 += 1;
            } else {
                tab[j] = result[i2];
                tab1[j] = temp1[i2];
                i2 += 1;
            }
            j += 1;
            continue;
        }
        if perm == 0 || perm == 1 || perm == 2 {
            if temp1[i1] > temp1[i2] {
                tab1[j] = temp1[i1];
                tab2[j] = temp2[i1];
                tab[j] = result[i1];
                j += 1;
                i1 += 1;
                continue;
            }
            if temp1[i1] < temp1[i2] {
                tab1[j] = temp1[i2];
                tab2[j] = temp2[i2];
                tab[j] = result[i2];
                j += 1;
                i2 += 1;
                continue;
            }
            if temp2[i1] <= temp2[i2] {
                tab1[j] = temp1[i1];
                tab2[j] = temp2[i1];
                tab[j] = result[i1];
                i1 += 1;
            } else {
                tab1[j] = temp1[i2];
                tab2[j] = temp2[i2];
                tab[j] = result[i2];
                i2 += 1;
            }
            j += 1;
        }
    }
    if i1 >= i {
        while i2 < dim {
            tab[j] = result[i2];
            tab1[j] = temp1[i2];
            tab2[j] = temp2[i2];
            j += 1;
            i2 += 1;
        }
    } else if i2 >= dim {
        while i1 < i {
            tab1[j] = temp1[i1];
            tab2[j] = temp2[i1];
            tab[j] = result[i1];
            j += 1;
            i1 += 1;
        }
    }
    for k in 0..dim {
        temp1[k] = tab1[k];
        temp2[k] = tab2[k];
        result[k] = tab[k];
    }
}

/// DMUMPS_REORDER_TREE with PERM = KEEP(70) = 0, SYM != 0, K215 = 0, K234 = 1, K55 = 0,
/// USE_DAD = .TRUE. Reorders the sons of every node and the leaves in NA.
pub fn reorder_tree(t: &mut Tree) {
    let nsteps = t.nsteps;
    let nbleaf = t.na[1] as usize;
    let mut nbroot = t.na[2] as usize;
    if nbroot == nbleaf {
        return; // PERM = 0
    }
    let k234 = 1;
    let k55 = 0;
    let step = |t: &Tree, i: i32| t.step[i as usize] as usize;
    let mut m = vec![0i64; nsteps + 1];
    let mut fact = vec![0i64; nsteps + 1];
    let mut tnstk = vec![0i32; nsteps + 1];
    let mut ii_max = 0i32;
    for i in 1..=nsteps {
        tnstk[i] = t.ne_steps[i];
        if t.ne_steps[i] >= ii_max {
            ii_max = t.ne_steps[i];
        }
    }
    let size_tab = (ii_max as usize).max(nbroot);
    let mut son = vec![0i32; ii_max as usize + 1];
    let mut temp = vec![0i32; ii_max as usize + 1];
    let mut tab1 = vec![0i64; size_tab + 1];
    let mut tab2 = vec![0i64; size_tab + 1];
    let mut t1 = vec![0i64; size_tab + 1];
    let mut t2 = vec![0i64; size_tab + 1];
    let mut result = vec![0i32; size_tab + 1];
    let mut ipool = vec![0i32; nbleaf.max(nsteps) + 2];
    ipool[1..=nbleaf].copy_from_slice(&t.na[3..3 + nbleaf]);
    let mut leaf = nbleaf + 1;
    let nelim_of = |t: &Tree, inode: i32| -> i64 {
        let mut c = 1i64;
        let mut cour = t.fils[inode as usize];
        while cour > 0 {
            c += 1;
            cour = t.fils[cour as usize];
        }
        c
    };
    let sizecb_sym = |nfr: i64, nelim: i64| (nfr - nelim) * (nfr - nelim + 1) / 2;
    'outer: loop {
        // label 91
        if leaf != 1 {
            leaf -= 1;
        }
        let mut inode = ipool[leaf];
        loop {
            // label 96
            let nfr = t.nd_steps[step(t, inode)] as i64;
            let nelim = nelim_of(t, inode);
            if t.ne_steps[step(t, inode)] == 0 {
                m[step(t, inode)] = nfr * nfr;
            }
            fact[step(t, inode)] += nfr * nelim;
            let ifath = t.dad_steps[step(t, inode)];
            if ifath == 0 {
                nbroot -= 1;
                if nbroot == 0 {
                    break 'outer;
                }
                continue 'outer;
            }
            fact[step(t, ifath)] += fact[step(t, inode)];
            let sf = step(t, ifath);
            tnstk[sf] -= 1;
            if tnstk[sf] != 0 {
                continue 'outer;
            }
            inode = ifath;
            let mut inn = inode;
            let mut dernier = inn;
            let mut cnt = 1i64;
            loop {
                inn = t.fils[inn as usize];
                if inn > 0 {
                    dernier = inn;
                    cnt += 1;
                } else {
                    break;
                }
            }
            let ncb = t.nd_steps[step(t, inode)] as i64 - cnt;
            inn = -inn;
            let nes = t.ne_steps[step(t, inode)] as usize;
            for i in 1..=nes {
                son[i] = inn;
                temp[i] = inn;
                if inn > 0 {
                    inn = t.frere_steps[step(t, inn)];
                }
            }
            let nfr = t.nd_steps[step(t, inode)] as i64;
            for ii in 1..=nes {
                tab1[ii] = 0;
                tab2[ii] = 0;
                let s = son[ii];
                let nelim = nelim_of(t, s);
                let sizecb = sizecb_sym(t.nd_steps[step(t, s)] as i64, nelim);
                if k234 != 0 && k55 == 0 {
                    tab1[ii] = (nfr * nfr).max(m[step(t, s)]) - sizecb;
                    tab2[ii] = sizecb;
                } else {
                    tab1[ii] = m[step(t, s)] - sizecb;
                    tab2[ii] = sizecb;
                }
            }
            fusion_sort(&mut son[1..=nes], &mut tab1[1..=nes], &mut tab2[1..=nes], 0, &mut result[1..=nes], &mut t1[1..=nes], &mut t2[1..=nes]);
            for ii in 1..=nes {
                let s = temp[ii];
                let nelim = nelim_of(t, s);
                tab1[ii] = sizecb_sym(t.nd_steps[step(t, s)] as i64, nelim);
            }
            fusion_sort(&mut temp[1..=nes], &mut tab1[1..=nes], &mut tab2[1..=nes], 3, &mut result[1..=nes], &mut t1[1..=nes], &mut t2[1..=nes]);
            let ifath = inode;
            let mut mem_sec_perm = 0i64;
            for pass in 1..=2 {
                let mut sum = 0i64;
                let fact_size = 0i64;
                let mut mem_size = 0i64;
                let mut sizecb_lastson = 0i64;
                let tab: &[i32] = if pass == 1 { &son } else { &temp };
                for i in 1..=nes {
                    let s = tab[i];
                    let nelim = nelim_of(t, s);
                    let nfr_s = t.nd_steps[step(t, s)] as i64;
                    let sizecb = sizecb_sym(nfr_s, nelim);
                    mem_size = mem_size.max(m[step(t, s)] + sum + fact_size);
                    sum += sizecb;
                    sizecb_lastson = sizecb;
                }
                let sizecb = (ncb * (ncb + 1)) / 2;
                let ndf = t.nd_steps[step(t, ifath)] as i64;
                if pass == 1 {
                    m[step(t, ifath)] = mem_size.max(ndf * ndf + sum - sizecb_lastson + fact_size);
                }
                // PERM = 0: always evaluated
                mem_sec_perm = mem_size.max(ndf * ndf + sum.max(sizecb) + fact_size);
            }
            let use_temp = if mem_sec_perm == m[step(t, ifath)] {
                true
            } else if mem_sec_perm < m[step(t, ifath)] {
                panic!("Internal error 1 in DMUMPS_REORDER_TREE");
            } else {
                false
            };
            let tab: Vec<i32> = if use_temp { temp.clone() } else { son.clone() };
            for i in (1..=nes).rev() {
                if i == nes {
                    t.fils[dernier as usize] = -tab[i];
                    dernier = tab[i];
                    continue;
                }
                let sd = step(t, dernier);
                t.frere_steps[sd] = tab[i];
                if i == 1 {
                    let st = step(t, tab[i]);
                    t.frere_steps[st] = -inode;
                } else {
                    dernier = tab[i];
                }
            }
            // GOTO 96 with INODE = IFATH
        }
    }
    // label 116 / 001: rebuild the leaves in NA by a depth-first traversal
    let nbroot = t.na[2] as usize;
    let mut ipool = vec![0i32; t.n + 2];
    ipool[1..=nbroot].copy_from_slice(&t.na[3 + nbleaf..3 + nbleaf + nbroot]);
    let mut fin = nbroot;
    let mut leaf = t.na[1] as usize;
    loop {
        let inode = ipool[fin];
        let mut inn = inode;
        loop {
            inn = t.fils[inn as usize];
            if inn <= 0 {
                break;
            }
        }
        inn = -inn;
        let nes = t.ne_steps[step(t, inode)] as usize;
        for i in 1..=nes {
            son[i] = inn;
            inn = t.frere_steps[step(t, inn)];
        }
        for i in 1..=nes {
            ipool[fin] = son[i];
            son[i] = 0;
            fin += 1;
        }
        if nes == 0 {
            t.na[leaf + 2] = inode;
            leaf -= 1;
        } else {
            fin -= 1;
            continue;
        }
        fin -= 1;
        if fin == 0 {
            break;
        }
    }
}

/// DMUMPS_SORT_PERM (no Schur): elimination order induced by the leaf pool.
pub fn sort_perm(t: &mut Tree) {
    let mut inbleaf = t.na[1] as usize;
    let mut pool = vec![0i32; t.nsteps.max(inbleaf) + 2];
    pool[1..=inbleaf].copy_from_slice(&t.na[3..3 + inbleaf]);
    let mut nstk = t.ne_steps.clone();
    let mut iperm = 1i32;
    while inbleaf != 0 {
        let inode = pool[inbleaf];
        inbleaf -= 1;
        let mut inn = inode;
        while inn > 0 {
            t.sym_perm[inn as usize] = iperm;
            iperm += 1;
            inn = t.fils[inn as usize];
        }
        let inn = t.dad_steps[t.step[inode as usize] as usize];
        if inn != 0 {
            let s = t.step[inn as usize] as usize;
            nstk[s] -= 1;
            if nstk[s] == 0 {
                inbleaf += 1;
                pool[inbleaf] = inn;
            }
        }
    }
}
