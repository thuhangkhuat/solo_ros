//! Numerical factorization (JOB=2) and solve (JOB=3) for the sequential symmetric
//! indefinite path: arrowhead distribution of the scaled matrix
//! (DMUMPS_FAC_DIST_ARROWHEADS_OMP / DMUMPS_FAC_ARROW_ARRANGE), the LIFO node pool of
//! DMUMPS_FAC_PAR, front assembly (DMUMPS_FAC_ASM_NIV1, MUMPS_BUILD_SORT_INDEX,
//! DMUMPS_LDLT_ASM_NIV12), the type-1 LDL^T front factorization (DMUMPS_FAC1_LDLT with
//! DMUMPS_FAC_I_LDLT, DMUMPS_FAC_MQ_LDLT, DMUMPS_FAC_SQ_LDLT, DMUMPS_FAC_T_LDLT,
//! DMUMPS_SWAP_LDLT), contribution-block stacking (DMUMPS_FAC_STACK) and the
//! forward / diagonal / backward solve.
//!
//! Settings fixed by IPOPT's configuration (checked against the reference KEEP array):
//! KEEP(468)=3 (pivot search over the whole front row), KEEP(269)=0 (no PARPIV_T1),
//! KEEP(206)=1 (cyclic pivot search start), KEEP(420)=128 (outer panel), KEEP(3..6)
//! (inner block 16/32), KEEP(421)=-1 with GEMMT, KEEP(253)=0, no BLR, no OOC,
//! SEUIL=0 (no static pivoting), DKEEP(1)=-1 (no null-pivot detection).
//!
//! Index conventions follow the Fortran source: arrays carry a leading dummy element so
//! that variable and position numbers are 1-based. A front is stored column-major with
//! leading dimension NFRONT; `p(r, c)` is the 0-based offset of Fortran A(r, c).
use crate::tree::Tree;

const K206: i32 = 1;
const KEEP3: usize = 96;
const KEEP4: usize = 24;
const KEEP5: usize = 16;
const KEEP6: usize = 32;
const KEEP420: usize = 128;
const KEEP468: i32 = 3;

/// Arrowhead layout of the original entries, fixed by the structure and SYM_PERM.
#[derive(Clone, Debug)]
pub struct Arrow {
    /// start[v]..start[v+1] are the off-diagonal slots of variable v
    pub start: Vec<usize>,
    /// row index stored in each slot (INTARR)
    pub j: Vec<i32>,
    /// originating triplet (1-based) of each slot
    pub k: Vec<u32>,
    /// diagonal triplets of each variable, in input order
    pub dstart: Vec<usize>,
    pub dk: Vec<u32>,
}

/// DMUMPS_ANA_N_DIST + DMUMPS_ANA_DIST_ARROWHEADS + the arrangement loop of
/// DMUMPS_FAC_ARROW_ARRANGE + DMUMPS_QUICK_SORT_ARROWHEADS on principal variables.
pub fn build_arrow(n: usize, irn: &[i32], jcn: &[i32], t: &Tree) -> Arrow {
    let perm = &t.sym_perm;
    let nz = irn.len() - 1;
    let mut nincol = vec![0usize; n + 2];
    let mut ndiag = vec![0usize; n + 2];
    for k in 1..=nz {
        let (i, j) = (irn[k], jcn[k]);
        if i < 1 || j < 1 || i as usize > n || j as usize > n {
            continue;
        }
        if i == j {
            ndiag[i as usize] += 1;
        } else if perm[i as usize] < perm[j as usize] {
            nincol[i as usize] += 1;
        } else {
            nincol[j as usize] += 1;
        }
    }
    let mut start = vec![0usize; n + 2];
    let mut dstart = vec![0usize; n + 2];
    for v in 1..=n {
        start[v + 1] = start[v] + nincol[v];
        dstart[v + 1] = dstart[v] + ndiag[v];
    }
    let mut jv = vec![0i32; start[n + 1]];
    let mut kv = vec![0u32; start[n + 1]];
    let mut dk = vec![0u32; dstart[n + 1]];
    let mut iw4 = nincol.clone();
    let mut dfill = dstart.clone();
    for k in 1..=nz {
        let (i, j) = (irn[k], jcn[k]);
        if i < 1 || j < 1 || i as usize > n || j as usize > n {
            continue;
        }
        if i == j {
            dk[dfill[i as usize]] = k as u32;
            dfill[i as usize] += 1;
            continue;
        }
        let (iarr, jsend) = if perm[i as usize] < perm[j as usize] { (i, j) } else { (j, i) };
        let ia = iarr as usize;
        // IS8 = PTRAW(IARR) + IW4(IARR,1); slots are filled from the end
        let slot = start[ia] + iw4[ia] - 1;
        iw4[ia] -= 1;
        jv[slot] = jsend;
        kv[slot] = k as u32;
    }
    for v in 1..=n {
        if t.step[v] > 0 && nincol[v] > 0 {
            let (s, e) = (start[v], start[v + 1]);
            quick_sort_arrowheads(perm, &mut jv[s..e], &mut kv[s..e], 1, (e - s) as i32);
        }
    }
    Arrow { start, j: jv, k: kv, dstart, dk }
}

/// DMUMPS_QUICK_SORT_ARROWHEADS (1-based LO, HI into the slices).
fn quick_sort_arrowheads(perm: &[i32], il: &mut [i32], dl: &mut [u32], lo: i32, hi: i32) {
    let mut i = lo;
    let mut j = hi;
    let pivot = perm[il[((i + j) / 2 - 1) as usize] as usize];
    loop {
        while perm[il[(i - 1) as usize] as usize] < pivot {
            i += 1;
        }
        while perm[il[(j - 1) as usize] as usize] > pivot {
            j -= 1;
        }
        if i < j {
            il.swap((i - 1) as usize, (j - 1) as usize);
            dl.swap((i - 1) as usize, (j - 1) as usize);
        }
        if i <= j {
            i += 1;
            j -= 1;
        }
        if i > j {
            break;
        }
    }
    if lo < j {
        quick_sort_arrowheads(perm, il, dl, lo, j);
    }
    if i < hi {
        quick_sort_arrowheads(perm, il, dl, i, hi);
    }
}

/// Factors of one front, kept for the solve (offsets into the [`Factors`] arrays).
#[derive(Clone, Copy, Debug)]
pub struct NodeFac {
    pub nfront: usize,
    pub npiv: usize,
    /// `vars[voff + q]`, q = 1..=NFRONT: global variable at front position q
    /// (`two[voff + k]`: first position of a 2x2 pivot)
    pub voff: usize,
    /// `u[uoff..uoff + NPIV*NFRONT]`: Fortran rows 1..NPIV of every front column,
    /// column-major: L^T above the diagonal, D on it, 2x2 off-diagonal at (k+1, k)
    pub uoff: usize,
}

#[derive(Clone, Debug, Default)]
pub struct Factors {
    pub nodes: Vec<NodeFac>,
    pub vars: Vec<i32>,
    pub two: Vec<bool>,
    pub u: Vec<f64>,
    /// INFOG(12)
    pub nneg: i32,
}

/// Workspace reused across factorizations (memory only; no numerical state).
#[derive(Default)]
pub struct Work {
    front: Vec<f64>,
    itloc: Vec<i32>,
    diag: Vec<f64>,
    dbl: Vec<f64>,
    free_vals: Vec<Vec<f64>>,
    free_vars: Vec<Vec<i32>>,
}

/// A stacked contribution block (son CB as seen by FAC_ASM_NIV1).
struct Cb {
    lstk: usize,
    nelim: usize,
    vars: Vec<i32>,
    /// row I (1..LSTK), entries J = 1..I at (I-1)*LSTK + (J-1)
    vals: Vec<f64>,
}

#[inline(always)]
fn p(lda: usize, r: usize, c: usize) -> usize {
    (c - 1) * lda + (r - 1)
}

/// JOB=2. `a` and `irn`/`jcn` are 1-based (leading dummy element); `sca` is ROWSCA=COLSCA.
#[allow(clippy::too_many_arguments)]
pub fn factor(t: &Tree, arrow: &Arrow, sca: &[f64], irn: &[i32], jcn: &[i32], a: &[f64], uu_in: f64, fac: &mut Factors, w: &mut Work) -> Result<(), i32> {
    let n = t.n;
    // CNTL(1) handling of DMUMPS_FAC_DRIVER for KEEP(50)=2
    let mut uu = uu_in;
    if uu > 1.0 {
        uu = 1.0;
    }
    if uu < 0.0 {
        uu = 0.0;
    }
    if uu > 0.5 {
        uu = 0.5;
    }
    // arrowhead values: VAL = A * ROWSCA(IOLD) * COLSCA(JOLD)
    let val = |k: usize| a[k] * sca[irn[k] as usize] * sca[jcn[k] as usize];
    let diag = &mut w.diag;
    diag.clear();
    diag.resize(n + 1, 0.0);
    for v in 1..=n {
        let mut s = 0.0;
        for &k in &arrow.dk[arrow.dstart[v]..arrow.dstart[v + 1]] {
            s += val(k as usize);
        }
        diag[v] = s;
    }
    let dbl = &mut w.dbl;
    dbl.clear();
    dbl.extend(arrow.k.iter().map(|&k| val(k as usize)));

    let nbleaf = t.na[1] as usize;
    let mut pool: Vec<i32> = t.na[3..3 + nbleaf].to_vec();
    let mut nstk = t.ne_steps.clone();
    let mut cbs: Vec<Option<Cb>> = (0..=t.nsteps).map(|_| None).collect();
    // CB stack: (node, freed)
    let mut cb_stack: Vec<(i32, bool)> = Vec::new();
    let itloc = &mut w.itloc;
    itloc.clear();
    itloc.resize(n + 1, 0);
    fac.nodes.clear();
    fac.vars.clear();
    fac.two.clear();
    fac.u.clear();
    fac.nneg = 0;
    let front = &mut w.front;
    let free_vals = &mut w.free_vals;
    let free_vars = &mut w.free_vars;
    let mut sons: Vec<i32> = Vec::new();
    let mut cbset: Vec<i32> = Vec::new();

    while let Some(inode) = pool.pop() {
        let step = t.step[inode as usize] as usize;
        // own variables (FILS chain) and sons
        let mut vars: Vec<i32> = free_vars.pop().unwrap_or_default();
        vars.clear();
        vars.push(0);
        let mut inn = inode;
        while inn > 0 {
            vars.push(inn);
            inn = t.fils[inn as usize];
        }
        let numorg = vars.len() - 1;
        let ifson = -inn;
        sons.clear();
        let mut ison = ifson;
        while ison > 0 {
            sons.push(ison);
            ison = t.frere_steps[t.step[ison as usize] as usize];
        }
        let numstk = sons.len();
        let nass: usize = sons.iter().map(|&s| cbs[t.step[s as usize] as usize].as_ref().unwrap().nelim).sum();
        let nfront_ana = t.nd_steps[step] as usize + nass;
        let nass1 = nass + numorg;
        // ISON_TOP: the CB on top of the stack, when it is not the only record
        let mut ison_top = -9999;
        if cb_stack.len() >= 2 {
            let top = cb_stack.last().unwrap().0;
            if t.dad_steps[t.step[top as usize] as usize] == inode {
                ison_top = top;
            }
        }
        // MUMPS_BUILD_SORT_INDEX: own variables, then delayed variables of the sons,
        // then the CB variables merged in elimination order
        for pos in 1..=numorg {
            itloc[vars[pos] as usize] = pos as i32;
        }
        for &s in &sons {
            let cb = cbs[t.step[s as usize] as usize].as_ref().unwrap();
            for &d in &cb.vars[..cb.nelim] {
                vars.push(d);
                itloc[d as usize] = (vars.len() - 1) as i32;
            }
        }
        cbset.clear();
        for &s in &sons {
            let cb = cbs[t.step[s as usize] as usize].as_ref().unwrap();
            for &v in &cb.vars[cb.nelim..] {
                if itloc[v as usize] == 0 {
                    itloc[v as usize] = -1;
                    cbset.push(v);
                }
            }
        }
        for iorg in 1..=numorg {
            let v = vars[iorg] as usize;
            for &j in &arrow.j[arrow.start[v]..arrow.start[v + 1]] {
                if itloc[j as usize] == 0 {
                    itloc[j as usize] = -1;
                    cbset.push(j);
                }
            }
        }
        cbset.sort_unstable_by_key(|&v| t.sym_perm[v as usize]);
        for &v in &cbset {
            vars.push(v);
            itloc[v as usize] = (vars.len() - 1) as i32;
        }
        let nfront = vars.len() - 1;
        if nfront > nfront_ana {
            return Err(-53);
        }
        // front allocation (zeroed)
        let nf = nfront;
        front.clear();
        front.resize(nf * nf, 0.0);
        // son contributions, starting from ISON_TOP when set
        let mut order: Vec<i32> = Vec::with_capacity(numstk);
        if numstk > 0 {
            let first = if ison_top > 0 { sons.iter().position(|&s| s == ison_top).unwrap_or(0) } else { 0 };
            for q in 0..numstk {
                order.push(sons[(first + q) % numstk]);
            }
        }
        for &s in &order {
            let sstep = t.step[s as usize] as usize;
            let cb = cbs[sstep].take().unwrap();
            if cb.lstk > 0 {
                let iw: Vec<usize> = cb.vars.iter().map(|&v| itloc[v as usize] as usize).collect();
                ldlt_asm_niv12(front, nf, nass1, &cb, &iw);
            }
            free_vals.push(cb.vals);
            free_vars.push(cb.vars);
            // free the CB record
            if let Some(r) = cb_stack.iter_mut().rev().find(|r| r.0 == s && !r.1) {
                r.1 = true;
            }
            while matches!(cb_stack.last(), Some(&(_, true))) {
                cb_stack.pop();
            }
        }
        // original entries (label 260)
        for iorg in 1..=numorg {
            let v = vars[iorg] as usize;
            let ijrow = itloc[v] as usize;
            front[(ijrow - 1) * nf + (ijrow - 1)] += diag[v];
            for s in arrow.start[v]..arrow.start[v + 1] {
                let pj = itloc[arrow.j[s] as usize] as usize;
                front[(pj - 1) * nf + (ijrow - 1)] += dbl[s];
            }
        }
        for &v in &vars[1..] {
            itloc[v as usize] = 0;
        }
        // DMUMPS_FAC1_LDLT
        let mut cols = vars;
        let (npiv, nneg) = fac1_ldlt(front, nf, nass1, &mut cols, uu)?;
        fac.nneg += nneg;
        // DMUMPS_FAC_STACK
        let dad = t.dad_steps[step];
        if dad == 0 && nass1 != npiv {
            return Err(-10);
        }
        let uoff = fac.u.len();
        for c in 1..=nf {
            let src = (c - 1) * nf;
            fac.u.extend_from_slice(&front[src..src + npiv]);
        }
        let voff = fac.vars.len();
        fac.vars.extend(cols.iter().map(|v| v.abs()));
        fac.two.extend(cols.iter().map(|&v| v < 0));
        if dad != 0 {
            let lstk = nf - npiv;
            let mut vals = free_vals.pop().unwrap_or_default();
            vals.clear();
            vals.resize(lstk * lstk, 0.0);
            for i in 1..=lstk {
                let src = (npiv + i - 1) * nf + npiv;
                vals[(i - 1) * lstk..(i - 1) * lstk + i].copy_from_slice(&front[src..src + i]);
            }
            let mut cbv = free_vars.pop().unwrap_or_default();
            cbv.clear();
            cbv.extend_from_slice(&fac.vars[voff + npiv + 1..voff + nf + 1]);
            cbs[step] = Some(Cb { lstk, nelim: nass1 - npiv, vars: cbv, vals });
            cb_stack.push((inode, false));
            let ds = t.step[dad as usize] as usize;
            nstk[ds] -= 1;
            if nstk[ds] == 0 {
                pool.push(dad);
            }
        }
        fac.nodes.push(NodeFac { nfront: nf, npiv, voff, uoff });
        free_vars.push(cols);
    }
    Ok(())
}

/// DMUMPS_LDLT_ASM_NIV12 with ETATASS=0 and an unpacked son CB.
fn ldlt_asm_niv12(a: &mut [f64], nfront: usize, nass1: usize, cb: &Cb, iw: &[usize]) {
    let ncols = cb.lstk;
    let nelim = cb.nelim;
    let son = &cb.vals;
    for i in 1..=nelim {
        let poselt = (iw[i - 1] - 1) * nfront;
        let mut iposcb = (i - 1) * ncols;
        for j in 1..=i {
            a[poselt + iw[j - 1] - 1] += son[iposcb];
            iposcb += 1;
        }
    }
    for i in nelim + 1..=ncols {
        let mut iposcb = (i - 1) * ncols;
        let pi = iw[i - 1];
        if pi <= nass1 {
            for j in 1..=nelim {
                a[pi + (iw[j - 1] - 1) * nfront - 1] += son[iposcb];
                iposcb += 1;
            }
        } else {
            let poselt = (pi - 1) * nfront;
            for j in 1..=nelim {
                a[poselt + iw[j - 1] - 1] += son[iposcb];
                iposcb += 1;
            }
        }
        let poselt = (pi - 1) * nfront;
        for j in nelim + 1..=i {
            a[poselt + iw[j - 1] - 1] += son[iposcb];
            iposcb += 1;
        }
    }
}

/// DMUMPS_SET_INNERBLOCKSIZE
fn inner_block_size(nass: usize) -> usize {
    if nass < KEEP4 {
        nass
    } else if nass > KEEP3 {
        KEEP6.min(nass)
    } else {
        KEEP5.min(nass)
    }
}

struct PivState {
    npiv: usize,
    inopv: i32,
    inextpiv: usize,
    maxfromm: f64,
    is_maxfromm_avail: bool,
    nneg: i32,
}

/// DMUMPS_FAC1_LDLT (no BLR, no OOC). Returns (NPIV, negative pivots).
fn fac1_ldlt(a: &mut [f64], nfront: usize, nass: usize, cols: &mut [i32], uu: f64) -> Result<(usize, i32), i32> {
    let mut pivot_option = KEEP468;
    if uu == 0.0 {
        pivot_option = 0;
    }
    let nbkjib = inner_block_size(nass);
    let nblr = KEEP420;
    let mut st = PivState { npiv: 0, inopv: 0, inextpiv: 1, maxfromm: 0.0, is_maxfromm_avail: false, nneg: 0 };
    let mut iend_block = 0usize;
    let mut iend_blr = 0usize;
    let last_row = if pivot_option >= 3 {
        nfront
    } else {
        nass // PIVOT_OPTION=2; option 1 uses IEND_BLR below
    };
    while iend_blr < nass {
        let ibeg_blr = st.npiv + 1;
        iend_blr = (iend_blr + nblr).min(nass);
        let lr = if pivot_option <= 1 { iend_blr } else { last_row };
        while iend_block < iend_blr {
            let ibeg_block = st.npiv + 1;
            iend_block = (iend_block + nbkjib).min(iend_blr);
            loop {
                let pivsiz = fac_i_ldlt(a, nfront, nass, ibeg_block, iend_block, iend_blr, cols, uu, pivot_option, &mut st)?;
                if st.inopv == 1 {
                    break;
                } else if st.inopv <= 0 {
                    st.inopv = 0;
                    let ifinb = fac_mq_ldlt(a, nfront, nass, st.npiv, iend_block, pivsiz, lr, uu != 0.0, &mut st);
                    if pivsiz == 2 {
                        cols[st.npiv + 1] = -cols[st.npiv + 1];
                    }
                    st.npiv += pivsiz;
                    if ifinb == 0 {
                        continue;
                    }
                    break;
                } else {
                    break;
                }
            }
            if iend_blr > iend_block {
                fac_sq_ldlt(a, nfront, ibeg_block, iend_block, st.npiv, iend_blr, lr);
            }
        }
        fac_sq_ldlt(a, nfront, ibeg_blr, iend_blr, st.npiv, nass, lr);
        if pivot_option <= 1 {
            // TRSM branch of DMUMPS_FAC_SQ_LDLT is only reached with PIVOT_OPTION <= 1
            return Err(crate::UNSUPPORTED);
        }
    }
    fac_t_ldlt(a, nfront, nass, st.npiv);
    Ok((st.npiv, st.nneg))
}

/// DMUMPS_FAC_I_LDLT. Returns PIVSIZ; sets `st.inopv`.
#[allow(clippy::too_many_arguments)]
fn fac_i_ldlt(
    a: &mut [f64],
    nfront: usize,
    nass: usize,
    ibeg_block: usize,
    iend_block: usize,
    iend_blr: usize,
    cols: &mut [i32],
    uu: f64,
    pivot_option: i32,
    st: &mut PivState,
) -> Result<usize, i32> {
    let lda = nfront;
    let pivnul = -1.0f64; // DKEEP(1)
    let seuil = 0.0f64;
    let tiny = f64::MIN_POSITIVE;
    let uulocm1 = if uu > 0.0 { 1.0 / uu } else { 1.0 };
    let mut pivsiz = 1usize;
    let npiv = st.npiv;
    let mut npivp1 = npiv + 1;
    st.inopv = 0;
    let mut ishift = 0usize;
    let mut ipiv_end = iend_block;
    if K206 >= 1 {
        if st.inextpiv > npivp1 && st.inextpiv <= iend_block {
            ishift = st.inextpiv - npivp1;
        }
        ipiv_end = iend_block + ishift;
        if ishift > 0 && st.is_maxfromm_avail {
            let pivot = a[p(lda, npivp1, npivp1)];
            if st.maxfromm > pivnul {
                let upd = st.maxfromm;
                if pivot.abs() >= uu * upd && pivot.abs() > seuil.max(tiny) {
                    ishift = 0;
                }
            }
        }
        if ishift > 0 {
            st.is_maxfromm_avail = false;
        }
    }
    let lim = if pivot_option == 3 {
        nfront
    } else if pivot_option >= 2 {
        nass
    } else {
        iend_blr
    };
    let mut found: Option<(usize, usize, f64)> = None; // (ipiv, jmax, detpiv)
    'search: for ipiv_shift in npivp1 + ishift..=ipiv_end {
        let ipiv = if ipiv_shift <= iend_block {
            ipiv_shift
        } else {
            if ibeg_block == npivp1 {
                break 'search;
            }
            ipiv_shift - iend_block - 1 + npivp1
        };
        let apos = p(lda, npiv + 1, ipiv);
        let pospv1 = p(lda, ipiv, ipiv);
        let pivot = a[pospv1];
        let abs_pivot = pivot.abs();
        if uu == 0.0 || pivot_option == 0 {
            if abs_pivot < seuil {
                unreachable!();
            } else if abs_pivot == 0.0 {
                return Err(-10);
            } else if pivot < 0.0 {
                st.nneg += 1;
            }
            st.is_maxfromm_avail = false;
            return Ok(1);
        }
        if st.is_maxfromm_avail {
            if st.maxfromm > pivnul {
                let upd = st.maxfromm;
                if abs_pivot >= uu * upd && abs_pivot > seuil.max(tiny) {
                    if pivot < 0.0 {
                        st.nneg += 1;
                    }
                    found = Some((ipiv, 0, 0.0));
                    break 'search;
                }
            }
            st.is_maxfromm_avail = false;
        }
        let mut amax = -1.0f64;
        let mut jmax = 0usize;
        for r in npiv + 1..ipiv {
            let v = a[apos + (r - npiv - 1)].abs();
            if v > amax {
                amax = v;
                jmax = r;
            }
        }
        let mut j1 = pospv1 + lda;
        for j in 1..=iend_block - ipiv {
            let v = a[j1].abs();
            if v > amax {
                amax = v;
                jmax = ipiv + j;
            }
            j1 += lda;
        }
        let mut rmax = 0.0f64;
        let j1_ini = j1;
        for j in 1..=lim.saturating_sub(iend_block) {
            rmax = a[j1_ini + (j - 1) * lda].abs().max(rmax);
        }
        // RMAX_NORELAX = 0 without PARPIV_T1; DKEEP(1) < 0 disables null pivots
        if abs_pivot >= uu * rmax.max(amax) && abs_pivot > seuil.max(tiny) {
            if pivot < 0.0 {
                st.nneg += 1;
            }
            found = Some((ipiv, 0, 0.0));
            break 'search;
        }
        if npivp1 == iend_block || jmax == 0 {
            continue;
        }
        if abs_pivot.max(rmax).max(amax) <= tiny {
            continue;
        }
        if rmax < amax {
            for r in npiv + 1..ipiv {
                if r != jmax {
                    rmax = rmax.max(a[apos + (r - npiv - 1)].abs());
                }
            }
            let mut j1 = pospv1 + lda;
            for j in 1..=iend_block - ipiv {
                if ipiv + j != jmax {
                    rmax = a[j1].abs().max(rmax);
                }
                j1 += lda;
            }
        }
        let aposj = p(lda, npiv + 1, jmax);
        let pospv2 = p(lda, jmax, jmax);
        let offdag = if ipiv < jmax { aposj + (ipiv - npivp1) } else { apos + (jmax - npivp1) };
        let mut tmax = 0.0f64;
        if jmax < ipiv {
            for k in 1..=lim - jmax {
                if jmax + k != ipiv {
                    tmax = tmax.max(a[pospv2 + k * lda].abs());
                }
            }
            for kk in aposj..pospv2 {
                tmax = tmax.max(a[kk].abs());
            }
        } else {
            for k in 1..=lim - jmax {
                tmax = tmax.max(a[pospv2 + k * lda].abs());
            }
            for kk in aposj..pospv2 {
                if kk != offdag {
                    tmax = tmax.max(a[kk].abs());
                }
            }
        }
        tmax = tmax.max(seuil * uulocm1);
        let detpiv = a[pospv1] * a[pospv2] - a[offdag] * a[offdag];
        let absdetpiv = detpiv.abs();
        if (a[pospv2].abs() * rmax + amax * tmax) * uu > absdetpiv || absdetpiv == 0.0 {
            continue;
        }
        if (a[pospv1].abs() * tmax + amax * rmax) * uu > absdetpiv || absdetpiv == 0.0 {
            continue;
        }
        pivsiz = 2;
        if detpiv < 0.0 {
            st.nneg += 1;
        } else if a[pospv2] < 0.0 {
            st.nneg += 2;
        }
        found = Some((ipiv, jmax, detpiv));
        break 'search;
    }
    match found {
        Some((ipiv, jmax, detpiv)) => {
            // label 415
            if K206 >= 1 {
                st.inextpiv = (npivp1 + pivsiz).max(ipiv + 1);
            }
            for k in 1..=pivsiz {
                let lpiv = if pivsiz == 2 {
                    if k == 1 {
                        ipiv.min(jmax)
                    } else {
                        ipiv.max(jmax)
                    }
                } else {
                    ipiv
                };
                if lpiv != npivp1 {
                    swap_ldlt(a, cols, npivp1, lpiv, nfront, lda);
                }
                npivp1 += 1;
            }
            if pivsiz == 2 {
                a[(lda + 1) * npiv + 1] = detpiv;
            }
        }
        None => {
            // label 460 after the loop
            if K206 >= 1 {
                st.inextpiv = iend_block + 1;
            }
            st.inopv = if iend_block == nass { 1 } else { 2 };
        }
    }
    st.is_maxfromm_avail = false;
    Ok(pivsiz)
}

/// DMUMPS_SWAP_LDLT with LEVEL=1, PARPIV=0.
fn swap_ldlt(a: &mut [f64], cols: &mut [i32], npivp1: usize, ipiv: usize, lastrow2swap: usize, lda: usize) {
    let apos = lda * (ipiv - 1) + (npivp1 - 1);
    let idiag = apos + (ipiv - npivp1);
    cols.swap(npivp1, ipiv);
    // column NPIVP1 rows 1..NPIVP1-1 <-> column IPIV rows 1..NPIVP1-1
    for r in 0..npivp1 - 1 {
        a.swap((npivp1 - 1) * lda + r, (ipiv - 1) * lda + r);
    }
    // row NPIVP1 columns NPIVP1+1..IPIV-1 <-> column IPIV rows NPIVP1+1..IPIV-1
    let x0 = npivp1 * lda + (npivp1 - 1);
    for q in 0..ipiv.saturating_sub(npivp1 + 1) {
        a.swap(x0 + q * lda, apos + 1 + q);
    }
    let dpos = (npivp1 - 1) * lda + (npivp1 - 1);
    a.swap(idiag, dpos);
    if lastrow2swap > ipiv {
        for q in 0..lastrow2swap - ipiv {
            a.swap(apos + lda + q * lda, idiag + lda + q * lda);
        }
    }
}

/// DMUMPS_FAC_MQ_LDLT (non-VE branch, NVSCHUR_K253 = 0, PARPIV_T1 = 0). Returns IFINB.
#[allow(clippy::too_many_arguments)]
fn fac_mq_ldlt(a: &mut [f64], nfront: usize, nass: usize, npiv: usize, iend_block: usize, pivsiz: usize, last_row: usize, is_max_useful: bool, st: &mut PivState) -> i32 {
    let lda = nfront;
    let npiv_new = npiv + pivsiz;
    let mut ifinb = 0;
    st.is_maxfromm_avail = false;
    let ncb1 = last_row - iend_block;
    let nel2 = iend_block - npiv_new;
    if nel2 == 0 {
        ifinb = if iend_block == nass { -1 } else { 1 };
    }
    st.maxfromm = 0.0;
    if pivsiz == 1 {
        let apos = npiv * (nfront + 1);
        let valpiv = 1.0 / a[apos];
        let lpos = apos + lda;
        // The pivot column (APOS..) lies before every updated column (K1POS..), so the
        // two can be borrowed separately; the arithmetic is unchanged.
        if nel2 > 0 {
            if is_max_useful {
                st.is_maxfromm_avail = true;
            }
            for i in 1..=nel2 {
                let k1 = lpos + (i - 1) * lda;
                let (lo, hi) = a.split_at_mut(k1);
                let piv = &mut lo[apos..apos + i + 1];
                piv[i] = hi[0];
                hi[0] *= valpiv;
                let m = hi[0];
                let dst = &mut hi[1..=i];
                let src = &piv[1..=i];
                if is_max_useful {
                    dst[0] -= m * src[0];
                    st.maxfromm = st.maxfromm.max(dst[0].abs());
                    for jj in 1..i {
                        dst[jj] -= m * src[jj];
                    }
                } else {
                    for jj in 0..i {
                        dst[jj] -= m * src[jj];
                    }
                }
            }
        }
        if ncb1 > 0 {
            let mut mtmp = 0.0f64;
            for i in nel2 + 1..=nel2 + ncb1 {
                let k1 = lpos + (i - 1) * lda;
                let (lo, hi) = a.split_at_mut(k1);
                lo[apos + i] = hi[0];
                hi[0] *= valpiv;
                if nel2 > 0 {
                    let m = hi[0];
                    let dst = &mut hi[1..=nel2];
                    let src = &lo[apos + 1..=apos + nel2];
                    if is_max_useful {
                        dst[0] -= m * src[0];
                        mtmp = mtmp.max(dst[0].abs());
                        for jj in 1..nel2 {
                            dst[jj] -= m * src[jj];
                        }
                    } else {
                        for jj in 0..nel2 {
                            dst[jj] -= m * src[jj];
                        }
                    }
                }
            }
            if is_max_useful {
                st.maxfromm = st.maxfromm.max(mtmp);
            }
        }
    } else {
        let pospv1 = npiv * (nfront + 1);
        let pospv2 = pospv1 + nfront + 1;
        let offdag_old = pospv2 - 1;
        let offdag = pospv1 + 1;
        let swop = a[pospv2];
        let detpiv = a[offdag];
        let a22 = a[pospv1] / detpiv;
        let a11 = swop / detpiv;
        let a12 = -a[offdag_old] / detpiv;
        a[offdag] = a[offdag_old];
        a[offdag_old] = 0.0;
        let mut jj = pospv2 + nfront - 1;
        let mut ibeg = jj + 2;
        let mut iend = ibeg;
        for j2 in 1..=nel2 {
            let (k1, k2) = (jj, jj + 1);
            let mult1 = -(a11 * a[k1] + a12 * a[k2]);
            let mult2 = -(a12 * a[k1] + a22 * a[k2]);
            a[pospv1 + 2 + (j2 - 1)] = a[k1];
            a[pospv2 + 1 + (j2 - 1)] = a[k2];
            {
                let (lo, hi) = a.split_at_mut(ibeg);
                let c1 = &lo[pospv1 + 2..pospv1 + 2 + (iend - ibeg + 1)];
                let c2 = &lo[pospv2 + 1..pospv2 + 1 + (iend - ibeg + 1)];
                for (q, d) in hi[..=iend - ibeg].iter_mut().enumerate() {
                    *d += mult1 * c1[q] + mult2 * c2[q];
                }
            }
            a[jj] = -mult1;
            a[jj + 1] = -mult2;
            ibeg += nfront;
            iend += nfront + 1;
            jj += nfront;
        }
        iend -= 1;
        for j2 in 1..=last_row - iend_block {
            let row_shift = (j2 - 1) * nfront;
            let jj_loc = jj + row_shift;
            let ibeg_loc = ibeg + row_shift;
            let iend_loc = iend + row_shift;
            let (k1, k2) = (jj_loc, jj_loc + 1);
            let mult1 = -(a11 * a[k1] + a12 * a[k2]);
            let mult2 = -(a12 * a[k1] + a22 * a[k2]);
            a[pospv1 + 2 + nel2 + (j2 - 1)] = a[k1];
            a[pospv2 + 1 + nel2 + (j2 - 1)] = a[k2];
            if iend_loc >= ibeg_loc {
                let len = iend_loc - ibeg_loc + 1;
                let (lo, hi) = a.split_at_mut(ibeg_loc);
                let c1 = &lo[pospv1 + 2..pospv1 + 2 + len];
                let c2 = &lo[pospv2 + 1..pospv2 + 1 + len];
                for (q, d) in hi[..len].iter_mut().enumerate() {
                    *d += mult1 * c1[q] + mult2 * c2[q];
                }
            }
            a[jj_loc] = -mult1;
            a[jj_loc + 1] = -mult2;
        }
    }
    ifinb
}

/// C(i,j) -= sum_k U(i,k) L(k,j) for the upper triangle i <= j (DGEMMT 'U','N','N',
/// ALPHA=-1, BETA=1) on column-major blocks inside the front.
#[inline]
fn gemmt_upper_sub(a: &mut [f64], lda: usize, n: usize, kdim: usize, upos: usize, lpos: usize, cpos: usize) {
    // U columns (the pivots) precede every C column, and L(.,j) sits above C(.,j)
    for j in 0..n {
        let ccol = cpos + j * lda;
        let (lo, hi) = a.split_at_mut(ccol);
        let c = &mut hi[..=j];
        let lcol = &lo[lpos + j * lda..lpos + j * lda + kdim];
        for k in 0..kdim {
            let l = lcol[k];
            if l == 0.0 {
                continue;
            }
            let u = &lo[upos + k * lda..upos + k * lda + j + 1];
            for i in 0..=j {
                c[i] -= u[i] * l;
            }
        }
    }
}

/// C(m x n) -= U(m x k) L(k x n) (DGEMM 'N','N', ALPHA=-1, BETA=1).
#[inline]
#[allow(clippy::too_many_arguments)]
fn gemm_sub(a: &mut [f64], lda: usize, m: usize, n: usize, kdim: usize, upos: usize, lpos: usize, cpos: usize) {
    for j in 0..n {
        let ccol = cpos + j * lda;
        let (lo, hi) = a.split_at_mut(ccol);
        let c = &mut hi[..m];
        let lcol = &lo[lpos + j * lda..lpos + j * lda + kdim];
        for k in 0..kdim {
            let l = lcol[k];
            if l == 0.0 {
                continue;
            }
            let u = &lo[upos + k * lda..upos + k * lda + m];
            for i in 0..m {
                c[i] -= u[i] * l;
            }
        }
    }
}

/// DMUMPS_FAC_SQ_LDLT with CALL_TRSM=.FALSE., CALL_GEMM=.TRUE. and GEMMT available.
fn fac_sq_ldlt(a: &mut [f64], lda: usize, ibeg_block: usize, iend_block: usize, npiv: usize, last_col_gemm: usize, last_row_gemm: usize) {
    let nel1 = last_col_gemm - iend_block;
    let npiv_block = npiv + 1 - ibeg_block;
    if npiv_block == 0 || nel1 == 0 {
        return;
    }
    let lpos = lda * iend_block + (ibeg_block - 1);
    let upos = lda * (ibeg_block - 1) + iend_block;
    let apos = lda * iend_block + iend_block;
    gemmt_upper_sub(a, lda, nel1, npiv_block, upos, lpos, apos);
    let lpos = last_col_gemm * lda + (ibeg_block - 1);
    let upos = (ibeg_block - 1) * lda + iend_block;
    let apos = last_col_gemm * lda + iend_block;
    if last_row_gemm > last_col_gemm {
        gemm_sub(a, lda, nel1, last_row_gemm - last_col_gemm, npiv_block, upos, lpos, apos);
    }
}

/// DMUMPS_FAC_T_LDLT with POSTPONE_COL_UPDATE=.FALSE. (PIVOT_OPTION=3), ETATASS=0, GEMMT.
fn fac_t_ldlt(a: &mut [f64], nfront: usize, nass: usize, npiv: usize) {
    let lda = nfront;
    if nfront > nass && npiv > 0 {
        let lpos = nass * lda;
        let upos = nass;
        let apos = nass * lda + nass;
        gemmt_upper_sub(a, lda, nfront - nass, npiv, upos, lpos, apos);
    }
}

/// JOB=3 for one right-hand side, in place (0-based `rhs` of length N).
pub fn solve(f: &Factors, sca: &[f64], rhs: &mut [f64]) {
    let n = rhs.len();
    let mut w = vec![0.0f64; n + 1];
    for i in 1..=n {
        w[i] = rhs[i - 1] * sca[i];
    }
    let mut y: Vec<f64> = Vec::new();
    // forward: U^T y = w on each front, then update the CB rows
    for nd in &f.nodes {
        let np = nd.npiv;
        if np == 0 {
            continue;
        }
        let vars = &f.vars[nd.voff..nd.voff + nd.nfront + 1];
        let u = &f.u[nd.uoff..nd.uoff + np * nd.nfront];
        y.clear();
        y.extend((1..=np).map(|k| w[vars[k] as usize]));
        for k in 0..np {
            let col = &u[k * np..k * np + np];
            let mut s = y[k];
            for j in 0..k {
                s -= col[j] * y[j];
            }
            y[k] = s;
        }
        for c in np + 1..=nd.nfront {
            let col = &u[(c - 1) * np..c * np];
            let mut s = 0.0;
            for k in 0..np {
                s += col[k] * y[k];
            }
            w[vars[c] as usize] -= s;
        }
        for k in 0..np {
            w[vars[k + 1] as usize] = y[k];
        }
    }
    // diagonal (DMUMPS_SOL_LD_AND_RELOAD)
    for nd in &f.nodes {
        let np = nd.npiv;
        let vars = &f.vars[nd.voff..nd.voff + nd.nfront + 1];
        let two = &f.two[nd.voff..nd.voff + nd.nfront + 1];
        let u = &f.u[nd.uoff..nd.uoff + np * nd.nfront];
        let mut k = 1;
        while k <= np {
            let d = |r: usize, c: usize| u[(c - 1) * np + (r - 1)];
            if two[k] {
                let a11 = d(k, k);
                let a22 = d(k + 1, k + 1);
                let a12 = d(k + 1, k);
                let detpiv = a11 * a22 - a12 * a12;
                let b22 = a11 / detpiv;
                let b11 = a22 / detpiv;
                let b12 = -a12 / detpiv;
                let (v1, v2) = (vars[k] as usize, vars[k + 1] as usize);
                let (w1, w2) = (w[v1], w[v2]);
                w[v1] = w1 * b11 + w2 * b12;
                w[v2] = w1 * b12 + w2 * b22;
                k += 2;
            } else {
                let v = vars[k] as usize;
                let valpiv = 1.0 / d(k, k);
                w[v] *= valpiv;
                k += 1;
            }
        }
    }
    // backward: x_piv = y - U12 x_cb, then U11 x = .
    for nd in f.nodes.iter().rev() {
        let np = nd.npiv;
        if np == 0 {
            continue;
        }
        let vars = &f.vars[nd.voff..nd.voff + nd.nfront + 1];
        let u = &f.u[nd.uoff..nd.uoff + np * nd.nfront];
        y.clear();
        y.extend((1..=np).map(|k| w[vars[k] as usize]));
        for c in np + 1..=nd.nfront {
            let col = &u[(c - 1) * np..c * np];
            let xc = w[vars[c] as usize];
            if xc != 0.0 {
                for k in 0..np {
                    y[k] -= col[k] * xc;
                }
            }
        }
        for k in (0..np).rev() {
            let xk = y[k];
            if xk != 0.0 {
                let col = &u[k * np..k * np + np];
                for i in 0..k {
                    y[i] -= xk * col[i];
                }
            }
        }
        for k in 0..np {
            w[vars[k + 1] as usize] = y[k];
        }
    }
    for i in 1..=n {
        rhs[i - 1] = w[i] * sca[i];
    }
}
