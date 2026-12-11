//! Minimal FFI to IPOPT's C interface (IpStdCInterface.h, IPOPT 3.14, double / 32-bit index).
#![allow(non_camel_case_types)]
use std::os::raw::{c_char, c_int, c_void};

pub type ipindex = c_int;
pub type ipnumber = f64;
pub type UserDataPtr = *mut c_void;

#[repr(C)]
pub struct IpoptProblemInfo {
    _private: [u8; 0],
}
pub type IpoptProblem = *mut IpoptProblemInfo;

pub type EvalF = extern "C" fn(ipindex, *mut ipnumber, bool, *mut ipnumber, UserDataPtr) -> bool;
pub type EvalGradF =
    extern "C" fn(ipindex, *mut ipnumber, bool, *mut ipnumber, UserDataPtr) -> bool;
pub type EvalG =
    extern "C" fn(ipindex, *mut ipnumber, bool, ipindex, *mut ipnumber, UserDataPtr) -> bool;
pub type EvalJacG = extern "C" fn(
    ipindex,
    *mut ipnumber,
    bool,
    ipindex,
    ipindex,
    *mut ipindex,
    *mut ipindex,
    *mut ipnumber,
    UserDataPtr,
) -> bool;
pub type EvalH = extern "C" fn(
    ipindex,
    *mut ipnumber,
    bool,
    ipnumber,
    ipindex,
    *mut ipnumber,
    bool,
    ipindex,
    *mut ipindex,
    *mut ipindex,
    *mut ipnumber,
    UserDataPtr,
) -> bool;
pub type IntermediateCb = extern "C" fn(
    ipindex,
    ipindex,
    ipnumber,
    ipnumber,
    ipnumber,
    ipnumber,
    ipnumber,
    ipnumber,
    ipnumber,
    ipnumber,
    ipindex,
    UserDataPtr,
) -> bool;

// ApplicationReturnStatus (IpReturnCodes_inc.h)
pub const SOLVE_SUCCEEDED: c_int = 0;
pub const SOLVED_TO_ACCEPTABLE_LEVEL: c_int = 1;
pub const FEASIBLE_POINT_FOUND: c_int = 6;

extern "C" {
    pub fn CreateIpoptProblem(
        n: ipindex,
        x_L: *mut ipnumber,
        x_U: *mut ipnumber,
        m: ipindex,
        g_L: *mut ipnumber,
        g_U: *mut ipnumber,
        nele_jac: ipindex,
        nele_hess: ipindex,
        index_style: ipindex,
        eval_f: EvalF,
        eval_g: EvalG,
        eval_grad_f: EvalGradF,
        eval_jac_g: EvalJacG,
        eval_h: EvalH,
    ) -> IpoptProblem;
    pub fn FreeIpoptProblem(p: IpoptProblem);
    pub fn AddIpoptStrOption(p: IpoptProblem, keyword: *const c_char, val: *const c_char) -> bool;
    pub fn AddIpoptNumOption(p: IpoptProblem, keyword: *const c_char, val: ipnumber) -> bool;
    pub fn AddIpoptIntOption(p: IpoptProblem, keyword: *const c_char, val: ipindex) -> bool;
    pub fn SetIntermediateCallback(p: IpoptProblem, cb: IntermediateCb) -> bool;
    pub fn IpoptSolve(
        p: IpoptProblem,
        x: *mut ipnumber,
        g: *mut ipnumber,
        obj_val: *mut ipnumber,
        mult_g: *mut ipnumber,
        mult_x_L: *mut ipnumber,
        mult_x_U: *mut ipnumber,
        user_data: UserDataPtr,
    ) -> c_int;
}

/// CasADi's ipopt plugin reports success for these return codes (ipopt_interface.cpp).
pub fn casadi_success(status: c_int) -> bool {
    status == SOLVE_SUCCEEDED
        || status == SOLVED_TO_ACCEPTABLE_LEVEL
        || status == FEASIBLE_POINT_FOUND
}
