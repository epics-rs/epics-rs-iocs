//! The part of the Andor SDK3 `atcore.h` this driver calls, declared by hand.
#![allow(non_camel_case_types)]

use std::os::raw::{c_int, c_uint, c_void};

pub type AT_H = c_int;
pub type AT_BOOL = c_int;
pub type AT_64 = i64;
pub type AT_U8 = u8;
#[cfg(windows)]
pub type AT_WC = u16;
#[cfg(not(windows))]
pub type AT_WC = i32;

pub const AT_SUCCESS: c_int = 0;
pub const AT_HANDLE_SYSTEM: AT_H = 1;
pub const AT_CALLBACK_SUCCESS: c_int = 0;

pub type FeatureCallback =
    unsafe extern "system" fn(hndl: AT_H, feature: *const AT_WC, context: *mut c_void) -> c_int;

unsafe extern "system" {
    pub fn AT_InitialiseLibrary() -> c_int;
    pub fn AT_FinaliseLibrary() -> c_int;

    pub fn AT_Open(camera_index: c_int, hndl: *mut AT_H) -> c_int;
    pub fn AT_Close(hndl: AT_H) -> c_int;

    pub fn AT_RegisterFeatureCallback(
        hndl: AT_H,
        feature: *const AT_WC,
        callback: FeatureCallback,
        context: *mut c_void,
    ) -> c_int;
    pub fn AT_UnregisterFeatureCallback(
        hndl: AT_H,
        feature: *const AT_WC,
        callback: FeatureCallback,
        context: *mut c_void,
    ) -> c_int;

    pub fn AT_IsImplemented(hndl: AT_H, feature: *const AT_WC, implemented: *mut AT_BOOL) -> c_int;

    pub fn AT_SetInt(hndl: AT_H, feature: *const AT_WC, value: AT_64) -> c_int;
    pub fn AT_GetInt(hndl: AT_H, feature: *const AT_WC, value: *mut AT_64) -> c_int;
    pub fn AT_GetIntMax(hndl: AT_H, feature: *const AT_WC, value: *mut AT_64) -> c_int;
    pub fn AT_GetIntMin(hndl: AT_H, feature: *const AT_WC, value: *mut AT_64) -> c_int;

    pub fn AT_SetFloat(hndl: AT_H, feature: *const AT_WC, value: f64) -> c_int;
    pub fn AT_GetFloat(hndl: AT_H, feature: *const AT_WC, value: *mut f64) -> c_int;
    pub fn AT_GetFloatMax(hndl: AT_H, feature: *const AT_WC, value: *mut f64) -> c_int;
    pub fn AT_GetFloatMin(hndl: AT_H, feature: *const AT_WC, value: *mut f64) -> c_int;

    pub fn AT_SetBool(hndl: AT_H, feature: *const AT_WC, value: AT_BOOL) -> c_int;
    pub fn AT_GetBool(hndl: AT_H, feature: *const AT_WC, value: *mut AT_BOOL) -> c_int;

    pub fn AT_SetEnumIndex(hndl: AT_H, feature: *const AT_WC, value: c_int) -> c_int;
    pub fn AT_GetEnumIndex(hndl: AT_H, feature: *const AT_WC, value: *mut c_int) -> c_int;
    pub fn AT_GetEnumCount(hndl: AT_H, feature: *const AT_WC, count: *mut c_int) -> c_int;
    pub fn AT_IsEnumIndexAvailable(
        hndl: AT_H,
        feature: *const AT_WC,
        index: c_int,
        available: *mut AT_BOOL,
    ) -> c_int;
    pub fn AT_IsEnumIndexImplemented(
        hndl: AT_H,
        feature: *const AT_WC,
        index: c_int,
        implemented: *mut AT_BOOL,
    ) -> c_int;
    pub fn AT_GetEnumStringByIndex(
        hndl: AT_H,
        feature: *const AT_WC,
        index: c_int,
        string: *mut AT_WC,
        length: c_int,
    ) -> c_int;

    pub fn AT_Command(hndl: AT_H, feature: *const AT_WC) -> c_int;

    pub fn AT_GetString(
        hndl: AT_H,
        feature: *const AT_WC,
        string: *mut AT_WC,
        length: c_int,
    ) -> c_int;
    pub fn AT_GetStringMaxLength(hndl: AT_H, feature: *const AT_WC, length: *mut c_int) -> c_int;

    pub fn AT_QueueBuffer(hndl: AT_H, ptr: *mut AT_U8, size: c_int) -> c_int;
    pub fn AT_WaitBuffer(
        hndl: AT_H,
        ptr: *mut *mut AT_U8,
        size: *mut c_int,
        timeout: c_uint,
    ) -> c_int;
    pub fn AT_Flush(hndl: AT_H) -> c_int;
}
