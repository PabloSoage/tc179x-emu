//! Shared C99 ABI definitions and dynamic `.so` loader for `tc179x-aot`.

use std::ffi::{CString, c_void};
use std::path::Path;
use tricore::Cpu;

/// Exit reasons written by generated C code into `AotHost::exit_reason`.
pub const EXIT_BUDGET: u32 = 0;
pub const EXIT_INTERP: u32 = 1;
pub const EXIT_DISPATCH: u32 = 2;
pub const EXIT_PSPR_VALIDATE: u32 = 3;

/// Return codes from `aot_pcp_step`.
pub const PCP_RES_IDLE: u32 = 0;
pub const PCP_RES_RAN: u32 = 1;
pub const PCP_RES_EXIT: u32 = 2;
pub const PCP_RES_ERROR: u32 = 3;
pub const PCP_RES_FALLBACK: u32 = 4;
pub const PCP_RES_STALL: u32 = 5;

/// Direct-mapped PC -> AOT region function entry.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct AotSlot {
    pub tag_pc: u64,
    pub func: *const c_void,
}

impl Default for AotSlot {
    fn default() -> Self {
        Self {
            tag_pc: u64::MAX,
            func: std::ptr::null(),
        }
    }
}

/// Host state & slow-bus callbacks passed to generated AOT C functions.
#[repr(C)]
pub struct AotHost {
    pub machine: *mut c_void,
    pub read_ptrs: *const usize,
    pub write_ptrs: *const usize,
    pub flash: *const u8,
    pub dspr: *mut u8,
    pub pspr: *mut u8,
    pub pram: *mut u8,
    pub cmem: *mut u8,
    pub pspr_code_lines: *const u8,
    pub pspr_line_valid: *const u8,
    pub exit_reason: u32,
    pub _pad0: u32,
    pub initial_budget: u64,
    pub base_now: u64,
    pub ie_reset_now: u64,
    pub fn_table: *const AotSlot,
    pub fn_table_mask: u32,
    pub _pad1: u32,
    pub sync_now: extern "C" fn(*mut c_void, u64, u32),
    pub read8_slow: extern "C" fn(*mut c_void, u32) -> u8,
    pub read16_slow: extern "C" fn(*mut c_void, u32) -> u16,
    pub read32_slow: extern "C" fn(*mut c_void, u32) -> u32,
    pub write8_slow: extern "C" fn(*mut c_void, u32, u8),
    pub write16_slow: extern "C" fn(*mut c_void, u32, u16),
    pub write32_slow: extern "C" fn(*mut c_void, u32, u32),
}

/// C-compatible PCP state passed to `aot_pcp_step`.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct AotPcpState {
    pub r: [u32; 8],
    pub pc: u16,
    pub channel: u8,
    pub active: u8,
    pub cppn: u8,
    pub cfg_context: u8,
    pub cfg_restart: u8,
    pub _pad: u8,
    pub executed: u64,
    pub stall_added: u64,
    pub post_valid: u8,
    pub post_srpn: u8,
    pub post_tos: u8,
    pub fault_kind: u8,
    pub fault_pc: u16,
    pub fault_opcode: u16,
}

pub type AotTricoreRunFn = unsafe extern "C" fn(*mut Cpu, *mut AotHost, u64) -> u64;
pub type AotPcpStepFn = unsafe extern "C" fn(*mut AotPcpState, *mut AotHost) -> u32;
pub type AotPtrFn = unsafe extern "C" fn() -> *const u8;
pub type AotLenFn = unsafe extern "C" fn() -> u32;
pub type AotInitTableFn = unsafe extern "C" fn(*mut AotSlot, u32);

/// Loaded native `.so` AOT artifact.
pub struct AotLibrary {
    #[cfg(unix)]
    handle: *mut c_void,
    pub tricore_run: AotTricoreRunFn,
    pub pcp_step: AotPcpStepFn,
    pub init_fn_table: AotInitTableFn,
    pub pspr_snapshot: *const u8,
    pub pspr_code_lines: *const u8,
    pub cmem_snapshot: *const u8,
    pub cmem_used_len: u32,
}

#[cfg(unix)]
mod dl {
    use std::ffi::{c_char, c_int, c_void};
    pub const RTLD_NOW: c_int = 2;
    unsafe extern "C" {
        pub fn dlopen(filename: *const c_char, flags: c_int) -> *mut c_void;
        pub fn dlsym(handle: *mut c_void, symbol: *const c_char) -> *mut c_void;
        pub fn dlclose(handle: *mut c_void) -> c_int;
        pub fn dlerror() -> *const c_char;
    }
}

impl AotLibrary {
    #[cfg(unix)]
    pub fn load(path: &Path) -> Result<Self, String> {
        use std::ffi::CStr;
        let abs = if path.is_absolute() {
            path.to_path_buf()
        } else {
            std::env::current_dir()
                .map_err(|e| e.to_string())?
                .join(path)
        };
        let cpath = CString::new(abs.to_string_lossy().as_bytes())
            .map_err(|_| "invalid path containing NUL".to_string())?;
        let handle = unsafe { dl::dlopen(cpath.as_ptr(), dl::RTLD_NOW) };
        if handle.is_null() {
            let err = unsafe {
                let p = dl::dlerror();
                if p.is_null() {
                    "unknown dlopen error".to_string()
                } else {
                    CStr::from_ptr(p).to_string_lossy().into_owned()
                }
            };
            return Err(format!("dlopen({}) failed: {err}", abs.display()));
        }

        unsafe fn sym(handle: *mut c_void, name: &str) -> Result<*mut c_void, String> {
            let cname = CString::new(name).unwrap();
            let p = unsafe { dl::dlsym(handle, cname.as_ptr()) };
            if p.is_null() {
                return Err(format!("missing symbol {name} in AOT library"));
            }
            Ok(p)
        }

        unsafe {
            let tricore_run: AotTricoreRunFn =
                std::mem::transmute(sym(handle, "aot_tricore_run")?);
            let pcp_step: AotPcpStepFn = std::mem::transmute(sym(handle, "aot_pcp_step")?);
            let init_fn_table: AotInitTableFn =
                std::mem::transmute(sym(handle, "aot_init_fn_table")?);
            let get_pspr_snap: AotPtrFn =
                std::mem::transmute(sym(handle, "aot_pspr_snapshot")?);
            let get_pspr_lines: AotPtrFn =
                std::mem::transmute(sym(handle, "aot_pspr_code_lines")?);
            let get_cmem_snap: AotPtrFn =
                std::mem::transmute(sym(handle, "aot_cmem_snapshot")?);
            let get_cmem_len: AotLenFn = std::mem::transmute(sym(handle, "aot_cmem_used_len")?);

            Ok(Self {
                handle,
                tricore_run,
                pcp_step,
                init_fn_table,
                pspr_snapshot: get_pspr_snap(),
                pspr_code_lines: get_pspr_lines(),
                cmem_snapshot: get_cmem_snap(),
                cmem_used_len: get_cmem_len(),
            })
        }
    }

    #[cfg(not(unix))]
    pub fn load(path: &Path) -> Result<Self, String> {
        Err(format!(
            "AOT .so loading requires Unix/WSL (attempted {})",
            path.display()
        ))
    }
}

#[cfg(unix)]
impl Drop for AotLibrary {
    fn drop(&mut self) {
        if !self.handle.is_null() {
            unsafe {
                dl::dlclose(self.handle);
            }
        }
    }
}
