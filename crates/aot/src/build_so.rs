//! Parallel C99 shard compilation and linking of the native library with `clang`.

use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::{Arc, Mutex};
use std::time::Instant;

use crate::discover::Discovery;
use crate::{emit_pcp, emit_tricore};

/// The `clang` to use: `TC179X_CLANG`, else the one on `PATH`, else (Windows) the default
/// LLVM install.
pub fn clang() -> PathBuf {
    if let Some(p) = std::env::var_os("TC179X_CLANG") {
        return PathBuf::from(p);
    }
    let exe = if cfg!(windows) { "clang.exe" } else { "clang" };
    if let Some(path) = std::env::var_os("PATH") {
        for dir in std::env::split_paths(&path) {
            let c = dir.join(exe);
            if c.is_file() {
                return c;
            }
        }
    }
    let llvm = PathBuf::from(r"C:\Program Files\LLVM\bin\clang.exe");
    if cfg!(windows) && llvm.is_file() {
        return llvm;
    }
    PathBuf::from(exe)
}

/// Flags for compiling one translation unit of the generated code.
fn cc_flags() -> Vec<&'static str> {
    let mut f = vec![
        "-O2",
        "-march=native",
        "-std=c11",
        "-Wno-unused-label",
        "-Wno-unused-variable",
        // A variable read in its own initialiser is undefined behaviour that clang may
        // compile into anything: refuse it.
        "-Werror=uninitialized",
    ];
    if !cfg!(windows) {
        f.push("-fPIC");
    }
    f
}

/// Generate the C for `d`, compile it and link it into the library `out_so`.
pub fn build_shared_library(d: &Discovery, rom_hash: u64, out_so: &Path) -> Result<(), String> {
    let t0 = Instant::now();
    let cc = clang();
    let pid = std::process::id();
    let work_dir = std::env::temp_dir().join(format!("tc179x_aot_{pid}"));
    if work_dir.exists() {
        let _ = std::fs::remove_dir_all(&work_dir);
    }
    std::fs::create_dir_all(&work_dir).map_err(|e| format!("mkdir {}: {e}", work_dir.display()))?;

    let common_h = emit_tricore::emit_common_h(d);
    std::fs::write(work_dir.join("common.h"), &common_h).map_err(|e| e.to_string())?;

    let mut c_files = Vec::new();

    let pcp_c = emit_pcp::emit_pcp_c(d);
    std::fs::write(work_dir.join("pcp_cmem.c"), &pcp_c).map_err(|e| e.to_string())?;
    c_files.push("pcp_cmem.c".to_string());

    let num_shards = 32.min(d.regions.len().max(1));
    let (shards, resumes) = emit_tricore::emit_tricore_shards(d, num_shards);
    for (name, code) in shards {
        std::fs::write(work_dir.join(&name), &code).map_err(|e| e.to_string())?;
        c_files.push(name);
    }
    let dispatch_c = emit_tricore::emit_dispatch_c(d, rom_hash, &resumes);
    std::fs::write(work_dir.join("dispatch.c"), &dispatch_c).map_err(|e| e.to_string())?;
    c_files.push("dispatch.c".to_string());
    eprintln!(
        "aot compile: {} resume point(s) after exits to the interpreter",
        resumes.len()
    );

    let gen_ms = t0.elapsed().as_millis();
    let t_cc = Instant::now();

    let jobs = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(8)
        .min(c_files.len());
    let queue = Arc::new(Mutex::new(c_files.clone()));
    let err_slot = Arc::new(Mutex::new(None::<String>));

    let mut handles = Vec::with_capacity(jobs);
    for _ in 0..jobs {
        let q = Arc::clone(&queue);
        let es = Arc::clone(&err_slot);
        let wd = work_dir.clone();
        let cc = cc.clone();
        handles.push(std::thread::spawn(move || {
            loop {
                if es.lock().unwrap().is_some() {
                    break;
                }
                let next = q.lock().unwrap().pop();
                let Some(cfile) = next else { break };
                let ofile = cfile.strip_suffix(".c").unwrap().to_string() + ".o";
                let out = Command::new(&cc)
                    .current_dir(&wd)
                    .args(cc_flags())
                    .args(["-c", &cfile, "-o", &ofile])
                    .output();
                match out {
                    Ok(o) if o.status.success() => {}
                    Ok(o) => {
                        let msg = format!(
                            "clang failed on {cfile}:\n{}",
                            String::from_utf8_lossy(&o.stderr)
                        );
                        *es.lock().unwrap() = Some(msg);
                        break;
                    }
                    Err(e) => {
                        *es.lock().unwrap() = Some(format!("failed to run {}: {e}", cc.display()));
                        break;
                    }
                }
            }
        }));
    }
    for h in handles {
        let _ = h.join();
    }
    if let Some(err) = err_slot.lock().unwrap().take() {
        return Err(err);
    }

    let o_files: Vec<String> = c_files
        .iter()
        .map(|c| c.strip_suffix(".c").unwrap().to_string() + ".o")
        .collect();
    if let Some(parent) = out_so.parent()
        && !parent.as_os_str().is_empty()
    {
        std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
    }
    let abs_out = if out_so.is_absolute() {
        out_so.to_path_buf()
    } else {
        std::env::current_dir()
            .map_err(|e| e.to_string())?
            .join(out_so)
    };
    let mut link_cmd = Command::new(&cc);
    link_cmd
        .current_dir(&work_dir)
        .args(["-shared", "-O2", "-march=native"]);
    if cfg!(windows) {
        link_cmd.arg("-fuse-ld=lld");
    }
    link_cmd.arg("-o").arg(&abs_out).args(&o_files);
    let link_out = link_cmd
        .output()
        .map_err(|e| format!("failed to spawn clang linker: {e}"))?;
    if !link_out.status.success() {
        return Err(format!(
            "clang link failed:\n{}",
            String::from_utf8_lossy(&link_out.stderr)
        ));
    }

    let cc_ms = t_cc.elapsed().as_millis();
    if std::env::var_os("TC179X_AOT_KEEP").is_some() {
        eprintln!("aot compile: generated C kept in {}", work_dir.display());
    } else {
        let _ = std::fs::remove_dir_all(&work_dir);
    }

    eprintln!(
        "aot compile: {} TriCore regions ({} blocks), {} PCP PCs | codegen {} ms, clang ({} threads) {} ms -> {}",
        d.regions.len(),
        d.blocks.len(),
        d.pcp_pcs.len(),
        gen_ms,
        jobs,
        cc_ms,
        abs_out.display()
    );
    Ok(())
}
