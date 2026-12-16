//! Diagnostics: console error reporting that works on every target.
//!
//! Native targets print to stderr; WASM prints to the browser console
//! (`console.error` / `console.warn`) via a wasm-bindgen import, because
//! std's stderr is a no-op on `wasm32-unknown-unknown` — without this, a
//! failure in the web build would be completely silent.
//!
//! [`install_panic_hook`] is the safety net for every panic that was not
//! reworked into a graceful error (index-out-of-bounds, arithmetic overflow,
//! slice panics, panics inside dependencies): it prints the panic message
//! and source location to the console before the panic unwinds/aborts, so a
//! crash always leaves a helpful, actionable message behind.

/// Print an error message to the console (stderr natively, browser console
/// on WASM).
pub fn error(msg: &str) {
    platform::error(msg);
}

/// Print a warning message to the console (stderr natively, browser console
/// on WASM).
pub fn warn(msg: &str) {
    platform::warn(msg);
}

/// Install a panic hook that reports every panic to the console with its
/// source location before the default unwind/abort behavior continues.
///
/// Call once at program start (done in `main`, `app::run` and `mapstool`).
/// Installing again simply replaces the previous hook, so calling it more
/// than once is harmless.
pub fn install_panic_hook() {
    std::panic::set_hook(Box::new(|info| {
        let location = info
            .location()
            .map(|l| format!("{}:{}", l.file(), l.line()))
            .unwrap_or_else(|| "unknown location".to_string());
        let payload = info
            .payload()
            .downcast_ref::<&str>()
            .map(|s| s.to_string())
            .or_else(|| info.payload().downcast_ref::<String>().cloned())
            .unwrap_or_else(|| "non-string panic payload".to_string());
        error(&format!(
            "internal error: panic at {location}: {payload}\n\
             this is a bug in maps, not in your data — please report it \
             (include the message above and the .osm.pbf file if possible)"
        ));
    }));
}

#[cfg(not(target_arch = "wasm32"))]
mod platform {
    pub fn error(msg: &str) {
        eprintln!("error: {msg}");
    }

    pub fn warn(msg: &str) {
        eprintln!("warning: {msg}");
    }
}

#[cfg(target_arch = "wasm32")]
mod platform {
    use wasm_bindgen::prelude::*;

    #[wasm_bindgen]
    extern "C" {
        #[wasm_bindgen(js_namespace = console, js_name = error)]
        fn console_error(msg: &str);
        #[wasm_bindgen(js_namespace = console, js_name = warn)]
        fn console_warn(msg: &str);
    }

    pub fn error(msg: &str) {
        console_error(&format!("error: {msg}"));
    }

    pub fn warn(msg: &str) {
        console_warn(&format!("warning: {msg}"));
    }
}
