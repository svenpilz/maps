fn main() {
    // Safety net: any panic not reworked into a graceful error still prints
    // a helpful message (with location) to the console — stderr natively,
    // the browser console on WASM (this main is the wasm start function).
    maps::diag::install_panic_hook();
    maps::app::run();
}
