//! Parallel helpers. Multi-threaded via rayon on native targets; sequential
//! fallback on WASM (wasm32-unknown-unknown has no threads without atomics,
//! and we do not want to require that feature set).

/// Run `f` over `items`, in parallel where supported.
pub fn map_collect<T, R, F>(items: Vec<T>, f: F) -> Vec<R>
where
    T: Send,
    R: Send,
    F: Fn(T) -> R + Sync + Send,
{
    #[cfg(not(target_arch = "wasm32"))]
    {
        use rayon::prelude::*;
        items.into_par_iter().map(f).collect()
    }
    #[cfg(target_arch = "wasm32")]
    {
        items.into_iter().map(f).collect()
    }
}
