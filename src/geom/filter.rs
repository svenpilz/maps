//! 1D profile filters used on lane-width profiles: median, moving average,
//! percentile clamping.

/// Median filter over a sliding window (odd size).
pub fn median_filter(values: &[f64], window_size: usize) -> Vec<f64> {
    let window_size = if window_size % 2 == 1 { window_size } else { window_size + 1 };
    let half = window_size / 2;
    let mut out = Vec::with_capacity(values.len());
    let mut buf: Vec<f64> = Vec::with_capacity(window_size);
    for i in 0..values.len() {
        buf.clear();
        buf.extend_from_slice(&values[i.saturating_sub(half)..=(i + half).min(values.len() - 1)]);
        buf.sort_unstable_by(f64::total_cmp);
        out.push(buf[buf.len() / 2]);
    }
    out
}

/// Moving average smoothing, O(n) with a sliding window sum (window is
/// [i-half, i+half] clipped to the input; even sizes are rounded up to the
/// next odd size, as in `median_filter`).
pub fn moving_average(values: &[f64], window_size: usize) -> Vec<f64> {
    if values.is_empty() || window_size <= 1 {
        return values.to_vec();
    }
    let window_size = if window_size % 2 == 1 { window_size } else { window_size + 1 };
    let half = window_size / 2;
    let n = values.len();
    let mut out = Vec::with_capacity(n);
    let (mut lo, mut hi) = (0usize, 0usize); // window is [lo, hi)
    let mut sum = 0.0;
    for i in 0..n {
        let want_hi = (i + half).min(n - 1) + 1;
        while hi < want_hi {
            sum += values[hi];
            hi += 1;
        }
        let want_lo = i.saturating_sub(half);
        while lo < want_lo {
            sum -= values[lo];
            lo += 1;
        }
        out.push(sum / (hi - lo) as f64);
    }
    out
}

/// Clamp outliers: limit each value to [p_lo, p_hi] percentiles of the profile.
/// Percentiles are validated: clamped to [0, 100] and swapped if lo > hi,
/// so `f64::clamp` never panics on reversed bounds.
pub fn clamp_percentile(values: &[f64], lo_pct: f64, hi_pct: f64) -> (Vec<f64>, f64, f64) {
    if values.is_empty() {
        return (values.to_vec(), 0.0, 0.0);
    }
    let lo_pct = lo_pct.clamp(0.0, 100.0);
    let hi_pct = hi_pct.clamp(0.0, 100.0);
    let (lo_pct, hi_pct) = if lo_pct <= hi_pct {
        (lo_pct, hi_pct)
    } else {
        (hi_pct, lo_pct)
    };
    let mut sorted = values.to_vec();
    sorted.sort_unstable_by(f64::total_cmp);
    let percentile_index = |pct: f64| {
        (((pct / 100.0) * (sorted.len() - 1) as f64).round() as usize).min(sorted.len() - 1)
    };
    let lo = sorted[percentile_index(lo_pct)];
    let hi = sorted[percentile_index(hi_pct)];
    (values.iter().map(|x| x.clamp(lo, hi)).collect(), lo, hi)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn filters() {
        let values = vec![0.0, 0.0, 100.0, 0.0, 0.0];
        let m = median_filter(&values, 3);
        assert_eq!(m, vec![0.0, 0.0, 0.0, 0.0, 0.0]);
        let a = moving_average(&[1.0, 2.0, 3.0, 4.0], 3);
        // windows [1,2],[1,2,3],[2,3,4],[3,4]
        assert!((a[0] - 1.5).abs() < 1e-12);
        assert!((a[1] - 2.0).abs() < 1e-12);
        assert!((a[2] - 3.0).abs() < 1e-12);
        assert!((a[3] - 3.5).abs() < 1e-12);
        let (c, lo, hi) = clamp_percentile(&[0.0, 1.0, 2.0, 3.0, 100.0], 20.0, 80.0);
        assert_eq!((lo, hi), (1.0, 3.0));
        assert_eq!(c[4], 3.0);
    }
}
