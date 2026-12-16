//! 1D profile filters used on lane-width profiles: median, moving average,
//! percentile clamping.

/// Median filter over a sliding window (odd size).
pub fn median_filter(v: &[f64], win: usize) -> Vec<f64> {
    let win = if win % 2 == 1 { win } else { win + 1 };
    let half = win / 2;
    let mut out = Vec::with_capacity(v.len());
    let mut buf: Vec<f64> = Vec::with_capacity(win);
    for i in 0..v.len() {
        buf.clear();
        buf.extend_from_slice(&v[i.saturating_sub(half)..=(i + half).min(v.len() - 1)]);
        buf.sort_unstable_by(f64::total_cmp);
        out.push(buf[buf.len() / 2]);
    }
    out
}

/// Moving average smoothing, O(n) with a sliding window sum (window is
/// [i-half, i+half] clipped to the input, as before).
pub fn moving_average(v: &[f64], win: usize) -> Vec<f64> {
    if v.is_empty() || win <= 1 {
        return v.to_vec();
    }
    let half = win / 2;
    let n = v.len();
    let mut out = Vec::with_capacity(n);
    let (mut lo, mut hi) = (0usize, 0usize); // window is [lo, hi)
    let mut sum = 0.0;
    for i in 0..n {
        let want_hi = (i + half).min(n - 1) + 1;
        while hi < want_hi {
            sum += v[hi];
            hi += 1;
        }
        let want_lo = i.saturating_sub(half);
        while lo < want_lo {
            sum -= v[lo];
            lo += 1;
        }
        out.push(sum / (hi - lo) as f64);
    }
    out
}

/// Clamp outliers: limit each value to [p_lo, p_hi] percentiles of the profile.
pub fn clamp_percentile(v: &[f64], lo_pct: f64, hi_pct: f64) -> (Vec<f64>, f64, f64) {
    if v.is_empty() {
        return (v.to_vec(), 0.0, 0.0);
    }
    let mut s = v.to_vec();
    s.sort_unstable_by(f64::total_cmp);
    let pct_idx = |pct: f64| {
        (((pct / 100.0) * (s.len() - 1) as f64).round() as usize).min(s.len() - 1)
    };
    let lo = s[pct_idx(lo_pct)];
    let hi = s[pct_idx(hi_pct)];
    (v.iter().map(|x| x.clamp(lo, hi)).collect(), lo, hi)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn filters() {
        let v = vec![0.0, 0.0, 100.0, 0.0, 0.0];
        let m = median_filter(&v, 3);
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
