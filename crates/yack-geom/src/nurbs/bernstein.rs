// yack: polynomials over the unit square in tensor-product Bernstein form, for bounding.
// Adapted from springrep@f2ad60e src/geom/bernstein.rs (MIT OR Apache-2.0, (c) 2026 Springcraft, Inc.).
// Changes: written onto yack's types with checked access (no indexing; a value outside a net reads NaN,
// which no bound accepts), the de Casteljau runs on a vector each, Newton's method for a common zero not
// carried (the search uses the surface's own); tests are new and check each result against a closed form.
//! Polynomials over the unit square in tensor-product Bernstein form: their bounds, products,
//! derivatives and de Casteljau halves (L. Piegl and W. Tiller, *The NURBS Book*, 2nd ed., 1997,
//! ch. 1; R. T. Farouki and V. T. Rajan, "Algorithms for polynomials in Bernstein form", CAGD 5, 1988).

/// A polynomial in tensor-product Bernstein form over its own unit square: `rows` coefficients along
/// u by `cols` along v.
#[derive(Clone, Debug)]
pub(super) struct Net {
    pub(super) rows: usize,
    pub(super) cols: usize,
    pub(super) c: Vec<f64>,
}

/// The binomial coefficient, in floating point.
pub(super) fn binomial(n: usize, k: usize) -> f64 {
    (0..k).fold(1.0, |b, i| b * (n - i) as f64 / (i + 1) as f64)
}

/// De Casteljau's value at `t` of a polynomial in Bernstein form on one parameter.
pub(super) fn scalar_casteljau(c: &[f64], t: f64) -> f64 {
    let mut level = c.to_vec();
    for k in (1..level.len()).rev() {
        for i in 0..k {
            if let (Some(&a), Some(&b)) = (level.get(i), level.get(i + 1))
                && let Some(slot) = level.get_mut(i)
            {
                *slot = (1.0 - t) * a + t * b;
            }
        }
    }
    level.first().copied().unwrap_or(0.0)
}

/// Interval product.
pub(super) fn mul((a, b): (f64, f64), (c, d): (f64, f64)) -> (f64, f64) {
    let p = [a * c, a * d, b * c, b * d];
    (p.iter().copied().fold(f64::INFINITY, f64::min), p.iter().copied().fold(f64::NEG_INFINITY, f64::max))
}

impl Net {
    pub(super) fn at(&self, i: usize, j: usize) -> f64 {
        self.c.get(i * self.cols + j).copied().unwrap_or(f64::NAN)
    }

    /// The least and greatest control value, between which the polynomial lies.
    pub(super) fn range(&self) -> (f64, f64) {
        self.c.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &x| (lo.min(x), hi.max(x)))
    }

    pub(super) fn clear_of_zero(&self) -> bool {
        let (lo, hi) = self.range();
        lo > 0.0 || hi < 0.0
    }

    /// The least and greatest control value of [`Net::derivative`], without building it.
    pub(super) fn derivative_range(&self, across_u: bool) -> (f64, f64) {
        let len = if across_u { self.rows } else { self.cols };
        if len < 2 {
            return (0.0, 0.0);
        }
        let degree = (len - 1) as f64;
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for i in 0..self.rows - usize::from(across_u) {
            for j in 0..self.cols - usize::from(!across_u) {
                let next = if across_u { self.at(i + 1, j) } else { self.at(i, j + 1) };
                let d = degree * (next - self.at(i, j));
                lo = lo.min(d);
                hi = hi.max(d);
            }
        }
        (lo, hi)
    }

    /// The derivative across u, or across v: the steps between neighbouring control values times the
    /// degree (Piegl and Tiller, eq. 1.9).
    pub(super) fn derivative(&self, across_u: bool) -> Net {
        let (rows, cols) = if across_u {
            (self.rows.saturating_sub(1).max(1), self.cols)
        } else {
            (self.rows, self.cols.saturating_sub(1).max(1))
        };
        let degree = if across_u { self.rows } else { self.cols } as f64 - 1.0;
        let c = (0..rows)
            .flat_map(|i| (0..cols).map(move |j| (i, j)))
            .map(|(i, j)| {
                if degree < 1.0 {
                    0.0
                } else if across_u {
                    degree * (self.at(i + 1, j) - self.at(i, j))
                } else {
                    degree * (self.at(i, j + 1) - self.at(i, j))
                }
            })
            .collect();
        Net { rows, cols, c }
    }

    /// The product of two polynomials, in Bernstein form of the summed degrees.
    pub(super) fn times(&self, o: &Net) -> Net {
        let (m1, n1, m2, n2) = (self.rows - 1, self.cols - 1, o.rows - 1, o.cols - 1);
        let (rows, cols) = (m1 + m2 + 1, n1 + n2 + 1);
        let table = |n: usize| (0..=n).map(|k| binomial(n, k)).collect::<Vec<f64>>();
        let (bm1, bn1, bm2, bn2) = (table(m1), table(n1), table(m2), table(n2));
        let mut c = vec![0.0; rows * cols];
        for i1 in 0..=m1 {
            for j1 in 0..=n1 {
                let a = self.at(i1, j1) * bm1.get(i1).copied().unwrap_or(0.0) * bn1.get(j1).copied().unwrap_or(0.0);
                for i2 in 0..=m2 {
                    for j2 in 0..=n2 {
                        let w = o.at(i2, j2) * bm2.get(i2).copied().unwrap_or(0.0) * bn2.get(j2).copied().unwrap_or(0.0);
                        if let Some(x) = c.get_mut((i1 + i2) * cols + j1 + j2) {
                            *x += a * w;
                        }
                    }
                }
            }
        }
        let (bm, bn) = (table(m1 + m2), table(n1 + n2));
        for i in 0..rows {
            for j in 0..cols {
                let by = bm.get(i).copied().unwrap_or(1.0) * bn.get(j).copied().unwrap_or(1.0);
                if let Some(x) = c.get_mut(i * cols + j) {
                    *x /= by;
                }
            }
        }
        Net { rows, cols, c }
    }

    pub(super) fn plus(&self, o: &Net) -> Net {
        Net { rows: self.rows, cols: self.cols, c: self.c.iter().zip(&o.c).map(|(a, b)| a + b).collect() }
    }

    pub(super) fn minus(&self, o: &Net) -> Net {
        Net { rows: self.rows, cols: self.cols, c: self.c.iter().zip(&o.c).map(|(a, b)| a - b).collect() }
    }

    pub(super) fn scaled(&self, k: f64) -> Net {
        Net { rows: self.rows, cols: self.cols, c: self.c.iter().map(|a| a * k).collect() }
    }

    /// The two halves, cut across u or across v at the middle (de Casteljau).
    pub(super) fn halves(&self, across_u: bool) -> [Net; 2] {
        let (lines, len) = if across_u { (self.cols, self.rows) } else { (self.rows, self.cols) };
        let idx = |line: usize, k: usize| if across_u { k * self.cols + line } else { line * self.cols + k };
        let (mut first, mut second) = (self.c.clone(), self.c.clone());
        for line in 0..lines {
            let mut level: Vec<f64> = (0..len).map(|k| self.c.get(idx(line, k)).copied().unwrap_or(f64::NAN)).collect();
            for step in 0..len {
                if let (Some(slot), Some(&q)) = (first.get_mut(idx(line, step)), level.first()) {
                    *slot = q;
                }
                if let (Some(slot), Some(&q)) = (second.get_mut(idx(line, len - 1 - step)), level.last()) {
                    *slot = q;
                }
                level = level.iter().zip(level.iter().skip(1)).map(|(a, b)| 0.5 * (a + b)).collect();
            }
        }
        let net = |c| Net { rows: self.rows, cols: self.cols, c };
        [net(first), net(second)]
    }

    /// The value at `(s, t)` of the unit square.
    pub(super) fn eval(&self, s: f64, t: f64) -> f64 {
        let along: Vec<f64> = (0..self.rows)
            .map(|i| scalar_casteljau(self.c.get(i * self.cols..(i + 1) * self.cols).unwrap_or(&[]), t))
            .collect();
        scalar_casteljau(&along, s)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `p(s, t) = 1 + 2s − 3t + 4st`: bilinear, so its Bernstein coefficients are its corner values.
    fn p(s: f64, t: f64) -> f64 {
        1.0 + 2.0 * s - 3.0 * t + 4.0 * s * t
    }

    fn net() -> Net {
        Net { rows: 2, cols: 2, c: vec![p(0.0, 0.0), p(0.0, 1.0), p(1.0, 0.0), p(1.0, 1.0)] }
    }

    #[test]
    fn a_bilinear_net_evaluates_and_is_bounded_by_its_control_values() {
        let n = net();
        for (s, t) in [(0.0, 0.0), (0.3, 0.8), (1.0, 0.5), (0.5, 0.5)] {
            assert!((n.eval(s, t) - p(s, t)).abs() < 1e-14, "{s} {t}");
        }
        assert_eq!(n.range(), (-2.0, 4.0));
        assert!(!n.clear_of_zero());
        assert!(n.scaled(1.0).minus(&Net { rows: 2, cols: 2, c: vec![5.0; 4] }).clear_of_zero());
    }

    #[test]
    fn the_halves_are_the_polynomial_on_each_side_and_the_derivative_is_its_partial() {
        let n = net();
        let [lo, hi] = n.halves(true);
        for (s, t) in [(0.2, 0.7), (0.9, 0.1)] {
            assert!((lo.eval(s, t) - p(0.5 * s, t)).abs() < 1e-14);
            assert!((hi.eval(s, t) - p(0.5 + 0.5 * s, t)).abs() < 1e-14);
        }
        let [left, right] = n.halves(false);
        assert!((left.eval(0.4, 0.6) - p(0.4, 0.3)).abs() < 1e-14);
        assert!((right.eval(0.4, 0.6) - p(0.4, 0.8)).abs() < 1e-14);
        // ∂p/∂s = 2 + 4t, ∂p/∂t = −3 + 4s.
        let (ds, dt) = (n.derivative(true), n.derivative(false));
        assert!((ds.eval(0.3, 0.25) - (2.0 + 4.0 * 0.25)).abs() < 1e-14);
        assert!((dt.eval(0.3, 0.25) - (-3.0 + 4.0 * 0.3)).abs() < 1e-14);
        assert_eq!(n.derivative_range(true), (2.0, 6.0));
    }

    #[test]
    fn a_product_and_a_sum_are_the_product_and_the_sum_of_the_polynomials() {
        let n = net();
        let sq = n.times(&n);
        assert_eq!((sq.rows, sq.cols), (3, 3));
        for (s, t) in [(0.2, 0.7), (0.9, 0.1), (0.5, 0.5)] {
            assert!((sq.eval(s, t) - p(s, t) * p(s, t)).abs() < 1e-13, "{s} {t}");
            assert!((n.plus(&n).eval(s, t) - 2.0 * p(s, t)).abs() < 1e-14);
        }
        assert_eq!(mul((-1.0, 2.0), (3.0, 4.0)), (-4.0, 8.0));
        assert!((binomial(6, 2) - 15.0).abs() < 1e-14);
    }
}
