//! Discrete-time LQR / LQI design for the upright equilibrium.

use crate::config::LqrConfig;
use crate::model::PlantModel;
use nalgebra::{DMatrix, DVector};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct LqrDesign {
    /// Gains on [x, θ, ẋ, θ̇, F, (∫x)] producing a commanded force [N]: F_cmd = -K·z.
    pub k: Vec<f64>,
    /// Closed-loop discrete pole magnitudes (all < 1 when stable).
    pub pole_mags: Vec<f64>,
    pub dt: f64,
    pub integral: bool,
}

#[derive(Debug, thiserror::Error)]
pub enum LqrError {
    #[error("Riccati iteration did not converge")]
    NoConvergence,
    #[error("closed loop unstable (max |pole| = {0:.4})")]
    Unstable(f64),
    #[error("singular matrix")]
    Singular,
}

/// Zero-order-hold discretisation via the matrix exponential of [[A B],[0 0]]·dt.
pub fn c2d(a: &DMatrix<f64>, b: &DMatrix<f64>, dt: f64) -> (DMatrix<f64>, DMatrix<f64>) {
    let n = a.nrows();
    let m = b.ncols();
    let mut big = DMatrix::<f64>::zeros(n + m, n + m);
    big.view_mut((0, 0), (n, n)).copy_from(&(a * dt));
    big.view_mut((0, n), (n, m)).copy_from(&(b * dt));
    let e = expm(&big);
    (e.view((0, 0), (n, n)).into_owned(), e.view((0, n), (n, m)).into_owned())
}

/// Matrix exponential: scaling and squaring with a 12th-order Taylor series.
/// Plenty for these small, well-scaled matrices.
pub fn expm(m: &DMatrix<f64>) -> DMatrix<f64> {
    let n = m.nrows();
    let norm = m.abs().row_sum().max();
    let mut s = 0;
    if norm > 0.5 {
        s = ((norm / 0.5).log2().ceil()) as i32;
    }
    let scaled = m / 2f64.powi(s);
    let mut term = DMatrix::<f64>::identity(n, n);
    let mut sum = term.clone();
    for k in 1..=12 {
        term = &term * &scaled / k as f64;
        sum += &term;
    }
    for _ in 0..s {
        sum = &sum * &sum;
    }
    sum
}

/// Solve the discrete algebraic Riccati equation by fixed-point iteration and
/// return the LQR gain K (u = -K x).
pub fn dlqr(
    ad: &DMatrix<f64>,
    bd: &DMatrix<f64>,
    q: &DMatrix<f64>,
    r: &DMatrix<f64>,
) -> Result<DMatrix<f64>, LqrError> {
    let mut p = q.clone();
    for _ in 0..200_000 {
        let btp = bd.transpose() * &p;
        let s = r + &btp * bd;
        let s_inv = s.try_inverse().ok_or(LqrError::Singular)?;
        let k = &s_inv * &btp * ad;
        let p_next = q + ad.transpose() * &p * ad - ad.transpose() * &p * bd * &k;
        let p_next = (&p_next + p_next.transpose()) * 0.5;
        let diff = (&p_next - &p).abs().max();
        p = p_next;
        if diff < 1e-10 * (1.0 + p.abs().max()) {
            let btp = bd.transpose() * &p;
            let s_inv = (r + &btp * bd).try_inverse().ok_or(LqrError::Singular)?;
            return Ok(s_inv * btp * ad);
        }
    }
    Err(LqrError::NoConvergence)
}

/// Continuous (A, B) for the 5-state model, optionally augmented with ∫x.
pub fn continuous_model(model: &PlantModel, integral: bool) -> (DMatrix<f64>, DMatrix<f64>) {
    let (a5, b5) = model.linearize_upright();
    let n = if integral { 6 } else { 5 };
    let mut a = DMatrix::<f64>::zeros(n, n);
    let mut b = DMatrix::<f64>::zeros(n, 1);
    for i in 0..5 {
        for j in 0..5 {
            a[(i, j)] = a5[i][j];
        }
        b[(i, 0)] = b5[i];
    }
    if integral {
        a[(5, 0)] = 1.0;
    }
    (a, b)
}

pub fn design(model: &PlantModel, cfg: &LqrConfig, dt: f64) -> Result<LqrDesign, LqrError> {
    let (a, b) = continuous_model(model, cfg.integral);
    let n = a.nrows();
    let (ad, bd) = c2d(&a, &b, dt);
    let q = DMatrix::from_diagonal(&DVector::from_iterator(n, cfg.q.iter().copied().take(n)));
    let r = DMatrix::from_element(1, 1, cfg.r);
    let k = dlqr(&ad, &bd, &q, &r)?;
    let acl = &ad - &bd * &k;
    let mags: Vec<f64> = acl.complex_eigenvalues().iter().map(|c| c.norm()).collect();
    let maxp = mags.iter().cloned().fold(0.0, f64::max);
    if maxp >= 1.0 {
        return Err(LqrError::Unstable(maxp));
    }
    Ok(LqrDesign { k: k.row(0).iter().copied().collect(), pole_mags: mags, dt, integral: cfg.integral })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn expm_of_rotation() {
        let w = 1.3;
        let m = DMatrix::from_row_slice(2, 2, &[0.0, -w, w, 0.0]);
        let e = expm(&m);
        assert!((e[(0, 0)] - w.cos()).abs() < 1e-10);
        assert!((e[(1, 0)] - w.sin()).abs() < 1e-10);
    }

    #[test]
    fn default_design_is_stable_with_sane_signs() {
        let d = design(&PlantModel::default(), &LqrConfig::default(), 0.004).unwrap();
        // Rod tilting toward +x (θ>0) must push the cart toward +x: F = -Kθ·θ > 0 ⇒ Kθ < 0.
        assert!(d.k[1] < 0.0, "K = {:?}", d.k);
        assert!(d.pole_mags.iter().all(|&p| p < 1.0));
    }

    #[test]
    fn scalar_dlqr_matches_closed_form() {
        // x+ = a x + b u, q, r: P solves P = q + a²P - a²b²P²/(r + b²P)
        let (a, b, q, r) = (1.2, 0.5, 1.0, 1.0);
        let k = dlqr(
            &DMatrix::from_element(1, 1, a),
            &DMatrix::from_element(1, 1, b),
            &DMatrix::from_element(1, 1, q),
            &DMatrix::from_element(1, 1, r),
        )
        .unwrap()[(0, 0)];
        let p = (k * r) / (a * b - k * b * b); // from K = abP/(r+b²P)
        let resid = q + a * a * p - a * a * b * b * p * p / (r + b * b * p) - p;
        assert!(resid.abs() < 1e-8);
    }
}
