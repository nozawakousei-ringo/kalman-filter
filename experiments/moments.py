"""Probe the public EKF/UKF update with a state-independent measurement."""
from math import cos, exp, pi

import numpy as np

from kfilter import (ExtendedKalmanFilter_SingleObservation,
                     UnscentedKalmanFilter_SingleObservation)

HEADING = pi / 4
SPREADS = (.025, .05, .1, .2, .4, .5, .8)


def predict(method, transform, mean, std, *, kappa=0.):
    """Return transformed mean and variance. Use f with nonzero output variance."""
    if not np.isfinite(std) or std <= 0:
        raise ValueError("std must be positive and finite")
    if method == 'UKF':
        if not np.isfinite(kappa) or kappa <= -1:
            raise ValueError("one-dimensional sigma points require kappa > -1")
        f = UnscentedKalmanFilter_SingleObservation()
        f.scaling_number = float(kappa)
    elif method == 'EKF':
        f = ExtendedKalmanFilter_SingleObservation()
    else:
        raise ValueError("method must be EKF or UKF")
    f.prediction_state_vector = [float(mean)]
    f.prediction_covariance_matrix = np.array([[std**2]])
    f.transition_function = lambda x, u: transform(x)
    # A constant measurement with positive variance gives zero gain.
    # Keep the leading dimension for both row and column inputs.
    f.observation_function = lambda x: np.zeros_like(x)
    f.noise_coefficient_matrix = [1.]
    f.system_noise_covariance_number = 0.
    f.observation_covariance_number = 1.
    f.update(0.)
    np.testing.assert_allclose(f.g, 0., atol=1e-14)
    return float(f.x.item()), float(f.p.item())


def cosine_rows():
    for s in SPREADS:
        truth = cos(HEADING) * exp(-s*s/2)
        ekf = predict('EKF', np.cos, HEADING, s)[0]
        ukf = predict('UKF', np.cos, HEADING, s)[0]
        yield dict(sigma_rad=s, exact_m=truth, ekf_m=ekf, ukf_m=ukf,
                   ekf_abs_m=abs(ekf-truth), ukf_abs_m=abs(ukf-truth))


def quadratic_rows():
    mu, s = 1., .5
    exact = (mu**2+s**2, 4*mu**2*s**2+2*s**4)
    for method, k in [('Exact', None), ('EKF', None), ('UKF', 0.), ('UKF', 2.)]:
        m, v = exact if method == 'Exact' else predict(method, np.square, mu, s, kappa=k)
        yield dict(method=method, kappa=k, mean=m, variance=v)
