import math
import unittest

import numpy as np

from experiments.moments import HEADING, cosine_rows, predict
from experiments.robot import data, estimator, rmse, run


class MomentTests(unittest.TestCase):
    def test_quadratic_mean(self):
        for mu, std in [(1., .5), (-2., .3), (.3, .8)]:
            for k in (0., 1., 2.):
                mean, _ = predict("UKF", np.square, mu, std, kappa=k)
                self.assertAlmostEqual(mean, mu**2 + std**2)

    def test_quadratic_variance_needs_fourth_moment(self):
        _, default = predict("UKF", np.square, 1., .5)
        _, matched = predict("UKF", np.square, 1., .5, kappa=2.)
        self.assertAlmostEqual(default, 1.)
        self.assertAlmostEqual(matched, 1.125)
        self.assertNotAlmostEqual(default, matched)

    def test_ekf_linearization(self):
        mean, var = predict("EKF", np.square, 1., .5)
        self.assertAlmostEqual(mean, 1.)
        self.assertAlmostEqual(var, 1., places=8)

    def test_cubic_gaussian_mean(self):
        mu, std = .8, .4
        result, _ = predict("UKF", lambda x: x**3, mu, std)
        self.assertAlmostEqual(result, mu**3 + 3*mu*std**2)

    def test_cosine_integral_by_gauss_hermite_quadrature(self):
        nodes, weights = np.polynomial.hermite.hermgauss(32)
        for r in cosine_rows():
            theta = HEADING + np.sqrt(2)*r['sigma_rad']*nodes
            oracle = weights @ np.cos(theta) / np.sqrt(np.pi)
            self.assertAlmostEqual(r['exact_m'], oracle, places=13)
            self.assertAlmostEqual(r['ukf_m'], math.cos(HEADING)*math.cos(r['sigma_rad']))

    def test_local_error_orders(self):
        rows = list(cosine_rows())
        for name, order in [('ekf_abs_m', 2), ('ukf_abs_m', 4)]:
            slope = math.log2(rows[1][name]/rows[0][name])
            self.assertAlmostEqual(slope, order, delta=.01)

    def test_invalid_inputs(self):
        with self.assertRaises(ValueError):
            predict("UKF", np.cos, .7, 0.)
        with self.assertRaises(ValueError):
            predict("UKF", np.cos, .7, .5, kappa=-1.)


class TrackingTests(unittest.TestCase):
    def test_seeded_path(self):
        a = run(0, .5)
        self.assertEqual(a, run(0, .5))
        self.assertEqual(len(a), 80)
        self.assertNotEqual(a[0], run(1, .5)[0])

    def test_rmse_uses_both_axes(self):
        rows = [dict(x=1, y=2, obs_x=4, obs_y=6), dict(x=0, y=1, obs_x=0, obs_y=1)]
        self.assertAlmostEqual(rmse(rows, 'obs'), 5/math.sqrt(2))

    def test_covariance_stays_symmetric_positive_semidefinite(self):
        for method in ('EKF', 'UKF'):
            f = estimator(method, 1.)
            for _, z in data(6, 1.):
                f.update(z, .035)
                self.assertTrue(np.isfinite(f.x).all())
                np.testing.assert_allclose(f.p, f.p.T, atol=1e-12)
                self.assertGreaterEqual(np.linalg.eigvalsh(f.p).min(), -1e-12)
