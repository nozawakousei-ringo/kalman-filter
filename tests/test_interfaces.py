"""Closed-form posterior for a static 2-D state, used as an independent check."""

import unittest

import numpy as np

import kfilter


class GaussianUpdateTest(unittest.TestCase):
    def check_posterior(self, cls, *, linear, multiple):
        # Independent N(0, 1) priors. Two repeated observations of each
        # observed coordinate; variances 1 and 2, no process noise.
        filt = cls()
        filt.prediction_state_vector = np.zeros(2)
        filt.prediction_covariance_matrix = np.eye(2)
        if linear:
            filt.transition_matrix = np.eye(2)
            filt.observation_matrix = np.eye(2) if multiple else np.array([1., 0.])
        else:
            filt.transition_function = lambda state, control: state
            filt.observation_function = lambda state: state if multiple else state[:1]

        if multiple:
            filt.noise_coefficient_matrix = np.eye(2)
            filt.system_noise_covariance_matrix = np.zeros((2, 2))
            filt.observation_covariance_matrix = np.diag([1., 2.])
        else:
            filt.noise_coefficient_matrix = [1., 0.]
            filt.system_noise_covariance_number = 0.
            filt.observation_covariance_number = 1.

        for measurement in ([1., 3.], [2., -1.]):
            filt.update(np.asarray(measurement) if multiple else measurement[0])

        # Scalar Gaussian conjugacy: posterior precision = 1 + 2 / R.
        mean = [1., .5 if multiple else 0.]
        var = [1/3, .5 if multiple else 1.]
        np.testing.assert_allclose(filt.x[:, 0], mean, atol=1e-9)
        np.testing.assert_allclose(filt.p, np.diag(var), atol=1e-9)

    def test_kf_single(self):
        self.check_posterior(kfilter.KalmanFilter_SingleObservation, linear=True, multiple=False)

    def test_kf_multiple(self):
        self.check_posterior(kfilter.KalmanFilter_MultipleObservation, linear=True, multiple=True)

    def test_ekf_single(self):
        self.check_posterior(kfilter.ExtendedKalmanFilter_SingleObservation, linear=False, multiple=False)

    def test_ekf_multiple(self):
        self.check_posterior(kfilter.ExtendedKalmanFilter_MultipleObservation, linear=False, multiple=True)

    def test_ukf_single(self):
        self.check_posterior(kfilter.UnscentedKalmanFilter_SingleObservation, linear=False, multiple=False)

    def test_ukf_multiple(self):
        self.check_posterior(kfilter.UnscentedKalmanFilter_MultipleObservation, linear=False, multiple=True)


if __name__ == '__main__':
    unittest.main()
