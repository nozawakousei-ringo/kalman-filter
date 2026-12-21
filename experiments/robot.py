"""Compare recursive EKF and UKF estimates using paired position measurements."""
import numpy as np

from kfilter import (ExtendedKalmanFilter_MultipleObservation,
                     UnscentedKalmanFilter_MultipleObservation)

DT, SPEED, OMEGA = .1, 1., .35
TURN_STD, GPS_STD, START_STD = .03, .2, .1
STEPS, TRIALS = 80, 50
SPREADS = (.1, .5, 1.)


def move(state, turn):
    x, y, theta = state
    return np.array([x + SPEED*DT*np.cos(theta),
                     y + SPEED*DT*np.sin(theta), theta + turn])


def estimator(method, spread):
    cls = {'EKF': ExtendedKalmanFilter_MultipleObservation,
           'UKF': UnscentedKalmanFilter_MultipleObservation}[method]
    f = cls()
    f.transition_function = move
    f.observation_function = lambda x: x[:2]
    f.noise_coefficient_matrix = np.array([[0.], [0.], [1.]])
    f.system_noise_covariance_matrix = np.array([[TURN_STD**2]])
    f.observation_covariance_matrix = GPS_STD**2*np.eye(2)
    f.prediction_state_vector = np.zeros(3)
    f.prediction_covariance_matrix = np.diag([START_STD**2, START_STD**2, spread**2])
    return f


def data(seed, spread):
    rng = np.random.default_rng(seed)
    x = rng.normal(size=3)*[START_STD, START_STD, spread]
    for _ in range(STEPS):
        x = move(x, OMEGA*DT)
        x[2] += rng.normal(scale=TURN_STD)
        yield x, x[:2] + rng.normal(scale=GPS_STD, size=2)


def run(seed, spread):
    filters = {key: estimator(key, spread) for key in ('EKF', 'UKF')}
    logs = []
    for i, (truth, z) in enumerate(data(seed, spread)):
        row = dict(seed=seed, sigma_rad=spread, time_s=(i+1)*DT,
                   x=truth[0], y=truth[1], obs_x=z[0], obs_y=z[1])
        for key, f in filters.items():
            f.update(z.copy(), OMEGA*DT)
            row[key+'_x'], row[key+'_y'] = f.x[:2, 0]
        logs.append(row)
    return logs


def rmse(rows, key):
    squared = [(r[key+'_x']-r['x'])**2 + (r[key+'_y']-r['y'])**2 for r in rows]
    return float(np.sqrt(np.mean(squared)))


def benchmark():
    scores, example = [], []
    for spread in SPREADS:
        for seed in range(TRIALS):
            rows = run(seed, spread)
            scores.append(dict(sigma_rad=spread, seed=seed,
                               **{k: rmse(rows, k) for k in ('obs', 'EKF', 'UKF')}))
            if seed == 6 and spread == 1.:
                example = rows
    return scores, example


def summarize(scores):
    for spread in SPREADS:
        group = [r for r in scores if r['sigma_rad'] == spread]
        # Equal length trials. Pool squared distances, not per-trial RMSEs.
        yield dict(sigma_rad=spread, n=len(group),
                   **{k: np.sqrt(np.mean([r[k]**2 for r in group]))
                      for k in ('obs', 'EKF', 'UKF')},
                   ukf_lower=sum(r['UKF'] < r['EKF'] for r in group))
