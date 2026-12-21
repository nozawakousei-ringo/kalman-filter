"""Run from the repository root with python -m experiments.run."""
import csv
from pathlib import Path

import numpy as np

from . import moments, robot

OUT = Path(__file__).resolve().parents[1] / 'figures'
TEAL, CORAL, NAVY = '#007669', '#bf512b', '#182f49'


def save(name, rows):
    with (OUT / (name + '.csv')).open('w', encoding='utf8', newline='') as f:
        writer = csv.DictWriter(f, list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def plot(probe, scores, trace):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    plt.rcParams.update({'font.size': 10, 'axes.spines.right': False,
                         'axes.spines.top': False, 'text.color': NAVY,
                         'axes.labelcolor': NAVY, 'axes.titleweight': 'bold'})
    fig, (a, b) = plt.subplots(1, 2, figsize=(10.8, 4.15), layout='constrained')
    s = np.array([r['sigma_rad'] for r in probe])
    t = np.linspace(0, .8, 201)
    c = np.cos(moments.HEADING)
    a.plot(t, c*np.exp(-t*t/2), lw=2, color=NAVY, label='Exact mean')
    for name, color, marker in [('ekf', CORAL, 's'), ('ukf', TEAL, 'o')]:
        a.plot(s, [r[name+'_m'] for r in probe], color=color, ls='none',
               marker=marker, mfc='white', mew=1.6, label=name.upper())
        b.loglog(s, [r[name+'_abs_m'] for r in probe], color=color, marker=marker,
                 label=name.upper(), lw=2)
    a.set(xlabel='Heading standard deviation (rad)', ylabel='Mean x displacement (m)')
    a.set_title('After a 1 m step at mean heading 45°', loc='left')
    b.set(xlabel='Heading standard deviation (rad)', ylabel='Absolute error (m)')
    b.set_title('Error in the predicted mean', loc='left')
    b.set_xticks([.025, .05, .1, .2, .4, .8], ['.025', '.05', '.1', '.2', '.4', '.8'])
    b.text(.052, .008, 'EKF  ~  σ²', color=CORAL, weight='bold')
    b.text(.16, 1.4e-6, 'UKF  ~  σ⁴', color=TEAL, weight='bold')
    a.legend(frameon=False, loc='lower left')
    for ax in a, b:
        ax.grid(alpha=.2)
    fig.savefig(OUT/'moments.png', dpi=165)
    plt.close(fig)

    fig, (a, b) = plt.subplots(1, 2, figsize=(10.8, 4.3), layout='constrained')
    col = lambda field: [r[field] for r in trace]
    a.scatter(col('obs_x'), col('obs_y'), s=10, c='#9eb0bd', alpha=.75, label='Observed')
    a.plot(col('x'), col('y'), color=NAVY, label='True path', lw=2)
    for m, color, style in [('EKF', CORAL, '--'), ('UKF', TEAL, '-')]:
        a.plot(col(m+'_x'), col(m+'_y'), style, color=color, lw=1.4, label=m)
    a.set_aspect('equal', adjustable='datalim')
    a.set(xlabel='x (m)', ylabel='y (m)')
    a.set_title('Largest EKF error  |  σ = 1 rad, seed 6', loc='left')
    a.legend(frameon=False, fontsize=9, loc='upper left')
    b.plot([.055, 1.65], [.055, 1.65], color=NAVY, ls='--', lw=1)
    for s, c, marker in zip(robot.SPREADS, ('#66799b', TEAL, CORAL), ('o','^','s')):
        group = [r for r in scores if r['sigma_rad'] == s]
        b.scatter([r['EKF'] for r in group], [r['UKF'] for r in group],
                  s=23, edgecolors=c, facecolors='none', marker=marker,
                  label=f'σ = {s} rad', alpha=.85)
    b.set(xscale='log', yscale='log', xlim=(.055, 1.65), ylim=(.055, 1.65),
          xlabel='EKF position RMSE (m)', ylabel='UKF position RMSE (m)')
    b.set_aspect('equal', adjustable='box')
    for axis in b.xaxis, b.yaxis:
        axis.set_ticks([.06,.1,.2,.5,1.,1.5], labels=['.06','.1','.2','.5','1','1.5'])
    b.set_title('Below the line favors UKF', loc='left')
    b.legend(frameon=False, loc='upper left', fontsize=9)
    b.annotate('seed 6', xy=(1.37,.687), xytext=(.55,.31), fontsize=9,
               arrowprops=dict(arrowstyle='->', color=NAVY))
    for ax in a, b:
        ax.grid(alpha=.18)
    fig.savefig(OUT/'robot.png', dpi=165)
    plt.close(fig)


def main():
    OUT.mkdir(exist_ok=True)
    probe = list(moments.cosine_rows())
    save('heading', probe)
    save('square', list(moments.quadratic_rows()))
    scores, trace = robot.benchmark()
    totals = list(robot.summarize(scores))
    save('paired', scores)
    save('example', trace)
    save('summary', totals)
    for row in totals:
        print(row)
    plot(probe, scores, trace)


if __name__ == '__main__':
    main()
