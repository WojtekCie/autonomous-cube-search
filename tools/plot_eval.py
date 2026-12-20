#!/usr/bin/env python3
"""Wykresy i statystyki z ewaluacji (pose_error_logger): blad lokalizacji w czasie
(sama odometria vs odometria + korekta AMCL) oraz blad detekcji kostek vs odleglosc
(calkowity vs sama percepcja).

Uzycie:  python3 tools/plot_eval.py <katalog z pose_errors.csv i detections.csv> <wyjscie bez rozszerzenia>
Wynik:   <wyjscie>_light.svg i <wyjscie>_dark.svg (motywy GitHuba) + statystyki na stdout.
"""
import csv
import sys

import matplotlib
import numpy as np

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

FALSE_ID_ERR = 1.0  # [m]
# trzy kolory serii rozroznialne takze przy daltonizmie, osobno dobrane do jasnego i ciemnego tla
THEMES = {
    'light': dict(odom='#257de0', amcl='#f47230', perc='#00b894', ink='#1f2328', ink2='#59636e',
                  grid='#e4e7eb', surface='#ffffff'),
    'dark': dict(odom='#338ced', amcl='#e76624', perc='#00a888', ink='#f0f6fc', ink2='#9198a1',
                 grid='#2a313a', surface='#0d1117'),
}


def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]} if rows else {}


def stats(name, v, unit=100.0, suffix='cm'):
    print(f'{name:34s} sr {unit * v.mean():6.1f}  med {unit * np.median(v):6.1f}  '
          f'RMS {unit * np.sqrt(np.mean(v ** 2)):6.1f}  maks {unit * v.max():6.1f} {suffix}')


def setup():
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 7.5, 'svg.hashsalt': 'eval',
                         'savefig.transparent': True})


def save(fig, out, theme):
    path = f'{out}_{theme}.svg'
    fig.savefig(path, dpi=200, metadata={'Date': None})
    plt.close(fig)
    print(f'zapisano {path}')


def style(ax, c):
    ax.set_facecolor('none')
    ax.grid(True, color=c['grid'], linewidth=0.6)
    ax.set_axisbelow(True)
    for side in ('top', 'right'):
        ax.spines[side].set_visible(False)
    for side in ('left', 'bottom'):
        ax.spines[side].set_color(c['ink2'])
        ax.spines[side].set_linewidth(0.6)
    ax.tick_params(colors=c['ink2'], labelsize=7, width=0.6, length=2.5)
    ax.xaxis.label.set_color(c['ink'])
    ax.yaxis.label.set_color(c['ink'])


def binned_median(x, y, edges, min_n=10):
    xc, med = [], []
    for lo, hi in zip(edges[:-1], edges[1:]):
        m = (x >= lo) & (x < hi)
        if m.sum() >= min_n:
            xc.append(0.5 * (lo + hi))
            med.append(np.median(y[m]))
    return np.array(xc), np.array(med)


def draw(pe, de, n_false, c):
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(7.5, 2.7),
                                   gridspec_kw={'width_ratios': [1.35, 1]})
    # (a) blad polozenia robota w czasie
    t = pe['t']
    ax1.plot(t, 100 * pe['err_odom'], color=c['odom'], linewidth=1.5,
             label=f'wheel odometry only (mean {100 * pe["err_odom"].mean():.0f} cm)')
    ax1.plot(t, 100 * pe['err_amcl'], color=c['amcl'], linewidth=1.5,
             label=f'with AMCL correction (mean {100 * pe["err_amcl"].mean():.0f} cm)')
    ax1.set_xlabel('simulated time [s]')
    ax1.set_ylabel('robot position error [cm]')
    ax1.set_title('Where the robot thinks it is', fontsize=8.5, color=c['ink'], loc='left')
    ax1.set_xlim(0, t[-1])
    ax1.set_ylim(0, 1.25 * 100 * max(pe['err_odom'].max(), pe['err_amcl'].max()))
    style(ax1, c)
    ax1.legend(frameon=False, fontsize=7, loc='upper left', labelcolor=c['ink'])
    # (b) blad detekcji vs odleglosc
    if de:
        d = de['distance']
        edges = np.arange(0.0, np.ceil(d.max()) + 0.5, 0.5)
        for key, color, label in (('err_total', c['amcl'], 'as reported by the robot'),
                                  ('err_percep', c['perc'], 'camera alone (true robot pose)')):
            ax2.scatter(d, 100 * de[key], s=6, color=color, alpha=0.25, linewidths=0,
                        rasterized=True)
            x, m = binned_median(d, 100 * de[key], edges)
            ax2.plot(x, m, color=color, linewidth=1.6, marker='o', markersize=3,
                     label=f'{label}, median')
        ax2.axvline(4.5, ymax=0.78, color=c['ink2'], linewidth=0.8, linestyle=(0, (3, 2)))
        ax2.text(4.65, 0.69, 'farther detections\nare ignored', transform=ax2.get_xaxis_transform(),
                 fontsize=6.3, color=c['ink2'], va='bottom',
                 bbox=dict(facecolor=c['surface'], edgecolor='none', pad=0.8, alpha=0.85))
        ax2.set_xlim(0, None)
        ax2.set_ylim(0, 1.3 * 100 * max(de['err_total'].max(), de['err_percep'].max()))
    ax2.set_xlabel('distance from camera to marker [m]')
    ax2.set_ylabel('cube position error [cm]')
    ax2.set_title('Error of single detections', fontsize=8.5, color=c['ink'], loc='left')
    style(ax2, c)
    ax2.legend(frameon=False, fontsize=7, loc='upper left', labelcolor=c['ink'])
    if n_false:
        print(f'na wykresie pominieto {n_false} falszywych identyfikacji')
    fig.tight_layout(pad=0.4, w_pad=1.2)
    return fig


def main():
    src, out = sys.argv[1], sys.argv[2]
    pe = load(f'{src}/pose_errors.csv')
    de = load(f'{src}/detections.csv')

    print(f'czas przebiegu: {pe["t"][-1]:.0f} s symulacji, {len(pe["t"])} probek, '
          f'{len(de.get("t", []))} detekcji')
    stats('blad polozenia: sama odometria', pe['err_odom'])
    stats('blad polozenia: odometria + AMCL', pe['err_amcl'])
    stats('blad kata: sama odometria', pe['yaw_err_odom'], np.degrees(1.0), 'st.')
    stats('blad kata: odometria + AMCL', pe['yaw_err_amcl'], np.degrees(1.0), 'st.')
    n_false = 0
    if de:
        # blad > 1 m = inna kostka/wzor odczytany jako to ID (falszywa identyfikacja)
        false = de['err_percep'] > FALSE_ID_ERR
        n_false = int(false.sum())
        print(f'falszywe identyfikacje (blad > {FALSE_ID_ERR:.0f} m): {n_false} detekcji, ID '
              f'{sorted(set(de["id"][false].astype(int).tolist()))}')
        de = {k: v[~false] for k, v in de.items()}
        stats('detekcja: blad calkowity', de['err_total'])
        stats('detekcja: sama percepcja', de['err_percep'])
        a, b = np.polyfit(de['distance'], de['err_radial'], 1)
        print(f'blad wzdluz promienia ~ {100 * a:+.1f} % odleglosci {100 * b:+.1f} cm '
              f'(ujemny = za blisko); poprzeczny: med |e| '
              f'{100 * np.median(np.abs(de["err_tangential"])):.1f} cm')
        for lo, hi in ((0, 2), (2, 3), (3, 4.5), (4.5, 9)):
            m = (de['distance'] >= lo) & (de['distance'] < hi)
            if m.any():
                print(f'  d {lo:.1f}-{hi:.1f} m: n={m.sum():4d}  percepcja med '
                      f'{100 * np.median(de["err_percep"][m]):5.1f} cm, wzdluz promienia med '
                      f'{100 * np.median(de["err_radial"][m]):+6.1f} cm, calkowity med '
                      f'{100 * np.median(de["err_total"][m]):5.1f} cm')

    setup()
    for theme, colors in THEMES.items():
        save(draw(pe, de, n_false, colors), out, theme)


if __name__ == '__main__':
    main()
