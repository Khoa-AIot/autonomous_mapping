#!/usr/bin/env python3
"""Vẽ các hình tĩnh trong README. Hình ROI và thoát kẹt gọi thẳng code của mission.

    python3 docs/tools/make_figures.py       # cần numpy matplotlib
"""
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle, FancyArrowPatch, Polygon, Rectangle

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'bounded_exploration_real'))
from bounded_exploration_real.escape_planner import (  # noqa: E402
    DEFAULT_MOTIONS, choose_escape_motion, footprint_gap, simulate, transform_points)
from bounded_exploration_real.geometry import inside_rectangle, rectangle_corners  # noqa: E402

OUT = ROOT / 'docs/images'
plt.rcParams.update({
    'font.family': ['Inter', 'DejaVu Sans'], 'font.size': 11, 'figure.dpi': 130,
    'axes.spines.top': False, 'axes.spines.right': False, 'axes.edgecolor': '#8c959f',
    'axes.titlesize': 12.5, 'axes.titleweight': 'bold', 'axes.titlelocation': 'left',
    'mathtext.fontset': 'cm', 'savefig.facecolor': 'white', 'savefig.dpi': 170})
INK, MUTE, BLUE, GREEN, ORANGE, RED, PURPLE, GREY = (
    '#1f2328', '#59636e', '#0969da', '#1a7f37', '#bc4c00', '#cf222e', '#8250df', '#d0d7de')


def save(fig, name):
    fig.savefig(OUT / name, bbox_inches='tight', pad_inches=.15)
    plt.close(fig)


def arrow(ax, a, b, color=INK, style='<->', lw=1.3):
    ax.add_patch(FancyArrowPatch(a, b, arrowstyle=style, mutation_scale=11, color=color, lw=lw,
                                 shrinkA=0, shrinkB=0, zorder=6))


def robot(ax, x, y, yaw, hx=.515, hy=.30, **kw):
    pts = rectangle_corners(x, y, yaw, hx, hy)
    ax.add_patch(Polygon(pts, **{'fc': '#ffd8b5', 'ec': ORANGE, 'lw': 1.6, 'zorder': 5, **kw}))


def fig_roi():
    a, b, mu, psi = 5.0, 3.6, .80, math.radians(20)
    fig, ax = plt.subplots(figsize=(8.6, 5.6))
    ax.add_patch(Rectangle((-8, -6), 16, 12, fc='#ffebe9', ec='none'))
    ax.add_patch(Polygon(rectangle_corners(0, 0, psi, a, b), fc='#ffebe9', ec=BLUE, lw=2.2))
    ax.add_patch(Polygon(rectangle_corners(0, 0, psi, a - mu, b - mu), fc='#ddf4ff', ec=ORANGE,
                         lw=1.8, ls='--'))
    robot(ax, 0, 0, psi)
    c, s = math.cos(psi), math.sin(psi)
    w = lambda x, y: (c * x - s * y, s * x + c * y)
    arrow(ax, (0, 0), w(1.7, 0), RED, '-|>', 2); ax.text(*w(1.85, -.12), r"$x'$", color=RED, size=14)
    arrow(ax, (0, 0), w(0, 1.4), GREEN, '-|>', 2); ax.text(*w(-.1, 1.55), r"$y'$", color=GREEN, size=14)
    arrow(ax, w(0, -1.5), w(a, -1.5)); ax.text(*w(2.3, -1.3), r'$a$', size=16)
    arrow(ax, w(-2.4, 0), w(-2.4, b)); ax.text(*w(-2.85, 1.5), r'$b$', size=16)
    arrow(ax, w(a - mu, 1.2), w(a, 1.2)); ax.text(*w(a - mu + .22, 1.55), r'$\mu$', size=16)
    ax.plot([0, 2.6], [0, 0], color=MUTE, lw=1, ls=':')
    th = np.linspace(0, psi, 20); ax.plot(1.35 * np.cos(th), 1.35 * np.sin(th), color=MUTE, lw=1.2)
    ax.text(1.5, .1, r'$\psi_s$', size=14, color=MUTE)
    for (px, py), n in ((w(2.6, 1.9), r'$p_1$'), (w(4.6, -2.3), r'$p_2$'), (w(6.0, .6), r'$p_3$')):
        ok = inside_rectangle(px, py, 0, 0, psi, a - mu, b - mu)
        ax.plot(px, py, 'o' if ok else 'X', ms=9, color=GREEN if ok else RED, zorder=7)
        ax.text(px + (.5 if n == r'$p_2$' else .16), py + (-.35 if n == r'$p_2$' else .16), n, size=14, color=GREEN if ok else RED)
    ax.text(-7.7, 4.4, 'Ngoài đường cam: explorer coi là tường,\nNav2 coi là vùng cấm', color=RED, size=10)
    ax.text(*w(-4.75, -3.35), 'biên nhiệm vụ', color=BLUE, size=10, rotation=20, va='bottom')
    ax.text(*w(-3.9, -2.72), 'biên cho tâm robot', color=ORANGE, size=10, rotation=20, va='bottom')
    ax.set(xlim=(-8, 8), ylim=(-5.7, 5.7), aspect='equal'); ax.axis('off')
    save(fig, 'hinh_roi.png')


def fig_room():
    fig, ax = plt.subplots(figsize=(9, 4.9))
    wall = dict(fc='#57606a', ec='none', zorder=3)
    ax.add_patch(Rectangle((0, 0), 13, 8.2, fc='#eaeef2', ec='none'))
    ax.add_patch(Rectangle((0, .6), 9.6, 2.0, fc='white', ec='none'))
    ax.add_patch(Rectangle((2.6, 2.6), 5.4, 3.3, fc='white', ec='none'))
    ax.add_patch(Rectangle((0, .45), 13, .15, **wall))
    ax.add_patch(Rectangle((0, 2.6), 4.6, .15, **wall)); ax.add_patch(Rectangle((6.0, 2.6), 7, .15, **wall))
    ax.add_patch(Rectangle((2.45, 2.6), .15, 5.6, **wall)); ax.add_patch(Rectangle((8.0, 2.6), .15, 5.6, **wall))
    ax.plot([9.6, 9.6], [.65, 2.55], color=GREEN, lw=5, zorder=4)
    ax.plot([2.65, 7.95], [5.9, 5.9], color='#d4a72c', lw=5, zorder=4)
    robot(ax, 1.3, 1.6, 0)
    ax.add_patch(Circle((5.3, 5.55), 2.5, fc='none', ec=PURPLE, lw=1.3, ls='--', zorder=4))
    arrow(ax, (5.3, 5.55), (5.3 + 2.5 * math.cos(2.35), 5.55 + 2.5 * math.sin(-.9) + 0), PURPLE, '-|>', 1.2)
    ax.text(3.45, 4.15, r'$R_p$', color=PURPLE, size=14)
    ax.plot([5.3], [5.55], 'o', color='#9a6700', zorder=6); ax.plot([9.3], [1.6], 'o', color=GREEN, zorder=6)
    arrow(ax, (4.6, 2.68), (6.0, 2.68), RED); ax.text(6.15, 2.12, r'$W_e\approx1{,}4$ m', color=RED, size=13)
    arrow(ax, (2.62, 4.95), (7.98, 4.95), BLUE); ax.text(5.55, 4.5, r'$W_l\geq3$ m', color=BLUE, size=13)
    arrow(ax, (8.75, .6), (8.75, 2.6), GREEN); ax.text(7.0, 1.2, r'$W_e\approx2$ m', color=GREEN, size=13)
    ax.text(9.85, 1.45, 'Frontier hành lang:\nđi trước', color=GREEN, size=11, weight='bold', va='center')
    ax.text(5.3, 6.35, 'Frontier phòng: để sau', color='#9a6700', size=11, weight='bold', ha='center')
    ax.text(10.1, 5.4, 'chưa biết', color=MUTE, ha='center')
    ax.set(xlim=(0, 13), ylim=(.2, 8.15), aspect='equal'); ax.axis('off')
    save(fig, 'hinh_hanh_lang_phong.png')


def fig_cost():
    v, w, rs = .20, .40, 1.5
    data = {'A': (40, 4.0, 3.8, 3.9, .5, BLUE), 'B': (100, 8.5, 8.0, 8.1, 2.0, ORANGE)}
    fig, (l, r) = plt.subplots(1, 2, figsize=(10.4, 4.2), gridspec_kw={'width_ratios': [1.05, 1]})
    robot(l, 0, 0, 0); arrow(l, (0, 0), (1.6, 0), RED, '-|>', 2)
    l.text(1.75, .12, 'hướng robot', color=RED, size=10)
    n = np.linspace(8, 260, 300)
    for name, (cells, dg, dc, dm, dth, col) in data.items():
        ang = dth if name == 'B' else -dth
        cx, cy = dc * math.cos(ang), dc * math.sin(ang)
        half = cells * .05 / 2
        t = np.array([-math.sin(ang), math.cos(ang)])
        l.plot([cx - half * t[0], cx + half * t[0]], [cy - half * t[1], cy + half * t[1]], color=col, lw=5)
        l.plot([0, cx], [0, cy], color=col, lw=1.2, ls='--')
        l.text(cx + (.35 if name == 'A' else -.3), cy + (-.1 if name == 'A' else .4),
               f'{name}: n = {cells} ô', color=col, weight='bold', ha='left' if name == 'A' else 'right')
        th = np.linspace(0, ang, 30); rr = 1.7 if name == 'A' else 1.0
        l.plot(rr * np.cos(th), rr * np.sin(th), color=col, lw=1.2)
        l.text((rr + .3) * math.cos(ang / 2), (rr + .3) * math.sin(ang / 2) + (-.28 if name == 'A' else .1),
               rf'$\Delta\theta_{name}$', color=col, size=12)
        D = max(dg + dc, 2 * dm) - rs
        T = dg / v + dth / w
        r.plot(n, D / n + T / np.sqrt(n), color=col, lw=2)
        C = D / cells + T / math.sqrt(cells)
        r.plot(cells, C, 'o', color=col, ms=8)
        r.annotate(rf'$C_{{0{name}}}={C:.2f}$'.replace('.', '{,}'), (cells, C), xytext=(10, 10),
                   textcoords='offset points', color=col, size=13)
        print(name, 'D', round(D, 2), 'T', round(T, 2), 'C', round(C, 3))
    l.set(aspect='equal', xlim=(-7, 7), ylim=(-3.2, 9)); l.axis('off')
    l.set_title('Hai frontier ứng viên')
    r.set(xlabel='kích thước cụm n (ô 0,05 m)', ylabel='chi phí $C_{0j}$ (thấp hơn = đi trước)', ylim=(0, 14))
    r.set_title('Cụm lớn thì rẻ, xa và lệch hướng thì đắt'); r.grid(color=GREY, lw=.6, alpha=.7)
    fig.tight_layout(); save(fig, 'hinh_chi_phi.png')


def fig_inflation():
    d = np.linspace(0, .85, 1000)
    rin, R, k = .30, .61, 1.0
    cost = np.where(d <= rin, 99, np.where(d <= R, 1 + np.floor(97 * (np.floor(
        252 * np.exp(-k * (d - rin))) - 1) / 251), 0))
    fig, (l, r) = plt.subplots(1, 2, figsize=(10.4, 3.7), gridspec_kw={'width_ratios': [1.15, 1]})
    l.fill_between(d, cost, color='#fff1e5'); l.plot(d, cost, color=ORANGE, lw=2)
    l.axhline(50, color=RED, ls='--', lw=1.3); l.text(.63, 53, 'ngưỡng chặn 50', color=RED, size=10)
    for x, t in ((rin, r'$r_{in}$'), (R, r'$R_{inf}$')):
        l.axvline(x, color=MUTE, lw=1, ls=':'); l.text(x + .01, 103, t, size=13, color=MUTE)
    l.set(xlabel='khoảng cách d tới vật cản (m)', ylabel=r'cost $\hat c$ (0 đến 100)', ylim=(0, 112), xlim=(0, .85))
    l.set_title('Cost quanh một vật cản', pad=14)
    for y0, W in ((1.75, 2.0), (0.0, 1.2)):
        for y in (y0, y0 + W):
            r.plot([0, 5], [y, y], color='#57606a', lw=5, solid_capstyle='butt')
        r.add_patch(Rectangle((0, y0), 5, min(R, W), fc='#ffd8b5', ec='none'))
        r.add_patch(Rectangle((0, max(y0, y0 + W - R)), 5, min(R, W), fc='#ffd8b5', ec='none'))
        if W > 2 * R:
            r.add_patch(Rectangle((0, y0 + R), 5, W - 2 * R, fc='#dafbe1', ec='none'))
        r.text(2.5, y0 + W / 2, 'còn chỗ đặt goal' if W > 2 * R else 'bị chặn hoàn toàn', ha='center',
               va='center', color=GREEN if W > 2 * R else RED, weight='bold')
        arrow(r, (5.2, y0), (5.2, y0 + W)); r.text(5.32, y0 + W / 2, f'{W:.1f} m'.replace('.', ','), va='center')
    r.set(xlim=(-.1, 6.1), ylim=(-.15, 3.95)); r.axis('off'); r.set_title('Lối 2,0 m và lối 1,2 m', pad=14)
    fig.tight_layout(); save(fig, 'hinh_inflation.png')


def fig_escape():
    hx, hy = .515, .30
    fig, (s, l, r) = plt.subplots(1, 3, figsize=(12.6, 3.9), gridspec_kw={'width_ratios': [.8, 1.1, 1]})
    # đứng yên
    s.add_patch(Circle((0, 0), .15, fc='#ddf4ff', ec=BLUE, ls='--', lw=1.4))
    t = np.linspace(0, 1, 60); rng = np.random.default_rng(3)
    s.plot(.05 * np.cumsum(rng.normal(size=60)) / 5, .05 * np.cumsum(rng.normal(size=60)) / 5, color=PURPLE, lw=1.4)
    s.plot(0, 0, '+', color=INK, ms=11, mew=2)
    arrow(s, (0, 0), (.15 * math.cos(.7), .15 * math.sin(.7)), BLUE, '-|>')
    s.text(.035, .075, '0,15 m', color=BLUE, size=10, ha='right')
    s.text(0, -.2, 'vết đi trong 15 s nằm gọn\ntrong vòng: coi là kẹt', ha='center', va='top', color=MUTE, size=10)
    s.set(xlim=(-.24, .24), ylim=(-.31, .2), aspect='equal'); s.axis('off'); s.set_title('1. Phát hiện kẹt')
    # LiDAR trong khe cửa: tường hai bên lệch, vật phía trước
    px = np.r_[np.linspace(-.1, .9, 40), np.linspace(-.1, .9, 40), np.full(25, .60)]
    py = np.r_[np.full(40, .36), np.full(40, -.42), np.linspace(-.42, .36, 25)]
    gap = footprint_gap(px, py, hx, hy)
    best = choose_escape_motion(px, py, hx, hy)
    print('gap now', gap, 'chosen', best)
    robot(l, 0, 0, 0)
    l.plot(px, py, '.', color=RED, ms=5, zorder=6)
    bx = -.05 * 1.5
    robot(l, bx, 0, 0, fc='none', ec=GREEN, ls='--')
    arrow(l, (-.55, 0), (-.95, 0), GREEN, '-|>', 2.4)
    l.text(-.75, .08, 'lùi', color=GREEN, weight='bold', ha='center')
    arrow(l, (.2, .30), (.2, .36), INK, '<->', 1); l.text(.24, .43, rf'$g_{{now}}={gap:.2f}$ m'.replace('.', '{,}'), size=12)
    l.text(.2, -.56, 'điểm LiDAR', color=RED, size=10, ha='center')
    l.set(xlim=(-1.05, 1.0), ylim=(-.72, .62), aspect='equal'); l.axis('off')
    l.set_title('2. Đo khe hở quanh thân xe')
    names = {'back': 'lùi', 'forward': 'tiến', 'turn_left': 'quay trái', 'turn_right': 'quay phải',
             'back_left': 'lùi cua trái', 'back_right': 'lùi cua phải',
             'forward_left': 'tiến cua trái', 'forward_right': 'tiến cua phải'}
    rows = []
    for name, lin, ang in DEFAULT_MOTIONS:
        gaps = [footprint_gap(*transform_points(px, py, *p), hx, hy) for p in simulate(lin * .05, ang * .15, 1.5)]
        rows.append((names[name], min(gaps), name == best[0]))
    rows = rows[::-1]
    r.barh([x[0] for x in rows], [x[1] * 100 for x in rows], color=[GREEN if x[2] else GREY for x in rows], height=.62)
    r.axvline(gap * 100, color=RED, ls='--', lw=1.3)
    r.text(gap * 100 + .1, 7.62, 'khe hiện tại', color=RED, size=9.5)
    r.set(xlabel='khe hở nhỏ nhất dọc động tác (cm)', xlim=(0, gap * 100 * 1.35)); r.tick_params(axis='y', length=0)
    r.set_title('3. Thử 8 động tác, chọn 1', pad=16)
    fig.tight_layout(); save(fig, 'hinh_thoat_ket.png')


if __name__ == '__main__':
    OUT.mkdir(parents=True, exist_ok=True)
    for f in (fig_roi, fig_room, fig_cost, fig_inflation, fig_escape):
        f()
