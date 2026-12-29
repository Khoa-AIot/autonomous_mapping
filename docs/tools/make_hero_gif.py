#!/usr/bin/env python3
"""Ảnh động đầu README: minh họa nguyên lý dò frontier trên world X5.

Đây KHÔNG phải bản ghi Gazebo hay robot thật. Script đọc các hộp tường trong
x5_building.sdf, giả lập tia LiDAR 2D lý tưởng và chọn frontier bằng cùng công
thức chi phí xuất phát C_0j và cùng luật "hành lang trước, phòng sau" như code
C++, nhưng bỏ qua Nav2, SLAM, nhiễu và bước quy hoạch động nhiều goal.

    python3 docs/tools/make_hero_gif.py      # cần numpy scipy matplotlib pillow
"""
import heapq
import io
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from PIL import Image
from scipy import ndimage as ndi

ROOT = Path(__file__).resolve().parents[2]
RES = 0.10
LIDAR_R = 12.0
CLEAR = 0.40                       # khoảng cách tâm robot tới tường khi lập đường
V, W, RS = 0.20, 0.40, 1.5         # m/s, rad/s, m: như explorer.yaml / nav_config.py
DOOR_MAX, ROOM_MIN, PROBE = 1.6, 3.0, 2.5
MIN_CLUSTER_M = 0.75
START = (12.58, 4.16, math.pi)
N8 = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


def load_world():
    root = ET.parse(ROOT / 'yumi_exploration_sim/worlds/x5_building.sdf').getroot()
    walls = next(m for m in root.iter('model') if m.get('name') == 'map_walls')
    boxes = []
    for c in walls.iter('collision'):
        x, y = map(float, c.find('pose').text.split()[:2])
        sx, sy = map(float, c.find('.//size').text.split()[:2])
        boxes.append((x - sx / 2, y - sy / 2, x + sx / 2, y + sy / 2))
    b = np.array(boxes)
    x0, y0 = b[:, 0].min() - 1, b[:, 1].min() - 1
    w = int((b[:, 2].max() + 1 - x0) / RES)
    h = int((b[:, 3].max() + 1 - y0) / RES)
    occ = np.zeros((h, w), bool)
    for bx0, by0, bx1, by1 in boxes:
        occ[round((by0 - y0) / RES):max(round((by1 - y0) / RES), round((by0 - y0) / RES) + 1),
            round((bx0 - x0) / RES):max(round((bx1 - x0) / RES), round((bx0 - x0) / RES) + 1)] = True
    return occ, x0, y0


def scan(occ, known, r, c):
    ang = np.linspace(-math.pi, math.pi, 1440, endpoint=False)
    alive = np.ones(ang.size, bool)
    for d in np.arange(0, LIDAR_R / RES, 0.5):
        rr = np.round(r + d * np.sin(ang)).astype(int)
        cc = np.round(c + d * np.cos(ang)).astype(int)
        alive &= (rr >= 0) & (cc >= 0) & (rr < occ.shape[0]) & (cc < occ.shape[1])
        if not alive.any():
            break
        i = np.flatnonzero(alive)
        hit = occ[rr[i], cc[i]]
        known[rr[i], cc[i]] = np.where(hit, 100, 0)
        alive[i[hit]] = False


def dijkstra(ok, src):
    dist = np.full(ok.shape, np.inf)
    prev = {}
    dist[src] = 0
    q = [(0.0, src)]
    while q:
        d, (r, c) = heapq.heappop(q)
        if d > dist[r, c]:
            continue
        for dr, dc in N8:
            a, b = r + dr, c + dc
            if 0 <= a < ok.shape[0] and 0 <= b < ok.shape[1] and ok[a, b]:
                nd = d + math.hypot(dr, dc)
                if nd < dist[a, b] - 1e-9:
                    dist[a, b] = nd
                    prev[a, b] = (r, c)
                    heapq.heappush(q, (nd, (a, b)))
    return dist, prev


def room_like(free, clear, geo, g):
    """Bản Python của classify_room_frontiers() trong room_priority.cpp."""
    p = math.ceil(PROBE / RES)
    best = {g: clear[g]}
    q = [(-clear[g], g)]
    entrance = local = 0.0
    while q:
        v, (r, c) = heapq.heappop(q)
        v = -v
        if v < best[r, c]:
            continue
        local = max(local, clear[r, c])
        d2 = (r - g[0]) ** 2 + (c - g[1]) ** 2
        if d2 >= (p - 2) ** 2 and geo[r, c] < geo[g] - p / 2:
            entrance = max(entrance, v)
            continue
        for dr, dc in N8:
            a, b = r + dr, c + dc
            if not (0 <= a < free.shape[0] and 0 <= b < free.shape[1]) or not free[a, b]:
                continue
            if (a - g[0]) ** 2 + (b - g[1]) ** 2 > p * p:
                continue
            nv = min(v, clear[a, b])
            if nv > best.get((a, b), 0):
                best[a, b] = nv
                heapq.heappush(q, (-nv, (a, b)))
    return 0 < 2 * entrance * RES < DOOR_MAX and 2 * local * RES >= ROOM_MIN


def frontiers(known, pose):
    r, c, yaw = pose
    occ = known == 100
    free = known == 0
    clear = ndi.distance_transform_edt(~occ)
    ok = free & (clear * RES >= CLEAR)
    ok[r, c] = True
    geo, prev = dijkstra(ok, (r, c))
    unknown = known < 0
    edge = unknown & ndi.binary_dilation(free & np.isfinite(geo), np.ones((3, 3))) \
        & (clear * RES > CLEAR)
    lab, n = ndi.label(edge, np.ones((3, 3)))
    out = []
    for k in range(1, n + 1):
        cells = np.argwhere(lab == k)
        if len(cells) * RES < MIN_CLUSTER_M:
            continue
        mu = cells.mean(0)
        near = np.argwhere(ndi.binary_dilation(lab == k, np.ones((3, 3))) & np.isfinite(geo))
        if not len(near):
            continue
        g = tuple(near[np.argmin(((near - mu) ** 2).sum(1))])
        cc = cells[np.argmin(((cells - mu) ** 2).sum(1))]
        dgeo = geo[g] * RES
        rob = np.array([r, c])
        dist = max(dgeo + np.hypot(*(cc - rob)) * RES, 2 * np.hypot(*(mu - rob)) * RES) - RS
        head = math.atan2(cc[0] - r, cc[1] - c) - yaw
        turn = abs(math.atan2(math.sin(head), math.cos(head)))
        size = len(cells) * RES / 0.05         # quy về số ô của lưới 0,05 m
        cost = dist / size + (dgeo / V + turn / W) / math.sqrt(size)
        out.append({'cells': cells, 'g': g, 'cost': cost, 'room': room_like(free, clear, geo, g)})
    return out, geo, prev


def main():
    occ, x0, y0 = load_world()
    known = np.full(occ.shape, -1, np.int16)
    r, c = round((START[1] - y0) / RES), round((START[0] - x0) / RES)
    yaw = START[2]
    scan(occ, known, r, c)
    trail = [(r, c)]
    frames = []
    travelled = 0.0
    blocked = []

    def draw(fr, goal, path, title):
        fig = plt.figure(figsize=(8.6, 6.2), dpi=100, facecolor='#0d1117')
        ax = fig.add_axes([0.005, 0.01, 0.655, 0.98])
        img = np.full((*known.shape, 3), (22, 27, 34), np.uint8)
        img[known == 0] = (222, 230, 238)
        img[known == 100] = (88, 166, 255)
        for f in fr:
            img[f['cells'][:, 0], f['cells'][:, 1]] = (210, 153, 34) if f['room'] else (46, 200, 90)
        ax.imshow(img, origin='lower', interpolation='nearest')
        for f in fr:
            ax.plot(f['g'][1], f['g'][0], 'o', ms=5, color='#d29922' if f['room'] else '#2ea043',
                    mec='#0d1117', mew=.6)
        t = np.array(trail)
        ax.plot(t[:, 1], t[:, 0], color='#8b5cf6', lw=1.5, alpha=.8)
        if path is not None and len(path) > 1:
            pa = np.array(path)
            ax.plot(pa[:, 1], pa[:, 0], color='#f778ba', lw=1.6, ls=(0, (3, 2)))
        if goal:
            ax.plot(goal[1], goal[0], '*', ms=15, color='#f778ba', mec='#0d1117')
        L, B = .515 / RES, .30 / RES
        cs, sn = math.cos(yaw), math.sin(yaw)
        body = [(cs * a - sn * b + c, sn * a + cs * b + r) for a, b in
                ((L, B), (L, -B), (-L, -B), (-L, B))]
        ax.add_patch(plt.Polygon(body, fc='#ff7b72', ec='#0d1117', lw=.8, zorder=5))
        ax.set_xlim(0, occ.shape[1]); ax.set_ylim(0, occ.shape[0]); ax.axis('off')
        tx = lambda y, s, **k: fig.text(.685, y, s, color=k.pop('color', '#e6edf3'),
                                       family='Inter', **k)
        tx(.90, 'Yumi tự dò map', fontsize=17, weight='bold')
        tx(.855, 'World X5, dựng từ map thật', fontsize=10.5, color='#8b949e')
        tx(.76, title, fontsize=12, weight='bold',
           color='#2ea043' if 'lang' in title else '#d29922' if 'phòng' in title else '#58a6ff')
        area = (known == 0).sum() * RES ** 2
        tx(.685, f'{area:.0f} m²', fontsize=20, weight='bold')
        tx(.65, 'diện tích trống đã biết', fontsize=9.5, color='#8b949e')
        tx(.575, f'{travelled:.0f} m', fontsize=20, weight='bold')
        tx(.54, 'quãng đường', fontsize=9.5, color='#8b949e')
        leg = fig.legend(handles=[
            Patch(fc='#ff7b72', label='robot 1,03 × 0,60 m'),
            Line2D([], [], color='#8b5cf6', lw=2, label='đường đã đi'),
            Line2D([], [], color='#f778ba', lw=0, marker='*', ms=11, label='goal đang chọn'),
            Patch(fc='#2ec85a', label='frontier hành lang'),
            Patch(fc='#d29922', label='frontier phòng (để sau)'),
            Patch(fc='#58a6ff', label='tường'),
            Patch(fc='#dee6ee', label='trống'),
            Patch(fc='#161b22', ec='#8b949e', label='chưa biết')],
            loc='lower left', bbox_to_anchor=(.675, .10), frameon=False, labelcolor='#e6edf3',
            prop={'family': 'Inter', 'size': 9.5}, handlelength=1.4, labelspacing=.65)
        leg.set_zorder(9)
        tx(.045, 'Minh họa nguyên lý, không phải\nbản ghi Gazebo hay robot thật', fontsize=8,
           color='#8b949e')
        buf = io.BytesIO(); fig.savefig(buf, facecolor=fig.get_facecolor()); plt.close(fig)
        frames.append(Image.open(buf).convert('RGB'))

    for step in range(400):
        fr, geo, prev = frontiers(known, (r, c, yaw))
        fr = [f for f in fr if not any(np.hypot(f['g'][0] - b[0], f['g'][1] - b[1]) * RES < .75
                                       for b in blocked)]
        cand = [f for f in fr if not f['room']] or fr
        if not cand:
            draw([], None, None, 'Hết frontier: xong')
            break
        best = min(cand, key=lambda f: f['cost'])
        path = [best['g']]
        while path[-1] in prev:
            path.append(prev[path[-1]])
        path = path[::-1]
        before = (known >= 0).sum()
        phase = 'Đang quét phòng' if best['room'] else 'Đang quét hành lang'
        gap = int(1.6 / RES)
        for k in range(1, len(path)):
            nr, nc = path[k]
            travelled += math.hypot(nr - r, nc - c) * RES
            back = path[max(0, k - 5)]
            yaw = math.atan2(nr - back[0], nc - back[1])
            r, c = nr, nc
            trail.append((r, c))
            if k % 3 == 0 or k == len(path) - 1:
                scan(occ, known, r, c)
            if k % gap == 0:
                draw(fr, best['g'], path[k:], phase)
            if k % 25 == 0 and (known[best['cells'][:, 0], best['cells'][:, 1]] >= 0).mean() > .9:
                break       # frontier đã lộ hết, chọn lại
        if (known >= 0).sum() - before < 15:
            blocked.append(best['g'])
    print('frames', len(frames), 'travelled', round(travelled), 'steps', step,
          'coverage', round((known == 0).sum() * RES ** 2), 'm2')
    pal = frames[len(frames) // 2].quantize(48, dither=Image.Dither.NONE)
    q = [f.quantize(palette=pal, dither=Image.Dither.NONE) for f in frames]
    out = ROOT / 'docs/images/kham_pha_x5.gif'
    q[0].save(out, save_all=True, append_images=q[1:], duration=[110] * (len(q) - 1) + [3500],
              loop=0, optimize=True)
    print(out, out.stat().st_size // 1024, 'KB')
    frames[len(frames) // 3].save('/tmp/f1.png'); frames[-1].save('/tmp/f2.png')


if __name__ == '__main__':
    main()
