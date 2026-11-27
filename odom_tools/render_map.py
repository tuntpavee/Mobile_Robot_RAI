#!/usr/bin/env python3
"""Render a Nav2/slam_toolbox map (.pgm + .yaml) as a readable PNG.

Usage: python3 render_map.py <map.yaml> <out.png>
Free = white, occupied = dark, unknown = light gray. Axes in metres (map frame),
1 m grid, scale bar, and the map origin (where mapping started) marked.
"""
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def load_yaml(path):
    meta = {}
    for line in Path(path).read_text().splitlines():
        if ':' in line:
            k, v = line.split(':', 1)
            meta[k.strip()] = v.strip()
    meta['resolution'] = float(meta['resolution'])
    meta['origin'] = [float(x) for x in meta['origin'].strip('[]').split(',')]
    return meta


def load_pgm(path):
    data = Path(path).read_bytes()
    tokens, i = [], 0
    while len(tokens) < 4:  # magic, width, height, maxval (skip comments)
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            i = data.index(b'\n', i) + 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        tokens.append(data[i:j])
        i = j
    i += 1
    w, h = int(tokens[1]), int(tokens[2])
    return np.frombuffer(data, dtype=np.uint8, count=w * h, offset=i).reshape(h, w)


def main():
    yaml_path, out = sys.argv[1], sys.argv[2]
    meta = load_yaml(yaml_path)
    img = load_pgm(Path(yaml_path).parent / meta['image'])
    res, (ox, oy, _) = meta['resolution'], meta['origin']
    h, w = img.shape

    # map_saver trinary: 254 free, 0 occupied, 205 unknown
    rgb = np.full((h, w, 3), 0.86)
    rgb[img >= 250] = (1.0, 1.0, 1.0)
    rgb[img <= 50] = (0.13, 0.15, 0.20)

    # crop to the explored area (+0.5 m margin)
    known = np.argwhere(img != 205)
    pad = int(0.5 / res)
    r0, c0 = np.maximum(known.min(0) - pad, 0)
    r1, c1 = np.minimum(known.max(0) + pad, [h - 1, w - 1])
    rgb = rgb[r0:r1 + 1, c0:c1 + 1]
    # image row 0 is the top (max y)
    x_min, x_max = ox + c0 * res, ox + (c1 + 1) * res
    y_max, y_min = oy + (h - r0) * res, oy + (h - r1 - 1) * res

    fig, ax = plt.subplots(figsize=(8, 8 * (y_max - y_min) / (x_max - x_min) + 0.6), dpi=160)
    ax.imshow(rgb, extent=(x_min, x_max, y_min, y_max), interpolation='nearest')
    ax.set_xticks(np.arange(np.ceil(x_min), x_max, 1.0))
    ax.set_yticks(np.arange(np.ceil(y_min), y_max, 1.0))
    ax.grid(color='#4a7bd0', alpha=0.25, linewidth=0.6)
    ax.set_xlabel('x (m, map frame)')
    ax.set_ylabel('y (m, map frame)')

    ax.plot(0, 0, marker='o', markersize=7, color='#d0482f', zorder=5)
    ax.annotate('mapping start', (0, 0), xytext=(8, 8), textcoords='offset points',
                color='#d0482f', fontsize=9, fontweight='bold')

    # 1 m scale bar, bottom-left
    sx, sy = x_min + 0.3, y_min + 0.3
    ax.plot([sx, sx + 1.0], [sy, sy], color='black', linewidth=3, solid_capstyle='butt')
    ax.text(sx + 0.5, sy + 0.12, '1 m', ha='center', fontsize=9)

    free = int((img >= 250).sum())
    ax.set_title(f'iRED room map (partial) - slam_toolbox, {res * 100:.0f} cm cells\n'
                 f'explored free area {free * res * res:.1f} m²', fontsize=11)
    fig.tight_layout()
    fig.savefig(out)
    print(f'wrote {out}: map {w}x{h} px, shown x {x_min:.1f}..{x_max:.1f} m, y {y_min:.1f}..{y_max:.1f} m')


if __name__ == '__main__':
    main()
