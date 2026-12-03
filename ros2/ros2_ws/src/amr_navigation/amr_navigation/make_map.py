"""Generate the static Nav2 map (PGM + YAML) from cell_layout.yaml. Usage: make_map.py <layout.yaml> <out_dir>"""
import os
import sys

import yaml


def main():
    layout, out = sys.argv[1], sys.argv[2]
    m = yaml.safe_load(open(layout))['map']
    res, (ox, oy), (sx, sy) = m['resolution'], m['origin'], m['size']
    w, h = int(round(sx / res)), int(round(sy / res))
    grid = [[254] * w for _ in range(h)]                 # free
    for ob in m['obstacles']:
        x0, y0, x1, y1 = ob['box'] if isinstance(ob, dict) else ob
        for r in range(h):
            yc = oy + (h - 1 - r + 0.5) * res             # PGM row 0 = top (max y)
            if not (y0 <= yc <= y1):
                continue
            for c in range(w):
                xc = ox + (c + 0.5) * res
                if x0 <= xc <= x1:
                    grid[r][c] = 0                        # occupied
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, 'cell_map.pgm'), 'wb') as f:
        f.write(f'P5\n{w} {h}\n255\n'.encode())
        f.write(bytes(v for row in grid for v in row))
    with open(os.path.join(out, 'cell_map.yaml'), 'w') as f:
        f.write(f'image: cell_map.pgm\nmode: trinary\nresolution: {res}\norigin: [{ox}, {oy}, 0.0]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    print(f'map {w}x{h} @ {res} m -> {out}')


if __name__ == '__main__':
    main()
