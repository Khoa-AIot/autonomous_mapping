"""Remove small obstacle blobs floating in free space from a saved map.

A person or a moving cart scanned while mapping leaves a small occupied blob
in the middle of a corridor. The rule: an 8-connected occupied cluster is
removed when its area is below max_area_m2 AND it is more than min_wall_gap_m
away from every large cluster (walls, furniture), so broken pieces of a
dotted wall are kept.

  python3 -m bounded_exploration_real.map_cleanup <map.yaml> [max_area_m2]
writes <map>_clean.yaml/.pgm next to the original (which is left untouched).
"""

from pathlib import Path
import sys

import numpy as np
import yaml
from PIL import Image

FREE, OCC, UNKNOWN = 254, 0, 205


def _label(mask):
    """8-connected labelling; scipy when available, small BFS otherwise."""
    try:
        from scipy.ndimage import label
        return label(mask, structure=np.ones((3, 3)))
    except ImportError:
        labels = np.zeros(mask.shape, np.int32)
        count = 0
        h, w = mask.shape
        for r0, c0 in zip(*np.nonzero(mask)):
            if labels[r0, c0]:
                continue
            count += 1
            stack = [(r0, c0)]
            labels[r0, c0] = count
            while stack:
                r, c = stack.pop()
                for dr in (-1, 0, 1):
                    for dc in (-1, 0, 1):
                        rr, cc = r + dr, c + dc
                        if 0 <= rr < h and 0 <= cc < w and mask[rr, cc] and not labels[rr, cc]:
                            labels[rr, cc] = count
                            stack.append((rr, cc))
        return labels, count


def clean_floating_blobs(pixels, resolution, max_area_m2=0.3, min_wall_gap_m=0.3):
    """pixels: map_saver trinary image (0 occupied, 254 free, 205 unknown).

    A cluster is removed when it is smaller than max_area_m2 and lies farther
    than min_wall_gap_m from every large cluster (walls, furniture). Unknown
    cells next to a blob are allowed: a person casts a LiDAR shadow.
    Returns (cleaned_pixels, removed_cluster_count, removed_cell_count).
    """
    occupied = pixels == OCC
    labels, count = _label(occupied)
    if count == 0:
        return pixels.copy(), 0, 0
    max_cells = max_area_m2 / (resolution * resolution)
    sizes = np.bincount(labels.ravel(), minlength=count + 1)
    small = sizes <= max_cells
    small[0] = False
    large_mask = occupied & ~small[labels]
    if large_mask.any():
        try:
            from scipy.ndimage import distance_transform_edt
            gap = distance_transform_edt(~large_mask) * resolution
        except ImportError:
            return pixels.copy(), 0, 0      # cannot tell blobs from wall pieces safely
        near_wall = np.zeros(count + 1, bool)
        np.logical_or.at(near_wall, labels[occupied], gap[occupied] <= min_wall_gap_m)
    else:
        near_wall = np.zeros(count + 1, bool)
    remove = small & ~near_wall
    mask = remove[labels]
    out = pixels.copy()
    out[mask] = FREE
    return out, int(remove.sum()), int(mask.sum())


def clean_map_file(yaml_path, max_area_m2=0.3):
    """Write <stem>_clean.yaml/.pgm; returns (clean_yaml_path, clusters, cells)."""
    yaml_path = Path(yaml_path)
    meta = yaml.safe_load(yaml_path.read_text())
    image_path = Path(meta['image'])
    if not image_path.is_absolute():
        image_path = yaml_path.parent / image_path
    pixels = np.array(Image.open(image_path).convert('L'))
    cleaned, clusters, cells = clean_floating_blobs(pixels, float(meta['resolution']), max_area_m2)
    out_image = image_path.with_name(image_path.stem + '_clean.pgm')
    Image.fromarray(cleaned).save(out_image)
    meta['image'] = out_image.name
    out_yaml = yaml_path.with_name(yaml_path.stem + '_clean.yaml')
    out_yaml.write_text(yaml.safe_dump(meta, sort_keys=False))
    return out_yaml, clusters, cells


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 1
    out, clusters, cells = clean_map_file(sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 0.3)
    print(f'{out}: removed {clusters} floating blob(s), {cells} cell(s)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
