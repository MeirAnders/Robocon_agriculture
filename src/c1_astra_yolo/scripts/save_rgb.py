"""Read only ost.yaml, verify the calibration, never overwrite an existing file."""
import argparse
import math
from pathlib import Path
import tarfile

import yaml


def save(archive, dest):
    with tarfile.open(archive, 'r:gz') as f:
        members = [m for m in f.getmembers() if m.name in ('ost.yaml', './ost.yaml')
                   and m.isfile() and 0 < m.size < 128 * 1024]
        if len(members) != 1:
            raise ValueError('No unique ost.yaml found')
        raw = f.extractfile(members[0]).read()
    cal = yaml.safe_load(raw)
    if (cal['image_width'], cal['image_height']) != (640,480):
        raise ValueError('Expected RGB 640x480')
    if cal['camera_name'] != 'astra_pro_rgb':
        raise ValueError('Expected astra_pro_rgb. Verify this calibration belongs to the RGB lens.')
    for field, count, idx in [('camera_matrix',9,4), ('projection_matrix',12,5)]:
        values = cal[field]['data']
        if len(values) != count or not all(map(math.isfinite, values)) or min(values[0],values[idx]) <= 0:
            raise ValueError('Invalid ' + field)
    dest.parent.mkdir(exist_ok=True,parents=True)
    with dest.open('xb') as f:
        f.write(raw)
    print('已保存', dest)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--archive', default='/tmp/calibrationdata.tar.gz')
    parser.add_argument('--out', default='~/Desktop/camera_info/astra_pro_rgb_640x480.yaml')
    args = parser.parse_args()
    save(Path(args.archive).expanduser(), Path(args.out).expanduser())
