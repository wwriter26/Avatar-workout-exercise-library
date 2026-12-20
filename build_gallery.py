"""Build an offline gallery for a selection of exercise IDs, without the fitness app."""
import argparse
import json
from pathlib import Path
from shutil import copyfile

import numpy as np
from PIL import Image, ImageDraw
from render import HERE, Motion, catalog, movie, selected
from studio import Scene, model
from foundation import SHINS


def targets_image(scene, row):
    views = [scene.render(0, 640, 2, [az, 1, 0, .90, 1.99], row)[0][:, 160:480]
             for az in (0, 180)]
    return Image.fromarray(np.concatenate(views, axis=1))


def make_preview(scene, row, root):
    for field, t in (('start', 0), ('work_pose', row.get('work', .5))):
        image, _ = scene.render(t, 360)
        Image.fromarray(image).save(root / row[field])
    poses = Image.new('RGB', (864, 482), '#191614')
    ImageDraw.Draw(poses).text((10, 12), f"{row['number']:03}   {row['name']}", fill='#ffab86')
    for j in range(8):
        pose, _ = scene.render(j / 8, 216)
        poses.paste(Image.fromarray(pose), (216 * (j % 4), 50 + 216 * (j // 4)))
    poses.save(root / row['proof'], quality=94)


def build(numbers, table, root, size):
    if root.resolve() == HERE:
        raise ValueError('Use a separate folder so the full catalog is preserved')
    for folder in ('loops', 'maps', 'poses', 'proof'):
        (root / folder).mkdir(exist_ok=True, parents=True)
    full = Scene('master', {})
    anterior = model('master')
    for part in anterior.parts:
        if part.bone.startswith('shin'):
            part.material = {'bone': 'calves', 'calves': 'suit'}.get(part.material, part.material)
    shin = Scene('master', {}, anterior)
    data = []
    for i in numbers:
        key = f'{i:03}'
        row = dict(table[i], video=f'loops/{key}.mp4', start=f'poses/{key}-start.webp',
                   work_pose=f'poses/{key}-work.webp', proof=f'proof/{key}.jpg', map=f'maps/{key}.webp')
        scene = Motion(i, row)
        movie(scene, root / row['video'], size, row['fps'], row['frames'], None)
        make_preview(scene, row, root)
        poster = shin if i in SHINS or i in (196, 651) else full
        targets_image(poster, row).save(root / row['map'], quality=92)
        print(key, row['name'], flush=True)
        data.append(row)
    for name in ('LICENSE', 'MEDIA-LICENSE.md'):
        copyfile(HERE / name, root / name)
    text = json.dumps(data, ensure_ascii=False, indent=2)
    (root / 'catalog.json').write_text(text + '\n', encoding='utf-8')
    template = (HERE / 'gallery.html').read_text(encoding='utf-8')
    template = template.replace('href="Reviews.csv" download>Reviews', 'href="MEDIA-LICENSE.md">License')
    template = template.replace('href="Overview.jpg">Overview', 'href="catalog.json">Catalog')
    template = template.replace(' · HD', f' · {size}px').replace('·   HD', f'·   {size}px')
    page = template.replace('/*CATALOG*/', json.dumps(data).replace('<', r'\u003c'))
    (root / 'index.html').write_text(page, encoding='utf-8')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('ids', help='One number, comma-separated IDs, a range or all')
    parser.add_argument('--size', type=int, default=720)
    parser.add_argument('--output', type=Path, default=Path('gallery'))
    args = parser.parse_args()
    if args.size % 2 or not 64 <= args.size <= 2160:
        parser.error('Use an even pixel size from 64 to 2160')
    rows = catalog()
    build(list(rows) if args.ids == 'all' else selected(args.ids, rows), rows, args.output, args.size)
