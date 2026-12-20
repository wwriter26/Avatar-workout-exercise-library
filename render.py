"""Render the TrainrSync exercise collection locally."""
import argparse
import json
import os
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / 'engine'))
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
from PIL import Image
from rig import Motion, MUSCLES, validate_motion

AUTHORS = {'pilot', 'core', 'legs', 'press', 'pull', 'lower', 'upper', 'trunk',
           'push', 'mobility', 'wholebody', 'foundation', 'reachwork', 'drawwork'}


def catalog():
    rows = json.loads((HERE / 'catalog.json').read_text(encoding='utf-8'))
    table = {s['number']: s for s in rows}
    if len(rows) != len(table) or any(s['author'] not in AUTHORS for s in rows):
        raise ValueError('Invalid IDs or unknown motion module')
    return table


def selected(text, table):
    result = set()
    for part in text.split(','):
        start, _, end = part.partition('-')
        result.update(range(int(start), int(end or start) + 1))
    if not result or result - table.keys():
        raise ValueError('Specify existing numbers, e.g. 1,95,911-915')
    return sorted(result)


def targets(primary, secondary):
    if primary is None and secondary is None:
        return None
    def parse(text):
        return [x.strip().lower() for x in (text or '').split(',') if x.strip()]
    main, assist = parse(primary), parse(secondary)
    unknown = set(main + assist) - set(MUSCLES)
    if unknown:
        raise ValueError('Unknown targets. Choose from ' + ', '.join(MUSCLES))
    if set(main) & set(assist):
        raise ValueError('Give each region one role')
    return {'primary_muscles': main, 'secondary_muscles': assist}


def movie(scene, out, size, fps, n, overrides):
    cmd = ['ffmpeg', '-v', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
           '-s', f'{size}x{size}', '-r', str(fps), '-i', '-', '-an', '-c:v', 'libx264',
           '-crf', '17', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(out)]
    with subprocess.Popen(cmd, stdin=subprocess.PIPE) as proc:
        for index in range(n):
            rgb, _ = scene.render(index / n, size, targets=overrides)
            proc.stdin.write(rgb.tobytes())
    if proc.returncode:
        raise subprocess.CalledProcessError(proc.returncode, cmd)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('ids', nargs='?', help='One ID, comma-separated list, range or all')
    parser.add_argument('--list', nargs='?', const='', metavar='SEARCH')
    parser.add_argument('--output', '-o', type=Path, default=Path('renders'), help='File or directory for exports')
    parser.add_argument('--size', type=int, default=720)
    parser.add_argument('--fps', type=int)
    parser.add_argument('--frame', type=float, help='PNG at a normalized time in [0,1)')
    parser.add_argument('--mask', action='store_true', help='Save a region mask beside the PNG')
    parser.add_argument('--primary', help='Comma-separated regions. Overrides both target lists')
    parser.add_argument('--secondary', help='Comma-separated assisting regions')
    parser.add_argument('--check', action='store_true', help='Check poses and one render per ID without saving')
    args = parser.parse_args()
    table = catalog()
    if args.list is not None:
        for i, row in table.items():
            line = f"{i:04}   {row['name']}   {row['group']}   {row['focus']}   {', '.join(row['primary_muscles'])}"
            if args.list.casefold() in line.casefold():
                print(line)
        return
    if not args.ids:
        parser.error('Choose IDs or use --list')
    try:
        ids = list(table) if args.ids == 'all' else selected(args.ids, table)
        overrides = targets(args.primary, args.secondary)
    except ValueError as exc:
        parser.error(str(exc))
    if args.size % 2 or not 64 <= args.size <= 2160:
        parser.error('Use an even pixel size from 64 to 2160')
    if args.fps is not None and not 1 <= args.fps <= 120:
        parser.error('FPS must be from 1 to 120')
    if args.frame is not None and not 0 <= args.frame < 1:
        parser.error('Frame time must be in [0,1)')
    if args.mask and args.frame is None:
        parser.error('Use --mask with --frame')
    ext = '.png' if args.frame is not None else '.mp4'
    dest = args.output
    if dest.suffix and not dest.is_dir() and (len(ids) > 1 or dest.suffix.lower() != ext):
        parser.error('Choose a directory for multiple IDs or a file ending in ' + ext)
    for i in ids:
        spec = table[i]
        scene = Motion(i, spec)
        fps = args.fps or spec['fps']
        n = round(spec['duration'] * fps) if args.fps else spec['frames']
        if spec.get('sides') and n % 2:
            n += 1
        if args.check:
            stats = validate_motion(scene, min(24, n))
            rgb, _ = scene.render(.27, 128, aa=1)
            if stats['joint_gap_mm'] > .1 or rgb.max() == rgb.min():
                raise ValueError(f'Invalid rig or empty image for {i}')
            print(i, spec['name'], stats)
            continue
        out = dest if dest.suffix and not dest.is_dir() else dest / (f'{i:03}' + ext)
        out.parent.mkdir(parents=True, exist_ok=True)
        if args.frame is None:
            movie(scene, out, args.size, fps, n, overrides)
        else:
            rgb, mask = scene.render(args.frame, args.size, targets=overrides)
            Image.fromarray(rgb).save(out)
            if args.mask:
                Image.fromarray(mask).save(out.with_suffix('.mask.png'))
        print(i, spec['name'], out, flush=True)


if __name__ == '__main__':
    main()
