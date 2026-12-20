# TrainrSync-open-exercise-library

TrainrSync's collection of 1,510 animated exercise demonstrations. Each record has a stable number, a motion rig, a fitted camera, and separate primary and assisting targets. The 600 entries numbered 911 through 1510 also have written instructions and common mistakes.

![A selection of exercise demonstrations from the library](Overview.jpg)

## Get the library

Browse the [exercise catalog](catalog.json) or clone the repository to generate your own animations.

```sh
git clone https://github.com/wwriter26/TrainrSync-open-exercise-library.git
cd TrainrSync-open-exercise-library
```

For a pre-rendered gallery, check [GitHub Releases](https://github.com/wwriter26/TrainrSync-open-exercise-library/releases) for the full library ZIP. You can also build a gallery locally by following the steps below.

## Browse offline

Extract the full distribution and open **index.html** in a browser. Filter by training focus, movement, muscle or equipment. Use **New exercises only** for the 600 additions. Choose a card to play the demonstration, slow it down, switch to a front and back map, or open the pose sheet. The source archive skips the pre-rendered files and the gallery. Both archives include the renderer, catalog, overview, [review log](Reviews.csv) and [per-exercise inspection results](Inspection.csv).

## Render locally

Use Python 3.11 or later with a C++17 compiler available as `c++`. For video, install FFmpeg with the libx264 encoder. The renderer compiles its own small CPU rasterizer in a temporary folder. No account, network service, graphics driver or app checkout is required after installation. The CLI has been exercised on macOS with Python 3.13.

```sh
python3 -m venv .venv
. .venv/bin/activate
python3 -m pip install -r requirements.txt
python3 -m unittest -v
python3 build_gallery.py 1,95,106,911,1314,1472 --size 480
python3 render.py --list "physical therapy"
python3 render.py 95 -o cable-crunch.mp4
python3 render.py 911-913 --size 480 --output examples
python3 render.py 1314 --frame 0.45 --mask --output forearm.png
python3 render.py 1 --primary glutes --secondary quadriceps --frame 0.5 -o squat.png
python3 render.py 1,95,106,911,1314,1510 --check
```

Open `gallery/index.html` after the gallery command finishes. The generator writes new MP4s, working and starting poses, pose sheets and muscle maps using only the contents of this repository. For a complete rebuild use `python3 build_gallery.py all`. Use a separate output folder such as the default `gallery/` subdirectory. The full ZIP contains the pre-rendered catalog.

Use `python3 render.py all --check` for a sample render and a rig check of each exercise. Use `all` without that flag to export the entire collection. Existing output files at the selected paths will be overwritten. Run `shasum -a 256 -c SHA256SUMS` before editing to verify the extracted files.

## Use the catalog

Read `catalog.json` as an array. Keep the numeric ID for engine dispatch and `key` as a stable slug. The `scene` string identifies the corresponding app preset. Look up records by ID instead of relying on array order.

| Field | Meaning |
| --- | --- |
| `name`, `family`, `focus` | Display title, movement family and a broad browsing category |
| `group`, `equipment`, `setup` | Equipment filter, equipment description and optional setup |
| `author`, `camera` | Renderer module and five fitted camera parameters |
| `primary_muscles`, `secondary_muscles` | Intended working and assisting regions |
| `frames`, `fps`, `duration` | Encoded frame count, rate and approximate seconds |
| `video`, `start`, `work_pose`, `map`, `proof` | Relative paths in the full distribution |
| `review` | Independent AI review of sampled poses and equipment |
| `collection` | Original or extension. The extension also includes level, category, instructions and mistakes |

For example, save this as a Python script beside `render.py` to render a different target combination.

```python
from PIL import Image
from render import catalog, Motion, targets

scene = Motion(1, catalog()[1])
rgb, region_map = scene.render(0.5, 512, targets=targets("glutes", "quadriceps"))
Image.fromarray(rgb).save("custom.png")
```

Time is normalized to one loop in [0, 1). The optional `--frame` flag exports a PNG. Add `--mask` for an 8-bit grayscale PNG at the same size. Pixel value zero means no selectable region. For other pixels, `value & 31` is a one-based index in `engine/muscles.json` and `value & 32` identifies the anatomical right side. The centerline may be shared. Passing either target flag replaces both lists. Use `--primary ""` for a neutral figure. Recoloring changes only the highlight, never the motion. A visible target requires that the surface be visible from the selected camera.

## Interpretation and limits

The highlights illustrate intended targets. They do not measure muscle activation. The rig uses 17 broad regions. The torso moves as a single section and cannot show movement at each spinal joint. The calves control also covers front-of-shin work, and hand exercises use the forearm region. Some movements switch sides at the midpoint or return to a starting mark between loops. Playback speed describes the animation and does not specify a training dose.

Reviews in `Reviews.csv` are visual and technical checks by AI agents. They do not establish medical suitability. This collection includes general physical therapy examples. It does not prescribe exercises for a particular injury. Obtain qualified clinical guidance for individual rehabilitation. See [references and rights](MEDIA-LICENSE.md) and [contributing](CONTRIBUTING.md).
