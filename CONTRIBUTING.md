# Contributing an exercise

1. Search `python3 render.py --list` for the movement. A new camera angle or a different color assignment can usually reuse an existing ID.
2. Add a permanent, unused number and a unique lowercase slug to `catalog.json`. The public catalog is ordered by number. Use a related record as a guide for the optional fields.
3. Implement `model(number)` and `pose(number, t)` in the chosen module in `engine/`. Keep the same body proportions. The model uses meters. A pose maps each bone or fixture name to a 3 by 4 rigid transform. Columns 0 through 2 are the rotation and column 3 is the origin. The model and motion must provide matching attachment names.
4. Keep primary and assisting lists disjoint. Use the ordered names from `engine/muscles.json`. Preserve their indices when reusing the mask format. Mark any intentional middle cut with `sides`. For follow cameras, check both limbs and record the fitted camera from `Motion(number, spec).fit()` in the scene's spec.
5. Run the CLI with `--check`, render the entire loop and inspect it at normal and half speed. Check support contacts, grip changes, limb direction, head clearance, odd frames at loop seams and all equipment attachments. The geometry checks alone cannot catch every collision.
6. Ask a separate reviewer to inspect the result. Include the exercise ID, setup, evidence, reviewer observations and corrections. Seek clinical review before presenting a movement as suitable for an individual rehabilitation plan.

The offline gallery is a snapshot with embedded data. Changes in the JSON file take effect in the CLI. Run `python3 build_gallery.py all` to regenerate the media and embedded catalog. Regenerate checksums before distributing an updated archive.

Contribute only work you have permission to share under the licenses in this distribution. Exclude personal information, trainer videos and copyrighted source photography.
