"""Verdicts from observations for the 0060 W9 run: `in_state apple "in_bowl"` from the cameras alone.

Pure numpy and scipy: it reads RGB frames (and nothing of the simulator). The bowl is found once, in the top camera,
before the step starts (the arms at home, nothing over it); at the end the apple must be inside that circle, the bowl
still where it was, the apple still, and no wrist camera may be full of apple (held). Anything not certain is
`unknown`, and unknown fails closed (0046 U8).
"""

import numpy as np
from scipy import ndimage

## Pixel classes, from the YAM sim's top camera (bowl and plate 255/255/255, table about 255/224/180, apple about
## 195/33/37, orange about 248/133/26).
def white(im):
    return (im[..., 0] > 225) & (im[..., 1] > 225) & (im[..., 2] > 225)


def red(im):
    r, g, b = (im[..., i].astype(int) for i in range(3))
    return (r > 110) & (g < 90) & (b < 90) & (r - g > 70)


## Only the table is searched (the bottom rows hold the arms' bases), and a blob counts from this many pixels.
TABLE_ROWS = slice(30, 300)
MIN_CONTAINER_PX, MIN_APPLE_PX = 1200, 150
INSIDE = 0.70  # the apple's centre within this share of the bowl's radius
STILL_PX = 2.0  # the apple's centre moves at most this between the two end frames
BOWL_KEPT = 0.60  # share of the bowl's white pixels (outside the apple) still white at the end
EDGE_SPLIT = 0.15  # share of dark pixels round a container's outline: the bowl's is below, the plate's above
HELD_WRIST = 0.04 # a wrist camera with more of its frame red than this is holding the apple, or may be


def _blobs(mask):
    labels, n = ndimage.label(mask)
    out = []
    for i in range(1, n + 1):
        ys, xs = np.nonzero(labels == i)
        if len(xs):
            out.append({"area": len(xs), "cx": float(xs.mean()), "cy": float(ys.mean()), "mask": labels == i})
    return out


def find_bowl(top):
    """The bowl in the top camera before the step: of the two white blobs on the table, the one with no dark edge.
    @return `{"cx", "cy", "radius", "mask"}` in full-frame pixels, or None when two containers are not seen."""
    mask = np.zeros(top.shape[:2], bool)
    mask[TABLE_ROWS] = white(top)[TABLE_ROWS]
    mask = ndimage.binary_opening(mask, iterations=2)
    blobs = [b for b in _blobs(mask) if b["area"] >= MIN_CONTAINER_PX]
    if len(blobs) != 2:
        return None
    # The plate's outline has a dark edge (its rim and shadow); the bowl's does not. Area does not tell them apart.
    gray = top.mean(2)
    for b in blobs:
        ring = ndimage.binary_dilation(ndimage.binary_fill_holes(b["mask"]), iterations=3) & ~b["mask"]
        b["edge_dark"] = float(np.mean(gray[ring] < 200))
    bowl, plate = sorted(blobs, key=lambda b: b["edge_dark"])
    if not (bowl["edge_dark"] < EDGE_SPLIT < plate["edge_dark"]):
        return None
    filled = ndimage.binary_fill_holes(bowl["mask"])
    return {"cx": bowl["cx"], "cy": bowl["cy"], "radius": float(np.sqrt(filled.sum() / np.pi)), "mask": filled}


def apple(top):
    """The apple's centre in the top camera, or None when too little of it is seen."""
    blobs = [b for b in _blobs(ndimage.binary_opening(red(top))) if b["area"] >= MIN_APPLE_PX]
    if not blobs:
        return None
    a = max(blobs, key=lambda b: b["area"])
    return {"cx": a["cx"], "cy": a["cy"], "area": a["area"], "mask": a["mask"]}


def in_bowl(bowl, top_a, top_b, wrists):
    """`in_state apple "in_bowl"`: true, false or unknown, with the reason.
    @param bowl find_bowl() before the step (None: unknown).
    @param top_a, top_b Two top frames at the end, 0.5 s apart, the arms holding.
    @param wrists The wrist cameras' frames at the end, by name.
    @return `("true" | "false" | "unknown", reason)`.
    """
    if bowl is None:
        return "unknown", "the bowl was not found before the step"
    a, b = apple(top_a), apple(top_b)
    if a is None or b is None:
        return "unknown", "the apple is not seen by the top camera"
    for name, im in wrists.items():
        share = float(red(im).mean())
        if share > HELD_WRIST:
            return "unknown", f"the {name} wrist camera is {share:.0%} apple: it may be held"
    if np.hypot(a["cx"] - b["cx"], a["cy"] - b["cy"]) > STILL_PX:
        return "unknown", "the apple is still moving"
    ring = bowl["mask"] & ~ndimage.binary_dilation(a["mask"], iterations=4)
    kept = float(white(top_a)[ring].mean()) if ring.any() else 0.0
    if kept < BOWL_KEPT:
        return "unknown", f"only {kept:.0%} of the bowl is seen where it was: moved or covered"
    d = np.hypot(a["cx"] - bowl["cx"], a["cy"] - bowl["cy"])
    if d <= INSIDE * bowl["radius"]:
        return "true", f"the apple is {d:.0f} px from the bowl's centre (radius {bowl['radius']:.0f} px)"
    return "false", f"the apple is {d:.0f} px from the bowl's centre (radius {bowl['radius']:.0f} px)"
