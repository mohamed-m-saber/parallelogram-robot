#!/usr/bin/env python3
"""
Turns a picture into G-code for this arm.
  - black-and-white drawings (line art, stencils) are used as they are (best results): thin lines are
    drawn once along their middle, black areas wider than WIDE_MM on paper are outlined and filled
    with diagonal lines (like lineart_glasses.gcode and messi.gcode)
  - photos with a face: the person is cut out (background left out), cropped to head and shoulders,
    outlined, and the parts darker than the darkest PHOTO_DARK_PERCENT % of the face become black
  - other photos: the darkest PHOTO_DARK_PERCENT % of the picture become black.
    A transparent background (phone "lift subject", remove.bg …) counts as white.
  - Stencil style (option): made into bold black shapes like a stencil. Photos with a face: hair, brows,
    eyes, beard and shadows become solid shapes (no outline around the person); drawings: areas full of
    lines (hair, beard) become solid black. Real stencils hardly change.
Output like fit_gcode.py: fits a square of SIZE mm, (0,0) = lower-left, pen up Z5 / down Z0 F300.
Defaults are in settings.json → "image_to_gcode". The dashboard's G-code page uses this too.
Usage: python3 image_to_gcode.py picture.jpg [--size 100] [--fill 0.9] [--dark 16] [--stencil] [--out name.gcode]
       --fill 0 = outlines only (fastest)
Writes <name>.gcode next to this script and a preview PNG in plots/.
"""
import os, sys, math, json, argparse, hashlib
import numpy as np
import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
WORK_PX = 800          # photos: the picture's longer side is scaled to this many pixels for the work
LINE_PX = 1200         # drawings: the same (more pixels: smoother middle lines)
RING_MAX_MM = 3.0     # drawings: black shapes narrower than this are filled with rings along their outline (no zig-zag)
DOT_MAX_MM, DOT_ASPECT = 8.0, 1.8   # drawings: compact black spots up to this size (pupils) are drawn round: circle + straight lines
PUPIL_SAME_RATIO = 0.6             # drawings: two pupils at least this × as big as each other are drawn the same size
SPOT_MIN_MM = 1.0                   # drawings: small round spots count as filled (pupils) only when at least this thick
NAME_DOT_MM = 5.0                 # name: solid round dots up to this size (letter holes) → small circles
NAME_GAP, NAME_MAX = 0.02, 0.25   # name band: white rows (part of the picture height) under it; its bottom within the top 25 %
LID_JOIN_MM = 1.2                   # … eyelid pieces ending this close to the round pupil are joined over / under it
BROW_MM = 5.0, 45.0, 2.0            # drawings: eyebrows = closed outlines this long (mm), at least this × longer than wide, above a pupil
BROW_PAIR_GAP_MM = 3.0           # … or two lines (upper and lower edge) whose ends are at most this far apart
DOT_SPACING_MM = 0.4                # … its lines at most this far apart (about the pen width: solid black)
WIDE_PX = 8.0         # drawings: … and at least this many px wide in the 1200-px picture (face lines are ~4-7 px, the name banner 8.4)
WIDE_MM = 0.6          # drawings: black shapes wider than this on paper are filled, narrower ones are single lines
LINE_MAX_MM, LINE_RATIO = 2.0, 8.0   # drawings: shapes thinner than this and longer than RATIO × their width
                                     # (glasses rims, thick outlines) stay single lines
DRAW_BLUR, DRAW_LEVEL = 0.6, 185   # drawings: light smoothing (px), and grey darker than this is black (keeps thin grey lines)
MIN_AREA = 25          # px², smaller black specks / white holes are left out
SMOOTH = 5             # px, moving average along the outlines (removes pixel steps)
SIMPLIFY_PX = 0.6      # px, outline simplification
TOL_MM, MIN_STROKE_MM = 0.05, 0.3   # final simplification and shortest stroke kept (as fit_gcode.py)
STENCIL_SKIN = 0.5                 # stencil, photos: darker than this × the face's skin tone is black
STENCIL_SHADOW = 0.10, 0.25        # … and darker than the surroundings (blur: × face width) by this × skin tone
STENCIL_FINE = 0.03, 0.10          # … and fine dark details (eyelids, iris, nostrils, mouth line, a scarf's checks):
                                   #     darker than their close surroundings (blur: × face width) by this × skin tone
STENCIL_FACE_MM = 0.15, 0.6        # … head: shapes smoothed (mm), shapes and holes smaller than this (mm)² left out
STENCIL_CLOTHES_MM = 0.25, 1.2     # … below the chin (patterns kept)
STENCIL_DENSE = 0.45, 0.6, 2.5     # stencil, drawings: where lines cover more than this share (within mm),
                                   # areas wider than this (mm) become solid black (hair, beard)
FACE_MODEL = os.path.join(HERE, "face_detection_yunet.onnx")   # face finder (OpenCV Zoo YuNet, MIT licence)
DEFAULTS = {"size_mm": 150.0, "fill_mm": 0.5, "fill_angle_deg": 45.0, "photo_dark_percent": 16.0,
            "feed_mm_min": 1000.0, "fill_feed_mm_min": 1000.0, "stencil": True,
            "small_mm": 6.0, "small_feed_mm_min": 200.0, "small_retrace": True,
            "drawing_dense_fill": False}


def load_defaults():
    """The "image_to_gcode" section of settings.json (missing values: DEFAULTS)."""
    try:
        with open(os.environ.get("ROBOT_SETTINGS", os.path.join(HERE, "settings.json")), encoding="utf-8") as f:
            return {**DEFAULTS, **json.load(f).get("image_to_gcode", {})}
    except (OSError, ValueError):
        return dict(DEFAULTS)


def _find_face(bgr):
    """The biggest face (x, y, w, h) in the picture, or None (no face, or no model file)."""
    if not os.path.exists(FACE_MODEL):
        return None
    try:
        det = cv2.FaceDetectorYN.create(FACE_MODEL, "", (bgr.shape[1], bgr.shape[0]), 0.7)
        faces = det.detect(bgr)[1]
    except (cv2.error, AttributeError):
        return None
    if faces is None or not len(faces):
        return None
    return faces[np.argmax(faces[:, 2] * faces[:, 3]), :4]


def _person(bgr, face):
    """Mask of the person around the face (GrabCut: the face is sure, the picture's edges are not)."""
    H, W = bgr.shape[:2]
    x, y, w, h = face
    m = np.full((H, W), cv2.GC_PR_BGD, np.uint8)
    m[int(max(0, y - 0.7 * h)):, int(max(0, x - 0.9 * w)):int(min(W, x + 1.9 * w))] = cv2.GC_PR_FGD
    m[int(y + 0.1 * h):int(y + 0.9 * h), int(x + 0.15 * w):int(x + 0.85 * w)] = cv2.GC_FGD
    m[:4] = m[:, :4] = m[:, -4:] = cv2.GC_BGD
    cv2.setRNGSeed(0)                                             # same result every time
    cv2.grabCut(bgr, m, None, np.zeros((1, 65)), np.zeros((1, 65)), 5, cv2.GC_INIT_WITH_MASK)
    n, lab, st, _ = cv2.connectedComponentsWithStats(np.isin(m, [cv2.GC_FGD, cv2.GC_PR_FGD]).astype(np.uint8))
    return lab == 1 + np.argmax(st[1:, cv2.CC_STAT_AREA]) if n > 1 else np.ones((H, W), bool)


def _resize(img, k, mask=False):
    size = (max(1, round(img.shape[1] * k)), max(1, round(img.shape[0] * k)))
    if mask:                                                      # smooth edges, not blocky
        return cv2.resize(img.astype(np.float32), size, interpolation=cv2.INTER_LINEAR) > 0.5
    return cv2.resize(img, size, interpolation=cv2.INTER_CUBIC if k > 1 else cv2.INTER_AREA)


def _cut_out_screenshot(img):
    """A phone screenshot of a drawing (dark screen around a white rectangle): only the white rectangle,
    everything around it white. Other pictures are returned as they are."""
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    H, W = gray.shape
    b = max(2, int(0.03 * min(H, W)))
    edge = np.r_[gray[:b].ravel(), gray[-b:].ravel(), gray[:, :b].ravel(), gray[:, -b:].ravel()]
    if np.mean(edge < 100) < 0.5:                                 # edges not dark: not a screenshot
        return img
    k = max(3, int(0.02 * min(H, W))) | 1
    bright = cv2.morphologyEx((gray > 200).astype(np.uint8), cv2.MORPH_CLOSE, np.ones((k, k), np.uint8))
    n, lab, st, _ = cv2.connectedComponentsWithStats(bright)
    if n < 2:
        return img
    i = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
    x, y, w, h = st[i, :4]
    c = max(cv2.findContours((lab == i).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0],
            key=cv2.contourArea)
    inside = np.zeros((H, W), np.uint8)
    cv2.drawContours(inside, [c], -1, 1, -1)                      # the rectangle with the drawing's lines in it
    inside = cv2.erode(inside, np.ones((5, 5), np.uint8)) > 0     # not its dark rim
    if w * h < 0.15 * H * W or inside.sum() < 0.85 * w * h:       # no big white rectangle
        return img
    out = img.copy()
    out[~inside] = 255
    return out[y:y + h, x:x + w]


def _clean(black, sigma, min_px):
    """Bold shapes: edges smoothed (sigma px), shapes and holes smaller than min_px left out."""
    b = cv2.GaussianBlur(black.astype(np.float32), (0, 0), sigma) > 0.5
    n, lab, st, _ = cv2.connectedComponentsWithStats(b.astype(np.uint8))
    b = np.isin(lab, [i for i in range(1, n) if st[i, cv2.CC_STAT_AREA] >= min_px])
    n, lab, st, _ = cv2.connectedComponentsWithStats((~b).astype(np.uint8))
    return b | np.isin(lab, [i for i in range(1, n) if st[i, cv2.CC_STAT_AREA] < min_px])


def _dense_areas(black, px_per_mm):
    """Stencil, drawings: the areas full of lines (hair, beard) as solid shapes."""
    share, blur_mm, wide_mm = STENCIL_DENSE
    dense = cv2.GaussianBlur(black.astype(np.float32), (0, 0), blur_mm * px_per_mm) > share
    disc = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (int(wide_mm * px_per_mm) | 1,) * 2)
    solid = cv2.morphologyEx(dense.astype(np.uint8), cv2.MORPH_OPEN, disc) > 0     # not along single lines
    return _clean(solid, 0.3 * px_per_mm, (2 * px_per_mm) ** 2)


def _photo_stencil(gray, face, person, px_per_mm):
    """Stencil, photos with a face: in the head, the parts darker than the skin tone or than their
    surroundings (brows, eyes, nostrils, beard, shadows) as solid shapes; below the chin the same (clothes, patterns)."""
    H, W = gray.shape
    fx, fy, fw, fh = face
    skin = float(np.median(gray[int(fy + fh / 4):int(fy + 3 * fh / 4), int(fx + fw / 4):int(fx + 3 * fw / 4)]))
    g = gray.astype(np.float32)
    dark = g < STENCIL_SKIN * skin
    shadow = g < cv2.GaussianBlur(g, (0, 0), STENCIL_SHADOW[0] * fw) - STENCIL_SHADOW[1] * skin
    shadow |= g < cv2.GaussianBlur(g, (0, 0), STENCIL_FINE[0] * fw) - STENCIL_FINE[1] * skin
    yy, xx = np.mgrid[:H, :W]
    head = ((xx - fx - fw / 2) / (0.66 * fw)) ** 2 + ((yy - fy - 0.42 * fh) / (0.9 * fh)) ** 2 < 1   # hair, face, beard
    body = yy > fy + 1.05 * fh
    if person is not None:
        head &= person; body &= person
    (s1, a1), (s2, a2) = STENCIL_FACE_MM, STENCIL_CLOTHES_MM
    return (_clean(head & (dark | shadow), s1 * px_per_mm, (a1 * px_per_mm) ** 2)
            | _clean(body & (dark | shadow), s2 * px_per_mm, (a2 * px_per_mm) ** 2))


def _black_mask(data, dark_percent, stencil=False, size_mm=100.0, dense_fill=False):
    """Picture file bytes → (black mask, person mask or None, 'drawing' / 'portrait' / 'photo'),
    at work size. Portrait = a photo with a face: background left out, cropped to head and shoulders."""
    img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_UNCHANGED) if data else None
    if img is None:
        raise ValueError("This file is not a picture that can be read (use JPG, PNG, BMP or WEBP)")
    if img.dtype != np.uint8:
        img = (img / 257).astype(np.uint8)
    alpha = None
    if img.ndim == 2:
        img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    elif img.shape[2] == 4:
        alpha = img[..., 3] > 128
        img = img[..., :3].copy()
        img[~alpha] = 255                                         # transparent = white
        if alpha.mean() > 0.99:                                   # nothing transparent (a plain photo saved as PNG):
            alpha = None                                          # not a cut-out person, find the person as usual
    img = _cut_out_screenshot(img)
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

    if np.mean((gray < 50) | (gray > 205)) > 0.9:                 # already black and white
        k = LINE_PX / max(gray.shape)
        black = cv2.GaussianBlur(_resize(gray, k), (0, 0), DRAW_BLUR) < DRAW_LEVEL   # smooth edges first
        band = max(3, int(0.01 * max(black.shape)))               # a frame line along an edge (cropped screenshot)
        for side in (black[:band], black[-band:], black[:, :band].T, black[:, -band:].T):
            if side.any(axis=0).mean() > 0.6:
                side[:] = False
        if stencil and dense_fill and black.any():           # off by default: it filled over the
            ys, xs = np.nonzero(black)                           # curls of inked hair and the eyes
            black |= _dense_areas(black, max(np.ptp(xs), np.ptp(ys), 1) / size_mm)
        person, kind = (_resize(alpha, k, True) if alpha is not None else None), "drawing"
    else:
        k = WORK_PX / max(gray.shape)
        small = _resize(img, k)
        face = _find_face(small)
        person = alpha
        if face is not None:
            if person is None:
                person = _resize(_person(small, face), 1 / k, True)
            x, y, w, h = face / k                                 # head and shoulders, in the full picture
            x0, x1 = int(max(0, x - 0.75 * w)), int(min(gray.shape[1], x + 1.75 * w))
            y0, y1 = int(max(0, y - 0.75 * h)), int(min(gray.shape[0], y + 1.6 * h))
            gray, person = gray[y0:y1, x0:x1], person[y0:y1, x0:x1]
            face_box = np.array([x - x0, y - y0, w, h])
        k = WORK_PX / max(gray.shape)
        gray = cv2.createCLAHE(2.0, (8, 8)).apply(_resize(gray, k))   # even out the lighting
        for _ in range(3):
            gray = cv2.bilateralFilter(gray, 9, 30, 7)            # flatten skin, keep edges
        if person is not None:
            person = _resize(person, k, True)
        if stencil and face is not None:
            black = _photo_stencil(gray, face_box * k, person, max(gray.shape) / size_mm)
        else:
            if face is not None:                                  # the darkest part of the face sets the level
                fx, fy, fw, fh = (face_box * k).astype(int)
                ref = gray[max(0, fy):fy + fh, max(0, fx):fx + fw]
            elif person is not None and person.any():
                ref = gray[person]
            else:
                ref = gray
            black = gray < np.percentile(ref, dark_percent)
            cross = cv2.getStructuringElement(cv2.MORPH_CROSS, (3, 3))
            black = cv2.morphologyEx(black.astype(np.uint8), cv2.MORPH_CLOSE, cross, iterations=2)
            black = cv2.morphologyEx(black, cv2.MORPH_OPEN, cross, iterations=2) > 0
        kind = "portrait" if face is not None else "photo"
    if person is not None:
        black &= person
    black[:2] = black[-2:] = False
    black[:, :2] = black[:, -2:] = False
    return black, person, kind


def _person_outline(person):
    """The person's outline as lines, left out along the picture's edges (where the crop cuts)."""
    H, W = person.shape
    out = []
    for c in cv2.findContours(person.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]:
        if cv2.contourArea(c) < 20 * MIN_AREA:
            continue
        c = c.reshape(-1, 2).astype(float)
        keep = (c[:, 0] > 3) & (c[:, 0] < W - 4) & (c[:, 1] > 3) & (c[:, 1] < H - 4)
        if not keep.all():
            cut = int(np.argmin(keep)); c, keep = np.roll(c, -cut, 0), np.roll(keep, -cut)   # start at a cut
        e = np.flatnonzero(np.diff(np.r_[0, keep.astype(int), 0]))
        for s0, e0 in zip(e[::2], e[1::2]):
            ln = c[s0:e0]
            if len(ln) > 2 * SMOOTH:
                pad = np.vstack([np.repeat(ln[:1], 2 * SMOOTH, 0), ln, np.repeat(ln[-1:], 2 * SMOOTH, 0)])
                ln = np.column_stack([np.convolve(pad[:, i], np.ones(4 * SMOOTH + 1) / (4 * SMOOTH + 1), "valid")
                                      for i in (0, 1)])
                ln = cv2.approxPolyDP(ln.astype(np.float32).reshape(-1, 1, 2), SIMPLIFY_PX, False).reshape(-1, 2)
                out.append(ln.astype(float))
    return out


def _outlines(black):
    """Closed outlines (outer edges and holes) of the black shapes, smoothed."""
    out = []
    for c in cv2.findContours(black.astype(np.uint8), cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)[0]:
        if abs(cv2.contourArea(c)) < MIN_AREA:
            continue
        c = c.reshape(-1, 2).astype(float)
        if len(c) > SMOOTH:
            pad = np.vstack([c[-(SMOOTH // 2):], c, c[:SMOOTH // 2]])
            c = np.column_stack([np.convolve(pad[:, i], np.ones(SMOOTH) / SMOOTH, "valid") for i in (0, 1)])
        c = cv2.approxPolyDP(c.astype(np.float32).reshape(-1, 1, 2), SIMPLIFY_PX, True).reshape(-1, 2).astype(float)
        out.append(np.vstack([c, c[:1]]))
    return out


_THIN_CACHE = {}


def _thin(mask):
    """Zhang-Suen thinning: the middle line (1 px) of every black line. The same picture is thinned
    more than once in a conversion (it is slow): the last few results are kept."""
    key = (mask.shape, hashlib.md5(np.packbits(mask.astype(bool)).tobytes()).hexdigest())
    if key not in _THIN_CACHE:
        if len(_THIN_CACHE) > 4:
            _THIN_CACHE.clear()
        _THIN_CACHE[key] = _thin_work(mask)
    return _THIN_CACHE[key].copy()


def _thin_work(mask):
    m = mask.astype(np.uint8)
    while True:
        changed = False
        for step in (0, 1):
            p = np.pad(m, 1)
            P2, P3, P4, P5 = p[:-2, 1:-1], p[:-2, 2:], p[1:-1, 2:], p[2:, 2:]
            P6, P7, P8, P9 = p[2:, 1:-1], p[2:, :-2], p[1:-1, :-2], p[:-2, :-2]
            ring = [P2, P3, P4, P5, P6, P7, P8, P9, P2]
            B = sum(x.astype(np.int32) for x in ring[:8])
            A = sum(((ring[i] == 0) & (ring[i + 1] == 1)).astype(np.int32) for i in range(8))
            c = ((P2 * P4 * P6 == 0) & (P4 * P6 * P8 == 0)) if step == 0 else ((P2 * P4 * P8 == 0) & (P2 * P6 * P8 == 0))
            rm = (m == 1) & (B >= 2) & (B <= 6) & (A == 1) & c
            if rm.any():
                m[rm] = 0
                changed = True
        if not changed:
            return m > 0


def _trace(mask):
    """1-px lines → polylines (from the line ends first, then the loops)."""
    pts = set(zip(*np.nonzero(mask)))
    nbs = [(-1, 0), (0, -1), (0, 1), (1, 0), (-1, -1), (-1, 1), (1, -1), (1, 1)]   # straight neighbours first
    lines = []
    for ends_first in (True, False):
        for p in sorted(pts):
            if p not in pts or (ends_first and sum((p[0] + a, p[1] + b) in pts for a, b in nbs) != 1):
                continue
            ln = [p]; pts.discard(p)
            while True:
                nxt = [(p[0] + a, p[1] + b) for a, b in nbs if (p[0] + a, p[1] + b) in pts]
                if not nxt:
                    break
                p = nxt[0]; ln.append(p); pts.discard(p)
            lines.append(np.array([(c, r) for r, c in ln], float))
    return lines


def _lines_and_areas(black, px_per_mm, lines_only=False):
    """A drawing → (single lines along the middle of the thin black lines, mask of the wide black areas).
    lines_only: everything becomes single middle lines (no areas), e.g. the hollow letters of a name."""
    if lines_only:
        return _middle_lines(black, np.zeros(black.shape, bool), px_per_mm), np.zeros(black.shape, bool)
    b8 = black.astype(np.uint8)
    disc = lambda mm: cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (int(mm * px_per_mm) | 1,) * 2)
    half_width = cv2.distanceTransform(b8, cv2.DIST_L2, 5)
    # wide parts: where the black is at least wide_px across (in the picture, so the same lines stay
    # lines at any drawing size), grown back to their full shape
    wide_px = max(WIDE_MM * px_per_mm, WIDE_PX)
    seeds = (half_width >= wide_px / 2).astype(np.uint8)
    grow = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (int(wide_px) | 1,) * 2)
    n, lab, st, _ = cv2.connectedComponentsWithStats(cv2.dilate(seeds, grow) & b8)
    keep = []
    for i in range(1, n):
        a = st[i, cv2.CC_STAT_AREA]
        if a < 2.0 * px_per_mm ** 2:
            continue
        w = 2 * half_width[lab == i].max()                        # thickest place
        if w < LINE_MAX_MM * px_per_mm and a / w > LINE_RATIO * w:  # long and thin: a thick line, not an area
            continue
        keep.append(i)
    area = np.isin(lab, keep)
    # small round black spots (pupils) are filled too, not drawn as scribbles. Only spots thicker
    # than the lines (at least SPOT_MIN_MM across): a crossing or a thick bit of an ordinary line
    # also looks like a small round spot, and taking it out cut that line in two.
    n, lab, st, _ = cv2.connectedComponentsWithStats(cv2.morphologyEx(b8, cv2.MORPH_OPEN, disc(0.5)))
    for i in range(1, n):
        a = st[i, cv2.CC_STAT_AREA]
        if 0.2 * px_per_mm ** 2 <= a < 2.0 * px_per_mm ** 2 and 2 * half_width[lab == i].max() >= SPOT_MIN_MM * px_per_mm:
            c = cv2.findContours((lab == i).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0][0]
            if 4 * math.pi * a / max(cv2.arcLength(c, True), 1) ** 2 > 0.6:
                area |= lab == i
    return _middle_lines(black, area, px_per_mm), area


def _middle_lines(black, area, px_per_mm):
    """Single lines along the middle of the black lines, away from the areas, smoothed."""
    near_area = cv2.dilate(area.astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))) > 0
    lines = []
    for ln in _trace(_thin(black) & ~near_area):
        if len(ln) < 2 or np.hypot(*np.diff(ln, axis=0).T).sum() < 0.4 * px_per_mm:
            continue
        # a traced ring (iris, eyebrow outline) ends a pixel or two short of its start: close it
        closed = len(ln) > 10 and np.hypot(*(ln[0] - ln[-1])) <= 2.9
        if len(ln) > SMOOTH:
            if closed:
                pad = np.vstack([ln[-(SMOOTH // 2):], ln, ln[:SMOOTH // 2]])
            else:
                pad = np.vstack([np.repeat(ln[:1], SMOOTH // 2, 0), ln, np.repeat(ln[-1:], SMOOTH // 2, 0)])
            sm = np.column_stack([np.convolve(pad[:, i], np.ones(SMOOTH) / SMOOTH, "valid") for i in (0, 1)])
            if not closed:
                sm[0], sm[-1] = ln[0], ln[-1]
            ln = sm
        if closed:
            ln = np.vstack([ln, ln[:1]])
        lines.append(cv2.approxPolyDP(ln.astype(np.float32).reshape(-1, 1, 2), 1.0, False).reshape(-1, 2).astype(float))
    return lines


def _name_lines(name, px_per_mm):
    """The name's hollow letters: one line along the middle of each letter's band. The small solid
    dots in the holes of o, d, e … (the band closes the hole) are drawn as small circles, not filled."""
    n, lab, st, _ = cv2.connectedComponentsWithStats(name.astype(np.uint8))
    dots = np.zeros(name.shape, bool)
    for i in range(1, n):
        x, y, w, h, a = st[i]
        if max(w, h) <= NAME_DOT_MM * px_per_mm and a >= 0.6 * w * h and max(w, h) <= 1.5 * min(w, h):
            dots |= lab == i
    return _lines_and_areas(name & ~dots, px_per_mm, lines_only=True)[0] + _outlines(dots)


def _name_band(black):
    """ArmBot pictures have the name on top (hollow letters, signature.py), with white rows between
    it and the drawing. Returns the name's black pixels, or None if there is no such band."""
    H = black.shape[0]
    rows = black.any(axis=1)
    ys = np.flatnonzero(rows)
    if not len(ys):
        return None
    gap, run = max(8, int(NAME_GAP * H)), 0
    for y in range(ys[0], H):
        run = run + 1 if not rows[y] else 0
        if run >= gap:
            end = y - run + 1
            break
    else:
        return None
    if end > NAME_MAX * H or not rows[end:].any():
        return None
    name = np.zeros_like(black)
    name[:end] = black[:end]
    return name


def _hatch(black, spacing, angle_deg):
    """Parallel lines across the black areas (ending just inside the outlines), back and forth."""
    H, W = black.shape
    fill = cv2.erode(black.astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_CROSS, (3, 3)), iterations=2) > 0
    a = math.radians(angle_deg)
    d = np.array([math.cos(a), math.sin(a)]); nrm = np.array([-d[1], d[0]])
    corners = np.array([[0, 0], [W, 0], [0, H], [W, H]], float)
    t = np.arange((corners @ d).min(), (corners @ d).max(), 0.5)
    out, flip = [], False
    for o in np.arange((corners @ nrm).min(), (corners @ nrm).max(), spacing):
        p = o * nrm + t[:, None] * d
        xi, yi = np.round(p[:, 0]).astype(int), np.round(p[:, 1]).astype(int)
        ok = (xi >= 0) & (xi < W) & (yi >= 0) & (yi < H)
        val = np.zeros(len(t), bool); val[ok] = fill[yi[ok], xi[ok]]
        e = np.flatnonzero(np.diff(np.r_[0, val.astype(int), 0]))
        segs = [p[[s0, e0 - 1]] for s0, e0 in zip(e[::2], e[1::2]) if e0 - s0 > 3]
        out += [sg[::-1] for sg in segs[::-1]] if flip else segs
        flip = not flip
    return out


def _round_dots(area, px_per_mm, spacing, angle_deg=45.0):
    """Drawings: small compact black spots (pupils, often cut flat by the eyelid lines) → a round
    pupil drawn with lines: straight parallel lines across the biggest circle that fits inside the
    spot (fill angle, at most DOT_SPACING_MM apart), no outline; just the circle when the fill is off. Returns (area without them, strokes)."""
    a8 = area.astype(np.uint8)
    spacing = min(spacing, DOT_SPACING_MM * px_per_mm) if spacing > 0 else 0.0
    n, lab, st, _ = cv2.connectedComponentsWithStats(a8)
    keep, dots, circles = area.copy(), [], []
    for i in range(1, n):
        x, y, w, h, a = st[i]
        if max(w, h) > DOT_MAX_MM * px_per_mm or max(w, h) > DOT_ASPECT * min(w, h) or a < 0.55 * w * h:
            continue
        comp = np.zeros((h + 2, w + 2), np.uint8)
        comp[1:-1, 1:-1] = lab[y:y + h, x:x + w] == i
        cs = cv2.findContours(comp, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]
        solid = np.zeros_like(comp)
        # the highlight (white dot) filled in, also when it sits on the spot's edge and cuts a
        # notch into it instead of a hole (that pupil came out much smaller than the other one)
        cv2.drawContours(solid, [cv2.convexHull(c) for c in cs], -1, 1, -1)
        dist = cv2.distanceTransform(solid, cv2.DIST_L2, 5)
        r = float(dist.max()) - 0.5
        if r < 0.5 * px_per_mm:                              # smaller than 1 mm across: leave as it is
            continue
        cy, cx = np.unravel_index(int(np.argmax(dist)), dist.shape)
        circles.append((cx + x - 1, cy + y - 1, r, h < 0.92 * w))   # cut flat by the eyelids?
        # the whole spot goes: its corners outside the circle would otherwise be outlined
        # and draw the rectangle around the round pupil again
        keep[lab == i] = False
    # the two pupils of a face are drawn the same size (the bigger one: a pupil comes out smaller
    # when the eyelid or the highlight cuts into its spot, never bigger)
    if circles:
        eyes = _eyes(circles)
        if len(eyes) == 2 and min(e[2] for e in eyes) >= PUPIL_SAME_RATIO * max(e[2] for e in eyes):
            rr = max(e[2] for e in eyes)
            circles = [(cx, cy, rr, cut) if (cx, cy, r, cut) in eyes else (cx, cy, r, cut)
                       for cx, cy, r, cut in circles]
    for cx, cy, r, _ in circles:
        # straight parallel lines across the circle (fill angle), back and forth
        a = math.radians(angle_deg)
        d, nrm = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
        c, chords = np.array([cx, cy]), []
        if spacing > 0:
            o = -(r - spacing / 2)
            while o <= r - spacing / 2 + 1e-9:
                half = math.sqrt(max(r * r - o * o, 0.0)) - 0.5   # end just inside the circle
                if half > 0.5:
                    p0, p1 = c + o * nrm - half * d, c + o * nrm + half * d
                    chords.append((p0, p1) if len(chords) % 2 == 0 else (p1, p0))
                o += spacing
        if chords:                                   # only the lines, no outline around them
            pts = []
            for p0, p1 in chords:
                pts += [tuple(p0), tuple(p1)]
        else:                                        # fill off: the circle, or the pupil would vanish
            n = max(16, int(2 * math.pi * r / 1.5))
            pts = [(cx + r * math.cos(2 * math.pi * k / n), cy + r * math.sin(2 * math.pi * k / n))
                   for k in range(n + 1)]
        dots.append(np.array(pts, float))
    return keep, dots, circles


def _join_lids(lines, circles, px_per_mm):
    """Eyelid lines run over the pupil in these drawings; with the pupil drawn round they are
    left as short pieces on both sides of it. Join each pair (above the pupil, below it) into one
    line that passes just over / under the pupil, so an eyelid is one stroke, not two dashes."""
    lines = [np.asarray(l, float) for l in lines]
    tol = LID_JOIN_MM * px_per_mm
    for cx, cy, r, cut in circles:
        if not cut:                                          # a free round pupil: no eyelid runs over it
            continue
        for side in (-1, 1):                                 # -1: above the pupil (image y up), 1: below
            ends = []                                        # (line index, which end, point)
            for i, ln in enumerate(lines):
                for e in (0, -1):
                    x, y = ln[e]
                    d = math.hypot(x - cx, y - cy)
                    if d <= r + tol and (y - cy) * side > -0.5 * r:
                        ends.append((i, e, x, y))
            left = [t for t in ends if t[2] < cx - 0.3 * r]
            right = [t for t in ends if t[2] > cx + 0.3 * r]
            if not left or not right:
                continue
            a = min(left, key=lambda t: math.hypot(t[2] - cx, t[3] - cy))
            b = min(right, key=lambda t: math.hypot(t[2] - cx, t[3] - cy))
            if a[0] == b[0]:
                continue
            la = lines[a[0]] if a[1] == -1 else lines[a[0]][::-1]      # ends at the pupil
            lb = lines[b[0]] if b[1] == 0 else lines[b[0]][::-1]       # starts at the pupil
            A, B, T = la[-1], lb[0], np.array([cx, cy + side * (r + 1.0)])
            P1 = 2 * T - (A + B) / 2                                # curve through T, just outside the pupil
            t = np.linspace(0, 1, 16)[1:-1, None]
            arc = (1 - t) ** 2 * A + 2 * (1 - t) * t * P1 + t ** 2 * B
            merged = np.vstack([la, arc, lb])
            lines = [l for k, l in enumerate(lines) if k not in (a[0], b[0])] + [merged]
    return lines


def _brow_chords(mask, a, spacing):
    """Straight lines across a filled eyebrow mask (a = angle along the eyebrow, radians), back and
    forth along it, as one stroke: the longest piece on each line."""
    H, W = mask.shape
    along, across = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
    ys, xs = np.nonzero(mask)
    P = np.column_stack([xs, ys]).astype(float)
    pa, pc = P @ along, P @ across
    t = np.arange(pc.min() - 1, pc.max() + 1, 0.5)
    pts, flip = [], False
    for o in np.arange(pa.min() + spacing / 2, pa.max(), spacing):
        q = o * along + t[:, None] * across
        xi, yi = np.round(q[:, 0]).astype(int), np.round(q[:, 1]).astype(int)
        inside = (xi >= 0) & (xi < W) & (yi >= 0) & (yi < H)
        val = np.zeros(len(t), bool); val[inside] = mask[yi[inside], xi[inside]]
        e = np.flatnonzero(np.diff(np.r_[0, val.astype(int), 0]))
        if not len(e):
            continue
        k = int(np.argmax(e[1::2] - e[::2]))                  # the longest piece across
        seg = [q[e[2 * k]], q[e[2 * k + 1] - 1]]
        pts += seg[::-1] if flip else seg
        flip = not flip
    return np.array(pts, float)


def _brow_eye(pts, eyes, px_per_mm):
    """If the shape (points, picture px) looks like an eyebrow above one of the eyes: (that eye's
    index, angle along the shape in radians), else None."""
    lo, hi, ratio = BROW_MM
    (bx, by), (rw, rh), ang = cv2.minAreaRect(np.asarray(pts, np.float32))
    long, short = max(rw, rh), max(min(rw, rh), 1e-6)
    if not (lo * px_per_mm <= long <= hi * px_per_mm and long >= ratio * short):
        return None
    for i, (cx, cy, r, _) in enumerate(eyes):
        if 1.5 * r < cy - by < 12 * px_per_mm and abs(bx - cx) < long / 2 + r:
            return i, math.radians(ang if rw >= rh else ang + 90)
    return None


def _fill_brows(lines, circles, black, px_per_mm, spacing):
    """Eyebrows drawn as outlines (a closed loop above a pupil) → filled with straight lines across
    the eyebrow, back and forth along it, in one stroke and without the outline: an outline whose
    two ends do not quite meet on paper looked open. Returns (other lines, eyebrow strokes)."""
    if not circles or spacing <= 0:
        return lines, []
    keep, brows = [], []
    H, W = black.shape
    eyes = _eyes(circles)
    found = set()
    for ln in lines:
        ln = np.asarray(ln, float)
        L = np.hypot(*np.diff(ln, axis=0).T).sum() if len(ln) > 1 else 0.0
        gap = np.hypot(*(ln[0] - ln[-1])) if len(ln) > 1 else 0.0
        hit = None
        if len(ln) > 5 and gap < min(2.5 * px_per_mm, 0.15 * L):     # a loop, even if its ends don't meet
            hit = _brow_eye(ln, eyes, px_per_mm)
        if hit is None:
            keep.append(ln)
            continue
        # the eyebrow: inside of the outline + the outline's own black width
        fill = np.zeros((H, W), np.uint8)
        cv2.fillPoly(fill, [np.round(ln).astype(np.int32)], 1)
        grown = cv2.dilate(fill, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7)))
        pts = _brow_chords((fill > 0) | ((grown > 0) & black), hit[1], spacing)
        if len(pts) >= 6:
            brows.append(pts)
            found.add(hit[0])
        else:
            keep.append(ln)
    # an eye still without its eyebrow: the outline may have been traced in pieces, or it runs on
    # into another line (the nose). Look in the picture itself for the eyebrow's white inside: a
    # white hole closed by black, eyebrow-shaped, wholly above that eye.
    if len(found) < len(eyes):
        b8 = black.astype(np.uint8)
        cs, hier = cv2.findContours(b8, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
        line_w = 2 * np.median(cv2.distanceTransform(b8, cv2.DIST_L2, 5)[_thin(black)]) if black.any() else 3.0
        grow = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (int(2 * line_w + 3) | 1,) * 2)
        holes = [] if hier is None else [j for j in range(len(cs)) if hier[0][j][3] >= 0 and len(cs[j]) >= 6]
        for j in sorted(holes, key=lambda j: -cv2.contourArea(cs[j])):
            c = cs[j]
            hit = _brow_eye(c.reshape(-1, 2), eyes, px_per_mm)
            if hit is None or hit[0] in found or c[:, 0, 1].max() >= eyes[hit[0]][1] - eyes[hit[0]][2]:
                continue                                         # wholly above its eye (not a name banner)
            inner = np.zeros((H, W), np.uint8)
            cv2.drawContours(inner, cs, j, 1, -1)
            if (inner.astype(bool) & black).sum() > 0.25 * inner.sum():
                continue                                         # other black inside: not an empty eyebrow
            # the eyebrow: its white inside + the black outline around it
            fill = (inner > 0) | ((cv2.dilate(inner, grow) > 0) & black)
            pts = _brow_chords(fill, hit[1], spacing)
            if len(pts) < 6:
                continue
            near = cv2.dilate(fill.astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))) > 0
            keep = _cut_out(keep, near, px_per_mm)              # its outline goes; a line running on (nose) stays
            brows.append(pts)
            found.add(hit[0])
    # still none: an eyebrow drawn as two lines (upper and lower edge) whose ends meet or nearly meet
    # → the space between them is the eyebrow
    for e in range(len(eyes)):
        if e in found:
            continue
        cx, cy, r, _ = eyes[e]
        cand = []
        for i, ln in enumerate(keep):
            hit = _brow_eye(ln, eyes, px_per_mm) if len(ln) >= 3 else None
            if hit is not None and hit[0] == e and ln[:, 1].max() < cy - r:
                cand.append(i)
        best = None
        for a in cand:
            for b in cand:
                if b <= a:
                    continue
                A, B = keep[a], keep[b]
                if np.hypot(*(A[0] - B[0])) + np.hypot(*(A[-1] - B[-1])) > np.hypot(*(A[0] - B[-1])) + np.hypot(*(A[-1] - B[0])):
                    B = B[::-1]
                g = max(np.hypot(*(A[0] - B[0])), np.hypot(*(A[-1] - B[-1])))
                if g > BROW_PAIR_GAP_MM * px_per_mm:
                    continue
                poly = np.vstack([A, B[::-1]])
                hit = _brow_eye(poly, eyes, px_per_mm)
                if hit is None or hit[0] != e or (best is not None and g >= best[0]):
                    continue
                best = (g, a, b, poly, hit[1])
        if best is None:
            continue
        g, a, b, poly, ang = best
        fill = np.zeros((H, W), np.uint8)
        cv2.fillPoly(fill, [np.round(poly).astype(np.int32)], 1)
        grown = cv2.dilate(fill, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7)))
        pts = _brow_chords((fill > 0) | ((grown > 0) & black), ang, spacing)
        if len(pts) < 6:
            continue
        keep = [ln for k, ln in enumerate(keep) if k not in (a, b)]
        brows.append(pts)
        found.add(e)
    # the two eyebrows the same way: both filled, or both left as drawn (never one of each)
    if len(eyes) == 2 and len(found) == 1:
        return [np.asarray(ln, float) for ln in lines], []
    return keep, brows


def _eyes(circles):
    """The two pupils among the round spots: the biggest pair side by side (not a dark ear spot or
    the dots of letters). Without such a pair: all the big ones."""
    rmax = max(c[2] for c in circles)
    big = [c for c in circles if c[2] >= 0.6 * rmax]
    pairs = [(a, b) for i, a in enumerate(big) for b in big[i + 1:]
             if abs(a[0] - b[0]) >= 4 * max(a[2], b[2]) and abs(a[1] - b[1]) <= 0.35 * abs(a[0] - b[0])]
    return list(max(pairs, key=lambda p: p[0][2] + p[1][2])) if pairs else big


def _dense(ln, step=1.0):
    """The points along a line, about step px apart."""
    ln = np.asarray(ln, float)
    if len(ln) < 2:
        return ln
    seg = np.hypot(*np.diff(ln, axis=0).T)
    t = np.r_[0, np.cumsum(seg)]
    s = np.linspace(0, t[-1], max(2, int(t[-1] / step) + 1))
    return np.column_stack([np.interp(s, t, ln[:, 0]), np.interp(s, t, ln[:, 1])])


def _at(mask, p):
    H, W = mask.shape
    return mask[np.clip(np.round(p[:, 1]).astype(int), 0, H - 1), np.clip(np.round(p[:, 0]).astype(int), 0, W - 1)]


def _share_inside(ln, mask):
    """Which part (0-1) of a line lies on the mask."""
    return float(np.mean(_at(mask, _dense(ln))))


def _cut_out(lines, mask, px_per_mm):
    """The lines without their parts on the mask; pieces left shorter than 1 mm go."""
    out = []
    for ln in lines:
        p = _dense(ln)
        on = _at(mask, p)
        if not on.any():
            out.append(ln)
            continue
        e = np.flatnonzero(np.diff(np.r_[0, (~on).astype(int), 0]))
        for a, b in zip(e[::2], e[1::2]):
            piece = p[a:b]
            if len(piece) >= 2 and np.hypot(*np.diff(piece, axis=0).T).sum() >= px_per_mm:
                out.append(cv2.approxPolyDP(piece.astype(np.float32).reshape(-1, 1, 2), 1.0, False).reshape(-1, 2).astype(float))
    return out


def _narrow(area, max_px):
    """The black shapes whose thickest place is narrower than max_px."""
    n, lab, _, _ = cv2.connectedComponentsWithStats(area.astype(np.uint8))
    hw = cv2.distanceTransform(np.pad(area.astype(np.uint8), 1), cv2.DIST_L2, 5)[1:-1, 1:-1]
    thick = np.zeros(n); np.maximum.at(thick, lab.ravel(), hw.ravel())
    return np.isin(lab, [i for i in range(1, n) if 2 * thick[i] < max_px])


def _rings(black, spacing):
    """Drawings: fill the black areas with rings that follow their outline, one fill spacing apart
    (a thick letter outline becomes a solid band, a pupil a solid dot), instead of zig-zag hatch."""
    dist = cv2.distanceTransform(np.pad(black.astype(np.uint8), 1), cv2.DIST_L2, 5)[1:-1, 1:-1]
    out, level = [], spacing
    while (dist > level).any():
        for c in _outlines(dist > level):
            out.append(c)
        level += spacing
    # parts narrower than the next ring (e.g. a 1 mm thick letter outline): their middle line too
    gap = dist - spacing * np.floor(dist / spacing - 1e-6)
    mid = _thin(black) & (dist > 0.5 * spacing) & (gap > 0.4 * spacing)
    out += [ln for ln in _trace(mid) if len(ln) >= 3]
    return out


def _order(strokes, start):
    """Greedy: always the nearest stroke next. Open strokes may be drawn backwards, closed
    outlines start at their point nearest to the pen. Returns the strokes and their indices."""
    closed = [len(s) > 2 and np.allclose(s[0], s[-1]) for s in strokes]
    cands = [s[:-1] if c else s[[0, -1]] for s, c in zip(strokes, closed)]
    pts = np.vstack(cands)
    owner = np.repeat(np.arange(len(strokes)), [len(c) for c in cands])
    first = np.r_[0, np.cumsum([len(c) for c in cands])[:-1]]
    done = np.zeros(len(strokes), bool)
    order, which, pos = [], [], np.asarray(start, float)
    for _ in strokes:
        dist = ((pts - pos) ** 2).sum(1)
        dist[done[owner]] = np.inf
        j = int(np.argmin(dist)); i = owner[j]; k = j - first[i]
        done[i] = True
        st = strokes[i]
        if closed[i]:
            st = np.vstack([st[k:-1], st[:k + 1]])
        elif k:
            st = st[::-1]
        order.append(st); which.append(i); pos = st[-1]
    return _shorter_travel(order, which, start)


def _shorter_travel(order, which, start, passes=30):
    """Makes the pen-up travel of a stroke order shorter (2-opt and moving single strokes), so the
    arm finishes one part of the drawing before going to the next instead of coming back for
    left-over strokes. Strokes may be drawn backwards (a closed one keeps its start point)."""
    order, which = list(order), list(which)
    n = len(order)
    if n < 3:
        return order, which
    P0 = np.asarray(start, float)
    S = np.array([s[0] for s in order], float)
    E = np.array([s[-1] for s in order], float)
    d = lambda a, b: np.hypot(*(np.asarray(a) - np.asarray(b)).T)

    def flip(i, j):                                           # strokes i..j in reverse order and direction
        order[i:j + 1] = [s[::-1] for s in order[i:j + 1][::-1]]
        which[i:j + 1] = which[i:j + 1][::-1]
        S[i:j + 1], E[i:j + 1] = E[i:j + 1][::-1].copy(), S[i:j + 1][::-1].copy()

    for _ in range(passes):
        better = False
        # 2-opt: draw a run of strokes the other way round
        for i in range(n - 1):
            prev = E[i - 1] if i else P0
            j = np.arange(i + 1, n)
            nxt = np.vstack([S[i + 2:], [[np.nan, np.nan]]])[: len(j)]
            old = d(prev, S[i]) + np.where(np.isnan(nxt[:, 0]), 0, d(E[j], np.nan_to_num(nxt)))
            new = d(prev, E[j]) + np.where(np.isnan(nxt[:, 0]), 0, d(S[i], np.nan_to_num(nxt)))
            k = int(np.argmin(new - old))
            if new[k] - old[k] < -1e-6:
                flip(i, int(j[k])); better = True
        # move one stroke to where it fits best (either way round)
        for i in range(n):
            prev = E[i - 1] if i else P0
            gain = d(prev, S[i]) + (d(E[i], S[i + 1]) - d(prev, S[i + 1]) if i + 1 < n else 0)
            st, s_i, e_i, w = order[i], S[i].copy(), E[i].copy(), which[i]
            Er = np.delete(E, i, 0); Sr = np.delete(S, i, 0)
            a = np.vstack([[P0], Er])                          # the pen before each place 0..n-1
            b = np.vstack([Sr, [[np.nan, np.nan]]])            # the next stroke's start (none at the end)
            tail = lambda p: np.where(np.isnan(b[:, 0]), 0, d(p, np.nan_to_num(b)) - d(a, np.nan_to_num(b)))
            fwd = d(a, s_i) + tail(e_i)
            bwd = d(a, e_i) + tail(s_i)
            cost = np.minimum(fwd, bwd)
            k = int(np.argmin(cost))
            if cost[k] < gain - 1e-6 and k != i:
                del order[i]; del which[i]
                S, E = Sr, Er
                if bwd[k] < fwd[k]:
                    st, s_i, e_i = st[::-1], e_i, s_i
                order.insert(k, st); which.insert(k, w)
                S = np.insert(S, k, s_i, 0); E = np.insert(E, k, e_i, 0)
                better = True
        if not better:
            break
    return order, which


def _join(order, black, max_gap, fill):
    """Pen stays down for short hops that stay inside the black area (they are filled anyway).
    fill: per stroke, True for fill lines; returned per point of the joined strokes."""
    H, W = black.shape
    wide = cv2.dilate(black.astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_CROSS, (3, 3))) > 0

    def inside(p, q):
        n = max(2, int(np.hypot(*(q - p))))
        pts = np.round(p + (q - p) * np.linspace(0, 1, n)[:, None]).astype(int)
        return wide[np.clip(pts[:, 1], 0, H - 1), np.clip(pts[:, 0], 0, W - 1)].all()

    merged, flags = [order[0]], [np.full(len(order[0]), fill[0])]
    for st, fl in zip(order[1:], fill[1:]):
        gap = np.hypot(*(st[0] - merged[-1][-1]))
        if gap < 2.0 or (gap < max_gap and inside(merged[-1][-1], st[0])):
            merged[-1] = np.vstack([merged[-1], st])
            flags[-1] = np.r_[flags[-1], np.full(len(st), fl)]
        else:
            merged.append(st); flags.append(np.full(len(st), fl))
    return merged, flags


def convert(data, name="picture", size_mm=None, fill_mm=None, fill_angle_deg=None, photo_dark_percent=None,
            feed_mm_min=None, stencil=None, fill_feed_mm_min=None):
    """Picture file bytes → (G-code text, info dict). Options left as None come from settings.json."""
    o = load_defaults()
    size_mm = float(size_mm if size_mm is not None else o["size_mm"])
    fill_mm = float(fill_mm if fill_mm is not None else o["fill_mm"])
    angle = float(fill_angle_deg if fill_angle_deg is not None else o["fill_angle_deg"])
    dark = float(photo_dark_percent if photo_dark_percent is not None else o["photo_dark_percent"])
    feed = float(feed_mm_min if feed_mm_min is not None else o["feed_mm_min"])
    fill_feed = float(fill_feed_mm_min if fill_feed_mm_min is not None else o["fill_feed_mm_min"])
    stencil = bool(stencil if stencil is not None else o["stencil"])
    if not (5 <= size_mm <= 400 and 0 <= fill_mm <= 20 and 1 <= dark <= 99 and 10 <= feed <= 5000
            and 10 <= fill_feed <= 10000):
        raise ValueError("Size must be 5–400 mm, fill 0–20 mm (0 = outlines only), dark 1–99 %, feed 10–5000 mm/min, "
                         "fill speed 10–10000 mm/min")

    black, person, kind = _black_mask(data, dark, stencil, size_mm, bool(o.get("drawing_dense_fill", False)))
    H, W = black.shape
    if not black.any():
        raise ValueError("No black shapes found in the picture" + (" (try a higher dark %)" if kind != "drawing" else ""))
    if kind == "drawing":
        ys, xs = np.nonzero(black)
        px_per_mm = max(np.ptp(xs), np.ptp(ys), 1) / size_mm
        # the name on top: one line along each hollow letter, not outlined and filled
        name_px = _name_band(black)
        body = black & ~name_px if name_px is not None else black
        strokes, area = _lines_and_areas(body, px_per_mm)
        spots = area
        area, dots, circles = _round_dots(area, px_per_mm, fill_mm * px_per_mm, angle)
        if circles:
            # the lines were traced away from the whole black spot around each pupil (often with
            # bits of the eyelid / iris lines in it): trace them again away from the round pupil
            # only, so they reach it instead of stopping short; pieces lying in the spot go
            disc = np.zeros((H, W), np.uint8)
            for cx, cy, r, _ in circles:
                cv2.circle(disc, (int(round(cx)), int(round(cy))), int(math.ceil(r)) + 1, 1, -1)
            gone = cv2.dilate((spots & ~area).astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
            strokes = [ln for ln in _middle_lines(body, area | (disc > 0), px_per_mm)
                       if _share_inside(ln, gone) < 0.6]
        strokes = _join_lids(strokes, circles, px_per_mm)
        strokes, brows = _fill_brows(strokes, circles, body, px_per_mm,
                                     min(fill_mm, DOT_SPACING_MM) * px_per_mm if fill_mm > 0 else 0.0)
        strokes += _outlines(area) + dots + brows
        if name_px is not None:
            strokes += _name_lines(name_px, px_per_mm)
    else:
        area = black
        outline = person is not None and not (stencil and kind == "portrait")   # stencils: no outline around the person
        strokes = _outlines(black) + (_person_outline(person) if outline else [])
    if not strokes:
        raise ValueError("No black shapes found in the picture" + (" (try a higher dark %)" if kind != "drawing" else ""))
    pts = np.vstack(strokes)
    px_per_mm = max(np.ptp(pts[:, 0]), np.ptp(pts[:, 1]), 1) / size_mm
    spacing = fill_mm * px_per_mm
    is_fill = [False] * len(strokes)
    if fill_mm > 0:
        if kind == "drawing":   # narrow black shapes (letter outlines, pupils): rings; wide ones: hatch
            narrow = _narrow(area, RING_MAX_MM * px_per_mm)
            hatch = _rings(narrow, max(spacing, 1.0)) + _hatch(area & ~narrow, max(spacing, 1.0), angle)
        else:
            hatch = _hatch(area, max(spacing, 1.0), angle)
        strokes += hatch; is_fill += [True] * len(hatch)
    order, which = _order(strokes, (W / 2, H))
    order, fills = _join(order, black, 2.5 * spacing, [is_fill[i] for i in which])

    # pixels → mm: fit SIZE × SIZE, lower-left at (0,0), y up
    pts = np.vstack(order)
    x0, y1 = pts[:, 0].min(), pts[:, 1].max()
    k = size_mm / max(np.ptp(pts[:, 0]), np.ptp(pts[:, 1]), 1e-9)
    mm, fast, dropped = [], [], 0
    for st, fl in zip(order, fills):
        full = np.column_stack([(st[:, 0] - x0) * k, (y1 - st[:, 1]) * k])
        s = cv2.approxPolyDP(full.astype(np.float32).reshape(-1, 1, 2), TOL_MM, False).reshape(-1, 2).astype(float)
        if np.hypot(*np.diff(s, axis=0).T).sum() < MIN_STROKE_MM:
            dropped += 1
            continue
        # the kept points are a subsequence of full: a segment goes at the fill speed only
        # when every point it replaces belongs to fill lines
        idx, j = [], 0
        for p in s:
            while j < len(full) - 1 and np.abs(full[j] - p).max() > 1e-3:
                j += 1
            idx.append(j)
        mm.append(s); fast.append([bool(fl[a:b + 1].all()) for a, b in zip(idx[:-1], idx[1:])])
    w_mm, h_mm = float(np.ptp(pts[:, 0]) * k), float(np.ptp(pts[:, 1]) * k)
    # Short lines (eyelids, nose, small marks): on this arm the slack at the start of a stroke is a
    # big part of a 2-5 mm line. They are drawn slower, and there and back in one pen-down, so
    # they come out complete and as dark as the long lines.
    small_mm, small_feed = float(o.get("small_mm", 0) or 0), float(o.get("small_feed_mm_min", feed) or feed)
    small = []
    for i, (st, fs) in enumerate(zip(mm, fast)):
        is_small = small_mm > 0 and not any(fs) and np.hypot(*np.diff(st, axis=0).T).sum() < small_mm
        if is_small and o.get("small_retrace", True):
            mm[i], fast[i] = np.vstack([st, st[-2::-1]]), fs + fs[::-1]
        small.append(is_small)
    seg_mm = [np.hypot(*np.diff(s, axis=0).T) for s in mm]
    draw_mm = float(sum(L.sum() for L in seg_mm))
    small_draw_mm = float(sum(L.sum() for L, sm in zip(seg_mm, small) if sm))
    fill_draw_mm = float(sum(L[np.array(fs, bool)].sum() for L, fs in zip(seg_mm, fast)))
    n_pts = sum(len(s) for s in mm)

    f = lambda v: f"{v:.3f}".rstrip("0").rstrip(".")
    style = ("stencil style: " if stencil else "") + ("lines + " if kind == "drawing" else "") + \
        ("outlines + fill of the black areas" if fill_mm > 0 else "outlines of the black areas") + \
        (f", fill lines at F{fill_feed:g}" if fill_mm > 0 and fill_feed != feed else "")
    out = [f"; {os.path.splitext(name)[0]} — {style}, made from {name} by image_to_gcode.py",
           f"; Size {f(w_mm)} x {f(h_mm)} mm, (0,0) = lower-left, {len(mm)} strokes, {n_pts} points, "
           f"{draw_mm / 10:.0f} cm of line",
           "G21         ; Use millimeters", "G90         ; Absolute positioning", "G0 Z5       ; Lift pen", ""]
    for s, fs, sm in zip(mm, fast, small):
        out += [f"G0 X{f(s[0][0])} Y{f(s[0][1])}", "G1 Z0 F300"]
        last = None
        for (px, py), fl in zip(s[1:], fs):
            # the kind is written with each speed change: the dashboard's speed boxes set the
            # line / fill speed of these moves when the G-code is run (also from a saved file)
            move = "fill" if fl else ("small" if sm else "line")
            v = fill_feed if fl else (min(feed, small_feed) if sm else feed)
            out.append(f"G1 X{f(px)} Y{f(py)}" + (f" F{v:g} ; {move}" if (v, move) != last else ""))
            last = (v, move)
        out.append("G0 Z5")
    out += ["", "G0 X0 Y-10   ; Move clear of the drawing", "M30         ; End program"]
    # rough time as fit_gcode.py: drawing at the feed + ~2.5 s per stroke (pen down, settle, lift, travel)
    minutes = ((draw_mm - fill_draw_mm - small_draw_mm) / feed * 60 + fill_draw_mm / fill_feed * 60
               + small_draw_mm / min(feed, small_feed) * 60 + 2.5 * len(mm)) / 60
    info = dict(kind=kind, width_mm=round(w_mm, 1), height_mm=round(h_mm, 1), strokes=len(mm), dropped=dropped,
                points=n_pts, line_cm=round(draw_mm / 10), minutes=round(minutes, 1), feed=feed, fill_feed=fill_feed,
                stencil=stencil, strokes_mm=mm)
    return "\n".join(out) + "\n", info


def preview_png(strokes_mm, path, px_per_mm=8):
    """The strokes drawn black on white (top = +Y)."""
    pts = np.vstack(strokes_mm)
    w, h = int(pts[:, 0].max() * px_per_mm) + 20, int(pts[:, 1].max() * px_per_mm) + 20
    canvas = np.full((h, w), 255, np.uint8)
    for s in strokes_mm:
        p = np.column_stack([10 + s[:, 0] * px_per_mm, h - 10 - s[:, 1] * px_per_mm])
        cv2.polylines(canvas, [np.round(p * 4).astype(np.int32)], False, 0, 1, cv2.LINE_AA, shift=2)
    cv2.imwrite(path, canvas)


if __name__ == "__main__":
    d = load_defaults()
    ap = argparse.ArgumentParser(description="Picture → G-code (stencil style: outlines + fill of the black areas)")
    ap.add_argument("picture")
    ap.add_argument("--size", type=float, default=d["size_mm"], help="fit into a square of this many mm")
    ap.add_argument("--fill", type=float, default=d["fill_mm"], help="fill line spacing, mm (0 = outlines only)")
    ap.add_argument("--angle", type=float, default=d["fill_angle_deg"], help="fill line angle, degrees")
    ap.add_argument("--dark", type=float, default=d["photo_dark_percent"], help="photos: %% of the picture that becomes black")
    ap.add_argument("--feed", type=float, default=d["feed_mm_min"], help="drawing feed, mm/min")
    ap.add_argument("--fill-feed", type=float, default=d["fill_feed_mm_min"], help="fill lines feed, mm/min")
    ap.add_argument("--stencil", action="store_true", default=d["stencil"], help="stencil style: bold black shapes")
    ap.add_argument("--out", help="output file (default: <picture name>.gcode next to this script)")
    a = ap.parse_args()
    try:
        with open(a.picture, "rb") as fp:
            text, info = convert(fp.read(), os.path.basename(a.picture), a.size, a.fill, a.angle, a.dark, a.feed,
                                 a.stencil, a.fill_feed)
    except (OSError, ValueError) as e:
        sys.exit(f"✗ {e}")
    out = a.out or os.path.join(HERE, os.path.splitext(os.path.basename(a.picture))[0] + ".gcode")
    with open(out, "w", encoding="utf-8") as fp:
        fp.write(text)
    os.makedirs(os.path.join(HERE, "plots"), exist_ok=True)
    png = os.path.join(HERE, "plots", os.path.splitext(os.path.basename(out))[0] + "_preview.png")
    preview_png(info["strokes_mm"], png)
    print(f"{out}\n  {info['kind']}: {info['width_mm']} x {info['height_mm']} mm, {info['strokes']} strokes, "
          f"{info['line_cm']} cm of line, about {info['minutes']:.0f} min at F{info['feed']:g} "
          f"(fill F{info['fill_feed']:g})\n  preview: {png}")
