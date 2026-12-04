"""
pixy_controller.py - Pixy camera (USB) communication, block geometry checks and
the "which block is this?" logic. Supports BOTH the original Pixy (CMUcam5, "Pixy1")
and the Pixy2; the connected model is detected automatically (see PixyCamera.open).

Design
  * The camera does the colour recognition and size filtering you trained in
    PixyMon. This program never retrains it, never changes its signatures and
    never writes camera parameters. It only switches the camera to the
    color_connected_components program (which PixyMon also uses) and reads blocks.
  * Pixel width/height/centre/signature/index/age come straight from the camera;
    area = width x height is computed here.
  * The camera is read in a SEPARATE PROCESS. If the USB call ever hangs, the
    main program keeps running, notices that frames stopped arriving, and
    stops the motor. (A hung call inside the main process could block the stop.)
  * Uses the official Python wrappers: Pixy2 (github.com/charmedlabs/pixy2) and the
    original Pixy / CMUcam5 libpixyusb (github.com/charmedlabs/pixy). See below.

Coordinates: everything is converted to "motion coordinates":
    along-axis position p grows in the pushing direction;
    `lead` = downstream edge of a blob, `trail` = upstream edge;
    `perp` = blob size across the motion direction (= one block height, even when
    two touching same-colour blocks merge into one long blob).
"""

import collections
import multiprocessing as mp
import os
import queue
import statistics
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
MAX_BLOCKS = 32
BLOCK_COLORS = ("red", "yellow", "green")
PIXY_RESULT_BUSY = -2


class CameraError(Exception):
    pass


Detection = collections.namedtuple("Detection", "sig x y w h index age")
Frame = collections.namedtuple("Frame", "seq t width height blocks")


def area(det):
    return det.w * det.h


# ==========================================================================
# Finding the camera library (Pixy2 and original Pixy / CMUcam5)
# ==========================================================================
# Both official libraries build a Python module with the SAME name, "pixy":
#   Pixy2  (github.com/charmedlabs/pixy2, scripts/build_python_demos.sh -> build/python_demos)
#          init(), change_prog(), get_frame_width(), get_frame_height(), ccc_get_blocks(), BlockArray
#          Block fields m_signature, m_x, m_y, m_width, m_height, m_angle, m_index, m_age
#   Pixy1  (github.com/charmedlabs/pixy, scripts/build_libpixyusb_swig.sh -> build/libpixyusb_swig)
#          pixy_init(), pixy_get_blocks(max, BlockArray), pixy_close(), BlockArray
#          Block fields type, signature, x, y, width, height, angle (no index/age, no resolution query)
# Each library is classified by reading its pixy.py text (never imported in the main process), and
# each is only ever imported inside its own short-lived child process, so the two never clash.

PIXY1_FRAME = (320, 200)          # original Pixy colour-tracking frame: x 0..319, y 0..199
PIXY2_DEFAULT_PATHS = ["~/pixy2/build/python_demos"]
PIXY1_DEFAULT_PATHS = ["~/pixy/build/libpixyusb_swig"]


def classify_module_dir(path):
    """'pixy2', 'pixy1' or None for a directory holding pixy.py + _pixy*.so."""
    path = os.path.expanduser(path)
    src = os.path.join(path, "pixy.py")
    if not os.path.isfile(src):
        return None
    if not any(name.startswith("_pixy") and (name.endswith(".so") or ".so" in name) for name in os.listdir(path)):
        return None
    try:
        with open(src, errors="ignore") as handle:
            text = handle.read()
    except OSError:
        return None
    if "def ccc_get_blocks" in text or "ccc_get_blocks =" in text or "ccc_get_blocks(" in text:
        return "pixy2"
    if "def pixy_get_blocks" in text or "pixy_get_blocks =" in text or "pixy_get_blocks(" in text:
        return "pixy1"
    return None


def find_libraries(cam_cfg):
    """{'pixy2': [dirs], 'pixy1': [dirs]} for every installed library found."""
    dirs = [HERE] + list(cam_cfg.get("pixy_search_paths", PIXY2_DEFAULT_PATHS)) + \
        list(cam_cfg.get("pixy1_search_paths", PIXY1_DEFAULT_PATHS)) + PIXY2_DEFAULT_PATHS + PIXY1_DEFAULT_PATHS
    if cam_cfg.get("search_sys_path", True):
        # also wherever `import pixy` would find a module (venv / system site-packages, PYTHONPATH)
        dirs += [p for p in sys.path if p and os.path.isdir(p)]
    found = {"pixy2": [], "pixy1": []}
    for d in dirs:
        full = os.path.abspath(os.path.expanduser(d))
        kind = classify_module_dir(full)
        if kind and full not in found[kind]:
            found[kind].append(full)
    return found


def _import_from(path):
    """Import the 'pixy' module from exactly this directory (child process only)."""
    for name in ("pixy", "_pixy"):
        sys.modules.pop(name, None)
    sys.path.insert(0, path)
    import pixy  # noqa: the SWIG wrapper in `path`
    return pixy


def api_report(cam_cfg):
    """Text lines describing the installed camera libraries (no import in this process)."""
    found = find_libraries(cam_cfg)
    lines = ["Python %s" % sys.version.split()[0]]
    for kind, label in (("pixy2", "Pixy2 library (ccc_get_blocks)"), ("pixy1", "original Pixy library (pixy_get_blocks)")):
        lines.append("  %-42s %s" % (label, ", ".join(found[kind]) or "NOT installed"))
    return lines


# ==========================================================================
# Camera reader processes
# ==========================================================================
def implausible(dets, width, height):
    """Text describing the first impossible block (garbage from a protocol mismatch), else None."""
    for sig, x, y, w, h, _, _ in dets:
        if not (0 <= x <= width and 0 <= y <= height and 0 < w <= width + 1 and 0 < h <= height + 1):
            return ("sig %d x=%d y=%d w=%d h=%d is impossible for a %dx%d frame" % (sig, x, y, w, h, width, height))
    return None


def _check_data(read_fn, width, height, seconds, model):
    """Read for `seconds`; fail if the camera returns impossible numbers (wrong protocol/library)."""
    end = time.monotonic() + seconds
    good = 0
    while time.monotonic() < end:
        dets = read_fn()
        if dets is None:
            time.sleep(0.005)
            continue
        bad = implausible(dets, width, height)
        if bad:
            raise CameraError("the %s library returned garbage block data (%s). This camera is NOT speaking "
                              "the %s protocol - wrong library for this camera" % (model, bad, model))
        if dets:
            good += 1
            if good >= 5:
                return
        time.sleep(0.005)


def _sender(out_q):
    def send(item):
        try:
            out_q.put_nowait(item)
        except queue.Full:
            try:
                out_q.get_nowait()
            except queue.Empty:
                pass
            try:
                out_q.put_nowait(item)
            except queue.Full:
                pass
    return send


def _pixy2_process(out_q, stop_evt, path, program):
    send = _sender(out_q)
    try:
        pixy = _import_from(path)
        rc = pixy.init()
        if not isinstance(rc, int) or rc < 0:
            raise CameraError("Pixy2 library: init() returned %r - no Pixy2 answered the Pixy2 protocol" % (rc,))
        pixy.change_prog(program)
        width, height = int(pixy.get_frame_width()), int(pixy.get_frame_height())
        if not (100 <= width <= 1000 and 100 <= height <= 1000):
            raise CameraError("Pixy2 library: implausible frame size %sx%s reported" % (width, height))
        fps_fn = getattr(pixy, "get_fps", None)
        arr = pixy.BlockArray(MAX_BLOCKS)
        # One successful block read is required before the camera is reported as working.
        t0 = time.monotonic()
        while True:
            n = pixy.ccc_get_blocks(MAX_BLOCKS, arr)
            if isinstance(n, int) and n >= 0:
                break
            if time.monotonic() - t0 > 3.0:
                raise CameraError("Pixy2 library: ccc_get_blocks kept failing (%r)" % (n,))
            time.sleep(0.01)
        def read2():
            k = pixy.ccc_get_blocks(MAX_BLOCKS, arr)
            if not isinstance(k, int) or k < 0:
                return None
            return [(int(arr[i].m_signature), int(arr[i].m_x), int(arr[i].m_y), int(arr[i].m_width),
                     int(arr[i].m_height), 0, 0) for i in range(k)]
        _check_data(read2, width, height, 1.5, "Pixy2")
        send(("info", {"model": "Pixy2", "library": path, "width": width, "height": height,
                       "how": "init() handshake succeeded and the camera reported its frame size "
                              "(%dx%d)" % (width, height)}))
        errors, last_key, last_t = 0, None, 0.0
        while not stop_evt.is_set():
            n = pixy.ccc_get_blocks(MAX_BLOCKS, arr)
            if n == PIXY_RESULT_BUSY:
                time.sleep(0.001)
                continue
            if n is None or n < 0:
                errors += 1
                if errors >= 5:
                    send(("error", "ccc_get_blocks returned %s five times in a row" % (n,)))
                    return
                time.sleep(0.005)
                continue
            errors = 0
            dets = tuple((int(arr[i].m_signature), int(arr[i].m_x), int(arr[i].m_y), int(arr[i].m_width),
                          int(arr[i].m_height), int(getattr(arr[i], "m_index", -1)), int(getattr(arr[i], "m_age", -1)))
                         for i in range(n))
            t = time.monotonic()
            if dets == last_key and t - last_t < 0.012:
                time.sleep(0.001)
                continue
            last_key, last_t = dets, t
            fps = None
            if fps_fn is not None:
                try:
                    fps = float(fps_fn())
                except Exception:
                    fps = None
            send(("frame", t, width, height, dets, fps))
            time.sleep(0.001)
    except Exception as exc:
        send(("error", "%s: %s" % (type(exc).__name__, exc)))


def _pixy1_process(out_q, stop_evt, path, program):
    """Original Pixy (CMUcam5) via libpixyusb. The library keeps the most recent frame's blocks;
    polling faster than the camera returns the same blocks again, so a frame is published when
    the data changes, or at most every 20 ms (the camera's nominal 50 frames per second)."""
    send = _sender(out_q)
    try:
        pixy = _import_from(path)
        rc = pixy.pixy_init()
        if rc != 0:
            raise CameraError("original Pixy library: pixy_init() returned %r (camera not found, USB "
                              "permission, or not an original Pixy)" % (rc,))
        width, height = PIXY1_FRAME
        arr = pixy.BlockArray(MAX_BLOCKS)

        def read1():
            k = pixy.pixy_get_blocks(MAX_BLOCKS, arr)
            if k is None or k < 0:
                return None
            return [(int(arr[i].signature), int(arr[i].x), int(arr[i].y), int(arr[i].width), int(arr[i].height), 0, 0)
                    for i in range(k) if int(getattr(arr[i], "type", 0)) == 0]
        _check_data(read1, width, height, 1.5, "original Pixy")
        send(("info", {"model": "Pixy (CMUcam5, original)", "library": path, "width": width, "height": height,
                       "how": "pixy_init() succeeded; this library cannot report the frame size, so the "
                              "original Pixy standard %dx%d is used (x 0..%d, y 0..%d)" % (
                                  width, height, width - 1, height - 1)}))
        errors, last_key, last_t = 0, None, 0.0
        while not stop_evt.is_set():
            n = pixy.pixy_get_blocks(MAX_BLOCKS, arr)
            if n is None or n < 0:
                errors += 1
                if errors >= 5:
                    send(("error", "pixy_get_blocks returned %s five times in a row" % (n,)))
                    return
                time.sleep(0.005)
                continue
            errors = 0
            dets = []
            for i in range(n):
                b = arr[i]
                if int(getattr(b, "type", 0)) != 0:      # colour-code blocks are not used
                    continue
                dets.append((int(b.signature), int(b.x), int(b.y), int(b.width), int(b.height), -1, -1))
            dets = tuple(dets)
            t = time.monotonic()
            if dets == last_key and t - last_t < 0.020:
                time.sleep(0.002)
                continue
            last_key, last_t = dets, t
            send(("frame", t, width, height, dets, None))
            time.sleep(0.002)
        try:
            pixy.pixy_close()
        except Exception:
            pass
    except Exception as exc:
        send(("error", "%s: %s" % (type(exc).__name__, exc)))


class PixyCamera:
    """
    Pixy2 or original Pixy over USB, read in a child process. open() detects which camera
    actually answers: with camera model "auto" (default) it tries the Pixy2 protocol first
    (it fails cleanly on an original Pixy), then the original Pixy library.
    cam_cfg["model"] = "pixy1" or "pixy2" forces one of them.
    """

    def __init__(self, cam_cfg):
        self.cfg = cam_cfg
        self._q = None
        self._stop = None
        self._proc = None
        self.info = None
        self.error = None
        self.attempts = []
        self.seq = 0
        self._latest = None
        self.api_fps = None
        self._times = collections.deque(maxlen=60)

    def _try(self, target, path, timeout):
        ctx = mp.get_context("fork")
        self._q = ctx.Queue(maxsize=16)
        self._stop = ctx.Event()
        self.info, self.error = None, None
        self._proc = ctx.Process(target=target, daemon=True,
                                 args=(self._q, self._stop, path, self.cfg.get("program", "color_connected_components")))
        self._proc.start()
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._drain(block_s=0.1)
            if self.info:
                return True
            if self.error:
                break
        err = self.error or "no answer within %.0f s" % timeout
        self.close()
        self.error = err
        return False

    def open(self, timeout=8.0):
        found = find_libraries(self.cfg)
        model = str(self.cfg.get("model", "auto")).lower()
        order = {"pixy2": ["pixy2"], "pixy1": ["pixy1"]}.get(model, ["pixy2", "pixy1"])
        self.attempts = []
        for kind in order:
            for path in found[kind]:
                target = _pixy2_process if kind == "pixy2" else _pixy1_process
                if self._try(target, path, timeout):
                    self.info["attempts"] = list(self.attempts)
                    return self.info
                self.attempts.append("%s library at %s: %s" % (kind, path, self.error))
        if not found["pixy2"] and not found["pixy1"]:
            raise CameraError("No Pixy camera library found. For the original Pixy (CMUcam5) build it with "
                              "README section 'Install the original Pixy library'.")
        missing = [k for k in order if not found[k]]
        text = "; ".join(self.attempts)
        if missing:
            text += "; library not installed: %s" % ", ".join(
                {"pixy1": "original Pixy (pixy_get_blocks)", "pixy2": "Pixy2 (ccc_get_blocks)"}[k] for k in missing)
        raise CameraError("no camera answered. " + text)

    def _drain(self, block_s=0.0):
        got = False
        while True:
            try:
                item = self._q.get(timeout=block_s) if (block_s and not got) else self._q.get_nowait()
            except queue.Empty:
                break
            except (EOFError, OSError):
                self.error = "camera process pipe closed"
                break
            got = True
            kind = item[0]
            if kind == "info":
                self.info = item[1]
            elif kind == "error":
                self.error = item[1]
            elif kind == "frame":
                _, t, w, h, dets, fps = item
                self.seq += 1
                self.api_fps = fps
                self._times.append(t)
                self._latest = Frame(self.seq, t, w, h, [Detection(*d) for d in dets])
        if self._proc is not None and not self._proc.is_alive() and not self.error:
            self.error = "camera process exited"
        return got

    def latest(self):
        self._drain()
        return self._latest

    def wait_for_frame(self, after_seq, timeout):
        """Newest frame with seq > after_seq, or None after `timeout` s (never blocks longer)."""
        deadline = time.monotonic() + timeout
        while True:
            self._drain()
            if self.error:
                raise CameraError(self.error)
            if self._latest is not None and self._latest.seq > after_seq:
                return self._latest
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            self._drain(block_s=min(remaining, 0.02))

    @property
    def fps(self):
        if self.api_fps:
            return self.api_fps
        if len(self._times) >= 2 and self._times[-1] > self._times[0]:
            return (len(self._times) - 1) / (self._times[-1] - self._times[0])
        return None

    def close(self):
        if self._stop is not None:
            self._stop.set()
        if self._proc is not None:
            self._proc.join(timeout=1.0)
            if self._proc.is_alive():
                self._proc.terminate()
        self._proc = None


# ==========================================================================
# Geometry
# ==========================================================================
Blob = collections.namedtuple(
    "Blob", "det color lead trail along perp lead_clipped trail_clipped perp_clipped L")


class Analysis(object):
    __slots__ = ("error", "blobs", "leading", "full", "reason")

    def __init__(self, error=None, blobs=(), leading=None, full=False, reason=""):
        self.error, self.blobs, self.leading, self.full, self.reason = error, blobs, leading, full, reason

    @property
    def color(self):
        return self.leading.color if self.leading else None


class BlockAnalyzer:
    """Turns one camera frame into: which blob leads, its colour, and whether it is a full block."""

    def __init__(self, cam_cfg):
        self.cfg = cam_cfg
        self.colors = {}
        for color in BLOCK_COLORS:
            sig = cam_cfg.get("%s_signature" % color)
            if sig is not None:
                self.colors[int(sig)] = color
        self.axis = cam_cfg.get("motion_axis") or "x"
        self.direction = int(cam_cfg.get("motion_direction") or 1)

    def to_blob(self, d, width, height):
        clr = self.cfg["edge_clearance_px"]
        if self.axis == "x":
            c, ext, L, q, e, P = d.x, d.w, width, d.y, d.h, height
        else:
            c, ext, L, q, e, P = d.y, d.h, height, d.x, d.w, width
        if self.direction < 0:
            c = L - c
        lead, trail = c + ext / 2.0, c - ext / 2.0
        return Blob(d, self.colors.get(d.sig), lead, trail, float(ext), float(e),
                    lead >= L - clr, trail <= clr, (q - e / 2.0) <= clr or (q + e / 2.0) >= P - clr, L)

    def analyze(self, frame):
        if frame is None:
            return Analysis(error="no camera frame")
        W, H = frame.width, frame.height
        if W <= 0 or H <= 0:
            return Analysis(error="invalid frame size %sx%s" % (W, H))
        blobs = []
        for d in frame.blocks:
            if d.w <= 0 or d.h <= 0 or not (0 <= d.x <= W) or not (0 <= d.y <= H) \
                    or d.w > W + 1 or d.h > H + 1:
                return Analysis(error="invalid block data from camera: %r" % (d,))
            blobs.append(self.to_blob(d, W, H))
        if not blobs:
            return Analysis(blobs=blobs, reason="no blocks in view")
        biggest = max(b.perp for b in blobs)
        significant = [b for b in blobs if b.perp >= 0.5 * biggest]
        lead = max(significant, key=lambda b: b.lead)
        full, reason = self.is_full(lead)
        return Analysis(blobs=blobs, leading=lead, full=full, reason=reason)

    def is_full(self, b):
        c = self.cfg
        if b.lead_clipped:
            return False, "leading edge at image edge"
        if b.perp_clipped and not c.get("allow_perp_clipping", False):
            return False, "top/bottom cut off by image edge"
        # A blob cut by the image border on its trailing side may be only part of a block, so it must
        # show (nearly) a whole block length; an unclipped blob shows the whole coloured face, so a
        # slightly narrow reading is accepted.
        ratio = c.get("min_extent_ratio_clipped", c["min_extent_ratio"]) if b.trail_clipped else c["min_extent_ratio"]
        if b.along < ratio * b.perp:
            return False, "only %.0f%% of a block length visible%s" % (
                100.0 * b.along / b.perp, " (cut by the image edge)" if b.trail_clipped else "")
        lo, hi = c.get("block_size_px_min"), c.get("block_size_px_max")
        if lo is not None and b.perp < lo or hi is not None and b.perp > hi:
            return False, "size %.0f px outside calibrated range" % b.perp
        if b.along > 1.35 * b.perp:
            return True, "leading block of a merged group fully visible"
        return True, "single block fully visible"


class BlockSequenceDetector:
    """
    mode 'first': report the leading block once it is fully visible for
                  confirm_frames consecutive frames.
    mode 'next' : the current block was fully visible at `reference`. Report a NEW
                  block only when a fully visible leading block appears whose leading
                  edge is at least new_block_jump_fraction x block height BEHIND the
                  farthest leading edge seen since pushing resumed (the old block has
                  left the view / fallen), its height matches the previous block, and
                  this persists for confirm_frames frames. A blob that keeps moving
                  forward, flickers for one frame, changes tracking index or briefly
                  disappears is therefore never counted as a new block.
    update() returns ('none', None) | ('new', Blob) | ('fault', message).
    """

    def __init__(self, analyzer, mode, reference=None):
        self.a = analyzer
        self.cfg = analyzer.cfg
        self.mode = mode
        self.max_lead = reference.lead if reference is not None else None
        self.ref_size = reference.perp if reference is not None else None
        self.count = 0
        self.cand_color = None
        self.unknown_count = 0

    def update(self, analysis):
        if analysis.error:
            return "fault", analysis.error
        lb = analysis.leading
        if lb is None:
            self.count = 0
            return "none", None
        if lb.color is None:
            self.unknown_count += 1
            self.count = 0
            if self.unknown_count >= self.cfg["confirm_frames"]:
                return "fault", "leading object has unrecognised signature %d" % lb.det.sig
            return "none", None
        self.unknown_count = 0
        qualifies = analysis.full
        if self.mode == "next":
            eff_lead = lb.L if lb.lead_clipped else lb.lead
            size = self.ref_size or lb.perp
            jumped = (self.max_lead - lb.lead) >= self.cfg["new_block_jump_fraction"] * size
            same_size = abs(lb.perp - size) <= self.cfg["size_tolerance_fraction"] * size
            qualifies = qualifies and jumped and same_size
            self.max_lead = max(self.max_lead, eff_lead)
        if qualifies:
            if lb.color == self.cand_color:
                self.count += 1
            else:
                self.cand_color, self.count = lb.color, 1
            if self.count >= self.cfg["confirm_frames"]:
                return "new", lb
        else:
            self.count, self.cand_color = 0, None
        return "none", None


# ==========================================================================
# Interactive camera routines (motor is never touched here)
# ==========================================================================
def _collect(cam, seconds):
    frames, seq, end = [], 0, time.monotonic() + seconds
    while time.monotonic() < end:
        f = cam.wait_for_frame(seq, 0.5)
        if f is None:
            raise CameraError("no frames from the camera")
        seq = f.seq
        frames.append(f)
    return frames


def _largest(frame):
    return max(frame.blocks, key=area) if frame.blocks else None


def run_camera_test(cam, analyzer=None):
    from motor_controller import KeyWatcher
    info = cam.info or {}
    print("\nFrame %sx%s. Live data (press q to stop):" % (info.get("width"), info.get("height")))
    print(" sig color   x   y   w   h  area idx age | verdict")
    last_print, seq = 0.0, 0
    with KeyWatcher() as keys:
        while keys.poll() != "q":
            f = cam.wait_for_frame(seq, 1.0)
            if f is None:
                print("  (no frame for 1 s)")
                continue
            seq = f.seq
            if time.monotonic() - last_print < 0.25:
                continue
            last_print = time.monotonic()
            verdict = ""
            if analyzer is not None:
                an = analyzer.analyze(f)
                verdict = an.error or ("%s %s: %s" % (an.color, "FULL" if an.full else "not full", an.reason)
                                       if an.leading else an.reason)
            fps = cam.fps
            print("--- %d blocks, %s fps | %s" % (len(f.blocks), "%.1f" % fps if fps else "?", verdict))
            for d in sorted(f.blocks, key=area, reverse=True)[:4]:
                color = (analyzer.colors.get(d.sig) if analyzer else None) or "-"
                print(" %3d %-6s %3d %3d %3d %3d %5d %3d %3d" % (d.sig, color, d.x, d.y, d.w, d.h, area(d),
                                                             d.index, d.age))


def _learn_signature(cam, color):
    input("\nPlace one %s block FULLY in view at the normal stopping position, then press Enter..." % color.upper())
    frames = _collect(cam, 2.0)
    sigs = [(_largest(f).sig) for f in frames if f.blocks]
    if len(sigs) < 0.8 * len(frames):
        print("  The block was not seen in most frames (%d of %d). Check lighting/aim." % (len(sigs), len(frames)))
        return None
    sig, n = collections.Counter(sigs).most_common(1)[0]
    ws = [_largest(f).w for f in frames if f.blocks and _largest(f).sig == sig]
    hs = [_largest(f).h for f in frames if f.blocks and _largest(f).sig == sig]
    print("  Signature %d in %d/%d frames; width %d..%d px, height %d..%d px, area ~%d px^2" % (
        sig, n, len(frames), min(ws), max(ws), min(hs), max(hs), statistics.median(ws) * statistics.median(hs)))
    return sig


def setup_signature(cfgm, cam, color):
    """Learn ONE colour's signature from a live block. Never touches the other colours."""
    key = "%s_signature" % color
    current = cfgm.camera.get(key)
    if current is not None and not ask_yes("  %s is saved as signature %d. Re-learn it from a live block?" % (
            color.upper(), current)):
        if color == "green" and ask_yes("  Run the live green check (full accepted, half rejected) "
                                        "with signature %d instead?" % current):
            ok = _check_green(cfgm, cam, current)
            cfgm.mark("camera_green_signature", ok, "signature %d live check %s" % (
                current, "passed" if ok else "failed"))
        return
    sig = _learn_signature(cam, color)
    if sig is None:
        return
    others = {c: cfgm.camera.get("%s_signature" % c) for c in BLOCK_COLORS if c != color}
    clash = [c for c, s in others.items() if s == sig]
    if clash:
        print("  Signature %d is already used for %s. Check the PixyMon signature for %s; nothing saved."
              % (sig, clash[0], color))
        return
    if color == "green":
        if not _check_green(cfgm, cam, sig):
            cfgm.mark("camera_green_signature", False, "green check failed (signature %d)" % sig)
            return
        cfgm.set("camera", key, sig, save=False)
        cfgm.mark("camera_green_signature", True, "green=%d, full/partial check passed" % sig)
    else:
        cfgm.set("camera", key, sig, save=False)
        both = cfgm.camera["red_signature"] is not None and cfgm.camera["yellow_signature"] is not None
        cfgm.mark("camera_signatures", both, "red=%s yellow=%s" % (
            cfgm.camera["red_signature"], cfgm.camera["yellow_signature"]))
    print("  Saved: %s = signature %d (other colours unchanged: %s)" % (color, sig, others))


def _check_green(cfgm, cam, sig):
    """Green block: a full block must be accepted, a half-visible one rejected."""
    if cfgm.camera["motion_axis"] is None:
        print("  Motion direction not set (menu 3 -> 4); cannot run the green full/partial check.")
        return False
    cam_cfg = dict(cfgm.camera, green_signature=sig)
    analyzer = BlockAnalyzer(cam_cfg)
    ok = True
    for text, expected in (("the GREEN block fully in view at the stopping position", True),
                           ("the GREEN block HALF out of view on the side blocks come FROM", False)):
        input("  Arrange: %s. Press Enter..." % text)
        results = [analyzer.analyze(f) for f in _collect(cam, 1.5)]
        acc = sum(1 for r in results if r.leading is not None and r.full and r.color == "green")
        frac = acc / float(len(results) or 1)
        passed = frac >= 0.9 if expected else frac <= 0.05
        print("    accepted as a full green block in %.0f%% of frames (expected %s) -> %s" % (
            100 * frac, "ACCEPT" if expected else "REJECT", "PASS" if passed else "FAIL"))
        ok = ok and passed
    return ok


def setup_motion(cfgm, cam):
    print("\nHold a block in view near where it ENTERS the camera's view.")
    input("Press Enter, then over about 3 seconds slide it by hand in the PUSHING direction...")
    frames = [f for f in _collect(cam, 3.5) if f.blocks]
    if len(frames) < 10:
        print("  Not enough frames with a block. Try again.")
        return
    k = max(3, len(frames) // 10)
    x0 = statistics.mean(_largest(f).x for f in frames[:k])
    y0 = statistics.mean(_largest(f).y for f in frames[:k])
    x1 = statistics.mean(_largest(f).x for f in frames[-k:])
    y1 = statistics.mean(_largest(f).y for f in frames[-k:])
    dx, dy = x1 - x0, y1 - y0
    axis, delta = ("x", dx) if abs(dx) >= abs(dy) else ("y", dy)
    if abs(delta) < 20:
        print("  Movement too small (%.0f px). Slide it farther." % delta)
        return
    direction = 1 if delta > 0 else -1
    print("  Pushing direction = %s%s (moved %.0f px in x, %.0f px in y)" % (
        "increasing " if direction > 0 else "decreasing ", axis.upper(), dx, dy))
    if ask_yes("  Does that match what you did?"):
        cfgm.set("camera", "motion_axis", axis, save=False)
        cfgm.set("camera", "motion_direction", direction, save=False)
        cfgm.mark("camera_motion", True, "%s %+d" % (axis, direction))


def ask_yes(prompt):
    from motor_controller import ask_yes_no
    return ask_yes_no(prompt)


FULL_VIS_CASES = [
    ("one block fully in view at the stopping position", True),
    ("one block HALF out of view on the side blocks come FROM", False),
    ("one block HALF out of view on the side blocks LEAVE toward (platform edge)", False),
    ("two TOUCHING blocks of the SAME colour, the front one fully in view", True),
    ("one block with its top or bottom cut off by the image edge (raise/lower it)", False),
]


def setup_full_visibility(cfgm, cam):
    if cfgm.camera["motion_axis"] is None or cfgm.camera["red_signature"] is None:
        print("Identify signatures and motion direction first.")
        return
    analyzer = BlockAnalyzer(cfgm.camera)
    print("\nLIVE CHECK: does the existing PixyMon size filtering plus the edge checks accept ONLY full blocks?")
    passed = True
    for text, expected in FULL_VIS_CASES:
        input("\nArrange: %s. Press Enter..." % text)
        results = [analyzer.analyze(f) for f in _collect(cam, 1.5)]
        accepted = sum(1 for r in results if r.leading is not None and r.full)
        frac = accepted / float(len(results) or 1)
        ok = frac >= 0.9 if expected else frac <= 0.05
        reasons = collections.Counter(r.reason or r.error for r in results).most_common(2)
        print("  accepted as full block in %.0f%% of frames (expected %s) -> %s   [%s]" % (
            100 * frac, "ACCEPT" if expected else "REJECT", "PASS" if ok else "FAIL",
            "; ".join("%s x%d" % rc for rc in reasons)))
        passed = passed and ok
    cfgm.mark("camera_full_visibility", passed, "live check %s" % ("passed" if passed else "failed"))
    if passed:
        print("\nAll cases passed: the saved PixyMon configuration is sufficient. No extra calibration needed.")
    else:
        print("\nSome cases failed. Try option 4 (optional size calibration) and repeat this check.")


def setup_size_range(cfgm, cam):
    print("\nOPTIONAL size calibration (only needed if the live check failed).")
    sizes = []
    for color in [c for c in BLOCK_COLORS if cfgm.camera.get("%s_signature" % c) is not None]:
        input("Place one %s block fully in view at the stopping position, press Enter..." % color.upper())
        analyzer = BlockAnalyzer(cfgm.camera)
        for f in _collect(cam, 2.0):
            an = analyzer.analyze(f)
            if an.leading is not None and an.leading.color == color and not an.leading.perp_clipped:
                sizes.append(an.leading.perp)
    if len(sizes) < 20:
        print("  Too few clean frames; nothing saved.")
        return
    med = statistics.median(sizes)
    lo, hi = round(min(sizes) * 0.85), round(max(sizes) * 1.15)
    cfgm.set("camera", "block_size_px_min", lo, save=False)
    cfgm.set("camera", "block_size_px_max", hi)
    print("  Block height median %.0f px. Accepted range saved: %d..%d px." % (med, lo, hi))


def run_camera_setup(cfgm, cam):
    while True:
        c = cfgm.camera
        print("\n=== CAMERA SETUP (motor stays disabled) ===")
        print("  red sig %s | yellow sig %s | green sig %s | motion %s %s | size range %s..%s" % (
            c["red_signature"], c["yellow_signature"], c["green_signature"], c["motion_axis"],
            c["motion_direction"], c["block_size_px_min"], c["block_size_px_max"]))
        print("  1. RED signature (default 1): re-learn from a live block")
        print("  2. YELLOW signature (default 3): re-learn from a live block")
        print("  3. GREEN signature (default 2): live check, or re-learn from a live block")
        print("  4. Identify pushing direction in the image")
        print("  5. Live full-visibility check")
        print("  6. Optional size calibration (only if check 5 fails)")
        print("  7. Clear optional size range")
        print("  8. Back")
        print("  Saved values are only replaced if you choose that option and confirm.")
        choice = input("Choice: ").strip()
        try:
            if choice in ("1", "2", "3"):
                setup_signature(cfgm, cam, BLOCK_COLORS[int(choice) - 1])
            elif choice == "4":
                if c["motion_axis"] is None or ask_yes("  Replace saved motion %s %s?" % (
                        c["motion_axis"], c["motion_direction"])):
                    setup_motion(cfgm, cam)
            elif choice == "5":
                setup_full_visibility(cfgm, cam)
            elif choice == "6":
                setup_size_range(cfgm, cam)
            elif choice == "7":
                cfgm.set("camera", "block_size_px_min", None, save=False)
                cfgm.set("camera", "block_size_px_max", None)
            elif choice == "8":
                return
        except CameraError as exc:
            print("CAMERA ERROR: %s" % exc)
