"""Frame / substep loop and input timelines.

FPS MODEL
  * Physics runs at a fixed `physics_hz` (default 60). One render frame lasts dt = 1/fps.
  * Each frame: (1) input is sampled at the frame's start time (inputs change only at frame
    boundaries), (2) camera yaw is updated and, with shift_lock, the character yaw is SNAPPED to it
    (this is the camera "flick"), (3) a time accumulator gains dt and runs
    floor(acc * physics_hz) physics substeps (0 for frames faster than physics_hz), all with the
    same held input, capped at `max_substeps` per frame (excess time is dropped, like Roblox's
    catch-up limit).
  * Autorotate (non shift-lock) turns per substep inside the controller.
  * Sim time `sim.time` = substeps_run / physics_hz; state events carry that time.
"""
import math
from dataclasses import dataclass
from typing import Optional

from . import vec
from .humanoid import Character, CharacterConfig
from .world import World


@dataclass
class Input:
    move: Optional[tuple] = None   # raw world-space move vector (overrides keys)
    keys: str = ""                 # w a s d, camera-relative
    jump: bool = False
    camera_yaw: Optional[float] = None   # None = keep previous
    shift_lock: bool = False


def move_vector(inp, camera_yaw):
    if inp.move is not None:
        mx, mz = inp.move[0], inp.move[2]
    else:
        f, r = vec.yaw_forward(camera_yaw), vec.yaw_right(camera_yaw)
        k = inp.keys.lower()
        fa = ("w" in k) - ("s" in k)
        ra = ("d" in k) - ("a" in k)
        mx, mz = f[0] * fa + r[0] * ra, f[2] * fa + r[2] * ra
    n = math.hypot(mx, mz)
    return (mx / n, mz / n) if n > 1e-9 else (0.0, 0.0)


class Timeline:
    """Keyframes {"t","keys","move","jump","camera_yaw","shift_lock","lerp_yaw"}.
    Fields not given hold their previous value. lerp_yaw on a key that sets camera_yaw
    interpolates camera yaw linearly towards the next key that sets camera_yaw."""

    def __init__(self, keys):
        self.keys = sorted(keys, key=lambda k: k["t"])

    def sample(self, t):
        st = {"keys": "", "move": None, "jump": False, "camera_yaw": None, "shift_lock": False}
        yaw_key = None
        for i, k in enumerate(self.keys):
            if k["t"] > t + 1e-9:
                break
            for f in st:
                if f in k:
                    st[f] = k[f]
            if "camera_yaw" in k:
                yaw_key = i
        if yaw_key is not None and self.keys[yaw_key].get("lerp_yaw"):
            k0 = self.keys[yaw_key]
            nxt = next((k for k in self.keys[yaw_key + 1:] if "camera_yaw" in k), None)
            if nxt is not None and nxt["t"] > k0["t"]:
                u = min(1.0, max(0.0, (t - k0["t"]) / (nxt["t"] - k0["t"])))
                st["camera_yaw"] = k0["camera_yaw"] + (nxt["camera_yaw"] - k0["camera_yaw"]) * u
        mv = tuple(st["move"]) if st["move"] is not None else None
        return Input(mv, st["keys"], bool(st["jump"]), st["camera_yaw"], bool(st["shift_lock"]))


class Sim:
    def __init__(self, world, character_config=None, fps=60, physics_hz=60, max_substeps=8):
        self.world = world
        self.char = character_config if isinstance(character_config, Character) \
            else Character(world, character_config)
        self.fps, self.physics_hz, self.max_substeps = fps, physics_hz, max_substeps
        self.time = 0.0          # physics time
        self.frame_index = 0
        self.camera_yaw = self.char.yaw
        self._acc = 0.0
        self._substeps = 0

    @classmethod
    def from_scene(cls, scene, fps=60, overrides=None, **kw):
        from .scene import load_scene
        sc = load_scene(scene, overrides)
        sim = cls(sc.world, sc.config, fps=fps, **kw)
        sim.scene = sc
        return sim

    def on_state(self, cb):
        self.char.on_state(cb)

    def frame(self, inp=None, dt=None):
        """One render frame of `dt` seconds (default 1/fps)."""
        inp = inp or Input()
        ch = self.char
        if inp.camera_yaw is not None:
            self.camera_yaw = inp.camera_yaw
        if inp.shift_lock:
            ch.yaw = vec.wrap180(self.camera_yaw)   # the flick: yaw snaps at frame start
        move = move_vector(inp, self.camera_yaw)
        pdt = 1.0 / self.physics_hz
        self._acc += (1.0 / self.fps) if dt is None else dt
        n = 0
        while self._acc >= pdt - 1e-9 and n < self.max_substeps:
            ch.step(pdt, self._substeps * pdt, move, inp.jump, inp.shift_lock)
            self._substeps += 1
            self._acc -= pdt
            n += 1
        if self._acc >= pdt - 1e-9:
            self._acc = 0.0   # catch-up cap: drop the backlog
        self._acc = max(self._acc, 0.0)
        self.time = self._substeps * pdt
        self.frame_index += 1

    def record(self, t):
        c = self.char
        return {"t": t, "pos": c.position, "vel": c.velocity, "yaw": c.yaw, "state": c.state,
                "grounded": c.grounded, "floor": c.floor_part.name if c.floor_part else None}

    def run(self, timeline, duration):
        if not isinstance(timeline, Timeline):
            timeline = Timeline(timeline or [])
        trace = []
        for i in range(int(round(duration * self.fps))):
            t = self.frame_index / self.fps
            self.frame(timeline.sample(t))
            trace.append(self.record(t))
        return trace
