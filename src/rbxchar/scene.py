"""Scene JSON: {"gravity", "parts": [...], "character": {...}, "timeline": [...], "duration": s}."""
import json
from dataclasses import dataclass, field

from .humanoid import CharacterConfig
from .world import World


@dataclass
class Scene:
    world: World
    config: CharacterConfig
    timeline: list = field(default_factory=list)
    duration: float = 3.0


def load_json(path):
    with open(path) as f:
        return json.load(f)


def load_scene(src, overrides=None):
    d = load_json(src) if isinstance(src, (str, bytes)) or hasattr(src, "__fspath__") else dict(src)
    gravity = d.get("gravity", 196.2)
    world = World(d.get("parts", []), gravity=gravity)
    cd = {"gravity": gravity}
    cd.update(d.get("character", {}))
    cd.update(overrides or {})
    cfg = CharacterConfig.from_dict(cd)
    return Scene(world, cfg, d.get("timeline", []), d.get("duration", 3.0))
