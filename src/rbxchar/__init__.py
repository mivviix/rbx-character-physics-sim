"""rbxchar: headless Roblox Humanoid character simulator."""
from .humanoid import Character, CharacterConfig
from .sim import Input, Sim, Timeline
from .world import Part, World


def main() -> None:
    from .cli import main as _main
    _main()


__all__ = ["World", "Part", "Character", "CharacterConfig", "Sim", "Input", "Timeline", "main"]
