"""Arena-arena package: parameterised 2027 Webots arena."""

from .layout import Layout, LayoutError, Obstacle, Rect, build_layout, build_layout_with_obstacles
from .model import ConfigError, load_config
from .runner import ArenaRunner, ArenaRuntime

__all__ = [
    "ArenaRunner",
    "ArenaRuntime",
    "ConfigError",
    "Layout",
    "LayoutError",
    "Obstacle",
    "Rect",
    "build_layout",
    "build_layout_with_obstacles",
    "load_config",
]
