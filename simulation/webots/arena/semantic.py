"""Semantic map generation for the arena scene."""

from __future__ import annotations

import json
from typing import Any, Mapping, Sequence

from .layout import Layout, Obstacle

SEMANTIC_SCHEMA = "car_arena_semantic_map/v1"


def build_semantic_map(
    config: Mapping[str, Any],
    layout: Layout,
    obstacles: Sequence[Obstacle],
    *,
    config_sha256: str,
    config_file_sha256: str | None = None,
    world_sha256: str | None = None,
    world_file: str = "simulation/webots/worlds/car_arena.wbt",
) -> dict[str, Any]:
    """Build a machine-readable semantic map including the outer grey ring."""
    summary = layout.summary()
    payload: dict[str, Any] = {
        "schema": SEMANTIC_SCHEMA,
        "world_file": world_file,
        "world_file_base": "scene directory containing worlds/ and controllers/",
        "coordinate_system": {
            "frame": "ENU",
            "origin": "arena centre",
            "x": "east",
            "y": "north",
            "z": "up",
            "length_unit": "m",
            "angle_unit": "rad",
            "yaw_definition": "counter-clockwise from +x about +z",
        },
        "rule_source": dict(config["rule_source"]),
        "config_sha256": config_sha256,
        "world_sha256": world_sha256,
        "field": summary["field"],
        "passable_gray": summary["passable_gray"],
        "forbidden_blocks": summary["forbidden_blocks"],
        "start_stop_zones": summary["start_stop_zones"],
        "start_zone_policy": {
            "default": layout.start_zone_policy,
            "options": ["allow", "deny", "require_contained"],
            "note": "allow 允许包络进入启停区；deny 禁止；require_contained 要求包络完全落在同一个启停区内。",
        },
        "stations": summary["stations"],
        "raw_material": summary["raw_material"],
        "qr_board": summary["qr_board"],
        "obstacles": {
            "seed": layout.seed,
            "count": len(obstacles),
            "requested_count": layout.obstacle_count,
            "min_clearance_m": round(layout.obstacle_min_clearance, 9),
            "avoid": [
                "forbidden_blocks",
                "stations",
                "start_stop_zones",
                "raw_material_disc",
                "obstacle_overlap",
            ],
            "source": "规则：数量和位置随机抽签，现场未冻结；本文件只是 seed 决定的样本",
            "status": "assumed",
            "items": [obstacle.to_dict() for obstacle in obstacles],
        },
        "colors": summary["colors"],
        "robot": summary["robot"],
        "envelope_checks": {
            "point": "检查单点是否在场内、禁区或站区；启停区按策略处理。",
            "rotated_rectangle": "按机器人长宽和 yaw 生成四角完整包络，逐边 SAT 检测场外/禁区/站区；不只看中心点。",
            "station_policy": "暂存区/粗加工区按不可行驶站区处理；机械臂作业时底盘应留在灰色通行区。",
            "collision_policy": "build_layout_with_obstacles返回的布局检查抽样障碍柱及转盘投影；地面禁区仅为规则边界，无物理墙。单独build_layout不含抽样障碍物。",
        },
        "assumptions": {
            "dwell_rule": {
                "status": "unknown",
                "note": "规则写明转盘停留次数和时间以现场为准；当前场景连续旋转，experimental_dwell_s 不施加。",
            },
            "material_ring": {
                "status": "assumed",
                "note": "三物料120°均布及中心圆直径200 mm由图2给出；初始相位为假设，初赛物料外形按第6页图5。",
            },
            "station_surface_height": {
                "status": "assumed",
                "note": "站区台面高度未在规则中给出；本场景用齐平视觉层，现场必须实测。",
            },
            "qr_board": {
                "status": "assumed",
                "note": "二维码板位置/尺寸为可配占位；没有二维码解码，不能声称识别成功。",
            },
            "obstacles": {
                "status": "assumed",
                "note": "抽签尚未冻结；seed/count 只用于可复现实验。",
            },
        },
        "scope_notes": [
            "This is an arena geometry and kinematic turntable validation scene.",
            "No vehicle dynamics, mecanum contact, navigation, localisation, grasping or task strategy is implemented.",
            "No D500 lidar model and no HWT101 model are present.",
            "No walls were added because the rules excerpt does not specify them.",
            "All ground markings are non-colliding thin visual layers; they do not create physical steps.",
            "Supervisor placement is only for scene validation, not navigation evidence.",
            "No EXTERNPROTO or network resource is used.",
        ],
    }
    if config_file_sha256 is not None:
        payload["config_file_sha256"] = config_file_sha256
    return payload


def semantic_map_text(semantic_map: Mapping[str, Any]) -> str:
    return json.dumps(semantic_map, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
