"""Explicit simulation speed assumptions; never hardware ratings.

The baseline preserves the historical experiment. Sprint is an ideal-model
timing experiment, not a measured capability of the real robot.
"""
from copy import deepcopy

PROFILES = {
    "baseline": {
        "linear_m_s": .12, "yaw_rad_s": .5, "position_gain_s_inv": 1.5,
        "joints": {"yaw": .8, "tray": .8, "lift": .08, "reach": .10, "grip": .06},
    },
    "sprint": {
        "linear_m_s": .4, "yaw_rad_s": .5, "position_gain_s_inv": 5.,
        "joints": {"yaw": 6.4, "tray": 6.4, "lift": .64, "reach": .8, "grip": .12},
    },
}

PROFILES["station-settle"] = {**PROFILES["sprint"], "settle_encoder_frames": 4}
PROFILES["station-margin"] = {**PROFILES["station-settle"], "raw_dock_setback_m": .008}

PROFILES["station-reobserve"] = {**PROFILES["station-margin"], "wrist_reobserve": True}

PROFILES["station-cap"] = {**PROFILES["station-reobserve"], "locate_lower_cap": True}
PROFILES["station-cap-4mm"] = {**PROFILES["station-cap"], "raw_dock_setback_m": .004}

PROFILES["station-response"] = {**PROFILES["station-cap-4mm"], "feedback_handoffs": True}
PROFILES["station-angle"] = {**PROFILES["station-response"], "staging_scan_bias_deg": 75,
                             "staging_setback_m": .11}

PROFILES["station-transit"] = {**PROFILES["station-response"], "turn_at_crossing": True}
PROFILES["station-transfer"] = {**PROFILES["station-angle"], "turn_at_crossing": True}

# Fixed handling fixture, ENU metres. Observe west of the post, then enter
# the gap midway between its north face (y=.875) and the field edge (y=1.2).
PROFILES["station-return"] = {
    **PROFILES["station-response"],
    "return_approach_xy_m": ((.59, .97), (.65, 1.0375)),
}

PROFILES["station-steady"] = {**PROFILES["station-return"], "first_layer_cap_fallback": True}
PROFILES["station-aisle"] = {**PROFILES["station-steady"], "turn_at_crossing": True}

PROFILES["station-rough-fit"] = {**PROFILES["station-aisle"], "roughing_arc_fit": True}


# The mobile base can keep the scan heading while the turret reaches a floor ring.
PROFILES["station-rear-work"] = {**PROFILES["station-rough-fit"], "rough_work_yaw_rad": 1.5707963267948966}
PROFILES["station-side-work"] = {**PROFILES["station-rear-work"], "staging_work_yaw_rad": 1.5707963267948966}
PROFILES["sense-sprint"] = {**PROFILES["station-aisle"], "mount_position_p": 30., "qr_quarter_turn": True}
PROFILES["arm-sprint"] = {**PROFILES["station-rough-fit"], "arm_parallel_transfer": True}

# Keep separate planner and control limits: faster feedback follows the
# already swept path without making the search prefer a different aisle.
PROFILES["drive-sprint"] = {
    **PROFILES["station-rough-fit"],
    "travel_linear_m_s": .49,
    "arrival_gain_s_inv": 4.,
    "transit_handoff_m": .035,
}

# Both workstations can use the turret at a parked chassis heading.
PROFILES["race-coordinated"] = {**PROFILES["station-side-work"],
    "arm_parallel_transfer": True, "qr_quarter_turn": True}
PROFILES["race-express"] = {**PROFILES["race-coordinated"],
    "travel_linear_m_s": .49, "arrival_gain_s_inv": 4., "transit_handoff_m": .035,
    "conservative_return": True}
PROFILES["race-servo"] = {**PROFILES["race-express"], "tool_position_p": 28.}

# Observe and work facing north, with clearance for the deployed head.
PROFILES["race-cross"] = {**PROFILES["race-express"], "sideways_crossing": True,
    "staging_setback_m": .025, "staging_scan_bias_deg": 90.}
PROFILES["race-cross-servo"] = {**PROFILES["race-cross"], "tool_position_p": 28.}

PROFILES["race-central"] = {**PROFILES["race-cross-servo"], "central_raw_route": True}
PROFILES["race-park"] = {**PROFILES["race-central"], "parking_linear_m_s": .10,
    "return_approach_xy_m": ((.80, 1.026), None)}

PROFILES["race-center-return"] = {**PROFILES["race-central"], "central_return_route": True}
PROFILES["race-center-park"] = {**PROFILES["race-park"], "central_return_route": True}
PROFILES["race-slot"] = {**PROFILES["race-park"], "tray_lookahead": True}

PROFILES["race-cross-axis"] = {**PROFILES["race-cross"], "axis_odometry": True}
# Reducing travel was visible on the launch, QR and raw-material scan sites.
PROFILES["race-short-park"] = {**PROFILES["race-park"],
    "short_lidar_stations": ("launch", "read_code_route", "raw_route"),
    "reuse_parked_encoders": True}
PROFILES["station-raw-reuse"] = {**PROFILES["station-rough-fit"], "reuse_raw_dwell": True}


PROFILES["race-axis"] = {**PROFILES["race-center-return"],
    "axis_odometry": True, "tray_lookahead": True, "reuse_raw_dwell": True, "reuse_parked_encoders": True, "short_lidar_stations": ("launch", "read_code_route", "raw_route")}
PROFILES["race-north"] = {**PROFILES["race-axis"], "parking_yaw_rad": 1.5707963267948966}

PROFILES["race-inboard"] = {**PROFILES["race-north"],
    "return_approach_xy_m": ((.59, .90), (.65, 1.0375))}
PROFILES["race-dark-disc"] = {**PROFILES["race-north"], "dark_disc_view": True}
PROFILES["race-corner"] = {**PROFILES["race-north"], "garage_camera": True}


PROFILES["race-delivery"] = {**PROFILES["race-inboard"], "dark_disc_view": True}
PROFILES["race-finish"] = {**PROFILES["race-delivery"], "garage_target_y_m": 1.041}
PROFILES["race-visual-park"] = {**PROFILES["race-delivery"], "garage_camera": True}

PROFILES["race-pass"] = {**PROFILES["race-delivery"], "central_handoff": True}


PROFILES["race-course"] = {**PROFILES["race-finish"], "central_handoff": True,
    "code_scan_y_offset_m": -.020}


PROFILES["race-garage"] = {**PROFILES["race-course"], "garage_camera": True,
    "garage_target_y_m": 1.0465}


PROFILES["race-reference"] = {**PROFILES["race-garage"], "garage_target_y_m": 1.043,
    "west_garage_view_xy_m": (.64, 1.018)}


def get_profile(name="baseline"):
    if name not in PROFILES:
        raise ValueError("Unknown simulation motion profile: " + str(name))
    return {"name": name, "status": "assumed_not_hardware_validated", **deepcopy(PROFILES[name])}
