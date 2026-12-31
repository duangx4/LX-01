"""Parking policies for the articulated handling fixture."""
SKIPPED_STOPS = {
    "all": (),
    "all-no-rough": ("roughing_route",),
    "all-no-staging": ("staging_route",),
    "same-path-no-rough": ("roughing_route",),
    "same-path-no-staging": ("staging_route",),
    "work": ("roughing_route", "staging_route", "return_route"),
}

KEEP_OBSERVATION_WAYPOINTS = {"same-path-no-rough", "same-path-no-staging"}
