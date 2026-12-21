"""Turns the measured robot geometry into node parameters, so no size is written twice."""


def parameters(geometry):
    robot = geometry["robot"]
    half = robot["width_m"]/2
    radius, track = robot["wheel_radius_m"], robot["track_width_m"]
    values = {
        "state_estimation": dict(radius_left=radius, radius_right=radius, track=track,
                                 ticks=robot["encoder_counts_per_wheel_turn"]),
        "lane_occupancy": dict(front=robot["front_m"], rear=robot["rear_m"], left=half, right=-half),
        "obstacle_detection": dict(front=robot["front_m"], rear=robot["rear_m"], left=half, right=-half),
        "task_manager": dict(front=robot["front_m"]),
        "motion_controller": dict(wheel_radius=radius, track_width=track),
    }
    return {f"/**/{node}": {"ros__parameters": v} for node, v in values.items()}
