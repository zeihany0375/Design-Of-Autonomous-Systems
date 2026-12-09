"""Development-only encoding for measured, unconfirmed obstacle evidence."""


def uncertain_fields(result):
    valid = result.uncertain_distance_valid
    return dict(uncertain_obstacle_present=valid, uncertain_clearance_valid=valid,
                nearest_uncertain_clearance_m=result.uncertain_clearance if valid else None,
                uncertain_surface=result.uncertain_surface,
                uncertain_evidence_source="measured_point" if valid else None)
