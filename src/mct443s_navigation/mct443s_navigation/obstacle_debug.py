"""Optional obstacle markers with source headers and per-scan replacement."""

from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray


def markers(stamp, frame, config, result, evidence):
    entries = []

    def add(kind, color, points=(), size=.018, text=""):
        marker = Marker(id=len(entries), ns="b3", type=kind)
        marker.header.stamp = stamp
        marker.header.frame_id = frame
        marker.pose.orientation.w = 1.
        marker.scale.x = marker.scale.y = marker.scale.z = size
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
        marker.points = [Point(x=float(x), y=float(y), z=float(z)) for x, y, z in points]
        marker.text = text
        entries.append(marker)
        return marker

    add(Marker.LINE_STRIP, (0., 0., 0., 0.)).action = Marker.DELETEALL
    for box, color in ((config.footprint, (.3, .6, 1., 1.)),
                       (config.corridor, (.1, .9, .65, 1.))):
        x0, x1, y0, y1 = box
        add(Marker.LINE_STRIP, color, [(x, y, 0.) for x, y in
             ((x0,y0), (x1,y0), (x1,y1), (x0,y1), (x0,y0))])
    if evidence.points is not None:
        points = dict(zip(evidence.hit_indices, evidence.points))
        for c in evidence.clusters:
            color = ((1., .17, .12, 1.) if c.strong else (1., .65, .1, 1.)) if c.surface else (.6,.6,.6,1.)
            add(Marker.POINTS, color, [points[index] for index in c.indices])
    if evidence.unknown_ends is not None:
        add(Marker.POINTS, (.7, .2, 1., 1.), evidence.unknown_ends)
    label = result.state.name
    if result.distance_valid:
        add(Marker.POINTS, (1., 1., 1., 1.), [result.surface], size=.05)
        label += f" {result.clearance:.2f} m"
    if result.uncertain_distance_valid:
        add(Marker.POINTS, (1., .65, .1, 1.), [result.uncertain_surface], size=.05)
        label += f" | weak {result.uncertain_clearance:.2f} m"
    add(Marker.TEXT_VIEW_FACING, (1., 1., 1., 1.), size=.10, text=label).pose.position.z = .27
    return MarkerArray(markers=entries)
