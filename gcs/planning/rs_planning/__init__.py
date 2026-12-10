"""rs_planning: turn a mission area and a fleet into per-drone waypoint routes for rs_core.

Planners are pure functions (geometry in, :class:`~rs_planning.route.Route` out). :mod:`rs_planning.send` hands
routes to rs_core's RouteService; rs_core flies them leg by leg. See docs/how-to/work-on-planning.md.
"""
