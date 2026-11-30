"""Short labels for the RViz status overlay (pure Python, tested in test/test_status_text.py).

The safety gate publishes its state on /safety/status and the mission nodes publish JSON events
on /mission/events. These helpers turn them into one short line each, plus an RGB colour for the
gate state, so a viewer of RViz (or a GIF) can see what the robot decided and why.
"""

STATE_COLOURS = {          # r, g, b in 0..1
    'OK': (0.2, 0.9, 0.2),
    'IDLE': (0.7, 0.7, 0.7),
    'SLOW': (1.0, 0.85, 0.1),
    'WAIT_DYNAMIC': (1.0, 0.55, 0.0),
    'WAIT_BACKOFF': (1.0, 0.55, 0.0),
}
STOP_COLOUR = (1.0, 0.2, 0.2)

STATE_TEXT = {
    'OK': 'gate OK',
    'IDLE': 'gate idle',
    'SLOW': 'gate SLOW (obstacle near)',
    'WAIT_DYNAMIC': 'WAIT: moving obstacle predicted',
    'WAIT_BACKOFF': 'BACK OFF: moving obstacle',
    'STOP_FRONT': 'STOP: obstacle in front',
    'STOP_REAR': 'STOP: obstacle behind',
    'STOP_LIDAR_DROPOUT': 'STOP: LiDAR dropout',
    'STOP_NO_SENSOR_DATA': 'STOP: no ultrasonic data',
}

# Events that are too frequent or internal to show.
HIDDEN_EVENTS = {'dynamic_release', 'logger_stop', 'spawn_from_first_gt', 'goal_sent'}


def state_colour(state):
    if isinstance(state, str) and state.startswith('STOP'):
        return STOP_COLOUR
    return STATE_COLOURS.get(state, (1.0, 1.0, 1.0))


def state_text(state):
    return STATE_TEXT.get(state, str(state))


def event_text(ev):
    """One line for a /mission/events JSON dict, or None if it should not be shown."""
    name = ev.get('event')
    if name == 'coverage_plan':
        return f"width {ev['measured_width']:.2f} m -> {ev.get('n_lanes')} lanes"
    if name in HIDDEN_EVENTS or name is None:
        return None
    if name == 'waypoint_result':
        return f"{ev.get('name')}: {ev.get('outcome')}"
    if name == 'waypoint_failed_attempt':
        return f"{ev.get('name')} failed ({ev.get('reason')}) -> {ev.get('action')}"
    if name == 'waypoints_changed':
        return f"{ev.get('op')}: queue {' '.join(ev.get('queue', []))}"
    if name == 'dynamic_hold':
        return 'moving obstacle: wait before crossing'
    if name == 'branch_end':
        return f"{ev.get('branch')}: {ev.get('found', '').replace('_', ' ')}"
    if name == 'branch_skipped':
        return f"{ev.get('branch')}: blocked, skipped"
    if name == 'mission_done':
        return f"mission {ev.get('outcome')} in {ev.get('mission_time', 0):.0f} s"
    if 'lane' in ev:
        return f"lane {ev['lane']}: {name.replace('_', ' ')}"
    return name.replace('_', ' ')
