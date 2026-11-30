from amr_evaluation.status_text import event_text, state_colour, state_text


def test_state_colours_and_text():
    assert state_colour('STOP_FRONT') == state_colour('STOP_LIDAR_DROPOUT')
    assert state_colour('WAIT_DYNAMIC') != state_colour('OK')
    assert state_text('WAIT_DYNAMIC').startswith('WAIT')
    assert state_text('SOMETHING_NEW') == 'SOMETHING_NEW'


def test_event_lines_from_real_run_events():
    # Events as recorded in results/task_a_run12, task_b_run2 and task_c_run6 (events.csv).
    assert event_text({'name': 'A', 'outcome': 'reached', 'event': 'waypoint_result'}) == 'A: reached'
    assert event_text({'op': 'add', 'ok': True, 'queue': ['C', 'D', 'Home'],
                       'event': 'waypoints_changed'}) == 'add: queue C D Home'
    assert event_text({'name': 'D', 'reason': 'nav2_aborted', 'action': 'retry',
                       'event': 'waypoint_failed_attempt'}) == 'D failed (nav2_aborted) -> retry'
    assert event_text({'branch': 'B1', 'found': 'open_end', 'event': 'branch_end'}) == 'B1: open end'
    assert event_text({'lane': 0, 'event': 'obstacle_on_lane'}) == 'lane 0: obstacle on lane'
    assert event_text({'measured_width': 2.001, 'n_lanes': 4, 'event': 'coverage_plan'}) == 'width 2.00 m -> 4 lanes'
    assert event_text({'outcome': 'DONE', 'mission_time': 201.6,
                       'event': 'mission_done'}) == 'mission DONE in 202 s'


def test_hidden_events():
    assert event_text({'event': 'dynamic_release'}) is None
    assert event_text({'event': 'goal_sent', 'name': 'A'}) is None
