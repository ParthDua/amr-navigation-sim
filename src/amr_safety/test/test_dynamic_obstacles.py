import math

from amr_safety.dynamic_obstacles import (DynParams, Grid, HoldFilter, Track, Tracker, clusters,
                                          conflict, footprint_hits_disc, hold_decision,
                                          in_lane, min_clearance, unexplained_points)

P = DynParams()


def empty_grid():
    """10 x 10 m free map, 0.05 m cells, origin (0, 0), wall (occupied) column at x = 5."""
    w = h = 200
    data = [0] * (w * h)
    for j in range(h):
        data[j * w + 100] = 100
    return Grid(data, w, h, 0.05, 0.0, 0.0, P.free_radius)


def test_unexplained_points_keep_order_and_drop_wall_and_outside():
    g = empty_grid()
    pts = [(2.0, 2.0), (5.02, 2.0), (-1.0, 2.0), (2.0, 2.1), None]
    assert unexplained_points(pts, g) == [(2.0, 2.0), None, None, (2.0, 2.1), None]


def test_clusters_split_on_gap_and_on_none():
    pts = [(1.0, 0.0), (1.0, 0.05), (1.0, 0.10),          # object 1
           None,
           (2.0, 0.0), (2.0, 0.05),                        # only 2 points: noise
           (3.0, 0.0), (3.0, 0.05), (3.0, 0.10)]           # object 2 (gap from the last one)
    c = clusters(pts, P)
    assert len(c) == 2
    assert c[0][0] == 1.0 and math.isclose(c[0][1], 0.05)
    assert c[1][0] == 3.0


def test_tracker_estimates_velocity_and_flags_moving():
    tr = Tracker(P)
    for k in range(8):                       # 0.3 m/s along +x, measured at 10 Hz
        tr.update([(1.0 + 0.03 * k, 2.0)], 0.1 * k)
    assert len(tr.tracks) == 1
    t = tr.tracks[0]
    assert math.isclose(t.vx, 0.3, abs_tol=1e-6) and math.isclose(t.vy, 0.0, abs_tol=1e-6)
    assert tr.moving() == [t]


def test_jittering_static_cluster_is_not_moving():
    # A corner seen from a moving robot: the centroid jumps +-0.1 m between scans (large
    # finite-difference speed) but stays in place, so min_travel rejects it.
    tr = Tracker(P)
    for k in range(10):
        tr.update([(4.0 + (0.1 if k % 2 else -0.1), 4.0)], 0.1 * k)
    assert tr.tracks[0].speed() >= P.moving_speed
    assert tr.moving() == []


def test_implausibly_fast_track_is_not_moving():
    tr = Tracker(P)
    for k in range(8):                       # 2 m/s: a wrong match, not the box
        tr.update([(1.0 + 0.2 * k, 2.0)], 0.1 * k)
    assert tr.moving() == []


def test_grid_mask_needs_clear_neighbourhood_and_map_edge_is_not_clear():
    g = empty_grid()
    assert g.is_clear(2.0, 2.0)
    assert not g.is_clear(4.9, 2.0)           # 0.1 m from the wall column (x 5.00-5.05)
    assert g.is_clear(4.75, 2.0)              # 0.25 m away
    assert not g.is_clear(0.05, 2.0)          # next to the map edge
    assert not g.is_clear(-1.0, 2.0) and not g.is_clear(2.0, 11.0)


def test_static_cluster_is_not_moving_and_old_tracks_expire():
    tr = Tracker(P)
    for k in range(8):
        tr.update([(4.0, 4.0)], 0.1 * k)
    assert tr.moving() == []
    tr.update([], 0.7 + P.track_timeout + 0.01)
    assert tr.tracks == []


def test_footprint_disc_contact():
    # Robot at origin heading +x: footprint x -0.14..0.50, y +-0.27.
    assert footprint_hits_disc(0, 0, 0, 0.7, 0.0, 0.25, P)       # 0.20 m ahead of the nose
    assert not footprint_hits_disc(0, 0, 0, 0.8, 0.0, 0.25, P)
    assert footprint_hits_disc(0, 0, math.pi / 2, 0.0, 0.7, 0.25, P)   # rotated


# Task A geometry: robot below door C heading north (+y) at (11.25, 2.0); box lane y = 3.0.
ROBOT = (11.25, 2.0, math.pi / 2)


def box(x, vx):
    return Track(x, 3.0, 0.0, vx=vx, vy=0.0, updates=10)


def test_box_approaching_the_crossing_holds_the_robot():
    hold, _, reason = hold_decision(*ROBOT, [box(10.0, 0.3)], P)
    assert hold and 'contact' in reason


def test_box_moving_away_after_passing_releases_the_robot():
    hold, _, _ = hold_decision(*ROBOT, [box(12.3, 0.3)], P)
    assert not hold


def test_box_far_away_coming_slowly_is_no_conflict():
    # 3.25 m away at 0.3 m/s: it needs > 5 s (the horizon) to reach the crossing.
    assert conflict(*ROBOT, box(8.0, 0.3), P) is None


def test_robot_that_would_be_hit_standing_still_is_not_held():
    x, y, yaw = 11.25, 2.85, math.pi / 2           # nose well inside the box's path
    assert conflict(x, y, yaw, box(10.5, 0.3), P, speed=0.0, radius=P.stand_radius)
    assert (min_clearance(x, y, yaw, box(10.5, 0.3), P, P.sim_speed, P.stand_radius)
            > min_clearance(x, y, yaw, box(10.5, 0.3), P, 0.0, P.stand_radius))
    hold, _, _ = hold_decision(x, y, yaw, [box(10.5, 0.3)], P)
    assert not hold


def test_box_about_to_graze_the_nose_holds_the_robot():
    # task_a_run15, t = 166.4 s: robot in door C heading south (map pose about (11.03, 3.71)),
    # box coming west along the lane. Standing still it would just touch the nose, so the old
    # rule ("hit standing still -> no hold") released the hold; driving on hits sooner and
    # deeper, and the robot drove into the box. Hold whenever stopping keeps more room.
    # The robot centre is 0.7 m from the box's line of motion: it is not in the lane.
    for yaw in (-2.0, -1.9, -1.8, -1.6):
        for bx in (12.04, 11.92, 11.8):
            tr = Track(bx, 2.99, 0.0, vx=-0.31, vy=0.03, updates=10)
            assert conflict(11.03, 3.71, yaw, tr, P, speed=0.0, radius=P.stand_radius)
            assert not in_lane(11.03, 3.71, tr, P)
            hold, _, _ = hold_decision(11.03, 3.71, yaw, [tr], P)
            assert hold


def test_nose_inside_the_margin_only_is_still_held():
    # task_a_run11, t = 176.6 s: robot heading south above the lane, its nose 2 cm inside the
    # padded band (radius + margin) but clear of the box itself. Standing still is safe, so hold.
    x, y, yaw = 11.21, 3.94, -1.94
    tr = Track(9.49, 2.94, 0.0, vx=0.25, vy=-0.07, updates=10)    # as logged at t = 176.5 s
    assert conflict(x, y, yaw, tr, P, speed=0.0, radius=P.stand_radius) is None
    hold, _, _ = hold_decision(x, y, yaw, [tr], P)
    assert hold


def test_box_just_reversed_near_the_crossing_holds_the_robot():
    # GIF recording run, t = 144.1 s: the box had just turned at the east end (estimated
    # (12.1, 2.9), -0.2 m/s), the robot (11.12, 2.12) heading north to door C. With a 0.30 m
    # disc around the near-face centroid the "standing still" check reached the robot's nose,
    # the hold was released and the box hit the robot's side 2 s later.
    x, y, yaw = 11.12, 2.12, 1.37
    tr = Track(12.1, 2.9, 0.0, vx=-0.2, vy=0.0, updates=10)
    assert conflict(x, y, yaw, tr, P) is not None
    assert conflict(x, y, yaw, tr, P, speed=0.0, radius=P.stand_radius) is None
    hold, _, _ = hold_decision(x, y, yaw, [tr], P)
    assert hold


def test_hold_filter_releases_only_after_the_delay():
    f = HoldFilter(0.5)
    assert f.update(True, 0.0)
    assert f.update(False, 0.1) and f.update(False, 0.5)       # 0.4 s clear: still held
    assert f.update(True, 0.55)                                 # conflict again: timer reset
    assert f.update(False, 0.6) and not f.update(False, 1.1)    # 0.5 s clear: released
    assert not f.update(False, 1.2)


def test_robot_heading_away_from_the_lane_is_not_held():
    hold, _, _ = hold_decision(11.25, 2.0, -math.pi / 2, [box(10.5, 0.3)], P)
    assert not hold


def test_nose_parked_in_the_path_backs_off():
    # task_a_run17, t = 154.6-158.9 s: Nav2 itself had stopped the robot below door C heading
    # north, its nose at the edge of the box's path; the box hit it 4 times (the robot also
    # turned in place while waiting). Track as logged at t = 154.6 s. Driving on would be
    # clear, but Nav2 was not driving; standing still is hit, reversing is not: back off.
    x, y, yaw = 10.99, 2.30, 1.68
    tr = Track(9.46, 2.95, 0.0, vx=0.27, vy=-0.02, updates=10)
    assert min_clearance(x, y, yaw, tr, P, 0.0, P.stand_radius) < 0.0
    assert not in_lane(x, y, tr, P)
    hold, back_off, reason = hold_decision(x, y, yaw, [tr], P)
    assert hold and back_off and 'backing off' in reason


def test_in_lane_robot_still_drives_on_rather_than_backing_off():
    x, y, yaw = 11.25, 3.0, math.pi / 2           # centre on the box's line, heading across
    hold, back_off, _ = hold_decision(x, y, yaw, [box(10.5, 0.3)], P)
    assert not hold and not back_off
