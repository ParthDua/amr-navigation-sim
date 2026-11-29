# 05a Coverage maths (corridor lanes)

Code: `src/amr_missions/amr_missions/coverage_math.py`
Tests: `src/amr_missions/test/test_coverage_math.py`

## Concept: boustrophedon ("ox-turning")

1. Measure the corridor width and decide how close to the walls the robot may go.
2. Split the cross-section into parallel lanes running along the corridor, close enough that
   each lane's cleaning strip overlaps its neighbour a little (so no thin stripe is missed).
3. Drive lane 0 from one end to the other.
4. Step sideways to lane 1 and drive it back the other way, like an ox ploughing a field.
5. Repeat until the last lane is done.

## The formula

Inputs: `W` corridor width, `w` cleaning width (= robot width, 0.50 m), `o` overlap fraction
(0 <= o < 1), `c` clearance between robot side and wall.

```
U     = W - 2c - w                    usable width for lane centres
s_max = w * (1 - o)                   largest allowed lane-to-lane shift
n     = ceil(U / s_max) + 1           number of lanes   (n = 1 if U == 0)
s     = U / (n - 1)                   actual shift      (s = 0 if n == 1)
d_i   = c + w/2 + i*s,  i = 0..n-1    lane centre i, measured from the LEFT wall
o_act = 1 - s / w                     actual overlap    (0 if n == 1)
```

Cross-section (looking along the corridor, W = 2.0 m worked example):

```
 LEFT wall                                                        RIGHT wall
   |<-c->|<-w/2->|                                     |<-w/2->|<-c->|
   |     |       *-------s-------*-------s-------*-------s-------*     |
   |     |       d0              d1              d2              d3    |
   |     |       |<----------------- U ------------------------->|     |
   |<------------------------------- W ------------------------------->|
   * = lane centre.  The robot body (width w) is centred on each *.
```

## Derivation, line by line

- **U = W - 2c - w.** A lane centre cannot be closer to a wall than half the robot (w/2) plus
  the clearance (c). That is true on both sides, so remove 2*(c + w/2) = 2c + w from W. What is
  left, U, is the band where the centres of the first and last lanes may sit.
- **s_max = w(1 - o).** Two strips of width w whose centres are s apart overlap by w - s.
  Requiring overlap of at least o*w gives w - s >= o*w, so s <= w(1 - o).
- **ceil(U / s_max).** We must cross U in gaps no wider than s_max. U / s_max is usually not a
  whole number; rounding down would make a gap too wide (a missed stripe), so round **up**.
  The code subtracts 1e-9 first so that float noise (for example 0.9 / 0.45 = 2.0000000000000004)
  does not add an unnecessary lane when U is an exact multiple of s_max.
- **+1.** That gives the number of gaps. n lanes have n - 1 gaps between them (fence posts vs
  fence panels), so lanes = gaps + 1.
- **s = U / (n - 1).** Instead of using s_max and leaving a leftover sliver, spread the n lanes
  evenly over U. The first lane then touches the left clearance band and the last lane touches
  the right one.
- **Actual overlap >= requested.** Because n - 1 >= U / s_max, we get s = U/(n - 1) <= s_max,
  so o_act = 1 - s/w >= 1 - s_max/w = o. Spreading lanes evenly can only make them closer
  together, never further apart. It equals o exactly only when U / s_max is a whole number.

## Worked example

W = 2.0, w = 0.5, o = 0.10, c = 0.10:

| quantity | value |
|---|---|
| U = 2.0 - 0.2 - 0.5 | 1.3 m |
| s_max = 0.5 * 0.9 | 0.45 m |
| U / s_max | 2.889 |
| n = ceil(2.889) + 1 | 4 lanes |
| s = 1.3 / 3 | 0.4333 m |
| offsets d_i | 0.35, 0.7833, 1.2167, 1.65 m |
| right-wall gap of last lane = 2.0 - 1.65 - 0.25 | 0.10 m (= c) |
| actual overlap = 1 - 0.4333/0.5 | 13.3 % (>= 10 %) |

## Edge cases

- **U < 0** (W < 2c + w): the robot plus clearances does not fit, `ValueError`.
- **U == 0** (within 1e-9): exactly one lane, in the middle at W/2. Example W = 0.7 gives one
  lane at 0.35 m. (In floats 0.7 - 0.2 - 0.5 = -5.6e-17, which is why a tolerance is needed.)
- **Invalid inputs**: W <= 0, w <= 0, o outside [0, 1), c < 0 all raise `ValueError`.
  o = 1 is rejected because s_max would be 0 (infinite lanes).
- **x_start == x_end** in `boustrophedon_waypoints`: zero-length lane, `ValueError`.

## Frames

- **Corridor frame**: x along the corridor, y = distance from the LEFT wall (the left side when
  facing corridor +x). The origin is a point on the left wall at x = 0. This makes lane offsets
  simple positive numbers.
- **World (map) frame**: what Nav2 needs. The corridor +x axis points along `corridor_yaw`.
  Note that "distance from the left wall" points to the **right** of travel, so its world
  direction is (sin(yaw), -cos(yaw)), the opposite of the usual +y (left) axis.

```
X   = ox + x*cos(yaw) + y*sin(yaw)
Y   = oy + x*sin(yaw) - y*cos(yaw)
yaw_world = wrap(yaw + heading)          wrap to [-pi, pi]
```

Checks (both are unit tests):
- yaw = 0, origin (0, 1): corridor point (0.5, 0.35) -> world (0.5, 0.65). The left wall is at
  Y = 1 and the lane is 0.35 m below it.
- yaw = pi/2, origin (1, 2): corridor point (3, 0.35) -> world (1.35, 5.0). Driving north, the
  right side is +X. Heading pi in the corridor becomes pi/2 + pi = 3pi/2, wrapped to -pi/2.

`boustrophedon_waypoints(offsets, x_start, x_end)` gives two points per lane (start, end), with
heading 0 when moving +x and pi when moving -x. Lane 0 runs x_start -> x_end, lane 1 comes back,
and so on. For the worked example with x from 0.5 to 9.5:
`(0.5, 0.35, 0), (9.5, 0.35, 0), (9.5, 0.7833, pi), (0.5, 0.7833, pi), ...`

## Coverage % and overlap %

The coverage tracker keeps, for every FREE grid cell of the corridor, the number of distinct
lane passes that covered it (`visit_counts`).

- **coverage % = 100 * (cells with count >= 1) / (all free cells).** How much of the floor was
  cleaned at least once.
- **overlap % = 100 * (cells with count >= 2) / (cells with count >= 1).** Of the cleaned floor,
  how much was cleaned more than once (wasted effort, but also the safety margin).

Example: counts `[0, 0, 1, 1, 1, 1, 1, 1, 2, 3]` -> 8 of 10 covered = 80 %, 2 of those 8 seen
twice or more = 25 %. Empty input or nothing covered returns (0.0, 0.0).

Counting distinct passes (not raw samples) matters: a robot standing still for 10 s must not
make a cell look "overlapped".

## How to run the tests

From the repo root:

```
python3 -m pytest src/amr_missions/test/test_coverage_math.py -q
```

The test file adds `src/amr_missions` to `sys.path`, so no colcon build is needed.

## Live change ideas (interview)

All for W = 2.0, w = 0.5, unless stated. Each number was computed with the module.

| change | U / s_max | n | s (m) | actual overlap |
|---|---|---|---|---|
| baseline o = 10 %, c = 0.10 | 2.889 | 4 | 0.4333 | 13.3 % |
| overlap 10 % -> 25 % | 1.3 / 0.375 = 3.467 | 5 | 0.325 | 35.0 % |
| overlap 0 % | 1.3 / 0.5 = 2.6 | 4 | 0.4333 | 13.3 % |
| overlap 30 % | 1.3 / 0.35 = 3.714 | 5 | 0.325 | 35.0 % |
| clearance 0.10 -> 0.15 (U = 1.2) | 2.667 | 4 | 0.40 | 20.0 % |
| corridor W = 3.0 (U = 2.3) | 5.111 | 7 | 0.3833 | 23.3 % |
| robot width w = 0.4 (U = 1.4, s_max = 0.36) | 3.889 | 5 | 0.35 | 12.5 % |

With o = 25 % the offsets become 0.35, 0.675, 1.0, 1.325, 1.65 m. Note that o = 0 % and
o = 10 % give the same 4 lanes here: the lane count only changes when U / s_max crosses a whole
number. Quick check in a shell:
`python3 -c "import sys; sys.path.insert(0, 'src/amr_missions'); from amr_missions.coverage_math import compute_lanes; print(compute_lanes(2.0, 0.5, 0.25, 0.10))"`

## Rebuild from scratch

1. Write `compute_lanes(W, w, o, c)`: validate inputs (ValueError), compute U, raise if
   U < -1e-9, return one lane at W/2 if U <= 1e-9.
2. Otherwise compute s_max = w(1 - o), n = ceil(U/s_max - 1e-9) + 1, s = U/(n - 1),
   offsets = c + w/2 + i*s, actual overlap = 1 - s/w. Return a frozen `LanePlan` dataclass.
3. Write `boustrophedon_waypoints(offsets, x_start, x_end)`: for lane i, go start->end if i is
   even, end->start if odd; heading 0 if the lane moves +x, else pi; emit start and end points.
4. Write `corridor_to_world(points, ox, oy, yaw)`: apply the two equations above and wrap the
   heading with atan2(sin, cos).
5. Write `coverage_stats(counts)`: count cells >= 1 and >= 2, divide as defined, guard against
   empty input and zero covered.
6. Re-run the tests. Check the worked example by hand first: 4 lanes, 0.35 ... 1.65.
