# Path Smoothing (Why Raw Planner Output Is Not Enough)

> Sampling-based planners find *a* path.
> Path smoothing turns it into *a better* one, checking every change for collisions on the way.

## At a glance

- You will **explain** why RRT paths zig-zag, and how shortcutting removes the detours, checking every new segment for collisions.
- You will **predict** when a fitted curve fails its collision and joint-limit re-check and falls back to the polyline.
- You will **compute** what smoothing buys in execution time, with `smooth_path` followed by TOPP-RA.
- **Time:** ~20 min reading + ~15 min demo and exercises. **Prerequisites:** [05 Sampling-Based Planning](05_sampling_based_planning.md).

[Watch the 32-second clip](https://autonomics-labs.github.io/arm-planning-videos/#06-path-smoothing): *Shortcut first, then fit the curve*, narrated, with captions.

---

## 1. Why Raw RRT Paths Are Jagged

RRT grows a tree by:

1. Sampling a random configuration
2. Extending from the nearest node by a fixed step size

This step-size-driven extension creates two problems:

**Random directions** — each extension heads toward a fresh random sample, so consecutive edges point in unrelated directions. (Voronoi bias is why the tree spreads into unexplored space, not why its branches bend.)

**Unnecessary waypoints** — when RRT finally reaches the goal, the path is a sequence of fixed-step hops. Many intermediate nodes exist only because the step size forced them, not because they encode any meaningful geometry.

The result: a jagged, indirect path with many more waypoints than the geometry requires.

---

## 2. The Shortcutting Algorithm

Shortcutting removes redundant waypoints by testing whether intermediate nodes can be bypassed entirely.

### Pseudocode

```
function shortcut_smoothing(path, collision_check, max_iterations):
    for _ in range(max_iterations):
        if len(path) <= 2:
            break
        i = random integer in [0, len(path) - 2)
        j = random integer in (i+1, len(path))
        if is_collision_free_segment(path[i], path[j], collision_check):
            path = path[:i+1] + path[j:]   # remove all nodes between i and j
    return path

function is_collision_free_segment(q1, q2, collision_check):
    n_steps = ceil(dist(q1, q2) / step_size)
    for t in linspace(0, 1, n_steps + 1):
        q = q1 + t * (q2 - q1)
        if collision_check(q):
            return False
    return True
```

The key property: we only remove nodes when the straight-line segment in C-space is verified collision-free at the chosen resolution (every `step_size` radians). **The result is as safe as that resolution:** a thin enough obstacle can still hide between two samples, as [chapter 04](04_collision_checking.md) showed.

See the implementation in `core/path_smoothing.py` → `shortcut_smoothing()`. Its segment check, `_is_path_clear()`, tests the two endpoints and then the midpoint first, so a blocked shortcut is usually rejected after about three checks (on demo 07's scene: 3 checks for 95 of 96 rejected shortcuts). Its random pairs come from NumPy's global random state by default, so `np.random.seed(0)` before the call repeats a run. Or pass it a generator of its own, `rng=np.random.default_rng(0)` (or just `rng=0`): the same seed gives the same shortcut, and no other code can shift it.

<path-smoothing data-preset="chapter06" data-shortcut-iterations="0"><img src="figures/06_path_smoothing.png" alt="Left: in the C-space of a 2-link arm, a 26-waypoint RRT zig-zag (8.11 rad), its 4-waypoint shortcut (5.73 rad) and the 100-point smooth_path curve (6.14 rad) threading between two C-obstacle bands (matching arrowheads on the left and right edges mark where the right-hand band continues). Right: curvature along the smoothed curve, against arc length; the shortcut's two corners are vertical lines, kinks of 12 and 135 degrees in zero length, while the smooth_path curve spreads its turning over a finite peak, about 169 degrees in total."></path-smoothing>
*What to notice: shortcutting removes most of the length; the spline then adds a little back (in the figure, 5.73 → 6.14 rad) and turns the sharp corners into gradual bends. With too few shortcut passes the spline can clip a C-obstacle: `smooth_path` checks the curve and then falls back to the polyline. Drag the slider to see both outcomes.*
The sliver at the left edge is the right-hand band, continued: −π and +π are the same angle (the matching arrowheads; *Torus* in the [glossary](glossary.md)).

### When no two waypoints can see each other

Shortcutting joins **waypoints**. A planner with a long step returns a few long edges, and then often no two of
their ends can see each other. The README's race had a clear case, before its animation used the fix below:

- Demo 00's RRT\* path (seed 1) is 4 waypoints and 6.05 rad, and 150 shortcut tries remove nothing.
- The spline then adds 10 % (6.65 rad).
- On the way, the base turns to 163° and back, to reach a goal at 90°.

`smooth_path(..., shortcuts="points")` picks two random **points** anywhere along the path instead
(`point_shortcut_smoothing`; Geraerts & Overmars, 2007, compare the two kinds). A shortcut can now start partway
along one long edge and end partway along another, which cuts off the corner between them. A last pass drops every
waypoint whose two neighbours can see each other.

On the same path it leaves 2.88 rad, and the arm takes 3.12 s instead of 5.37 s. Over seeds 1–10 of the README's
race (demo 00's problem, each planner's default settings), it changed the medians like this:

| Shortcuts | Path length | Duration |
|---|---|---|
| Waypoint shortcuts (the default) | 7.8–11.3 rad | 6.0–6.5 s |
| `shortcuts="points"` | 2.2–2.7 rad | 2.6–4.4 s |

It has a price, and it is opt-in:

* **More checking.** A shortcut that starts partway along an edge samples the rest of that edge at new places.
  And the shortest shortcuts run right along the obstacles, which is where a coarse check is likeliest to step over
  one. In one trial, a shortcut accepted at 0.05 rad passed 0.044 rad deep into demo 00's slab between two samples.
  So with `"points"`, everything new is checked 5 times more finely (`POINT_SHORTCUT_REFINE`): every 0.01 rad for
  the default `step_size`.
* **Off by default.** The default stays `shortcuts="waypoints"`, so every number in this course is unchanged.
  The challenges' `shortest-path` par is too, and you may use point shortcuts to beat it.

---

## 3. Why Shortcutting Alone Is Not Enough

After shortcutting, you have fewer waypoints — but the path is still **piecewise-linear**. Every retained waypoint is a corner: a sharp change in direction in joint space.

These corners matter because:

* To follow a corner **exactly**, the velocity there must be zero if you want to respect acceleration limits: the robot must stop, turn, and restart. `ToppraTimeParameterizer(mode="stop_at_waypoints")` does precisely this at every waypoint.
* In practice, controllers either ignore corners (causing constraint violations) or interpolate through them (creating trajectories that don't follow the planned geometry).

Shortcutting reduces waypoint count; it does not remove the angular nature of the path.

---

## 4. Spline Fitting

Spline fitting converts the piecewise-linear path into a **smooth curve** that passes through (or near) the waypoints.

In `core/path_smoothing.py`, `spline_smoothing()` fits `scipy.interpolate` B-splines per joint axis: cubic when there are 4 or more waypoints, and quadratic for the common 3-waypoint shortcut, so even a single corner gets rounded. The output is the spline sampled at `num_points` configurations (100 by default; ask for more with `num_points`).

### Why This Matters for Time Parameterization

TOPP-RA computes trajectory timing from path derivatives:

```math
\dot{q} = q'(s)\,\dot{s}
```

```math
\ddot{q} = q''(s)\,\dot{s}^2 + q'(s)\,\ddot{s}
```

If `q(s)` has sharp corners, `q'(s)` jumps at each corner and `q''(s)` is undefined there. To follow a sharp corner exactly, the path speed must drop to zero there: turning instantly at nonzero speed would need infinite acceleration. That is physics, not a solver failure, so TOPP-RA's answer is correct, but slow. This repo's wrapper rounds each corner by at most 0.01 rad, so the arm slows almost to a stop at every corner: the raw path in demo 07 drops to 0.1–0.3 rad/s at its corners, against a peak of 1.65 rad/s.

A spline with wide, smooth bends has well-defined first and second derivatives everywhere, so TOPP-RA can keep the speed up through the bends and compute the time-optimal timing *for that curve* (up to its grid; see [chapter 08](08_toppra.md)).

**Sharp corners → the arm must (nearly) stop at each one → slow trajectories. Wide bends → speed through them.**

---

## 5. The Tradeoff: Smoother Is Not Shorter

Spline fitting pulls the path away from the straight segments between the waypoints. A spline through a tight set of RRT waypoints will:

* Pass through every waypoint but bulge outward at each corner, so the curve is always a little **longer** than the polyline it interpolates. Shortcutting is what shortens the path; the spline only rounds it. (Demo 07's scene: the curve through the 11 raw waypoints is 26.47 rad against the polyline's 24.27 rad; after 3 shortcut passes, 14.70 rad against 12.03 rad.)
* Overshoot into regions that were not checked for collisions (dangerous)
* Add an arc where the waypoints were already nearly straight (wasteful)

This is why `path_smoothing.py` includes `_fix_collisions()`: after spline fitting, every edge of the smoothed path is re-checked at `step_size` resolution, against the collision checker **and**, if you pass `joint_limits=robot.joint_limits()`, against the joint limits (a rounded corner can bulge past a limit just as easily as into an obstacle). If anything fails, the code falls back to the shortcut polyline, densely resampled, which was already valid. This is the last check of the path itself: timing and the robot's controller can still move the arm slightly off this curve ([chapter 07's table](07_path_vs_trajectory.md#where-the-geometry-can-still-change-after-the-collision-check) says where, and by how much).

Post-processing can create curves where a direct path existed. Smoothing is not free.

### Shortest is not fastest

The shortest path is a polyline that runs right along the obstacles, and it has sharp corners. TOPP-RA has to slow
the arm almost to a stop at each one. So a slightly longer path with rounded corners is often quicker:

| Path | Length | Duration |
|---|---|---|
| Demo 00's RRT\* path after point shortcuts (seed 1), timed as a polyline | 2.77 rad | 4.18 s |
| The spline `smooth_path` fits through those same waypoints (the 2.88 rad above) | 2.88 rad | 3.12 s |
| The shortest demo 00 path found while preparing this section (OMPL's Informed RRT\*, 60 s, then point shortcuts), a polyline | 1.86 rad | 3.55 s |
| A smooth curve from the same planner | 2.06 rad | 2.43 s |

A short path also leaves the spline little room. Its bulge at one corner hits the obstacle that corner bends round,
and then `smooth_path` falls back to the sharp polyline. In the README's race with point shortcuts, that happened on
8 of 37 paths. RRT-Connect's seed-10 path is the extreme case: point shortcuts make it half as long (5.40 → 2.71 rad)
but slower (4.39 → 4.90 s).

`smooth_path(..., round_corners=True)` (`round_polyline_corners`) tries to keep the rounding. When the curve fails,
it rounds each corner on its own before giving up on the curve:

1. First, a small parabola inside the corner.
2. If that hits something, a parabola through the corner that swings outside it. A short path bends round an
   obstacle, and that obstacle is inside the bend.
3. The curve shrinks until one fits; a corner where none does stays sharp.

On those 8 paths it cut the duration by 9–21 % (RRT\* on seed 2: 4.46 → 3.52 s). It is off by default too.

---

## 6. Key Insight: Path Smoothing Never Replans

Shortcutting and spline fitting only keep changes that pass the collision check at `step_size` resolution. Every shortcut segment is checked by `_is_path_clear()` before it is accepted, and the spline output is re-validated before use.

This means:

* Smoothing cannot find a path that the planner missed.
* Smoothing is a local improvement: it cannot escape a local minimum in C_free, and random shortcutting is not globally optimal.
* Smoothing never searches for a new route. It *may* change which side of an obstacle the path takes, but only by chance, when a straight shortcut happens to be free.
* It can still straighten the route it has, by a lot. Point shortcuts took demo 00's RRT\* path from 6.05 to 2.88 rad without leaving its side of the slab. What smoothing can't do is find a *different* route. If the planner returned a poor one, re-plan (or plan with an optimizing planner such as RRT\*).

Path smoothing is geometry refinement. **It is not replanning.**

---

## Run it

[![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/06_path_smoothing.ipynb) [![Run in your browser (beta)](https://img.shields.io/badge/run_in_your_browser-beta-F37726?logo=jupyter&logoColor=white)](https://autonomics-labs.github.io/arm-planning-is-not-magic/lite/lab/index.html?path=notebooks/06_path_smoothing.ipynb) *(the first visit downloads about 55 MB)*

Notebook 06 runs the whole pipeline on the UR5: an RRT-Connect path, shortcut, then the collision-checked spline,
with joint and end-effector plots before and after, and both polyline fallbacks (an obstacle and a joint limit).

In your own code, the whole default pipeline is three calls:

```python
from core.path_smoothing import smooth_path
from parameterization import ToppraTimeParameterizer

curve = smooth_path(raw_path, collision_check=robot.in_collision,
                    joint_limits=robot.joint_limits())       # shortcut + checked curve
t, q = ToppraTimeParameterizer(v_max, a_max).compute(curve)  # one TOPP-RA solve, no stops
```

TOPP-RA times the curve as **one** curve (its default `mode="smooth"`), so the robot sweeps through the rounded corners instead of stopping at each of the 100 samples. If `smooth_path` had to fall back to the polyline, the sharp corners are still there. TOPP-RA then slows right down at each one, which is exactly what physics requires. See [TOPP-RA, section 12](08_toppra.md) for a side-by-side timing of both modes.

```bash
python demos/07_plan_and_time.py     # plan around a sphere, smooth, time: raw vs smoothed in one table
python demos/00_start_here.py        # the same smooth_path step in 3D, in your browser (the 3D viewer)
```

Demo 07 prints (seeded, so you get the same numbers):

```text
             waypoints     length   duration
raw RRT             11  24.27 rad    21.78 s
smoothed           100   9.34 rad     9.57 s
```

> [!TIP]
> **Break it.** Demo 07 takes the number of shortcut passes as a flag, so you can starve the smoother.
>
> 1. **Change:** skip shortcutting entirely. **Predict:** what does a curve fitted through all 11 zig-zag waypoints look like, and will it pass the re-check? **Then run:** `python demos/07_plan_and_time.py --shortcut-iterations 0` **You should see:** the smoothed row turn into `490` samples, `24.27 rad`, `21.94 s`. The curve through the zig-zag swung into the obstacle and failed the re-check, so `smooth_path` fell back to the (densely resampled) raw polyline, and you gained nothing.
> 2. **Change:** allow only 3 shortcut passes. **Predict:** how close to the full result do you get? **Then run:** `python demos/07_plan_and_time.py --shortcut-iterations 3` **You should see:** `14.70 rad`, `11.33 s`. Try `--shortcut-iterations 10`: it already reaches the full `9.34 rad`, `9.57 s`. Returns diminish fast (Exercise 1 asks why).

## Check yourself

```bash
python -m exercises check 06      # write the greedy shortcut() yourself
python -m exercises challenge     # "shortest-path": beat par on the UR5 scene
```

## Check your understanding

Answer each question in your head first, then open it.

<details>
<summary><strong>Does fitting a spline through the waypoints shorten the path?</strong></summary>

**No, it makes it a little longer.** An interpolating spline passes through every waypoint, so it can't be shorter than the polyline (demo 07's raw path: 24.27 → 26.47 rad). Shortcutting does all the shortening; the spline only rounds the corners.

</details>

<details>
<summary><strong>If every waypoint is collision-free, is the spline collision-free?</strong></summary>

**Not necessarily.** Between waypoints the spline can bulge into an obstacle. That's why `smooth_path` re-checks the curve and falls back to the polyline when it hits.

</details>

<details>
<summary><strong>Can smoothing find a better route around an obstacle?</strong></summary>

**No.** Smoothing never searches. It can switch to the other side of an obstacle only by chance, when a straight shortcut happens to be free. A poor route needs re-planning. A long, roundabout path along a *good* route is different: shortcuts between points on the path (`shortcuts="points"`) can straighten it a great deal.

</details>

<details>
<summary><strong>Why can 150 shortcut tries leave a 4-waypoint path exactly as long as it was?</strong></summary>

**Because they only join waypoints.** With 4 waypoints there are just 3 shortcuts to try (1→3, 2→4 and 1→4), and if all three are blocked nothing changes, however many tries you allow. A shortcut between two points partway along the edges can still be free: that is `shortcuts="points"`.

</details>

<details>
<summary><strong>Why does the arm slow almost to a stop at a sharp corner?</strong></summary>

**Physics, not a solver failure.** Following a corner exactly means changing direction instantly, which is only possible at zero speed. Round the corner (or shortcut it) to keep moving.

</details>

## Exercises

1. **Shortcutting convergence.** Run `shortcut_smoothing()` on a 20-waypoint path with `max_iterations=10` versus `max_iterations=500`. How does waypoint count change? Is there a point of diminishing returns? Why does it depend on the obstacle geometry rather than just the iteration count?

2. **Spline overshoot.** In `core/path_smoothing.py`, `spline_smoothing()` uses `smoothing_factor=0.0` by default, meaning the spline interpolates exactly through every waypoint. Increase `smoothing_factor` to `0.5` for a 5-waypoint path. What happens to path length? What happens to the maximum deviation from the original waypoints? Under what conditions does a nonzero smoothing factor make sense?

3. **Acceleration demand at corners.** Take a path with a 90-degree turn in joint space at a single waypoint. Compute the path-parameter second derivative `q''(s)` analytically at that corner for a piecewise-linear parameterization. What does this imply for the acceleration constraint in TOPP-RA? Now apply spline smoothing and repeat. What changed?

4. **Collision after spline.** Construct a scenario (by hand or in a test) where `spline_smoothing()` produces a path that passes through `C_obs`. Verify that `_fix_collisions()` detects it and falls back. Now explain: if the fallback polyline is built from the shortcut waypoints, why might it still be jagged?

## Further reading

* R. Geraerts and M. H. Overmars, *Creating high-quality paths for motion planning*, IJRR 26(8), 2007. Shortcutting and other path-improvement techniques, compared on real planner output.
* K. Hauser and V. Ng-Thow-Hing, *Fast smoothing of manipulator trajectories using optimal bounded-acceleration shortcuts*, ICRA 2010. The natural next step: shortcuts that respect velocity and acceleration limits.

---

**Previous:** [05 Sampling-based planning](05_sampling_based_planning.md) · **Next:** [07 Path vs trajectory](07_path_vs_trajectory.md)
