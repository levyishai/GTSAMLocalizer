# What is GTSAM?

[GTSAM](https://gtsam.org) (Georgia Tech Smoothing and Mapping) is an open-source C++ library for estimating where things are from many
imperfect measurements. It is widely used in robotics research and industry for localization and mapping. GTSAMLocalizer is built on it,
and you do not need to know it to use the library. This page explains the idea behind it, because that idea is why the localizer
behaves the way it does.

## Unknowns and facts

Estimation starts with two lists.

**The unknowns** are what we want to know: where the robot was at each moment over the last two seconds (one pose every 20 ms) and,
when you ask for it, where each tag really is or how each camera is mounted.

**The facts** are what the sensors say, each with how sure it is:

- "Between 1.00 s and 1.02 s, the wheels say the robot moved 4.1 cm forward and turned 0.3°, give or take 1 mm and 0.05°."
- "At 1.013 s, camera 2 saw the top-left corner of tag 7 at pixel (412, 301), give or take one pixel."
- "The robot is on the floor: its height, roll and pitch are close to zero."
- "At 0.00 s the robot was at its autonomous starting pose, give or take 5 cm."

Each fact ties together the unknowns it is about. Drawn as a picture, unknowns are circles and facts are squares on the lines between
them; this picture is a **factor graph**:

<figure markdown>
  ![A factor graph: the robot's poses in a row joined by odometry, camera frames joining poses to tags](../assets/diagrams/factor-graph.svg){ width="720" }
  <figcaption>The robot's recent poses, joined by odometry, and camera frames that join poses to the tags they saw.</figcaption>
</figure>

## Springs

Think of every fact as a spring between the unknowns it connects. A spring is stiff when its fact is sure (a precise wheel step) and
soft when it is not (a corner seen from far away). The answer is where everything settles when all the springs pull at once: the poses
that disagree least with all the facts together, each weighed by how sure it is. That is the most likely answer given everything the
sensors said, and GTSAM finds it.

Two things come with the answer:

- **How sure it is.** A pose held by many stiff springs barely moves when you push it; one held by a few soft springs moves a lot. That
  give is the pose's uncertainty, the covariance the localizer reports with every pose.
- **Everything at once.** If the tags or the camera mounts are unknowns too, the same springs pull on them. A camera mounted a degree off
  makes every frame from that camera disagree in the same way, and the solve turns the mount until they agree. This is how the library
  learns a field and calibrates cameras from ordinary driving.

## Smoothing, not filtering

The usual robot pose estimator is a filter: it keeps one current estimate, and each new measurement nudges it. Once a measurement is
used, it is gone, and the estimate cannot be revisited.

A **smoother** keeps a window of the recent past, here the last two seconds, and solves for all of it at once. That matters on a robot:

- **Late frames land where they belong.** A camera frame arrives 30 to 100 ms after it was captured. A filter applies it to the pose it
  has now; the smoother attaches it to the pose at its capture time, and the correction carries forward through the odometry to now.
- **Raw corners, not pose solves.** A filter usually takes each camera's own pose solve, which has already thrown away information and
  carries the lens's distortion into its errors. The smoother takes the corners themselves, through the camera's full lens model, so a
  tag at the edge of a wide image counts exactly as much as it should.
- **Bad measurements are judged in context.** A corner that disagrees with everything else in the window stands out, and the library
  rejects its frame or limits its pull, instead of letting it drag the pose.

What happened before the window is not thrown away: GTSAM folds it into a single fact about the oldest pose in the window (this is
called marginalization), so the window always starts from everything that came before it.

## Fast enough for a robot loop

Solving a few hundred unknowns from scratch every 20 ms would be slow. GTSAM's incremental solver,
[iSAM2](https://www.cs.cmu.edu/~kaess/pub/Kaess12ijrr.pdf), updates only the part of the problem the newest facts touch. With the tags
known, a loop takes about 0.2 ms on a laptop; see [performance](../results/performance.md).

## Where to read more

- [How the localizer works](how-it-works.md): what happens in one loop, step by step.
- [The math behind it](math.md): the equations, for readers who want them.
- F. Dellaert and M. Kaess, [*Factor Graphs for Robot Perception*](https://www.cs.cmu.edu/~kaess/pub/Dellaert17fnt.pdf), 2017: the
  standard introduction, by GTSAM's authors.
- [gtsam.org](https://gtsam.org), with tutorials and the library's own documentation.
