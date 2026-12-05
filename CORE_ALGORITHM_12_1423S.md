# How the 12.1423-second RoboRacer lap works

An implementation-based tutorial on sensing, SLAM, localization, constrained path planning, pure pursuit, speed control, and the checks connecting them.

**Case study:** verified profile **track_2_12p1423s_20261029T041753Z**.  
**Documentation date:** October 29, 2026.  
**Audience:** readers who know basic arithmetic and programming but are new to robotics, control, and optimization.

This document explains the actual recorded configuration, not an imagined ideal controller. It also explains the reusable pipeline surrounding that configuration. It does not claim that every feature in the repository contributed to this lap.

**Plain-language expansion:** October 31, 2026. The recorded configuration and technical details below are retained; the added explanations unpack the ideas behind them.

### Start here: a picture of the whole job

Imagine driving a small car around a course with your eyes closed, using a spinning distance sensor, wheel counters, and a turn-rate sensor. Before racing, you make a map. Then you draw a smooth route on that map, work out where you need to slow down, and repeatedly ask whether the car is where you expected it to be. Every steering and throttle decision depends on those answers.

There are two very different kinds of work. **Planning before driving** is like studying a course and writing a pace plan. It can spend minutes trying alternatives. **Control while driving** is like making small corrections with your hands and feet. It must respond to the latest measurements quickly. A good plan helps, but it cannot replace those corrections.

The checks are a third part of the system. They ask whether measurements are believable, whether the proposed route fits the whole car, whether recent information is available, and whether commands still belong to the active controller. Think of these as inspections at several stages of a journey. Passing one inspection does not automatically pass the others.

### How to read this without mastering all the mathematics first

On a first pass, read each section's **The idea in everyday terms** paragraph and each equation's **Read it this way** explanation. The symbol definitions and detailed implementation notes are there for a closer second pass. You can understand the purpose of a calculation before learning how to derive it.

For the overall story, read sections 1–3, then 11–20 for planning, and 21–30 for execution. Return to sections 4–10 when you want to understand how the car estimates its position. Sections 31–34 are a reference for details, alternatives, and limitations.

Keep four questions beside you: **What goes in? What comes out? Why does this help? What could make the result untrustworthy?** The explanations below use these questions repeatedly. Numerical examples and analogies illustrate the calculations; they are not additional measurements from the recorded lap.

### Words that otherwise make the explanation harder

| Technical word | Everyday meaning in this guide |
|---|---|
| Pose / yaw / state | Position plus heading / direction the car points / the collection of quantities being tracked, sometimes including speed and steering |
| Odometry / localization | Estimate how far and how much we turned / estimate where we are on the map |
| Residual / innovation | What still disagrees after a proposed fit / how much a new observation disagrees with a prediction |
| Covariance | A table describing uncertainty and how errors in different quantities can move together |
| Observable / degenerate | The measurements can distinguish a change / the available geometry leaves some changes difficult to distinguish |
| Objective / constraint | The score we want to improve / a condition we require a proposal to satisfy |
| Feasible / incumbent | Passes the relevant requirements / the best checked candidate retained so far |
| Seed / warm start | An initial guess / a useful starting solution from an earlier stage |
| Gradient / Jacobian | How a score changes with small adjustments / a table of how several outputs change with several adjustments |
| Hessian / quadratic model | How those sensitivities change / a curved local approximation that helps choose a step |
| Linearization / trust region | Use a local straight-line approximation / limit how far we rely on that approximation |
| Collocation / dense validation | Check selected locations during search / check many more locations before accepting a route |
| Periodic / seam | Repeats around a closed lap / the chosen bookkeeping point where the end reconnects to the beginning |
| Feedforward / feedback | Anticipate what the plan requires / correct the difference between expected and measured behavior |
| Saturation / slew limit | A command has reached its allowed maximum or minimum / a command may change only so fast |
| Gate / watchdog / latched stop | An acceptance test / a check for missing or overdue progress / a stop that remains set rather than automatically clearing next tick |

An **algorithm** is simply a repeatable recipe. A **solver** is software that searches for numbers satisfying a mathematical problem. OSQP solves the local quadratic problems used here; SLSQP handles a direct nonlinear search. Their names describe tools, not guarantees of safety or of finding the fastest possible lap.

## Contents

1. [The evidence and the exact pipeline](#1-the-evidence-and-the-exact-pipeline)
2. [Essential vocabulary, notation, and units](#2-essential-vocabulary-notation-and-units)
3. [The architecture and the three different jobs called localization](#3-the-architecture-and-the-three-different-jobs-called-localization)
4. [Sensor packets, clocks, and coordinate frames](#4-sensor-packets-clocks-and-coordinate-frames)
5. [Encoder calibration and measured speed](#5-encoder-calibration-and-measured-speed)
6. [Scan-to-scan odometry](#6-scan-to-scan-odometry)
7. [Sensor fusion with the EKF](#7-sensor-fusion-with-the-ekf)
8. [SLAM and the original mapping pass](#8-slam-and-the-original-mapping-pass)
9. [Driving the mapping lap and handing over](#9-driving-the-mapping-lap-and-handing-over)
10. [Frozen-map localization during racing](#10-frozen-map-localization-during-racing)
11. [Turning the map into a track corridor](#11-turning-the-map-into-a-track-corridor)
12. [The periodic spline and its mathematical representation](#12-the-periodic-spline-and-its-mathematical-representation)
13. [Whole-car clearance and geometric validation](#13-whole-car-clearance-and-geometric-validation)
14. [The minimum-curvature seed](#14-the-minimum-curvature-seed)
15. [The speed envelope and the lap-time objective](#15-the-speed-envelope-and-the-lap-time-objective)
16. [The shared lap-time SQP](#16-the-shared-lap-time-sqp)
17. [Steering smoothing and learning from rejected steps](#17-steering-smoothing-and-learning-from-rejected-steps)
18. [Knot redistribution: the decisive final improvement in this plan](#18-knot-redistribution-the-decisive-final-improvement-in-this-plan)
19. [The newest generator: direct multistart minimum-time search](#19-the-newest-generator-direct-multistart-minimum-time-search)
20. [What the actual optimization history says](#20-what-the-actual-optimization-history-says)
21. [Starting a generated-path race](#21-starting-a-generated-path-race)
22. [Bringing an old matched pose to the present](#22-bringing-an-old-matched-pose-to-the-present)
23. [Finding progress on the path](#23-finding-progress-on-the-path)
24. [Pure pursuit, feedforward, and steering actuation](#24-pure-pursuit-feedforward-and-steering-actuation)
25. [The longitudinal PI controller](#25-the-longitudinal-pi-controller)
26. [Supervision, obstacle evidence, and stopping](#26-supervision-obstacle-evidence-and-stopping)
27. [Timing, watchdogs, and performance optimizations](#27-timing-watchdogs-and-performance-optimizations)
28. [What makes a lap verified and replayable](#28-what-makes-a-lap-verified-and-replayable)
29. [Why the estimate and the actual lap differ](#29-why-the-estimate-and-the-actual-lap-differ)
30. [One complete control-cycle walkthrough](#30-one-complete-control-cycle-walkthrough)
31. [Microoptimization and validation inventory](#31-microoptimization-and-validation-inventory)
32. [Other selectable or unused pieces](#32-other-selectable-or-unused-pieces)
33. [Tuning advice and features added after this record](#33-tuning-advice-and-features-added-after-this-record)
34. [Source map and limits of the explanation](#34-source-map-and-limits-of-the-explanation)

## 1. The evidence and the exact pipeline

**The idea in everyday terms:** Start by separating the stopwatch result from the computer prediction. The simulator accepted a clean 12.1423 s lap; the planner predicted 11.1233 s for its route. This section is the receipt: it records which map, settings, and software produced the result. The evidence matters because a feature being available in the repository does not mean the car used it.

### 1.1 The recorded result

The immutable profile's [manifest](saved_profiles/track_2_12p1423s_20261029T041753Z/manifest.json), [controller settings](saved_profiles/track_2_12p1423s_20261029T041753Z/controller.yaml), [planner report](saved_profiles/track_2_12p1423s_20261029T041753Z/route/report.json), and [run evidence](saved_profiles/track_2_12p1423s_20261029T041753Z/evidence/) are the primary evidence.

| Recorded property | Value | Interpretation |
|---|---:|---|
| Best accepted Unity lap | 12.1423 s | Measured result, not an optimizer estimate |
| Recorded collisions | 0 | The accepted session had no recorded collision |
| Generator | minimum_time | GUI label: Minimum lap time (multistart) |
| Estimated final lap | 11.1232718366 s | Model prediction for the exported curve |
| Estimated initial lap in timing optimization | 12.2445634374 s | Initial feasible input to the timing stage |
| Planned curve length | 45.9696607362 m | Length of the optimized rear-axle reference |
| Planned peak speed | 7.0474583686 m/s | Below the configured 12 m/s ceiling |
| Planned peak curvature | 1.5383436107 per m | Below the steering-geometry limit |
| Dense route validation poses | 2306 | Each pose checks many body points |
| Minimum corrected body-point clearance | 0.1975165694 m | Minimum over the sampled full footprint |
| Required planning clearance | 0.1950306196 m | Includes configured margins and sampling allowances |
| Maximum planned steering rate | 1.1909474158 rad/s | Below the configured 1.2 rad/s limit |
| Optimizer budget | 180 s | A computation budget, not lap duration |
| Online tracking backend | pure_pursuit | No online NMPC optimization for this record |
| Online pose source | map_pose | Accepted scan-to-map pose propagated with measured motion |
| Encoder conversion | 0.059 m per raw encoder unit | Stored with the record |
| Trust planned speed profile | false | Additional runtime speed limits remain active |
| LiDAR obstacle guard | true | Independent obstacle supervision remains active |

“Verified” means this software's clean-lap and archive checks passed. It is not a proof that every future replay is collision-free.

### 1.2 The parameter set that produced the record

| Setting | Recorded value | Role |
|---|---:|---|
| Wall safety margin | 0.06 m | Extra planning clearance beyond the physical body |
| Localization margin | 0.10 m | Additional allowance for localization/tracking uncertainty |
| Maximum speed | 12 m/s | Upper bound; not a constant driving command |
| Maximum turn speed | 12 m/s | Extra cap in bends; nonbinding if lower constraints dominate |
| Lateral acceleration | 6 m/s² | Cornering-speed budget |
| Friction coefficient | 1.2 | Model parameter controlling available combined acceleration |
| Grip fraction | 0.95 | Fraction of modeled friction made available |
| Forward acceleration | 3 m/s² | Speed-envelope and reference-ramp limit |
| Coasting deceleration | 1.7 m/s² | Assumed zero-throttle slowing capability |
| Steering rate | 1.2 rad/s | Rate limit in planning and tracking |
| Wheelbase | 0.33 m | Front-to-rear axle distance |
| Maximum physical steering angle | 0.52 rad | Approximately 29.8 degrees |
| Maximum throttle | 0.6 | Normalized actuator-command cap |
| Nominal control period | 0.05 s | Nominal 20 Hz; actual intervals depend on updates |
| Steering command gain | 0.5074420668 rad per normalized command | Command conversion |
| Steering feedback gain | 0.97 | Feedback-to-effective-angle conversion |
| Steering time constant | 0.03 s | First-order steering-response model |
| Input delay | 0.065 s | Used in actuator history/preview |
| Speed-reference preview | 0.12 s | Anticipates lower upcoming speed limits |
| Pure-pursuit base lookahead | 0.6 m | Constructor default actually used |
| Pure-pursuit speed lookahead coefficient | 0.25 s | Recorded override, not constructor default 0.35 |
| Curvature feedforward | enabled | Corrects the path-curvature/chord mismatch |
| Feedforward multiplier | 1.0 | No additional multiplier beyond the computed path curvature |
| Yaw-rate feedback gain | 0.0 | Optional yaw feedback was inactive |
| Continuous speed control | enabled | Limits both reference changes and normal throttle fall |

The archived YAML does not explicitly repeat every constructor default. This document checks how the node constructs the objects, not just the YAML keys.

### 1.3 What actually happened, chronologically

1. An earlier mapping session built the track map. The retained map is associated with the older 12.6165 s profile.
2. Offline generation reused that saved map; the car did not need to remap it.
3. The selected minimum-time pipeline produced the 11.1233 s estimated path in generation directory <code>launcher_plan_20261028T191955_093198Z_minimum_time</code>.
4. Generated-path run <code>launcher_run-generated_20261029T041703_110976Z</code> loaded independent map/path copies and the recorded settings.
5. Frozen-map localization, pure pursuit, measured-speed PI control, and supervision executed the race.
6. A clean 12.1423 s lap qualified during the normally completed three-lap session.
7. The system archived the map, path, speed envelope, configuration, calibration, runtime source, and evidence together.

The later tuning advisor did **not** produce this lap. It was added afterward.

## 2. Essential vocabulary, notation, and units

**The idea in everyday terms:** The system is easier to follow if you keep its four jobs separate: locate the car, draw a route, assign speeds, and issue commands. Think of a navigation app, a pace plan, and a driver working together. The vocabulary and units below let us describe their messages precisely. A unit check is a useful first defense against a calculation that looks plausible but means the wrong thing.

### 2.1 Four questions the system must answer

- **Where am I?** State estimation and localization.
- **Where should the car go?** Geometric path planning.
- **How fast should it travel along that path?** Velocity planning.
- **What steering and throttle should be sent now?** Feedback control.

A path is a curve through space. A speed profile assigns a target speed to positions along that curve. A controller tries to follow both despite imperfect measurements and delayed actuators.

### 2.2 Units are part of the algorithm

Positions and distances use meters. Speed uses meters per second. Acceleration uses meters per second squared. Angles use radians. Steering rate uses radians per second. Curvature uses inverse meters.

Curvature means “how quickly the direction changes as you travel.” A straight has zero curvature. A tighter bend has larger curvature magnitude. Its sign distinguishes left from right.

An angle of one radian is about 57.3 degrees. Mixing radians and degrees would give completely wrong steering.

### 2.3 Mathematical operations used below

A vector is an ordered collection of numbers. A matrix transforms vectors. A superscript transpose swaps rows and columns. A matrix inverse reverses an invertible transformation. A norm measures a vector's length. A derivative describes sensitivity or rate of change. A Jacobian collects many first derivatives. A Hessian collects second derivatives or, in least-squares approximations, first-derivative products.

“Minimize” means choose adjustable quantities to make an objective as small as possible. A constraint is a condition the choice must satisfy. A local optimum is best only relative to nearby alternatives; it need not be the best possible solution everywhere.

Each displayed equation is followed by its own definitions. Repeated definitions are intentional: the reader should not need to find an earlier glossary to decode a formula. Indexing, constants, and operators are described as well as the physical variables.

### 2.4 Reading equations as a set of practical questions

An equation often looks harder than its job. For example, a speed limit derived from curvature is answering “how fast can I go around this bend within the chosen sideways-acceleration budget?” You do not need to derive the square root before understanding the question and checking the units.

Read a sum as **add up the contributions**. Read an integral as **add tiny contributions over a continuous curve**. Read a derivative as **how quickly does this change?** A partial derivative asks the same question while changing one input and holding the others fixed. A matrix often just organizes many such relationships so the computer can handle them together.

A squared error gives big mistakes more influence than small ones. Absolute values ignore whether the error points left or right. A minimum chooses the stricter upper limit; a maximum often supplies a lower floor. Clipping means “keep this value between these bounds.” An approximation sign means the relationship is being simplified locally, which is a reason to check the rebuilt result.

### 2.5 How the checks fit together

| Stage | Practical question | What passing establishes | What it does not establish |
|---|---|---|---|
| Input validation | Is the packet well formed, finite, correctly framed, and timely? | It is eligible for processing | Its physical values are accurate |
| Sensor matching | Do enough observations agree, with useful geometry and plausible motion? | The proposed measurement passed the matcher’s requirements | Every direction is equally certain |
| Localization correction | Is this map adjustment supported and, when required, independently confirmed? | The correction is accepted under the localization rules | Future estimates cannot drift |
| Planning geometry | Does the sampled whole car fit, turn, and join smoothly around the lap? | The modeled route passed geometry validation with its allowances | Arbitrary tracking error or tire slip is safe |
| Speed planning | Can neighboring speeds connect under the chosen acceleration, grip, and steering-rate model? | The numerical envelope is consistent with that model | The real car will exactly achieve those speeds |
| Runtime supervision | Are the current estimated body, tracking, inputs, and obstacle evidence acceptable? | Ordinary driving may continue under those rules | Every unseen hazard or wrong estimate is detected |
| Command gate | Is the paired command fresh, valid, and from the required owner? | The bridge may forward that command | Zero throttle stops the car immediately |
| Lap qualification and archive | Was a whole eligible lap completed and the session normally finished? | A measured result can be retained with its evidence | Every future replay repeats its time or stays collision-free |

The checks intentionally overlap. A route passing the planner’s body test does not bypass the runtime body test, because the actual car may be displaced from the planned route. Similarly, a clean lap is stronger evidence than a predicted time, but remains evidence about that completed session.

Some failures reject just one observation or proposed path. Some temporarily request coasting. Others latch a stop. The exact response matters: “a check failed” does not always mean the process exits, and the frozen runtime has known persistent unhealthy states described in section 26.7.

### 2.6 A practical guide to reading the matrices

The equation notes below now include **What the objects store and how they combine**. These explain the contents and the intermediate results, rather than only naming a matrix “the Jacobian” or “the covariance.” A size such as $3\times2$ means three rows and two columns. These are sizes of numerical objects, not physical dimensions of the car.

**Start with rows and columns.** A scalar is one number. A column vector is a list of numbers arranged vertically. A matrix is a rectangular table. A position vector might store $[x,y]^\mathsf{T}$; a pose-error vector might store $[\Delta x,\Delta y,\Delta\psi]^\mathsf{T}$. The order matters: swapping position and angle entries without changing the accompanying matrices would apply the wrong rules to the wrong quantities.

**A matrix is often a recipe, not a list of measurements.** A rotation matrix stores coefficients for changing coordinate axes. A Jacobian stores sensitivities: “how much does output row i change when input column j changes slightly?” A covariance matrix stores uncertainty and links between errors. A weighting matrix says how much influence each error should have. All are tables of numbers, but they do different jobs.

**Matrix times vector means one weighted sum per output row.** Suppose an illustrative matrix has rows $[2,1]$ and $[-1,3]$, and the input vector contains $[4,5]^\mathsf{T}$. The first output is $2(4)+1(5)=13$; the second is $-1(4)+3(5)=11$. The output vector is $[13,11]^\mathsf{T}$. Each row consumes the whole input list and produces one answer. These example numbers demonstrate arithmetic only; they are not controller parameters.

**Matrix times matrix composes recipes.** In $AB$, each entry $(i,j)$ is the sum of row i of A multiplied against column j of B: $(AB)_{ij}=\sum_k A_{ik}B_{kj}$. If A has size $r\times s$ and B has size $s\times t$, the answer has size $r\times t$. The shared size s is the list being summed over. For an input vector v, $A(Bv)$ means B acts first and A acts next. You can regroup a valid product, but generally cannot swap its factors: $AB$ and $BA$ do different things and may not even both exist.

**A transpose changes which direction a table is read.** For a column vector, transpose makes a row. A row times a matching column is a dot product, one number: $[a,b][c,d]^\mathsf{T}=ac+bd$. A column times a row is an outer product, a whole table: its rows are $[ac,ad]$ and $[bc,bd]$. The same input numbers can therefore produce a scalar or a matrix depending on their arrangement. For a Jacobian, the transpose often collects many output-error contributions back into one entry per adjustable input; it is not generally an inverse.

**An inverse undoes an invertible recipe.** The identity matrix I has ones on its diagonal and zeros elsewhere, so Iv leaves v unchanged. An inverse satisfies $A^{-1}A=I$. In numerical code, an expression such as $H^{-1}b$ is often evaluated by solving $Hx=b$, rather than explicitly constructing every entry of the inverse. If H is singular or poorly supported, that operation is not automatically trustworthy. The scan-geometry and numerical checks below address that issue.

**A covariance table describes a cloud of possible errors.** For a pose ordered x, y, yaw, its three rows are $[P_{xx},P_{xy},P_{x\psi}]$, $[P_{yx},P_{yy},P_{y\psi}]$, and $[P_{\psi x},P_{\psi y},P_{\psi\psi}]$. The diagonal stores variances, which are squared standard deviations. Off-diagonal entries describe how two errors tend to vary together. A positive x/y covariance means positive x error tends to accompany positive y error; a negative one means they tend to move oppositely. Zero covariance does not in general prove independence. Covariance is not a table of position estimates and is not a worst-case error bound.

**Why does a covariance transformation have a matrix on both sides?** If output error is approximately A times input error, output covariance is $APA^\mathsf{T}$. Entry $(i,j)$ is $\sum_{a,b}A_{ia}P_{ab}A_{jb}$: combine the input-error links for output i and output j. The left factor changes one side of each error pairing; the transpose changes the other. It is not “move the estimate, then move it back.” For one scalar, doubling an uncertain quantity multiplies its variance by four: $2P(2)=4P$. The matrix version extends that idea to several quantities and their linked errors.

**Same letter, different local meaning.** R can mean a rotation matrix in geometry or measurement covariance in the EKF. H can mean a scan-fit normal matrix, a measurement Jacobian, or an optimization quadratic matrix. B can be a scalar helper in a motion formula or a spline interpolation matrix. Read each equation's local description. A “normal matrix” from least squares is also different from a wall “normal,” which is a perpendicular direction vector.

Unless stated otherwise, vectors below are columns. Matrix shapes in the notes describe the mathematical operation, even when NumPy stores a vector as a one-dimensional array or batches many operations into a higher-dimensional array. Transform matrices are an equivalent way to understand pose composition; the custom code can store the pose as translation plus yaw rather than literally storing a $3\times3$ matrix.

## 3. The architecture and the three different jobs called localization

**The idea in everyday terms:** Imagine three people working on the same journey: one counts recent steps, one draws the map, and one finds your current place on a finished map. Those are odometry, mapping SLAM, and racing localization. Their answers serve different purposes. The diagram follows information through these jobs; an arrow means information is used, rather than that the two boxes do identical work.

~~~mermaid
flowchart TD
    U["Unity sensor packets"] --> B["Bridge: timestamp, publish sensors, gate commands"]
    B --> O["Local sensor odometry: LiDAR + encoders + gyro"]
    O --> E["EKF: odom-frame estimate"]
    E --> S["Mapping only: SLAM Toolbox"]
    B --> S
    S --> M["Saved occupancy map"]
    M --> C["Corridor + feasible seed"]
    C --> P["Minimum-time optimization + dense validation"]
    P --> R["Frozen geometric route + speed envelope"]
    O --> L["Racing: scan-to-frozen-map localization"]
    M --> L
    L --> T["Timestamped rear-axle pose propagated to now"]
    B --> T
    R --> F["Projection + feedforward pure pursuit"]
    T --> F
    R --> V["Runtime speed supervision + measured-speed PI"]
    T --> V
    F --> V
    F --> G["Body, obstacle, freshness and command checks"]
    V --> G
    G --> B
    B --> A["Unity steering + throttle"]
    A --> U
~~~

There are three distinct estimation processes:

1. **Local odometry:** match recent observations to estimate motion over short intervals.
2. **SLAM during mapping:** estimate a consistent map and the historical poses that generated it.
3. **Frozen-map localization during racing:** estimate the current pose against an already saved map.

SLAM is not continually redrawing the track during this record's race. Keeping the racing map fixed prevents the planned route and its obstacle constraints from changing underneath the controller.

The node called <code>nmpc_tracker_node</code> contains multiple tracking backends and shared supervision. Its name is not evidence that the NMPC backend was active. The archived backend selection is the authoritative answer.

## 4. Sensor packets, clocks, and coordinate frames

**The idea in everyday terms:** A sensor reading needs both a time and a viewpoint. “A wall is one meter ahead” is incomplete until we know ahead of which sensor and at what moment. Coordinate frames are different sheets of graph paper attached to the track, car, and LiDAR. The calculations below translate between those sheets. Clock checks prevent an old or repeated reading from masquerading as a new observation.

### 4.1 What comes from the simulator

The bridge receives encoder positions, steering feedback, LiDAR ranges, angular velocity, lap counters/times, collision counters, and other simulator fields. Camera images, simulator world-position data, and absolute orientation fields also exist in the interface, but their availability does not imply that the racing estimator uses them.

For this record, camera-image decoding and world/wheel TF publication were disabled in the bridge. The controller does not use simulator IPS/world position as its racing pose. Simulator ground-truth values in evaluation logs are diagnostic measurements, not localization inputs.

### 4.2 Acquisition time and receipt time answer different questions

- **Acquisition/physics time:** when the simulated measurement happened.
- **Receipt/steady time:** when the process received or handled it on the host.

A measurement may be physically old despite arriving recently. Conversely, a paused simulation can have unchanged physics time while the wall-clock command watchdog must still function.

The bridge reconstructs simulation time from Unity's lap-time fields. Conceptually:

$$
t_{\mathrm{sim}}=t_{\mathrm{offset}}+t_{\mathrm{lap}}.
$$

**Every symbol:** $t_{\mathrm{sim}}$ is reconstructed simulation time in seconds; $t_{\mathrm{offset}}$ is the accumulated duration of earlier completed laps plus the initial time offset, in seconds; $t_{\mathrm{lap}}$ is elapsed time in the current Unity lap, in seconds; $+$ adds the two durations.

**Read it this way:** Read the running clock as “time in completed laps, plus time in this lap.” A stopwatch that resets at each finish-line crossing needs that accumulated offset to remain useful across laps. Rollover and reset checks distinguish an ordinary lap crossing from broken time history.

**What the objects store and how they combine:**

These are three scalars, not matrices. The offset stores elapsed time before the current lap and the lap timer stores elapsed time within it. Addition produces one total timestamp. No multiplication, coordinate change, or uncertainty calculation occurs here.

The implementation stores nanoseconds, begins at one second rather than ROS time zero, advances the offset using the previous lap duration at a rollover, and gives resets a new epoch. It rejects missing or inconsistent rollover information. Very small float-rounding reversals are clamped rather than treated as real backward time.

All sensors decoded from one accepted packet receive that packet's common physical timestamp. Repeated packets at an unchanged timestamp do not constitute new physical samples.

### 4.3 Frames: the same point can have different coordinates

The important frames are:

| Frame | Meaning | Typical owner/use |
|---|---|---|
| map | Fixed coordinates of the saved track | Planner and frozen-map localizer |
| odom | Locally continuous motion coordinates | EKF |
| roboracer_1 | Vehicle base, treated as rear axle in core geometric tracking | Sensor mounting and path tracking |
| lidar | Coordinates centered at the LiDAR | Raw scan points |
| Shared controller CoM state | Center-of-mass position used by the shared tracker interface | Converted explicitly to/from rear axle |

The map origin includes translation and yaw. Image rows and physical upward map coordinates are not interchangeable; the map loader reverses image rows appropriately.

The planar rotation used throughout is:

$$
R(\psi)=
\begin{bmatrix}
\cos\psi&-\sin\psi\\
\sin\psi&\cos\psi
\end{bmatrix},
\qquad
\mathbf{p}_A=R(\psi_{AB})\mathbf{p}_B+\mathbf{t}_{AB}.
$$

**Every symbol:** $R$ is a two-dimensional rotation matrix; $\psi$ is a rotation angle in radians; $\sin$ and $\cos$ are the sine and cosine functions; $\mathbf{p}_A$ is a point expressed in frame A, in meters; $\mathbf{p}_B$ is the same point expressed in frame B, in meters; $\psi_{AB}$ is frame B's heading relative to frame A; $\mathbf{t}_{AB}$ is frame B's origin expressed in frame A, in meters; matrix multiplication rotates the point; addition translates it.

**Read it this way:** First turn the point to match the new axes, then move it to the new origin. Imagine transferring a mark from graph paper attached to the car onto graph paper attached to the track. Rotation changes the viewpoint, not the physical location of the wall. Translation then accounts for the two origins being in different places.

**What the objects store and how they combine:**

| Object | Shape | What its entries store |
|---|---|---|
| $\mathbf p_B$ | $2\times1$ | The point's x and y coordinates in B |
| $R(\psi_{AB})$ | $2\times2$ | Coefficients converting B-axis components into A-axis components |
| $\mathbf t_{AB}$ | $2\times1$ | B's origin expressed in A coordinates |
| $\mathbf p_A$ | $2\times1$ | The final x and y coordinates in A |

The first row of R computes $\cos\psi\,x_B-\sin\psi\,y_B$; the second computes $\sin\psi\,x_B+\cos\psi\,y_B$. Thus R times the point produces the point's displacement from B's origin, now using A's axis directions. Adding t places that displacement at the correct origin. At a 90-degree rotation and zero translation, $[1,0]^\mathsf T$ becomes $[0,1]^\mathsf T$: one meter along B's forward axis points along A's positive y axis. The columns of R are B's two unit axes expressed in A.

For example, a LiDAR return one meter ahead of the sensor is not necessarily one meter ahead of the rear axle. The sensor mounting offset is about 0.2733 m forward of the rear axle in this implementation.

### 4.4 Rigid-transform composition

The helper code represents a planar pose by two coordinates and a yaw:

$$
(\mathbf{t}_a,\psi_a)\circ(\mathbf{t}_b,\psi_b)
=\left(\mathbf{t}_a+R(\psi_a)\mathbf{t}_b,\ \psi_a+\psi_b\right).
$$

**Every symbol:** $\mathbf{t}_a$ and $\mathbf{t}_b$ are two-dimensional translations in meters; $\psi_a$ and $\psi_b$ are yaw angles in radians; $\circ$ means compose two rigid transformations in the shown order; $R(\psi_a)$ is the planar sine/cosine rotation by $\psi_a$; the ordered pair on the right is the resulting translation and yaw; multiplication rotates the second translation into the first transformation's coordinates.

**Read it this way:** Chain two directions by expressing the second movement in the first movement’s axes before adding it. “Go forward one meter” means something different after a quarter turn. That is why simply adding the two translation vectors without rotating one would produce the wrong destination.

**What the objects store and how they combine:**

Both translations are $2\times1$ vectors storing x/y offsets; both angles are scalars. The $2\times2$ rotation stores how the first pose's axes face. Compute $R(\psi_a)\mathbf t_b$ first: its two rows convert the second translation into the first translation's coordinate directions. Add $\mathbf t_a$ to obtain the final translation. Separately add the yaw angles to obtain the final heading. This is composition of two poses, not entry-by-entry multiplication of two coordinate lists.

Removing the LiDAR lever arm uses transform conjugation:

$$
T_{\mathrm{body}}=T_{\mathrm{mount}}\,T_{\mathrm{lidar}}\,T_{\mathrm{mount}}^{-1}.
$$

**Every symbol:** $T_{\mathrm{body}}$ is the vehicle-base motion transform; $T_{\mathrm{mount}}$ is the fixed transform from vehicle base to LiDAR mounting coordinates; $T_{\mathrm{lidar}}$ is motion measured in the LiDAR frame; the superscript $-1$ means inverse rigid transform; juxtaposition means ordered transform composition, not multiplication of distances.

**Read it this way:** Convert the motion to the viewpoint of the rear axle. A flashlight held at arm’s length sweeps sideways when you rotate, even if your feet stay put. The LiDAR has the same lever-arm effect. The mounting transform removes that sensor-placement contribution from the inferred vehicle motion.

**What the objects store and how they combine:**

A planar transform T can be pictured as a $3\times3$ table with rows $[\cos\psi,-\sin\psi,t_x]$, $[\sin\psi,\cos\psi,t_y]$, and $[0,0,1]$. It contains rotation in its upper-left block and translation in its last column. Applied to a point stored as $[x,y,1]^\mathsf T$, it rotates and translates the point; the extra 1 is bookkeeping, not a third spatial coordinate.

In this product, all three factors have that transform shape. Working from the right on a point, first apply $T_{\mathrm{mount}}^{-1}$ to express it in the sensor coordinates, then apply the measured sensor motion, then apply $T_{\mathrm{mount}}$ to express the result in body coordinates. The product is one body-motion transform containing the combined rotation and translation. The inverse mounting translation is rotated as well as negated; it is not obtained by negating every table entry.

Why this matters: a sensor mounted ahead of the rear axle moves sideways when the car rotates. Treating that sensor motion as rear-axle motion creates a systematic turn error.

## 5. Encoder calibration and measured speed

**The idea in everyday terms:** A wheel counter is like a pedometer whose step length must be known. First turn raw counter changes into meters; then divide by elapsed time to estimate speed. Compare measurements over the same interval, as you would compare two stopwatches started together. Pairing, timing, and consistency checks keep mismatched samples from becoming apparently precise speed measurements. This record uses a fixed conversion rather than learning one while racing.

### 5.1 Raw encoders are not assumed to be meters

The code deliberately does not assume the raw encoder units are radians, wheel revolutions, or a particular gear ratio. It uses an identified or explicitly configured conversion:

$$
\Delta d=c_e\,\Delta q,\qquad
v_w=\frac{c_e\left(q(t)-q(t-\tau_w)\right)}{\tau_w}.
$$

**Every symbol:** $\Delta d$ is forward distance in meters; $c_e$ is the encoder conversion in meters per raw encoder unit; $\Delta q$ is change in average raw encoder position; $v_w$ is measured wheel-based forward speed in meters per second; $q(t)$ is average left/right encoder position at physical time $t$; $t$ is time in seconds; $\tau_w$ is the averaging window, 0.1 s here; the fraction is change in distance divided by elapsed time.

**Read it this way:** Multiply counter change by the meter conversion, then divide by the time window. For example, 10 raw units represent 0.59 m at the recorded scale; over 0.1 s that would be 5.9 m/s. This is an illustrative calculation. A smoother average is useful, but only if both endpoints of its time window are supported by real data.

**What the objects store and how they combine:**

All quantities here are scalars. Subtract the old counter position from the current one to obtain raw travel units. Multiplying by $c_e$ converts those units to meters. Dividing by $\tau_w$ converts that distance to meters per second. The multiplication changes the measurement's scale; it does not mix coordinate axes.

This record uses **0.059 m per raw unit**, even though the separate global calibration file can contain another value. Racing refinement is disabled and the archived frontend's external calibration-file path is empty.

A 0.1 s window reduces packet-to-packet jitter, but introduces averaging delay. Missing interpolation brackets must not be replaced by invented zero motion.

### 5.2 Pairing and comparing the measurements

Both wheel streams must provide new samples; the pairing code requires their timestamps to be within 0.02 s. Historical wheel positions are interpolated so comparisons use the same physical interval.

The independent scan-displacement comparison rejects a wheel measurement when:

$$
|v_w-v_s|>0.5+0.35|v_s|.
$$

**Every symbol:** $v_w$ is wheel-derived average forward speed over the comparison interval, in meters per second; $v_s$ is scan-derived average forward speed over that same interval, in meters per second; absolute-value bars mean magnitude; $0.5$ is the fixed discrepancy allowance in meters per second; $0.35$ is a dimensionless proportional allowance; $>$ means the wheel observation fails this consistency check.

**Read it this way:** Allow some fixed disagreement plus extra disagreement as scan-derived speed grows. At a scan-derived 4 m/s, the threshold is 1.9 m/s. Exceeding it rejects that wheel observation; staying below it is only one consistency test. The scan must first be able to observe forward motion independently, or it cannot serve as the referee.

**What the objects store and how they combine:**

Both speeds are scalars. Subtraction produces their disagreement; absolute value removes its sign. Multiplying scan speed magnitude by 0.35 creates the speed-dependent part of the permitted disagreement, then 0.5 adds the fixed allowance. The comparison returns a yes/no rejection decision, not an estimated speed or a matrix.

The comparison is suppressed when scan geometry cannot independently observe forward motion. Two parallel walls cannot reliably certify a forward-speed correction.

The accepted wheel twist gets uncertainty rather than being treated as exact. Its forward standard deviation is max(0.25 m/s, 0.3 times the speed magnitude), and its variance is the square of that value; unmeasured lateral/yaw components have very large uncertainty. Section 7.7 follows that covariance into the EKF.

### 5.3 How optional calibration is estimated

When explicit/frozen scale is not supplied and learning is enabled, the code collects relatively straight, forward LiDAR-motion windows, then forms:

$$
c_{\mathrm{candidate}}=\frac{\sum_i \Delta x_i}{\sum_i \Delta q_i},
\qquad
\eta=\frac{\operatorname{median}_j|c_j-\operatorname{median}_k c_k|}
{\operatorname{median}_k c_k}.
$$

**Every symbol:** $c_{\mathrm{candidate}}$ is a proposed meters-per-raw-unit conversion; $i$ indexes motion intervals within a calibration window; $\Delta x_i$ is LiDAR-estimated forward motion in meters in interval $i$; $\Delta q_i$ is average raw wheel-position change in that interval; $\sum$ means sum; $c_j$ and $c_k$ are candidate conversions from collected windows; $j$ and $k$ index those candidates; $\operatorname{median}$ is the middle value after sorting; absolute-value bars take magnitude; $\eta$ is dimensionless median relative spread.

**Read it this way:** Estimate the meter conversion by comparing total measured travel with total counter change. Then ask whether several windows agree with each other. The median is less easily pulled around by one odd window than an ordinary average. Straight-travel and minimum-data checks prevent learning a scale from motion that does not support the comparison.

**What the objects store and how they combine:**

Each $\Delta x_i$, $\Delta q_i$, and $c_j$ is a scalar; their collections are lists indexed by windows or intervals. Sum distances and raw counter changes separately, then divide the totals to get one scale candidate. For the spread statistic, find the middle candidate, take each candidate's absolute deviation from it, take the middle deviation, and divide by the middle candidate. There is no hidden matrix multiplication: the sums aggregate observations and the medians summarize consistency.

Windows need roughly 0.8–1.2 s of qualifying travel and at least 0.1 m of motion. Excess turning, lateral motion, reverse motion, missing time, or insufficient raw displacement invalidates a window. At least ten candidates are needed. A previously restored scale has stricter spread/change limits before refinement can replace it.

**Record-specific distinction:** that learning machinery exists, but the 12.1423 s race did not continuously adjust its 0.059 conversion.

## 6. Scan-to-scan odometry

**The idea in everyday terms:** Lay two transparent sketches of the walls on top of each other. Slide and rotate one until the wall outlines match. That is scan matching; its output estimates how the car moved between scans. The difficult part is recognizing when several different movements look equally convincing. The quality checks below test support, disagreement, and plausible motion, rather than trusting a visually neat overlap alone.

### 6.1 Turn polar LiDAR readings into points

For finite physical returns:

$$
\theta_i=\theta_{\min}+i\,\Delta\theta,\qquad
\mathbf{p}_i=
\begin{bmatrix}
r_i\cos\theta_i\\
r_i\sin\theta_i
\end{bmatrix}.
$$

**Every symbol:** $i$ is a retained beam index; $\theta_i$ is that beam's bearing in radians; $\theta_{\min}$ is the first bearing; $\Delta\theta$ is angular spacing between retained beams, including the stride; $r_i$ is measured range in meters; $\mathbf{p}_i$ is the resulting two-dimensional LiDAR-frame point in meters; $\cos$ and $\sin$ project range onto the two coordinate axes.

**Read it this way:** Each beam gives a length and direction, like a clock hand pointing to a wall. Sine and cosine turn that description into horizontal and vertical coordinates. Collecting those endpoints creates the wall sketch. Invalid or missing returns are discarded so they cannot draw imaginary surfaces.

**What the objects store and how they combine:**

For one beam, $r_i$, $\theta_i$, and the angle increment are scalars. Multiplying range by cosine gives its x component and multiplying by sine gives its y component. Stacking those two answers forms one $2\times1$ point vector. The index-times-increment product only chooses the beam direction. Repeating the recipe across beams makes a point cloud; it does not require a matrix product between different beams.

The conversion normally takes every third beam. Infinite no-return rays do not become artificial wall points. Returns outside physical range limits or containing nonfinite numbers are discarded.

### 6.2 What scan matching is trying to do

Imagine taking two photographs of the same walls from slightly different positions. Here the “photographs” are point clouds. The matcher searches for the translation and rotation that align the new cloud with the previous one.

It uses point-to-line residuals, not just point-to-point distances:

$$
e_i=\mathbf{n}_i^\mathsf{T}
\left(R(\psi)\mathbf{p}_i+\mathbf{t}-\mathbf{q}_i\right).
$$

**Every symbol:** $e_i$ is signed perpendicular wall-alignment error in meters for correspondence $i$; $i$ indexes matched point/wall pairs; $\mathbf{n}_i$ is the target wall's unit normal; superscript $\mathsf{T}$ transposes a vector so its product is a dot product; $R(\psi)$ rotates by trial yaw $\psi$, in radians; $\mathbf{p}_i$ is the current scan point in meters; $\mathbf{t}$ is trial translation in meters; $\mathbf{q}_i$ is the matched point on the previous scan's wall, in meters.

**Read it this way:** After moving the new sketch by a trial pose, measure how far each point sits across its matched wall. Sliding a point along the wall is less informative than moving it toward or away from the wall. The dot product with the wall normal selects precisely that across-wall disagreement.

**What the objects store and how they combine:**

R is $2\times2$, and p, t, q, and n are $2\times1$ vectors. The point vectors hold x/y positions; n holds a unit perpendicular direction, not a wall location. First Rp rotates the current point, then adding t places it at the trial location. Subtract q to obtain a two-component mismatch vector. Finally $\mathbf n^\mathsf T$ is a $1\times2$ row: multiplying it by that mismatch computes $n_x\Delta x+n_y\Delta y$, one signed across-wall error. An along-wall mismatch has zero dot product with the normal and therefore contributes no point-to-line error.

A normal points across a wall, perpendicular to its tangent. Distance along a long straight wall is poorly observable, while distance toward/away from it is observable.

Normals are estimated from neighboring points in the previous scan. Neighbor spans that are too short or cross a large discontinuity are rejected. A KD-tree makes nearest-point correspondence lookup much cheaper than comparing every pair of points.

### 6.3 Robust weighting and the small least-squares solve

Outliers receive lower weight:

$$
\omega_i=\min\!\left(1,\frac{0.025}{\max(|e_i|,10^{-9})}\right),
\quad
H=J^\mathsf{T}WJ,
\quad
\Delta\boldsymbol{\xi}=-H^{-1}J^\mathsf{T}W\mathbf{e}.
$$

**Every symbol:** $\omega_i$ is the dimensionless robust weight for correspondence $i$; $e_i$ is its perpendicular residual in meters; $0.025$ is the robust transition scale in meters; $10^{-9}$ is a small denominator floor in the residual's units; $\min$ and $\max$ select the smaller/larger argument; $J$ is the residual Jacobian with respect to the two translations and yaw; $W$ is a diagonal matrix containing the weights $\omega_i$; $H$ is the resulting three-by-three normal matrix; $\mathbf{e}$ is the residual vector; $\Delta\boldsymbol{\xi}$ is the proposed translation/yaw increment; superscript $\mathsf{T}$ means transpose and $-1$ means inverse.

**Read it this way:** Give ordinary agreements full weight and reduce the influence of unusually bad ones. Then use the table of sensitivities to choose a small slide-and-turn adjustment that reduces the combined disagreement. For example, a 0.10 m residual receives weight 0.25. This limits one bad correspondence’s influence; it does not make a mostly wrong set of correspondences reliable.

**What the objects store and how they combine:**

Let m be the number of accepted point/wall pairs in this solve.

| Object | Shape | What its rows and columns store |
|---|---|---|
| $\mathbf e$ | $m\times1$ | One current signed wall error per pair |
| J | $m\times3$ | Row i: error i's sensitivity to x shift, y shift, and yaw shift |
| W | $m\times m$ | Diagonal entry i: pair i's robust weight; all off-diagonal entries are zero |
| H | $3\times3$ | How those three adjustable directions affect the weighted fit, including coupled effects |
| $\Delta\boldsymbol\xi$ | $3\times1$ | The proposed x shift, y shift, and yaw shift |

1. $W\mathbf e$ scales each error by its weight. It does not combine errors from different pairs because W is diagonal.
2. $J^\mathsf T(W\mathbf e)$ is $3\times1$. Entry j sums $J_{ij}\omega_i e_i$ over pairs: collect all weighted error evidence about adjustment j.
3. $WJ$ scales each sensitivity row. $J^\mathsf T(WJ)$ forms H. Entry $(a,b)$ sums $\omega_iJ_{ia}J_{ib}$. A diagonal entry measures support for one adjustment direction; an off-diagonal entry measures coupling between two directions.
4. Solving $H\Delta\boldsymbol\xi=-J^\mathsf TW\mathbf e$ balances those coupled directions to propose an error-reducing increment. Multiplication by $H^{-1}$ in the written formula describes that solve; it does not say the matrix is always invertible.

H is not a table of wall points and is not itself a pose covariance. Geometry checks are needed because a direction with almost no support can make the solve unstable or underdetermined.

The weight behaves like a Huber least-squares weight: small errors retain full influence; a large isolated return has limited influence.

For a rotated point with coordinates $(a_i,b_i)$, the actual Jacobian row is:

$$
J_i=
\begin{bmatrix}
n_{x,i}&n_{y,i}&-n_{x,i}b_i+n_{y,i}a_i
\end{bmatrix}.
$$

**Every symbol:** $J_i$ is row $i$ of the point-to-line residual Jacobian; $n_{x,i}$ and $n_{y,i}$ are the two dimensionless components of the corresponding wall unit normal; $a_i$ and $b_i$ are the x and y coordinates, in meters, of the current scan point after applying the trial rotation but before translation; the first two columns describe translation sensitivity and the third describes sensitivity to yaw in radians.

**Read it this way:** The three entries answer three “what if” questions: what if we nudge the sketch horizontally, vertically, or rotate it a little? A distant point can move more under rotation than a nearby one, so the yaw entry depends on point position. Collecting these rows lets the small solve balance translation against rotation.

**What the objects store and how they combine:**

This is one $1\times3$ row of the m-by-3 table J. Its columns correspond, in order, to x translation, y translation, and yaw. Applied to a small increment $[\Delta t_x,\Delta t_y,\Delta\psi]^\mathsf T$, it predicts one scalar residual change: $n_x\Delta t_x+n_y\Delta t_y+(-n_xb+n_ya)\Delta\psi$. The third coefficient includes the point's lever arm, so a yaw change can move a distant point farther than a nearby one. These entries are sensitivities, not measured x, y, and yaw values.

### 6.4 Why degeneracy is checked explicitly

If the normal matrix has a nearly zero eigenvalue, one combination of motion variables barely affects the residual. An apparently excellent alignment score can therefore coexist with a very uncertain forward position.

The condition metric is:

$$
\chi=\frac{\lambda_{\max}}{\max(\lambda_{\min},10^{-12})}.
$$

**Every symbol:** $\chi$ is the dimensionless numerical condition metric; $\lambda_{\max}$ and $\lambda_{\min}$ are the largest and smallest eigenvalues of the three-by-three scan-matching normal matrix; $\max$ takes the larger value; $10^{-12}$ is a numerical eigenvalue floor preventing division by zero.

**Read it this way:** Compare the best-supported direction of adjustment with the least-supported one. A very large ratio warns that some motion could change a lot while barely affecting the fit. Think of a long blank hallway: shifting along it can look almost unchanged. The partial solve uses supported directions without pretending the missing direction was measured.

**What the objects store and how they combine:**

The eigenvalues are scalars extracted from the $3\times3$ H just described. They measure strength along combinations of the three adjustment directions, not necessarily along x, y, and yaw individually. The formula divides the largest strength by the smaller strength with a numerical floor. A large ratio means the table is much less informative in one combined direction. No matrix multiplication occurs in this displayed ratio.

If full observability is absent, a partial match may optimize only observable eigenmodes. Wheel/gyro initialization carries the unconstrained direction; the algorithm must not pretend LiDAR independently measured it.

A normal scan match requires at least 35 usable correspondences, sufficient overlap, limited residual, and plausible motion. Representative scan-to-scan defaults are 0.45 m correspondence radius, 0.04 m RMS residual limit, 0.4 overlap fraction, and condition limit 100,000. An individual solve increment over 0.3 m translation or 0.15 rad yaw is rejected as unstable.

### 6.5 From a finite transform to body velocity

Simply dividing x/y displacement by time is inaccurate for a rotating body. The implementation uses the planar rigid-motion logarithm:

$$
A=\frac{\sin\phi}{\phi},\quad B=\frac{1-\cos\phi}{\phi},\quad
V=\begin{bmatrix}A&-B\\B&A\end{bmatrix},\quad
\begin{bmatrix}v_x\\v_y\end{bmatrix}
=\frac{V^{-1}\mathbf{d}}{\Delta t},\quad
r=\frac{\phi}{\Delta t}.
$$

**Every symbol:** $\phi$ is the finite body yaw change in radians; $A$ and $B$ are dimensionless functions of that yaw change; $V$ is the two-by-two translation-integration matrix; $V^{-1}$ is its inverse; $\mathbf{d}$ is the two-dimensional body displacement in meters; $\Delta t$ is elapsed acquisition time in seconds; $v_x$ and $v_y$ are average body-frame longitudinal and lateral speeds in meters per second; $r$ is average yaw rate in radians per second; $\sin$ and $\cos$ are trigonometric functions. Near zero yaw, the code uses the identity matrix instead of the singular-looking ratios.

**Read it this way:** Undo the geometry of turning before converting displacement into forward and sideways speed. An arc’s endpoint is not the same as its traveled distance along the arc. The matrix accounts for that difference under the motion representation. Near straight travel, the special case avoids dividing by a yaw change that is effectively zero.

**What the objects store and how they combine:**

A and B are scalar coefficients determined by yaw change. V is a $2\times2$ table with rows $[A,-B]$ and $[B,A]$; it describes how forward/sideways motion integrated during a turn becomes endpoint displacement. The displacement d is $2\times1$, storing local x/y translation. $V^{-1}\mathbf d$ undoes that turning-related integration and produces two velocity-times-duration components. Dividing both components by $\Delta t$ gives $[v_x,v_y]^\mathsf T$. Separately dividing yaw change by duration gives scalar yaw rate. V is not a covariance or a table of sensor readings.

Accepted scan transforms accumulate into raw LiDAR odometry. Covariance propagates through the mounting transform, motion logarithm, and pose composition. Finite-difference Jacobians are used for those small three-dimensional uncertainty transformations, with small additional covariance floors.

The frontend also reports scan-based velocity averaged over 0.1 s and timestamps that average at the interval midpoint. This is a time-alignment correction, not an arbitrary smoothing delay hidden from the EKF.

For clarity, the first-order pose-covariance propagation used while accumulating motion is:

$$
P_{k+1}=F P_k F^\mathsf{T}+GQG^\mathsf{T},\quad
F=
\begin{bmatrix}
1&0&-\sin\theta\,d_x-\cos\theta\,d_y\\
0&1& \cos\theta\,d_x-\sin\theta\,d_y\\
0&0&1
\end{bmatrix},
\quad
G=
\begin{bmatrix}
\cos\theta&-\sin\theta&0\\
\sin\theta& \cos\theta&0\\
0&0&1
\end{bmatrix}.
$$

**Every symbol:** $P_k$ is the covariance of the current x/y/yaw pose; $P_{k+1}$ is covariance after the motion update; $k$ is the motion-update index; $F$ is the pose-composition Jacobian with respect to the previous pose; $G$ is its Jacobian with respect to the new local motion; $Q$ is that local motion's x/y/yaw covariance; $\theta$ is the previous pose's yaw in radians; $d_x,d_y$ are the local motion's translation components in meters; $\sin,\cos$ rotate translation; superscript $\mathsf{T}$ means transpose; zero/one entries preserve unchanged components. Covariance entries have the products of their components' units, such as square meters or meter-radians.

**Read it this way:** Carry old uncertainty through the movement, then add uncertainty from the new motion estimate. A small heading error becomes a larger position error after travel, which explains the angle-dependent entries. Covariance is an uncertainty description, not a correction command; moving it through the geometry keeps later confidence estimates consistent with the motion calculation.

**What the objects store and how they combine:**

All four covariance/Jacobian tables here are $3\times3$, with pose and motion quantities ordered x, y, yaw.

| Object | What it stores |
|---|---|
| $P_k$ | Uncertainty in the previous map/odometry-frame pose, including x/y/yaw cross-covariances |
| Q | Uncertainty in the new local motion increment |
| F | Row: updated pose component; column: previous pose component; entry: sensitivity of that output to that old component |
| G | Row: updated pose component; column: local motion component; entry: sensitivity of that output to that motion component |

F's first two diagonal ones preserve the previous position contribution. Its last column describes how old yaw error turns the new displacement in the wrong direction, creating position error. G rotates the new local translation uncertainty into the accumulated pose's axes while preserving the yaw component.

Compute $FP_kF^\mathsf T$ to carry the old uncertainty through the pose update. Compute $GQG^\mathsf T$ to express the new increment's uncertainty in the same output coordinates. Both outputs are $3\times3$ covariance tables; add corresponding entries to obtain $P_{k+1}$. For example, its x/y entry combines how the same underlying errors affect both updated coordinates. This addition is the first-order propagation used here; it treats old-pose and new-increment errors without an extra cross-covariance term between those two sources.

### 6.6 Rejection, retry, and known gap behavior

The frontend rejects invalid frame IDs, malformed encoder arrays, nonfinite values, reversed timestamps, and motion exceeding its plausibility limits. Its default scan-derived speed limit is 8 m/s and yaw-rate limit is 6 rad/s. These are measurement plausibility checks, not the GUI's 12 m/s profile ceiling.

Raw gyro rate can initialize motion matching, but gyro publication to the EKF requires recent LiDAR corroboration: a recent accepted scan within about 0.2 s and yaw-rate agreement within 0.05 rad/s. Absolute simulator orientation is deliberately marked unavailable in that validated IMU message. During matching, a gyro prior inconsistent with the previous measured turn rate is not allowed to override an independently observable fit.

A bad initial wheel/velocity guess is not automatically a bad scan. The matcher can retry from zero translation plus independently integrated gyro rotation, while keeping its quality gates.

For an ordinary rejected match, a bounded motion prior can carry uncertain motion forward rather than publishing a false zero observation. However, the frozen code has a distinct oversized-scan-gap branch: intervals above 0.25 s update the previous-scan reference, enlarge uncertainty, zero the local velocity, and return without accumulating the skipped displacement. That limitation can damage later map registration after a large hitch.

The freshness helper accepts tiny floating-point negative ages down to one microsecond, rather than misclassifying roundoff as a future sensor measurement. This does not authorize genuinely future or stale samples.

## 7. Sensor fusion with the EKF

**The idea in everyday terms:** Sensor fusion is like combining travel estimates from several imperfect instruments. Wheels help with forward motion, LiDAR with visible geometry, and a gyro with turning. The extended Kalman filter, or EKF, predicts what should happen, then adjusts toward measurements according to their uncertainty. It does not make every input true. The racing pose also has a separate path through the frozen-map localizer, explained below.

### 7.1 Why fuse sensors?

Wheel encoders are useful for short-term forward motion but can slip or be unevenly updated. LiDAR provides geometric motion but can be weak along parallel walls. A gyro measures turn rate but has its own timestamp and consistency issues.

The extended Kalman filter combines predictions and uncertain measurements. It keeps both an estimate and a covariance: “what we think” and “how uncertain we think it is.”

The configured robot_localization EKF runs in two-dimensional mode at a nominal 30 Hz, owns the odom-to-base transform, and allows lag smoothing with 0.5 s of history. The selected inputs include LiDAR odometry x/y/yaw, wheel forward twist, and corroborated gyro yaw rate. It does not fuse simulator absolute orientation or ground-truth position.

### 7.2 Prediction and correction mathematics

These are standard EKF equations explaining the third-party fusion engine; the repository configures that engine rather than implementing these matrix operations in its own Python node:

$$
\widehat{\mathbf{x}}^-_k=f(\widehat{\mathbf{x}}^+_{k-1},\Delta t),\qquad
P^-_k=F_kP^+_{k-1}F_k^\mathsf{T}+Q_k.
$$

**Every symbol:** $k$ is the current update index; $k-1$ is the previous update; $\widehat{\mathbf{x}}^-$ is the predicted state estimate before measurement correction; $\widehat{\mathbf{x}}^+$ is the corrected state estimate; $f$ is the configured nonlinear motion-prediction function; $\Delta t$ is elapsed time in seconds; $P^-$ and $P^+$ are predicted and corrected covariance matrices; $F_k$ is the Jacobian of $f$ with respect to state at this update; $Q_k$ is process-noise covariance; superscript $\mathsf{T}$ means transpose. State components carry their individual physical units.

**Read it this way:** Prediction is “where should we be now, given where we were and how we move?” The second equation also updates how uncertain that prediction is. Without a new reliable measurement, uncertainty should not simply disappear. The process-noise term represents imperfections in the assumed motion, rather than claiming the car follows its model exactly.

**What the objects store and how they combine:**

Let n be the filter state length. The vectors $\widehat{\mathbf x}^+$ and $\widehat{\mathbf x}^-$ have n entries containing estimates of position, orientation, velocity, and other configured state components. They are not uncertainty tables. The function f predicts the new state; the superscripts minus and plus label before/after measurement correction, not negative and positive values.

P, F, and Q are $n\times n$. P stores state-error variances and cross-covariances. F's row i, column j stores how predicted state component i responds to a small change in old component j. Q stores uncertainty introduced by imperfect motion prediction over the step. The product $FP^+F^\mathsf T$ maps the old error cloud through the prediction; adding Q introduces the new uncertainty. The result is the predicted uncertainty, not the predicted state itself.

The saved configuration uses 15-entry sensor-selection masks and a 225-entry process-noise table, consistent with the external filter's 15-state layout. Two-dimensional mode does not make every external-filter matrix identical to the custom $3\times3$ pose matrices in section 6. This remains a conceptual EKF formulation, not a claim that f is implemented in this repository's Python node.

$$
\mathbf{y}_k=\mathbf{z}_k-h(\widehat{\mathbf{x}}^-_k),\quad
S_k=H_kP^-_kH_k^\mathsf{T}+R_k,\quad
K_k=P^-_kH_k^\mathsf{T}S_k^{-1},\quad
\widehat{\mathbf{x}}^+_k=\widehat{\mathbf{x}}^-_k+K_k\mathbf{y}_k.
$$

**Every symbol:** $k$ is the current measurement-update index; $\mathbf{z}_k$ is the received measurement vector; $h$ predicts that measurement from state; $\widehat{\mathbf{x}}^-_k$ is the predicted state; $\mathbf{y}_k$ is the measurement innovation or prediction error; $H_k$ is the measurement-function Jacobian; $P^-_k$ is predicted state covariance; $R_k$ is measurement-noise covariance, unrelated to the rotation matrix used elsewhere; $S_k$ is innovation covariance; $K_k$ is Kalman gain; $\widehat{\mathbf{x}}^+_k$ is corrected state; superscript $\mathsf{T}$ means transpose and $-1$ means inverse.

**Read it this way:** First compare the new measurement with what the predicted state would have produced. Then use their uncertainties to decide how much to adjust. In a simple one-quantity analogy, a confident measurement pulls harder on an uncertain prediction. The full matrix version also handles linked quantities, such as a heading correction changing how position is interpreted.

**What the objects store and how they combine:**

Let n be the state length and m be the number of measurement components in this particular update; m can differ between sensors.

| Object | Shape | Contents |
|---|---|---|
| $\widehat{\mathbf x}^-$ | $n\times1$ | Predicted state values |
| z and y | $m\times1$ | Received measurements and their disagreements with predicted measurements |
| H | $m\times n$ | Row: measurement component; column: state component; sensitivity linking the two |
| P | $n\times n$ | Predicted state-error covariance |
| R | $m\times m$ | Measurement-error covariance, not a geometric rotation |
| S | $m\times m$ | Covariance of the expected measurement disagreement |
| K | $n\times m$ | How each measurement disagreement should adjust each state component |

1. $h(\widehat{\mathbf x}^-)$ predicts what the sensor would report from the predicted state. Subtracting it from z produces y, one disagreement per measured component.
2. $HP^-H^\mathsf T$ converts state uncertainty into predicted-measurement uncertainty. Adding R accounts for the sensor's own noise, producing S.
3. $P^-H^\mathsf T$ is $n\times m$ and describes links between state errors and predicted-measurement errors. Multiplying by $S^{-1}$ accounts for the scale and correlations of the expected disagreements. The result K is a correction recipe, not a covariance.
4. $K\mathbf y$ is $n\times1$. Its state entry i is $\sum_jK_{ij}y_j$: collect every relevant measurement disagreement into a correction for that state component. Add this vector to the predicted state.

For a scalar teaching example with P = 4, H = 1, and R = 1, S = 5 and K = 0.8. A +1 measurement disagreement shifts the state by +0.8. In the multivariable case, the off-diagonal links can let one measured quantity affect several state components. That is why “take the average of the sensors” is an incomplete description.

The Kalman gain is the balance between prediction uncertainty and measurement uncertainty. A large uncertainty attached to unobserved lateral wheel velocity prevents the filter from treating it as a precise measurement.

A standard numerically stable form of the covariance correction is:

$$
P^+_k=(I-K_kH_k)P^-_k(I-K_kH_k)^\mathsf{T}+K_kR_kK_k^\mathsf{T}.
$$

**Every symbol:** $k$ indexes the measurement update; $P^+_k$ is corrected state covariance; $P^-_k$ is predicted state covariance; $I$ is an identity matrix of the state dimension; $K_k$ is Kalman gain; $H_k$ is the measurement-function Jacobian; $R_k$ is measurement-noise covariance; superscript $\mathsf{T}$ means transpose. This is the standard Joseph-form EKF explanation, not a separate Python fusion algorithm added by this project.

**Read it this way:** After changing the estimate, update its uncertainty too. This expression accounts for both what the correction learned and the uncertainty still present in the measurement. It is bookkeeping for confidence, not another steering algorithm. Its numerically stable arrangement helps preserve a sensible covariance despite finite-precision arithmetic.

**What the objects store and how they combine:**

Use the same n and m as in the previous update. I is $n\times n$, K is $n\times m$, and H is $m\times n$. Therefore KH and $I-KH$ are $n\times n$. KH describes the portion of state error addressed by the measurement correction; $I-KH$ describes the old-error contribution left after that correction.

The product $(I-KH)P^-(I-KH)^\mathsf T$ propagates that remaining prior-error contribution into a new $n\times n$ covariance. The separate product $KRK^\mathsf T$ maps measurement noise through the same correction recipe K into state-error units. Adding them gives corrected covariance $P^+$. This updates confidence; it does not apply another correction to the state values. The transpose factors pair output errors on both sides, as explained in section 2.6. The standard form assumes the prior and measurement-noise sources are handled under the EKF's usual noise assumptions.

### 7.3 The subtle distinction between fusion and the racing pose

Lag smoothing can revise a recent EKF trajectory when a delayed scan arrives. Differencing an old saved EKF pose against a newly revised EKF pose can create a fictitious motion increment.

The frozen-map localizer therefore uses continuous **raw scan odometry** for its motion initialization, not differences between retrospectively revised EKF poses. The racing controller's selected map-pose mode uses timestamped accepted map poses and measured motion buffers. The EKF still exists for local fusion, TF, mapping, supervision, and fallback motion information.

This distinction is easy to miss if one assumes every node uses the filtered pose in the same way.

### 7.4 Follow the actual sensor inputs into the filter

Think of the EKF as maintaining a travel notebook. One page contains its current best estimate of position, direction, and motion. A second page records how uncertain those estimates are. Before hearing a new report, it advances the notebook using its motion model. When a report arrives, it compares the report with the predicted value and adjusts the notebook by an amount determined by their uncertainties.

The EKF does **not** receive the entire raw LiDAR scan and decide which laser beam to trust. The custom frontend first converts sensors into measurements the EKF understands. The [frozen EKF configuration](saved_profiles/track_2_12p1423s_20261029T041753Z/parameters/ekf_parameters.yaml) selects these inputs:

| Physical source | Processing before the EKF | Configured input topic | Quantities selected for fusion |
|---|---|---|---|
| LiDAR ranges | Scan-to-scan wall matching, sensor-to-body conversion, accumulation of pose and its covariance | `/local_odometry/lidar_odometry` (`nav_msgs/Odometry`) | Local-odometry X position, Y position, and yaw |
| Left and right wheel encoders | Time pairing, fixed 0.059 m/raw-unit conversion, 0.1 s speed window, plausibility and supported scan-consistency checks | `/local_odometry/wheel_twist` (`TwistWithCovarianceStamped`) | Body-forward velocity only |
| Gyroscope | Finite/frame/time checks and recent LiDAR turn-rate corroboration | `/local_odometry/imu` (`sensor_msgs/Imu`) | Yaw rate only |

Yaw is the heading angle; yaw rate is how quickly that angle changes. They are different measurements with different units. LiDAR supplies a local heading estimate, while the validated gyro supplies a rate of turning. Wheel speed is forward in the body axes, rather than the rate of change of map X regardless of heading.

The frontend also publishes `/local_odometry/lidar_twist`, but that topic is **not selected as a direct EKF input** in this profile. Likewise, a message containing a field does not establish that the filter uses it. The Boolean input masks select fields individually. The wheel message's zero lateral velocity is not fused as an exact “no sideways slip” observation. Simulator absolute position, simulator absolute orientation, cameras, and IMU linear acceleration are not selected as measured inputs here. The IMU adapter explicitly marks orientation and acceleration unavailable.

The fixed map is handled by the separate scan-to-map localizer in section 10. This EKF estimates local motion in `odom`; it does not itself match walls to that map. Its output includes fused odometry and the `odom`-to-`roboracer_1` transform. Section 7.3 explains why the record's racing controller uses accepted map poses and measured-motion propagation rather than simply treating the EKF position as the racing map pose.

### 7.5 What is actually inside the state and the prediction?

The external filter has 15 state slots, in this order:

| Slots, counting from 1 | Stored estimates | Coordinate meaning |
|---|---|---|
| 1–3 | X, Y, Z | Position in the local world/odom frame |
| 4–6 | Roll, pitch, yaw | Orientation angles |
| 7–9 | Forward, sideways, vertical velocity | Translational velocity in body axes |
| 10–12 | Roll, pitch, yaw angular velocity | Rotation rates |
| 13–15 | Forward, sideways, vertical acceleration | Translational acceleration state |

`two_d_mode: true` keeps the estimate planar. The software still uses the 15-slot layout; planar operation does not turn every internal matrix into a 3-by-3 matrix. A state slot can exist and be predicted without receiving its own direct sensor measurement. In particular, forward/sideways acceleration are model states here, not directly fused IMU acceleration measurements. The configuration and state order follow the [upstream sensor-configuration description](https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/humble-devel/doc/configuring_robot_localization.rst).

The prediction uses estimated velocity, orientation, acceleration, and elapsed time to advance the state. For intuition only, if we temporarily ignore sideways motion and acceleration, forward speed v over a short time h moves X by approximately $hv\cos\psi$ and Y by approximately $hv\sin\psi$; yaw advances by approximately $hr$. Here h is elapsed seconds, psi is heading, and r is yaw rate. These scalar products resolve body-forward travel into odom-axis distances. The full external model includes the additional state components.

The filter is “extended” because orientation makes the motion relationship nonlinear: rotating a velocity uses sine and cosine. F is the local sensitivity table used to propagate uncertainty through that nonlinear prediction. It is not a table of sensor weights.

The saved parameters do not enable command-based prediction through `use_control`. Its upstream default is false. Consequently, this EKF is not using the planned route, requested throttle, or pure-pursuit steering request as a promise of achieved motion. Measured-speed and actuator-history propagation in section 22 is another part of the stack. See the upstream [control-input parameter description](https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/humble-devel/doc/state_estimation_nodes.rst#L160).

### 7.6 P, Q, and R_z answer three different uncertainty questions

Here **R_z means measurement-noise covariance**, the same object denoted R or $R_k$ in section 7.2. Its subscript labels its association with measurement z. It does not mean a rotation about the z axis. It also does not mean the covariance of the raw measurement values over an entire changing drive: genuine vehicle motion is not sensor error.

| Table | The question it answers | Where it comes from here |
|---|---|---|
| P | How uncertain is the current state estimate, including linked errors between its components? | Maintained by prediction and correction inside the filter |
| Q | How much uncertainty should the motion prediction add because the model is imperfect? | The configured `process_noise_covariance`, with time scaling in prediction |
| R_z | How uncertain is this incoming measurement's error after its preprocessing and coordinate handling? | Covariance fields supplied by that measurement's publisher and prepared for fusion |
| S | How uncertain should the difference between this measurement and our prediction be? | Combine predicted-measurement uncertainty with R_z |
| K | How should that difference change our state estimate? | Calculated from P, the measurement-selection relationship H, and R_z |

R_z stores **variances**, not confidence percentages and not standard deviations. A speed standard deviation of 0.25 m/s corresponds to variance 0.0625 (m/s)². A yaw-rate standard deviation of 0.2 rad/s corresponds to variance 0.04 (rad/s)². Larger variance means the measurement is declared less precise. The Kalman gain K converts those uncertainty descriptions into an actual correction recipe.

P and R_z can also have off-diagonal entries. For an x/y/yaw measurement, an x/y entry describes how its position errors tend to vary together; an x/yaw entry describes linked position and heading errors. Such links matter after rotating a sensor or accumulating uncertain turns. Their units differ: x variance is m², yaw variance is rad², and x/yaw covariance is m·rad. Comparing their raw numbers as though they were percentages would be misleading.

The publisher chooses or estimates these noise descriptions. The EKF does not automatically discover the true sensor noise from one surprising reading. If a publisher claims unrealistically small covariance for a wrong measurement, the filter can trust that wrong measurement too much. R_z is a modeled description of uncertainty, not an independent certificate that the observation is accurate or unbiased.

### 7.7 Where the three measurement covariances come from

The following values come from the archived [sensor publisher](saved_profiles/track_2_12p1423s_20261029T041753Z/runtime/autodrive_roboracer/local_odometry_node.py) and [scan-matching implementation](saved_profiles/track_2_12p1423s_20261029T041753Z/runtime/autodrive_roboracer/local_odometry.py).

**Wheel forward speed.** The publisher chooses a speed-dependent standard deviation and squares it:

$$
\sigma_w=\max(0.25,0.3|v_w|),\qquad R_{z,w}=[\sigma_w^2].
$$

**Every symbol:** $v_w$ is measured wheel-forward speed in m/s; $\sigma_w$ is its assigned standard deviation in m/s; 0.25 is the minimum standard deviation in m/s; 0.3 is a dimensionless relative factor; $R_{z,w}$ is the one-component wheel-speed noise covariance before any additional planar constraints; brackets denote a 1-by-1 matrix.

**Read it this way:** The faster the wheels report motion, the less absolute precision the adapter claims. A 4 m/s wheel reading receives standard deviation 1.2 m/s and variance 1.44 (m/s)². At very low speed, standard deviation cannot fall below 0.25 m/s.

**What the objects store and how they combine:** This effective measurement has one selected component, so its covariance has one entry. Taking the maximum selects the standard deviation; squaring converts it to variance. The original ROS twist covariance is 6-by-6, ordered three linear then three angular components. The adapter initializes unmeasured components with very large variance (1,000,000) and embeds its planar block at indices 0, 1, and 5. The input mask still selects only forward velocity. An ignored field is excluded, rather than fused with a small-but-nonzero weight because of those placeholder variances.

**Gyro yaw rate.** The adapter assigns yaw-rate variance **0.04 (rad/s)²**, corresponding to standard deviation **0.2 rad/s**. It writes this at index 8 of the IMU's flattened 3-by-3 angular-velocity covariance, the z/z entry. The selected yaw-rate R_z is therefore effectively the 1-by-1 matrix `[0.04]`, before additional planar constraints.

Publishing is itself conditional: there must be an accepted LiDAR scan less than 0.2 s old and gyro turn rate must differ from the frontend's accepted LiDAR-derived yaw rate by less than 0.05 rad/s. The **0.05 agreement gate** and the **0.2 assigned standard deviation** do different jobs. The gate decides whether to send an observation; the variance states how uncertain a sent observation is. Neither is a hard bound on the true sensor error. If corroboration expires, raw gyro data may remain useful to initialize matching, but it is not automatically published as an EKF measurement.

**LiDAR x/y/yaw pose.** There is no single fixed “LiDAR noise = 0.01” setting for this input. For a full-geometry scan match, its increment covariance is approximately the inverse fit normal matrix times a residual-variance estimate. That variance is the larger of mean squared point-to-line residual and $(0.002\text{ m})^2$. Well-supported motion directions tend to have smaller uncertainty; weak directions tend to have larger uncertainty. Partial-geometry matches use a separate eigenmode-based construction so the unobserved mode is not falsely treated as precise.

That increment covariance is converted from LiDAR motion to rear-axle motion using a sensitivity matrix. The publisher adds a small diagonal increment floor `[2e-6, 2e-6, 1e-7]` in the corresponding x/y/yaw covariance units, then accumulates the pose covariance using the propagation in section 6.5. The resulting 3-by-3 x/y/yaw block is inserted in the ROS pose covariance at indices 0, 1, and 5. This includes possible off-diagonal terms; it is not simply three unrelated fixed error bars.

From the EKF's perspective, the selected pose covariance describes uncertainty of the **accumulated odometry pose** being reported. It is not just the residual of the newest scan. Uncertainty carried from earlier movement still matters. A numerical R_z for a particular scan must be read from that scan's published message; the YAML alone cannot tell us every value used during the lap.

### 7.8 How H chooses what can be compared

Comparing an x position directly with a wheel speed makes no sense. H extracts the part of the predicted state that the incoming measurement describes. A compact teaching state makes the selection visible:

$$
\mathbf x_{\mathrm{small}}=[X,Y,\psi,v,r]^\mathsf T,\qquad
H_L=\begin{bmatrix}1&0&0&0&0\\0&1&0&0&0\\0&0&1&0&0\end{bmatrix},\quad
H_w=\begin{bmatrix}0&0&0&1&0\end{bmatrix},\quad
H_g=\begin{bmatrix}0&0&0&0&1\end{bmatrix}.
$$

**Every symbol:** $\mathbf x_{\mathrm{small}}$ is an illustrative five-component column state, not the actual 15-component layout; X/Y are odom position in meters, psi is yaw in radians, v is forward speed in m/s, and r is yaw rate in rad/s; $H_L$, $H_w$, and $H_g$ select LiDAR pose, wheel speed, and gyro yaw rate respectively; zeros and ones are selection coefficients.

**Read it this way:** Each sensor compares its report with the matching line of the notebook. LiDAR compares three quantities; wheels compare speed; the gyro compares turn rate. No measurement is averaged directly with a different physical quantity.

**What the objects store and how they combine:** $H_L$ is 3-by-5 and returns the first three state components as a 3-by-1 predicted LiDAR measurement. $H_w$ and $H_g$ are each 1-by-5 and return one scalar state component. For instance, multiplying $H_w$ by the state gives $0X+0Y+0\psi+1v+0r=v$. In the actual 15-state layout, the corresponding selection columns are 1/2/6 for LiDAR, 7 for wheel-forward speed, and 12 for gyro yaw rate, counting from one. ROS coordinate preparation happens before this comparison. The external filter's 2-D handling can also add constrained zero out-of-plane variables, so these are the physical-sensor selections rather than a claim that every actual update has exactly these compact dimensions.

The wheel input does not directly measure X or Y, but it can still correct them indirectly. If P says forward-speed error and position error are linked, the speed innovation contributes to position correction through K. Likewise, a heading observation can influence velocity or other state estimates through their cross-covariances. “Not directly measured” does not mean “can never change during this update.”

### 7.9 Why R_z changes the weight: a complete scalar example

Temporarily consider only forward speed, with H = 1. This makes the same Kalman equations readable without a large matrix:

$$
K=\frac{P^-}{P^-+R_z},\qquad
\widehat v^+=\widehat v^-+K(z-\widehat v^-),\qquad
P^+=(1-K)P^-.
$$

**Every symbol:** $\widehat v^-$ and $\widehat v^+$ are predicted/corrected speeds; z is one new speed measurement, all in m/s; $P^-$ and $P^+$ are predicted/corrected speed-error variances in (m/s)²; R_z is measurement-error variance in the same units; K is the scalar dimensionless gain. The covariance expression is the simplified scalar equivalent of the standard correction under the usual assumptions, not a replacement for the stable matrix implementation.

**Read it this way:** The correction is the disagreement multiplied by how much the filter should listen to it. For this scalar case, the new value is also $(1-K)\widehat v^-+Kz$. Larger measurement noise means less movement toward z; larger prediction uncertainty means more movement toward z.

**What the objects store and how they combine:** All matrices have reduced to single entries. $P^-+R_z$ is expected disagreement variance. Dividing prediction variance by that sum gives a gain between zero and one for nonnegative variances. Multiplying the speed disagreement by K gives the speed adjustment, and the last expression updates its remaining uncertainty. General matrix gain entries need not behave like simple percentage weights between zero and one.

Suppose the prediction is **3.0 m/s**, its variance is **0.25 (m/s)²**, and the wheel report is **4.0 m/s**. The actual wheel-noise rule for that report assigns R_z = **1.44 (m/s)²**. The result is:

1. Expected disagreement variance: 0.25 + 1.44 = **1.69**.
2. Gain: 0.25 / 1.69 = approximately **0.1479**.
3. Speed disagreement: 4.0 − 3.0 = **1.0 m/s**.
4. Corrected speed: 3.0 + 0.1479 × 1.0 = approximately **3.1479 m/s**.
5. Corrected variance: (1 − 0.1479) × 0.25 = approximately **0.2130 (m/s)²**.

The report pulls the estimate upward, but does not replace it. These are illustrative prior values, not an extracted telemetry event. If a hypothetical more precise sensor reported the same 4 m/s with variance 0.0625, the same prior would give gain 0.8 and corrected speed 3.8 m/s. That second covariance is **not** what this publisher assigns to a 4 m/s wheel report; it demonstrates the effect of changing declared precision.

### 7.10 How the same weighting works for a matrix

Return to the correction equations in section 7.2. Their order is useful:

1. **Predict the sensor report:** H selects the relevant predicted state components after frame preparation.
2. **Find disagreement:** subtract that predicted report from measurement z to get innovation y. Heading disagreement must wrap around the angle boundary.
3. **Predict disagreement uncertainty:** $HP^-H^\mathsf T$ gives uncertainty in the predicted sensor report; adding R_z gives S.
4. **Find how state errors are linked to that report:** $P^-H^\mathsf T$ contains the relevant state/measurement error cross-covariances.
5. **Calculate gain:** multiplication by $S^{-1}$ accounts for expected disagreement scale and correlations. It produces one correction coefficient for each state-component/measurement-component pair.
6. **Apply correction:** Ky combines the measured disagreements into one correction per state component. Add it to the predicted state, then update P.

R_z is normally a different-sized table for different input types. For the physical LiDAR pose input it contains the x/y/yaw covariance block; for forward wheel speed it effectively has one component; for gyro yaw rate it effectively has one component. The filter can process timestamped messages separately. It does not need to wait for one synchronized five-value packet or build one permanent table mixing every sensor on every update.

For an illustrative LiDAR covariance, its rows would be `[variance(X), covariance(X,Y), covariance(X,yaw)]`, `[covariance(Y,X), variance(Y), covariance(Y,yaw)]`, and `[covariance(yaw,X), covariance(yaw,Y), variance(yaw)]`. Those are **error relationships**, not the measured X/Y/yaw values. Its shape matches the three measurement components, while P still describes uncertainty in the full state.

If the off-diagonal entries matter, S inverse does more than divide every coordinate by its own variance. It accounts for combinations of disagreement that are expected to occur together. For example, if x and y errors are strongly linked, two agreeing position components are not necessarily two independent pieces of evidence. This is why a matrix formulation matters beyond a list of individual sensor weights.

### 7.11 The configured process noise Q and why it also changes sensor influence

Making R_z small is one way for a measurement to pull harder. Making the prediction less certain through Q is another. During prediction, F transports the existing uncertainty P; process noise adds uncertainty about motion the model cannot perfectly predict.

The saved `process_noise_covariance` is diagonal. Its nontrivial planar entries are:

| State quantity | Configured diagonal value |
|---|---:|
| X, Y position | 0.0001 each |
| Yaw | 0.01 |
| Forward and sideways velocity | 0.05 each |
| Yaw rate | 10.0 |
| Forward and sideways acceleration | 0.1 each |

The remaining out-of-plane entries are 0.000001 each, and the configured off-diagonal entries are zero. This describes the archived configuration, not a claim that these values are uniquely optimal.

The [upstream prediction implementation](https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/humble-devel/src/ekf.cpp#L388) adds elapsed time multiplied by this configured Q table. Thus the $Q_k$ in the general equation in section 7.2 is a **per-step addition**, while the YAML table supplies the configured coefficients used to form that addition. Over a nominal 1/30 s step, the configured yaw-rate term contributes about 0.3333 to yaw-rate variance; the forward-speed term contributes about 0.001667 to forward-speed variance. Propagation of old uncertainty contributes too, so these additions alone are not the final P or the final gain.

The comparatively large yaw-rate coefficient permits its predicted value to change substantially between observations. It is not a claim that the gyro's measurement variance is 10: the gyro supplies R_z = 0.04. Q and R_z concern different uncertainty sources. Because the state components have different units, “10 is bigger than 0.05” by itself is not a general ranking of physical accuracy across unrelated quantities.

Even with diagonal configured Q, F and the correction steps can create off-diagonal P entries. Motion couples heading, position, and speed. The filter must retain those links to let a measurement of one quantity improve estimates of another.

### 7.12 Timing, rejected inputs, and corrections to the past

The nominal 30 Hz is the rate at which the filter is configured to produce estimates. It does not mean all three sensors supply a fresh report every 1/30 s. Measurements are timestamped and incorporated according to their times. `predict_to_current_time: true` asks for prediction to the current filter time, while `smooth_lagged_data: true` and `history_length: 0.5` provide a bounded history for delayed reports. The [upstream timing description](https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/humble-devel/doc/state_estimation_nodes.rst#L203) explains that delayed measurements can cause replay from an earlier state.

Imagine receiving a good location report that describes the car 0.2 s ago. It should correct the notebook at that earlier time and then replay subsequent motion, rather than pretending that old location is the car's present location. The history is bounded; it cannot repair arbitrarily old data. This also explains why differencing an old EKF output against a newly revised one can create fictitious motion, as discussed in section 7.3.

The configured `sensor_timeout` is 0.25 s. A timeout can leave prediction without a new measurement correction; timeout does not create a zero-speed observation. An ordinary frontend scan rejection similarly does not publish a new accepted LiDAR pose. The frontend may carry its own accumulated pose forward using a motion prior with enlarged uncertainty, which affects the next accepted pose. This internal frontend prediction and the EKF's own prediction are separate calculations.

The oversized scan-gap branch has the specific limitation already described in section 6.6. Gyro fusion also depends on recent LiDAR corroboration, so losing LiDAR can remove more than one source of correction. The wheel stream may still be usable if its own checks pass. A running predictor does not imply that all state directions remain well observed, and a published estimate alone does not establish that racing supervision should permit continued motion.

### 7.13 Which checks reject data, and which merely reduce its influence?

**Before fusion**, custom code checks timestamps, frames, finite values, encoder pairing, wheel plausibility, and supported wheel/scan agreement. Scan matching checks overlap, correspondence count, residual, conditioning, and plausible motion. Gyro forwarding has the independent recent-scan/agreement requirement. Failing these checks can prevent a report from reaching the EKF.

**During fusion**, the masks select usable fields and their covariance controls influence. A large covariance generally softens a correction; it is not the same action as rejecting the measurement. A small covariance does not exempt a report from the preceding validity checks.

The external filter supports innovation-based Mahalanobis rejection: judge a disagreement relative to S rather than merely judging its absolute magnitude. However, this archived YAML does not specify finite per-sensor rejection thresholds. The documented defaults are effectively unbounded, so do not credit this profile with an additional tightly tuned EKF outlier gate. The custom frontend gates remain important. See the [upstream threshold settings](https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/humble-devel/doc/state_estimation_nodes.rst#L221).

Covariance weighting cannot reliably remove a constant encoder-scale error or a gyro bias merely by treating them as random noise. The selected state does not include explicit encoder-scale or gyro-bias states. Calibration, validity checks, other observations, and model limitations still matter.

### 7.14 Limits of the weighting model and where to inspect it

The usual Kalman derivation assumes an appropriate motion/measurement model and suitably characterized noise. This implementation's sensor paths are not perfectly independent: wheels/gyro can seed scan matching, weak-geometry motion can depend on that seed, and accepted LiDAR turn rate gates gyro forwarding. Consecutive accumulated LiDAR poses also share their history. A normal per-message covariance does not encode every cross-sensor and cross-time dependency. Fusion is therefore a practical model-based estimate, not an automatic proof of statistically exact confidence.

Repeated updates can add information, but repeatedly reusing dependent evidence as if independent can make confidence too optimistic. A larger sample count alone does not guarantee a better estimate. Likewise, averaging helps random variation more readily than a systematic calibration error. These are reasons to inspect both uncertainty numbers and the actual measurement-production chain.

To inspect a particular update, collect the measurement timestamp, selected values and covariance, predicted state and P, elapsed time/process-noise contribution, innovation, and gain. Then ask: did the measurement pass the frontend checks; does its declared uncertainty match the visible geometry and sensor behavior; is the prediction already confident; and are we comparing quantities in the same frame at the same time? The archived YAML defines the configuration but is not a complete log of every intermediate R_z, P, or K used during the race.

The primary local evidence is the [frozen EKF YAML](saved_profiles/track_2_12p1423s_20261029T041753Z/parameters/ekf_parameters.yaml), [frontend publisher](saved_profiles/track_2_12p1423s_20261029T041753Z/runtime/autodrive_roboracer/local_odometry_node.py), and [scan-fit covariance and pose accumulation](saved_profiles/track_2_12p1423s_20261029T041753Z/runtime/autodrive_roboracer/local_odometry.py). Upstream links above explain the ROS Humble implementation. The profile freezes this project's Python runtime and parameter files, not every external filter-library source revision or binary; the upstream branch is supporting implementation context rather than an assertion of a byte-for-byte archived external library.

## 8. SLAM and the original mapping pass

**The idea in everyday terms:** During mapping, the car is solving a chicken-and-egg problem: it needs a position to draw walls, but needs walls to correct its position. SLAM adjusts both together. Picture a sketchbook of places connected by notes about the travel between them. Recognizing an earlier place helps straighten out accumulated drawing errors. Loop-closure checks help avoid connecting two different places that happen to look alike.

### 8.1 What SLAM estimates

SLAM means simultaneous localization and mapping. During the initial exploration pass, both the car's trajectory and the wall map are uncertain.

The mapping stack runs SLAM Toolbox's asynchronous mapping node. Its configuration selects the Ceres solver, sparse normal Cholesky linear solving, Levenberg–Marquardt trust strategy, scan matching, and loop closure. The retained map uses 0.05 m cells. The actual mapping parameter snapshot has simulation time enabled, despite the standalone configuration file's fallback value.

SLAM Toolbox maintains scan/pose relationships and provides occupancy mapping and graph serialization. See its [upstream description](https://raw.githubusercontent.com/SteveMacenski/slam_toolbox/humble/README.md). That is different from the custom frozen-map matcher used during this record's race.

### 8.2 The pose-graph idea, conceptually

Represent selected scan poses as graph vertices and relative-motion observations as edges. Re-observing a place adds a loop-closure edge, constraining accumulated drift.

A standard pose-graph objective can be written:

$$
\min_{\{T_i\}}\ 
\sum_{(i,j)\in\mathcal{E}}
\mathbf{e}_{ij}^\mathsf{T}\Omega_{ij}\mathbf{e}_{ij},
\qquad
\mathbf{e}_{ij}=\operatorname{Log}\!\left(Z_{ij}^{-1}T_i^{-1}T_j\right).
$$

**Every symbol:** $T_i$ and $T_j$ are the unknown planar poses at vertices $i$ and $j$; $\{T_i\}$ means the collection of poses being optimized; $\mathcal{E}$ is the set of graph edges; $Z_{ij}$ is the measured relative transform between those vertices; superscript $-1$ means inverse transform; $\operatorname{Log}$ converts a small transform discrepancy to a translation/yaw error vector; $\mathbf{e}_{ij}$ is that discrepancy vector; $\Omega_{ij}$ is its information or confidence-weighting matrix; superscript $\mathsf{T}$ means transpose; the sum adds the weighted edge discrepancies; $\min$ asks for poses minimizing that total.

**Read it this way:** Imagine places as pins joined by elastic bands representing measured travel. Adjust the pins so the bands disagree as little as possible with their measurements, giving more confident relationships more influence. A loop closure adds a band back to an earlier place and can spread a drift correction around the graph. A false closure would pull the map incorrectly, which is why candidate closures need checks.

**What the objects store and how they combine:**

Each T and Z can be represented as a $3\times3$ planar rotation/translation transform. $T_i^{-1}T_j$ gives the relative pose predicted by the current two graph vertices. Applying $Z_{ij}^{-1}$ compares that predicted relationship with the measured relationship, leaving a discrepancy transform. Log converts that transform into a $3\times1$ error vector: two translation-error components and one yaw-error component under the chosen coordinate convention.

$\Omega_{ij}$ is $3\times3$. Its entries weight those error components and their coupling; it acts as an information/confidence table. First $\Omega\mathbf e$ makes a weighted $3\times1$ error vector. Then $\mathbf e^\mathsf T(\Omega\mathbf e)$ multiplies corresponding error and weighted-error components and adds them, producing one scalar penalty for this edge. If the weighting is diagonal, this is simply three weighted squared errors. Sum the edge penalties to obtain the graph score. This is the teaching formulation already qualified below, not an assertion about the external solver's exact internal coordinates.

This is a teaching representation of the graph problem, not a claim that the external Ceres plugin uses this exact residual-coordinate expression internally. The archived parameters establish the solver selection; the complete external library implementation is outside the custom Python stack.

### 8.3 Local scan matching versus loop closure

Adjacent scans establish local relationships. Candidate loop closures are separately gated because neighboring parallel legs of a race track can look deceptively similar. The recorded SLAM settings include a 0.75 m loop-search distance, a minimum chain size of ten, and coarse/fine response thresholds of 0.7/0.8. Ordinary correlation search uses a 0.5 m search-space dimension and 0.01 m resolution.

These are search and acceptance settings, not promises that each scan creates an independent accurate global pose. The upstream [Karto mapper implementation](https://raw.githubusercontent.com/SteveMacenski/slam_toolbox/humble/lib/karto_sdk/src/Mapper.cpp) implements this external mapping machinery.

### 8.4 The occupancy map and why unknown is blocked

The saved raster distinguishes observed free space, observed occupied space, and unknown space. The map saver writes free as 254, occupied as 0, and unknown as 205 in a grayscale image, with YAML thresholds and an origin. Those are encoding values, not three different physical materials.

For the raster loader's conventional non-negated map:

$$
p_{\mathrm{occ}}=1-\frac{I}{255}.
$$

**Every symbol:** $p_{\mathrm{occ}}$ is the occupancy-like value decoded by the raster loader; $I$ is the grayscale pixel value between 0 and 255; $255$ is the maximum eight-bit pixel value; subtraction from one makes dark pixels more occupied. This formula describes decoding the saved image, not SLAM's internal probabilistic update rule.

**Read it this way:** For ordinary pixels, darker means more occupied. But the special unknown value is handled separately: “not seen” is not the same as “seen to be empty.” This equation reads a stored map image. It does not describe how SLAM originally accumulated evidence about those cells.

**What the objects store and how they combine:**

I is one pixel's scalar intensity here, not the identity matrix from the EKF. Dividing by 255 normalizes its value; subtracting from one reverses bright/dark ordering. The output is one occupancy-like value for that pixel. Applying the recipe to an image is a separate calculation per pixel, with explicit special handling for unknown pixels.

The code explicitly reserves pixel 205 as unknown even when a threshold alone could misclassify it as free. Unknown and outside-map space are blocked for planning. Hole-filling used to identify track topology later is not permission to drive through unknown cells.

The upstream Karto occupancy machinery is available in [its source header](https://raw.githubusercontent.com/SteveMacenski/slam_toolbox/humble/lib/karto_sdk/include/karto_sdk/Karto.h). This document does not substitute a generic log-odds mapper for the external implementation.

## 9. Driving the mapping lap and handing over

**The idea in everyday terms:** Before a saved route exists, the car needs a simpler way to explore. It uses LiDAR to choose openings and test short turning arcs, much as a cautious driver chooses clear space they can actually see. Completing the mapping drive, recognizing a place in SLAM, and parking afterward are separate events with separate checks. This workflow prepared a map; it was not running alongside the record race.

This section explains the reusable mapping workflow. The 12.1423 s run reused an existing map, so none of this exploration driving happened concurrently with its racing lap.

### 9.1 Reactive exploration before a route exists

The mapping controller cannot follow a racing line that has not been computed. It follows openings in LiDAR:

1. Sanitize invalid/too-close ranges conservatively.
2. Pool small beam groups by their minimum return.
3. Inflate obstacles sideways to account for vehicle width.
4. Prefer a broad, deep, relatively forward gap.
5. Aim near the middle of a near-best plateau, using the previous target for continuity.
6. For tight turns, compare a small set of bicycle arcs with swept-body and visibility checks.
7. Use a conservative measured-speed PI loop rather than mapping at racing speed.

Obstacle inflation converts a lateral clearance to an angular neighborhood:

$$
\beta_i=\arcsin\!\left(\min\left(1,\frac{c}{r_i}\right)\right),
\qquad
w_i=\left\lceil\frac{\beta_i}{\Delta\theta}\right\rceil.
$$

**Every symbol:** $i$ indexes a beam with positive range; $r_i$ is its measured obstacle distance in meters; $c$ is desired lateral clearance in meters; $\beta_i$ is the inflation half-angle in radians; $\arcsin$ is inverse sine; $\min$ caps the sine argument at one; $\Delta\theta$ is beam angular spacing in radians; $w_i$ is the integer number of neighboring beams affected on either side; the ceiling brackets round upward. Unknown/zero ranges take a separate small blocked-neighborhood rule.

**Read it this way:** Make a nearby obstacle occupy several neighboring directions, because the car has width. Hold a pencil near your eye and it blocks a wider angle than the same pencil far away. The inverse-sine calculation expresses that geometry, and rounding upward avoids leaving a narrow artificial sliver between beams.

**What the objects store and how they combine:**

All quantities are scalars for beam i. The ratio c/r is dimensionless; its capped inverse sine becomes an angular half-width. Dividing that angle by the angle between beams gives a number of beam intervals. Rounding upward converts it to an integer count. There is no interaction matrix between beams in this formula, although the resulting count determines which neighboring beams are marked affected.

The gap scoring rule is:

$$
S_i=r_i(0.75+0.25\cos\theta_i).
$$

**Every symbol:** $S_i$ is a beam's gap score in distance-like units; $r_i$ is the inflated free range in meters at beam $i$; $\theta_i$ is its bearing in radians relative to straight ahead; $\cos$ gives the forward preference; 0.75 and 0.25 are dimensionless weights.

**Read it this way:** Reward directions with more clear distance and give a modest preference to forward travel. Straight ahead receives factor 1; a sideways direction receives 0.75. The score helps choose an opening, but cannot by itself establish that the whole car can make the turn. The inflation and arc checks provide additional protection.

**What the objects store and how they combine:**

The cosine term produces a dimensionless directional preference. Its weighted sum with 0.75 is one scalar multiplier. Multiplying that by the beam's available distance produces one score. The i subscript selects a beam; it does not make $S_i$ a covariance or a matrix entry.

Near-equal high scores are grouped; their middle beams avoid aiming at the edge of a gap. The mapping arc fallback tests thirteen normalized steering candidates, samples travel every 0.05 m up to about 2 m, and rejects arcs that cannot provide meaningful collision-free forward travel.

For constant curvature, the rear-axle arc is:

$$
x(s)=\frac{\sin(\kappa s)}{\kappa},\qquad
y(s)=\frac{1-\cos(\kappa s)}{\kappa},\qquad
\psi(s)=\kappa s.
$$

**Every symbol:** $s$ is forward arc length in meters from the starting rear axle; $\kappa$ is constant curvature in inverse meters; $x(s)$ and $y(s)$ are local rear-axle coordinates in meters; $\psi(s)$ is accumulated heading change in radians; $\sin$ and $\cos$ describe the circular arc. At zero curvature the implementation uses straight travel instead of dividing by zero.

**Read it this way:** Hold steering steady and trace the circular path the rear axle would follow. These equations draw the trial arc one small travel step at a time. The mapping controller then checks the body and visible space along that arc. Drawing a geometrically possible arc is only the proposal; clearance and visibility determine whether it is usable.

**What the objects store and how they combine:**

The inputs s and curvature are scalars. Multiplying them gives heading change along the trial arc; sine and cosine convert that angle into circular-arc displacements. Division by curvature gives the correct distance scale. The three scalar results can be collected as a pose $[x,y,\psi]^\mathsf T$, but no displayed matrix product is being used to calculate them.

The visibility check probes the leading footprint against observed ranges; it does not assume unseen space is clear.

### 9.2 Ending mapping is different from SLAM loop closure

A geometric loop detector estimates traveled distance, return to the start neighborhood, and direction. The supervisor also detects a new lap crossing relative to the lap count at mapping start. It must not confuse a nonzero inherited counter with newly completed mapping.

The workflow stops exploration after its qualified completion event, then manages coasting and map saving. Current bounded handoff code can search short low-speed arcs for a clearer stopping location: at most about 0.35 m/s, with a 3 m / 15 s positioning budget. It checks the full body against the map and uses live LiDAR checks through the mapping driver.

The geometric return detector requires departure by more than 2 m and total travel above 6 m, then a return within 0.75 m and 0.4 rad of an early anchor. Movement below 0.02 m is not accumulated as travel; a jump above 0.5 m is treated as a correction rather than ordinary traveled distance. The relative lap-counter detector also refuses to finish on a start-line crossing before more than 6 m of travel.

Traversal direction uses the signed polygon sum:

$$
A_2=\sum_{i=0}^{N-1}\left(x_i y_{i+1}-y_i x_{i+1}\right).
$$

**Every symbol:** $A_2$ is twice the signed enclosed polygon area in square meters; $N$ is the number of retained traversal points; $i$ indexes them in travel order; $x_i,y_i$ are point $i$'s planar coordinates in meters; $i+1$ wraps to point zero at the end; $\sum$ adds cross-product contributions. A negative result indicates clockwise traversal in the adopted coordinate convention; a too-small magnitude is rejected as unusable direction evidence.

**Read it this way:** Add small signed area contributions around the traveled polygon. Their combined sign tells us which way the loop was traversed, like deciding whether a drawn outline was traced clockwise or counterclockwise. A tiny enclosed area provides poor direction evidence and is rejected; ordinary return-to-start and travel checks remain separate.

**What the objects store and how they combine:**

For each neighboring point pair, multiply x from the first point by y from the second, subtract the reversed-coordinate product, then add these contributions around the loop. Each contribution and the final answer are scalars. This is a signed two-dimensional cross-product calculation written in components; it is not a covariance between x and y measurements.

The current parking search checks seventeen steering candidates over a 0.8 m horizon with about 0.025 m travel spacing. It rejects blocked bodies and trajectories that materially worsen an already marginal start, then ranks endpoint clearance, mean clearance, and a small steering-magnitude penalty. This is separate from racing-line optimization.

Historical mapping behavior should be read from that mapping session's own frozen runtime. Later parking and shutdown improvements are not retroactively credited to the earlier map capture.

A conservative stopping-distance model used in handoff reasoning is:

$$
d_{\mathrm{stop}}=v\tau+\frac{v^2}{2a_c}.
$$

**Every symbol:** $d_{\mathrm{stop}}$ is predicted coasting-stop distance in meters; $v$ is current nonnegative forward speed in meters per second; $\tau$ is assumed delay before slowing begins, in seconds; $a_c$ is positive assumed coasting-deceleration magnitude in meters per second squared; the first term covers delay travel and the second covers constant-deceleration travel.

**Read it this way:** Stopping uses distance in two chunks: travel while the response is delayed, then travel while slowing. If delay is fixed, its distance grows with speed; the slowing distance grows with speed squared. Doubling speed therefore quadruples the second term. This stack coasts at zero throttle, so the assumed deceleration must not be mistaken for an active emergency brake.

**What the objects store and how they combine:**

Speed-times-delay produces a distance. Speed squared divided by twice the positive deceleration produces another distance. Add those two scalar distances to obtain the stopping estimate. Squaring speed here describes how stopping distance scales physically; it does not create an uncertainty variance.

It is a model, not an identified guarantee of braking performance. Sending zero throttle is a coast request in this stack.

## 10. Frozen-map localization during racing

**The idea in everyday terms:** Now the map is already drawn. The car predicts its new position from recent motion, then tries to align visible walls with that fixed map. Think of putting a transparent wall sketch on a printed floor plan. A long featureless hallway can tell you how far you are from a side wall without telling you how far along the hallway you are. The checks below explicitly handle that ambiguity and require evidence before large corrections.

### 10.1 Match against walls that are already known

The racing localizer extracts contours from **observed occupied cells**. It does not treat a free-to-unknown boundary as a physical wall. It smooths those contours, estimates tangents/normals, and builds one KD-tree at startup.

Each usable scan must have a raw odometry pose with the same acquisition timestamp. A small scan queue favors fresh work; a scan older than 0.3 s at processing is skipped. The node performs at most one fit per timer callback instead of bursting through a backlog.

A predicted global sensor pose comes from the last accepted global pose plus the relative raw-odometry motion:

$$
T^{\mathrm{pred}}_k
=T^{\mathrm{map}}_{k-1}
\left(T^{\mathrm{odom}}_{k-1}\right)^{-1}
T^{\mathrm{odom}}_k.
$$

**Every symbol:** $k$ is the current scan index; $k-1$ is the preceding accepted scan; $T^{\mathrm{pred}}_k$ is the current predicted LiDAR pose in map coordinates; $T^{\mathrm{map}}_{k-1}$ is the last accepted LiDAR pose in map coordinates; $T^{\mathrm{odom}}_{k-1}$ and $T^{\mathrm{odom}}_k$ are raw LiDAR poses in local odometry coordinates at the corresponding times; superscript $-1$ means inverse transform; adjacent transforms are composed in order.

**Read it this way:** Start at the last accepted location on the map, then add the relative motion measured since that scan. It is like moving a bookmark on a printed map using a short step count. This supplies a nearby starting guess for matching. Wall-fit quality and correction checks still decide whether a new map location is accepted.

**What the objects store and how they combine:**

The three pose factors can each be understood as a $3\times3$ rotation/translation transform. Group $\left(T^{\mathrm{odom}}_{k-1}\right)^{-1}T^{\mathrm{odom}}_k$ first: this gives the current sensor pose relative to its previous accepted pose, using the odometry history. It stores the intervening translation and turn, not a covariance. Multiplying on the left by the previous map pose anchors that relative motion on the saved map. The output is one predicted current map pose. When applied to a point, the rightmost transform acts first; changing factor order changes the frame chain.

This is an initialization, not permission to accept whatever pose ICP returns.

### 10.2 The robust local fit

The static matcher uses the same point-to-line idea as local odometry, with map-wall targets. It has a 0.5 m correspondence limit, 0.05 m RMS residual gate, minimum 0.6 overlap, and at least 35 correspondences. Huber-style weighting limits individual outliers.

It refines a small three-variable translation/yaw problem. Full-geometry proposals are solved inside a translation ball of radius approximately 0.5 m and a yaw box of ±0.25 rad. The trust-region solution preserves coupling between yaw and translation; merely clipping an unconstrained vector would not solve the same subproblem.

Individual iterations are further scaled to at most about 0.15 m translation and 0.05 rad yaw. A polishing phase removes gross normal-distance outliers before recomputing quality and covariance.

### 10.3 Detecting parallel-wall ambiguity

The localizer uses diversity of wall-normal directions in addition to the full normal matrix:

$$
N=\sum_i \omega_i\mathbf{n}_i\mathbf{n}_i^\mathsf{T},
\qquad
d_n=\frac{\nu_{\min}}{\max(\nu_1+\nu_2,10^{-12})}.
$$

**Every symbol:** $N$ is a two-by-two normal-direction information matrix; $i$ indexes accepted point/wall correspondences; $\omega_i$ is a dimensionless robust weight; $\mathbf{n}_i$ is a unit wall normal; superscript $\mathsf{T}$ means transpose; $\nu_1$ and $\nu_2$ are the two eigenvalues of $N$; $\nu_{\min}$ is their smaller value; $d_n$ is dimensionless normal diversity; $\sum$ adds contributions; $\max$ imposes a denominator floor.

**Read it this way:** Ask whether the visible walls provide information in two directions or mostly one. A corner supplies differently oriented walls; a straight hallway mostly supplies side walls. The smaller eigenvalue measures the weaker direction. The two entry/exit thresholds keep the weak-geometry decision from repeatedly switching due to tiny numerical changes.

**What the objects store and how they combine:**

Each normal $\mathbf n_i$ is $2\times1$, storing the x and y components of a unit direction perpendicular to a wall. Its transpose is $1\times2$. The outer product $\mathbf n_i\mathbf n_i^\mathsf T$ is $2\times2$, with rows $[n_x^2,n_xn_y]$ and $[n_xn_y,n_y^2]$. Multiplying by $\omega_i$ scales that wall's contribution, and summing gives N.

N is a table of directional support, not a point cloud or a pose covariance. Its diagonal entries accumulate support along the coordinate axes; off-diagonal entries describe mixed direction contributions. A horizontal normal $[1,0]^\mathsf T$ adds support only to the first diagonal entry. Many parallel normals still leave the perpendicular translation weak. The two eigenvalues describe total support along the strongest and weakest combined directions. Their normalized smaller value produces the scalar diversity score.

Parallel walls produce a low-diversity normal set. Their rasterized stair steps may make a matrix look numerically full-rank, but those tiny pixel effects are not trustworthy forward-position evidence.

The entry threshold is 0.02. After entering a weak-geometry state, the exit threshold is raised to 0.05. This hysteresis prevents repeated tiny false forward corrections as the estimate flickers around the original threshold.

### 10.4 Growing uncertainty in the unobserved direction

On a long straight, the code carries forward motion from odometry and grows uncertainty in the weak mode. The longitudinal recovery-search envelope is:

$$
\rho=\min(1.5,\ 0.15+3(0.03)d_p).
$$

**Every symbol:** $\rho$ is the allowed longitudinal recovery-search radius in meters; $d_p$ is accumulated travel in meters since fully informative geometry was last accepted; $0.15$ is an initial radius in meters; $0.03$ is a dimensionless provisional distance-scale uncertainty fraction; $3$ gives a three-times-uncertainty envelope; $1.5$ is the maximum search radius in meters; $\min$ selects the smaller bound.

**Read it this way:** Let the possible forward-position error grow with distance traveled without helpful landmarks, but cap the recovery search. After 5 m of weak travel, the formula gives 0.60 m. That is an allowed search radius, not a claim that the actual error is 0.60 m. Stronger geometry and quality checks are still required before accepting a correction found there.

**What the objects store and how they combine:**

This is scalar uncertainty budgeting. Multiply traveled distance by 0.03 to obtain a distance-scale allowance, multiply by three, add the initial 0.15 m, and cap at 1.5 m. The result is a search radius. It is not a covariance matrix, and the three-times multiplier does not by itself establish a measured Gaussian confidence interval.

The weak-direction covariance gets an additional term proportional to the square of 3% of accumulated travel. The “3%” is a prior used for uncertainty budgeting, not a measurement that this particular encoder calibration is exactly 3% wrong.

If sufficiently long weak travel is followed by a failed/boundary-limited fit, the matcher can search along the weak direction in 0.05 m increments. It does not perform an unrestricted global or lateral search.

### 10.5 A low residual is not enough to accept a correction

A normal correction exceeding 0.15 m translation or 0.08 rad yaw enters additional innovation checks. Larger eligible corrections require **three distinct, mutually consistent scan fits** before the map frame moves.

The ordinary larger-correction envelope is bounded, and weak-direction recovery has separate restrictions. The longitudinal recovery fit must have high overlap, low residual, strong geometry, limited across-track/yaw change, and remain within its independently derived search radius.

Repeated processing of identical scan points does not count as three independent confirmations. A failed or unconfirmed fit is diagnostic data only.

The accepted map-to-odom correction is:

$$
T_{\mathrm{map,odom}}=
T_{\mathrm{map,lidar}}
\left(T_{\mathrm{odom,lidar}}\right)^{-1}.
$$

**Every symbol:** $T_{\mathrm{map,odom}}$ transforms odometry coordinates into map coordinates; $T_{\mathrm{map,lidar}}$ is an accepted LiDAR pose in map coordinates; $T_{\mathrm{odom,lidar}}$ is the timestamp-matched LiDAR pose in odometry coordinates; superscript $-1$ means inverse transform; adjacent transforms are composed.

**Read it this way:** Use the same timestamped sensor pose expressed on two coordinate sheets to find how those sheets line up. The resulting transform lets odometry coordinates be interpreted on the map. It is derived from an accepted fit; repeatedly broadcasting that transform does not create new observations or renew the original scan’s acquisition time.

**What the objects store and how they combine:**

Both inputs are $3\times3$ pose transforms in the equivalent matrix representation. The inverse odometry-to-LiDAR pose maps an odometry-coordinate point into LiDAR coordinates; the accepted map-to-LiDAR pose then maps that representation into map coordinates. Their product is the map-from-odometry conversion. The translation in the result depends on both input rotations and translations, so subtracting the two x/y lists alone would generally be incorrect.

The node also publishes a timestamped accepted rear-axle map pose. The selected tracker consumes that direct pose rather than blindly treating a continuously rebroadcast map-to-odom correction as a new LiDAR measurement.

## 11. Turning the map into a track corridor

**The idea in everyday terms:** Turn the free region of the map into one usable closed road. First identify the connected circuit; then draw a rough middle line and short sideways rails at points around it. The optimizer may slide route nodes along those rails. These are convenient search limits, not a complete collision test. Checks reject maps that do not match the supported single-loop layout, and later stages inspect the whole car.

### 11.1 Choose one physically connected circuit

The planner first labels connected free-space components. With a known planning start, it selects the component containing that point. Disconnected exterior observations are irrelevant; they must not be joined to widen the road.

Without a known start, the largest component must account for almost all free area, or the map is treated as ambiguous. A selected track touching the raster border is rejected because the circuit may be incompletely observed.

The selected free-space component must surround exactly one significant infield, with infield area above 0.5 square meters. Multiple major holes, an open track, and branched/multiple-loop topology are outside this extraction method's supported model.

This explains the historical “expected one significant infield” error: it is a topology check, not a speed-controller failure.

### 11.2 Build a reference approximately between the boundaries

Distance transforms form a scalar field whose zero contour lies between the inner and outer boundaries:

$$
F(\mathbf{u})=D_{\mathrm{outer}}(\mathbf{u})-D_{\mathrm{inner}}(\mathbf{u}),
\qquad F(\mathbf{u})=0.
$$

**Every symbol:** $\mathbf{u}$ is a two-dimensional raster location; $F$ is the boundary-bisector scalar field; $D_{\mathrm{outer}}$ is the distance-transform value to the outside of the filled outer region; $D_{\mathrm{inner}}$ is distance to the significant infield region; zero identifies the extracted contour; subtraction compares the two distances. These operations identify topology/reference geometry and do not change the actual free-space mask.

**Read it this way:** Compare distance to the two sides and look for places where the distances balance. Those zero-valued locations supply a rough middle contour. This is a way to build a starting reference from track geometry. It does not declare filled holes or unknown cells drivable, and it does not itself identify the fastest racing line.

**What the objects store and how they combine:**

The input $\mathbf u$ is a two-coordinate raster location. Each D lookup returns one scalar distance, and subtracting them returns one scalar F value. Here F is a distance-comparison function, not the EKF prediction Jacobian. Searching for F = 0 locates balanced distances. A whole raster of such values is a sampled field; its lookup is not multiplication of the location vector by a matrix.

The resulting closed contour is oriented using the mapped traversal's clockwise/counterclockwise direction. A periodic smoothing spline reduces raster staircase noise. Dense evaluation and cumulative chord lengths produce approximately 0.15 m-spaced reference nodes.

The node closest to the supplied start is moved to the beginning of the cyclic array. This chooses a convenient seam; it does not insert a physical break in the loop.

### 11.3 Lateral rays define the available corridor

At each reference node, the planner computes a unit normal, then samples left/right rays at one-third of a map cell until observed free space ends.

The candidate node positions are:

$$
\mathbf{p}_i=\mathbf{c}_i+\alpha_i\mathbf{n}_i,
\qquad
\mathbf{n}_i=
\begin{bmatrix}
-\sin\psi_i\\
\cos\psi_i
\end{bmatrix}.
$$

**Every symbol:** $i$ indexes a reference node; $\mathbf{p}_i$ is the candidate racing node in map meters; $\mathbf{c}_i$ is the reference-node position in map meters; $\alpha_i$ is its adjustable signed lateral offset in meters; $\mathbf{n}_i$ is its unit left normal; $\psi_i$ is the reference tangent heading in radians; $\sin$ and $\cos$ construct a direction perpendicular to that tangent.

**Read it this way:** Give each reference point a short sideways slider. Its offset says how far to move left or right along that slider. Instead of freely moving every point in two dimensions, the optimizer adjusts these one-dimensional offsets. This makes the search smaller and ties it to the extracted track corridor.

**What the objects store and how they combine:**

The reference position c, normal n, and candidate position p are $2\times1$ vectors. The offset $\alpha_i$ is a scalar. Multiplication $\alpha_i\mathbf n_i$ scales both direction components by the same signed distance; it produces a displacement, not a rotation. Adding that displacement to c gives p. The normal's entries come from the heading and describe the allowed sideways direction at this reference node.

The offset bounds are:

$$
-w_{R,i}+b+d_{\mathrm{req}}
\ \leq\ \alpha_i\ \leq\
w_{L,i}-b-d_{\mathrm{req}}.
$$

**Every symbol:** $\alpha_i$ is node $i$'s lateral offset in meters; $w_{R,i}$ and $w_{L,i}$ are measured right and left corridor widths in meters; $b$ is physical body half-width, 0.14 m; $d_{\mathrm{req}}$ is required extra sampled-point planning clearance in meters; $\leq$ imposes lower and upper bounds.

**Read it this way:** Shorten each sideways slider by the car’s half-width and the required extra clearance. What remains is the allowed rear-axle offset range at that node. A negative or empty usable range is a geometry problem, not permission to shrink the car. Between nodes, both spline bulges and rotated body corners still need independent checks.

**What the objects store and how they combine:**

Each node has scalar left/right widths, body half-width, margin, and offset. Subtract the body and clearance allowances from the available widths to obtain an allowed interval for that node's offset. The two comparisons test whether the scalar offset stays inside it. Repeating across nodes creates arrays of bounds, but no multiplication across those arrays is implied here.

These bounds protect lateral placement at the nodes, but do **not** replace whole-car checks between nodes. A spline can bulge between controls, and a front corner can hit a wall while the rear axle remains inside a corridor ray.

## 12. The periodic spline and its mathematical representation

**The idea in everyday terms:** The route is a smooth curve through movable points, rather than a chain of sharp corners. Imagine a flexible drafting strip passing through marked locations and joining smoothly back to its start. A spline provides that mathematical curve. Its internal parameter is like page numbering: useful for finding a location, but not necessarily equal to meters traveled. The lookup below converts between that label and real distance.

### 12.1 Smoothness and the lap seam

The racing path is a periodic cubic spline through the offset nodes. Cubic pieces join with continuous position, first derivative, and second derivative. The seam has the same continuity conditions as every other join.

The spline parameter initially comes from cumulative chord length, but after offsets change it is not exact physical distance. Code must distinguish spline parameter from arc length.

For a generic spline parameter:

$$
\mathbf{p}(u)=\sum_j B_j(u)\mathbf{p}_j,\quad
\mathbf{p}'(u)=\sum_j B'_j(u)\mathbf{p}_j,\quad
\mathbf{p}''(u)=\sum_j B''_j(u)\mathbf{p}_j.
$$

**Every symbol:** $u$ is the periodic spline parameter; $\mathbf{p}(u)$ is the map-frame point in meters; $j$ indexes interpolation nodes; $B_j$ is the periodic interpolation basis function for node $j$; $\mathbf{p}_j$ is that node's map position in meters; a prime means derivative with respect to $u$, not time; $\sum$ combines all node contributions.

**Read it this way:** Build each curve point by combining the influence of the marked nodes. The first derivative describes its local direction and parameter spacing; the second describes how that direction changes. “Periodic” makes the finish-to-start join part of the same smooth curve, rather than a special corner inserted at the array boundary.

**What the objects store and how they combine:**

At one u, each $B_j(u)$ is a scalar interpolation weight and each $\mathbf p_j$ is a $2\times1$ node position. Scale every node vector by its weight and add the resulting vectors to obtain the two-coordinate curve point. Derivative weights $B'_j$ and $B''_j$ instead produce the two-coordinate tangent and second derivative. They are not speeds in time.

Equivalently, arrange n node positions as an $n\times2$ table with one x/y row per node. A $1\times n$ row of weights times that table gives a $1\times2$ point row; transpose it if a column representation is desired. At several evaluation locations, stack the weight rows to form an m-by-n evaluation matrix, giving an m-by-2 table of curve positions. Cubic interpolation weights are not probabilities and need not all be positive.

### 12.2 Heading, parameter speed, and curvature

$$
\psi(u)=\operatorname{atan2}(y'(u),x'(u)),\quad
\sigma(u)=\sqrt{x'(u)^2+y'(u)^2},\quad
\kappa(u)=\frac{x'(u)y''(u)-y'(u)x''(u)}
{\left(x'(u)^2+y'(u)^2\right)^{3/2}}.
$$

**Every symbol:** $u$ is spline parameter; $x(u)$ and $y(u)$ are map coordinates in meters; primes and double primes mean first and second derivatives with respect to $u$; $\psi(u)$ is tangent heading in radians; $\operatorname{atan2}$ is the quadrant-aware inverse tangent; $\sigma(u)$ is distance traveled per unit spline parameter, not vehicle speed; $\kappa(u)$ is signed geometric curvature in inverse meters; the square root and power normalize by tangent magnitude.

**Read it this way:** These three outputs answer “which way does the curve point?”, “how much physical distance does one parameter step cover?”, and “how sharply does it bend?” The last quantity is normalized so relabeling the parameter does not change the physical bend. A nearly zero tangent makes that normalization unstable, so the evaluator rejects it.

**What the objects store and how they combine:**

The tangent components $x',y'$ and second derivatives $x'',y''$ are scalars obtained from the preceding vector evaluations. atan2 combines tangent y and x to return heading. Their squared sum gives tangent magnitude squared. The signed cross-combination $x'y''-y'x''$ measures directional bending, and dividing by tangent magnitude cubed gives curvature. Each answer is a scalar per location; no matrix inverse is hidden in these operations.

A near-zero tangent would make curvature unstable and could represent a cusp. The path evaluator rejects it.

### 12.3 Numerical arc-length lookup

The code densely evaluates at least 4000 spline intervals, accumulates short chord lengths, and interpolates between parameter and physical distance. Timing and runtime reference samples are approximately 0.04 m apart.

The relationship being approximated is:

$$
s(u)=\int_0^u \sigma(\zeta)\,d\zeta,
\qquad
\mathbf{p}_{\mathrm{arc}}(s)=\mathbf{p}(u(s)).
$$

**Every symbol:** $u$ is spline parameter; $s(u)$ is physical distance along the curve in meters from its seam; $\sigma(\zeta)$ is tangent magnitude or distance per parameter unit at integration variable $\zeta$; $d\zeta$ denotes integration over parameter; $u(s)$ is the inverse distance-to-parameter lookup; $\mathbf{p}_{\mathrm{arc}}(s)$ is position at physical progress $s$; $\mathbf{p}$ is the original spline.

**Read it this way:** Walk along the curve in tiny pieces and add their lengths. Then build a two-way index between internal curve labels and meters traveled. Think of adding mile markers to a winding road drawn on paper. Runtime lookahead and speed samples need those mile markers, rather than assuming equal parameter steps cover equal distances.

**What the objects store and how they combine:**

The tangent magnitude $\sigma$ is a scalar function. Integrating it adds physical travel length along parameter u and returns scalar s. The inverse lookup u(s) maps a scalar physical distance back to a scalar parameter label; the outer function p then returns a $2\times1$ point. Here inverse lookup means reversing a monotone distance table, not inverting a square matrix.

The implementation uses dense chord summation and interpolation rather than a symbolic integral/inverse. Reusing this lookup avoids expensive reintegration every control cycle.

## 13. Whole-car clearance and geometric validation

**The idea in everyday terms:** Checking only a dot at the rear axle would be like checking whether a shopping cart handle fits through a doorway while ignoring the cart. The validator places a rectangle representing the entire car at many positions and checks many points on it. Extra allowances account for uncertainty and the spaces between samples. It also checks turnability and the lap join. These checks apply to the modeled route and footprint, with the limitations stated below.

### 13.1 Distance to blocked space

The map precomputes a Euclidean distance transform. Interpolating it gives fast approximate distance queries for many body points at once.

The returned clearance is made more conservative:

$$
d(\mathbf{x})=\max\!\left(0,\ \widetilde{D}(\mathbf{x})-\sqrt{2}\,r_m\right).
$$

**Every symbol:** $\mathbf{x}$ is a map-frame query point in meters; $d(\mathbf{x})$ is corrected clearance in meters; $\widetilde{D}(\mathbf{x})$ is the bilinearly interpolated distance-transform value in meters; $r_m$ is map resolution, 0.05 m here; $\sqrt{2}$ is the diagonal factor for a square cell; $\max$ floors negative clearance at zero.

**Read it this way:** Look up approximate distance to blocked map space, then subtract a raster-related allowance before trusting it. A coarse pixel map does not locate every wall edge exactly. Flooring at zero avoids reporting negative clearance, and outside-map points receive zero rather than invented free space.

**What the objects store and how they combine:**

The query x is a $2\times1$ map position, and $\widetilde D(\mathbf x)$ looks up one scalar distance. Multiplying cell resolution by $\sqrt2$ gives a scalar geometric allowance. Subtract it and clamp at zero. D is a stored distance field queried at a point; writing D(x) does not mean a matrix D multiplies x.

Outside-map queries return zero. The correction accounts conservatively for blocked-cell extent and interpolation effects; it is not the physical car radius.

### 13.2 The body is a rectangle around the rear axle

The footprint spans 0.12 m behind the rear axle, 0.40 m ahead, and 0.14 m to each side.

To place a body point in the map:

$$
\mathbf{b}_{ij}=\mathbf{p}_i+R(\psi_i)\mathbf{o}_j.
$$

**Every symbol:** $i$ indexes a sampled path pose; $j$ indexes a point in the vehicle footprint; $\mathbf{b}_{ij}$ is the body point in map meters; $\mathbf{p}_i$ is the rear-axle map position in meters; $\psi_i$ is car heading in radians; $R(\psi_i)$ is the planar rotation by that heading; $\mathbf{o}_j$ is the body-frame footprint offset in meters.

**Read it this way:** Place a stencil of the whole car at each sampled rear-axle position, rotating it to match the heading. Each stencil point then gets a map-clearance query. A front corner swings sideways in a turn, so checking a rear-axle dot or width alone would miss relevant collisions.

**What the objects store and how they combine:**

The rear-axle position p and body offset o are $2\times1$ vectors; R is a $2\times2$ rotation. Each offset stores a point's forward and sideways displacement in the car's own axes. R times that offset turns it into a map-axis displacement, and adding p gives the body point's map position. Repeating over footprint points and route poses creates a table indexed by pose i and body point j; those indices select repeated calculations rather than extra matrix factors.

Dense validation samples both the interior and boundary of that rectangle. With the record's spacings, the dense body grid has 22 longitudinal positions and 13 lateral positions: **286 points per pose**.

### 13.3 Where 0.1950306196 m comes from

The required sampled-point clearance is:

$$
d_{\mathrm{req}}=
m_s+m_\ell+\frac{h_b}{\sqrt{2}}
+\frac{h_p}{2}\left(1+r_b\kappa_{\max}\right),
\qquad
r_b=\sqrt{f_b^2+b^2},\qquad
\kappa_{\max}=\frac{\tan\delta_{\max}}{L}.
$$

**Every symbol:** $d_{\mathrm{req}}$ is required clearance in meters; $m_s$ is wall safety margin, 0.06 m; $m_\ell$ is localization margin, 0.10 m; $h_b$ is footprint-point spacing, 0.025 m; $h_p$ is validation path spacing, 0.02 m; $r_b$ is the farthest-front-corner radius from the rear axle, in meters; $f_b$ is body extent ahead of the rear axle, 0.40 m; $b$ is body half-width, 0.14 m; $\kappa_{\max}$ is maximum steering-feasible curvature in inverse meters; $\delta_{\max}$ is maximum steering angle, 0.52 rad; $L$ is wheelbase, 0.33 m; $\tan$ is tangent; $\sqrt{2}$ is the footprint-cell diagonal factor.

**Read it this way:** Add four allowances: safety space, localization uncertainty, gaps between body samples, and motion between path samples. The last allowance includes corner movement caused by rotation, not just forward travel. These are extra distances measured from footprint points; the physical car width is already in the stencil and must not be counted a second time.

**What the objects store and how they combine:**

Every quantity is scalar. Compute the farthest corner's radius from the body extents, and compute steering-feasible curvature from angle and wheelbase. Their product is dimensionless and accounts for corner motion during a heading change. Multiplying that allowance by half the path spacing gives a distance. Add it to the safety, localization, and body-sampling distances to obtain one required point-clearance threshold.

The footprint-spacing term budgets space between sampled body points. The path-spacing term budgets translation and corner rotation between neighboring path samples.

The physical width is already represented by the footprint offsets. It must not be added to this body-point clearance again when interpreting the validator's minimum.

### 13.4 Dense validation is separate from optimization collocation

Search uses relatively sparse constraints for speed. Before retaining/exporting a candidate, an independent validator:

1. Probes tangent magnitude to choose a dense parameter sample count.
2. Samples at least 500 poses, usually many more.
3. Transforms the full dense body grid at each pose.
4. Queries corrected map clearance for all those body points.
5. Checks the minimum against the required clearance.
6. Checks nonadjacent path segments for self-intersection.
7. Checks peak sampled curvature against the steering limit.
8. Checks position, first-derivative, and second-derivative seam consistency.
9. Returns the worst body locations as diagnostic witnesses.

The record's 2306 poses and 286 body points imply about **659,516 body-point clearance evaluations** for one dense pass.

For geometric steering feasibility:

$$
|\kappa|\leq\frac{\tan\delta_{\max}}{L}.
$$

**Every symbol:** $\kappa$ is sampled path curvature in inverse meters; absolute-value bars take its magnitude; $\delta_{\max}$ is the allowed physical steering angle in radians; $L$ is wheelbase in meters; $\tan$ is tangent; $\leq$ requires that the curvature stay within bicycle steering geometry.

**Read it this way:** Ask whether the car can turn tightly enough for every sampled bend using its wheelbase and maximum steering angle. A route may fit between walls and still be impossible to steer around. This is a geometric turning test; steering movement rate and speed feasibility are additional tests later in the pipeline.

**What the objects store and how they combine:**

Curvature, steering angle, and wheelbase are scalars. Taking tangent of the angle and dividing by wheelbase converts an actuator-angle limit into a geometric curvature limit. Absolute value discards turn direction so the same limit applies to left and right. The result of the inequality is a pass/fail decision at each sampled location.

The record's limit is about 1.7350 per m, while the planned peak is about 1.5383 per m.

The difference between the recorded minimum and required planning clearances is only about **2.49 mm above the configured conservative allowance**. It does not mean the car body was only 2.49 mm from a physical wall: the minimum itself is approximately 0.1975 m after the map-clearance correction.

These are finite numerical checks plus designed sampling allowances, not a formal proof of all continuous-time vehicle motions. They do not include arbitrary tire slip or a wrong pose estimate.

## 14. The minimum-curvature seed

**The idea in everyday terms:** Before searching for the fastest route, find a sensible smooth one. This is the seed, like a first draft that gives later editing something workable. The optimizer makes small sideways changes that tend to reduce sharp turning while respecting boundaries and body clearance. Its local mathematical model suggests changes; rebuilding and checking the actual curve decides whether they are usable. Gentle turning alone does not determine lap time.

### 14.1 Why use a geometric seed inside a minimum-time pipeline?

Starting directly with a difficult nonlinear time problem can leave the solver with a poor or unsafe initial route. A smooth, footprint-feasible geometric seed gives later optimization a useful place to begin.

The seed search minimizes integrated squared curvature:

$$
J_\kappa=\int_0^{S}\kappa(s)^2\,ds.
$$

**Every symbol:** $J_\kappa$ is the geometric seed objective; $s$ is physical distance along the loop in meters; $S$ is total loop length in meters; $\kappa(s)$ is signed curvature in inverse meters; $ds$ is a small arc-length element; squaring penalizes either turn direction equally; the integral adds the penalty around the loop.

**Read it this way:** Add a turning penalty around the entire lap. Squaring makes left and right count equally and makes sharp bends disproportionately expensive. A curvature of 2 contributes four times as much per meter as a curvature of 1. This builds a gentle starting route; it does not account for all distance-versus-speed tradeoffs that determine the fastest lap.

**What the objects store and how they combine:**

Curvature is one scalar at each physical distance s. Squaring produces a nonnegative local penalty, then the integral adds the penalty over the loop. The output is one objective value. $J_\kappa$ here names that scalar objective; in the later derivative formulas the same notation is also used for a matrix of curvature sensitivities, whose different role is stated there.

Small integrated curvature often helps speed but is not the same objective as minimum lap time. A longer detour with smooth turns can still be slower.

The implementation can score each fully feasible seed with the actual configured speed-envelope time and retain the fastest encountered seed, even while its exploration objective remains geometric curvature.

### 14.2 Sequential quadratic programming

A complicated nonlinear problem is approximated near the current offsets by a quadratic objective and linear constraints:

$$
\min_{\Delta\boldsymbol{\alpha}}\ 
\frac12\Delta\boldsymbol{\alpha}^\mathsf{T}H\Delta\boldsymbol{\alpha}
+\mathbf{g}^\mathsf{T}\Delta\boldsymbol{\alpha},
\qquad
\mathbf{l}\leq A\Delta\boldsymbol{\alpha}\leq\mathbf{u}.
$$

**Every symbol:** $\Delta\boldsymbol{\alpha}$ is the vector of proposed lateral-offset changes in meters; $H$ is a quadratic curvature-penalty matrix with small regularization; $\mathbf{g}$ is the local objective gradient; $A$ is the matrix of linearized constraints; $\mathbf{l}$ and $\mathbf{u}$ are lower and upper constraint bounds; superscript $\mathsf{T}$ means transpose; $\frac12$ is the standard quadratic-program convention; $\min$ chooses a step minimizing the local model.

**Read it this way:** Replace the difficult nearby search with a simpler bowl-shaped score and straight-line restrictions, solve for a small adjustment, then repeat. The gradient says which way looks better and the quadratic matrix describes how the score bends. Corridor, trust-region, steering, and clearance constraints restrict the suggestion. They approximate parts of the problem, so the real curve must still be checked.

**What the objects store and how they combine:**

Let n be the number of adjustable offsets and m the number of constraint rows.

| Object | Shape | Contents |
|---|---|---|
| $\Delta\boldsymbol\alpha$ | $n\times1$ | Proposed sideways movement of each node |
| g | $n\times1$ | First-order score change per unit movement of each node |
| H | $n\times n$ | Local quadratic score coefficients, including interactions between pairs of node movements |
| A | $m\times n$ | Row: one linearized constraint; column: one node movement's effect on that constraint |
| l and u | $m\times1$ | Allowed lower and upper values for each constraint row |

First $H\Delta\boldsymbol\alpha$ is n-by-1; multiplying it by $\Delta\boldsymbol\alpha^\mathsf T$ adds paired movement contributions to give one quadratic score. The separate dot product $\mathbf g^\mathsf T\Delta\boldsymbol\alpha$ gives the linear score change. H's diagonal concerns one variable squared; its off-diagonal entries couple pairs of variables. Neither H nor g stores a route.

The product $A\Delta\boldsymbol\alpha$ returns m predicted constraint quantities, one weighted sum per row. Compare each with its matching l/u entries. A corridor row can involve one node; a body-clearance row may involve several because several node edits can influence the same body point. The current-state contributions have been absorbed into the constraint bounds as appropriate.

Constraints include corridor bounds, a limited offset trust region, steering curvature, and full-body clearance approximations.

### 14.3 Exact spline curvature sensitivities

The periodic interpolation basis makes derivatives with respect to every offset analytical.

Define two tangent components, two second derivatives, and their offset sensitivities:

$$
a=x',\ b=y',\ c=x'',\ d=y'',\quad
q=a^2+b^2,\quad n=ad-bc,\quad
\frac{\partial\kappa}{\partial\alpha_j}
=\frac{a_jd+ad_j-b_jc-bc_j}{q^{3/2}}
-\frac{3n(aa_j+bb_j)}{q^{5/2}}.
$$

**Every symbol:** primes denote derivatives of spline coordinates $x,y$ with respect to the current spline parameter; $a,b$ are tangent components; $c,d$ are second-derivative components; $q$ is squared tangent magnitude; $n$ is the signed curvature numerator; $\kappa=n/q^{3/2}$ is geometric curvature in inverse meters; $\alpha_j$ is lateral offset $j$ in meters; subscripts $a_j,b_j,c_j,d_j$ mean the partial derivatives of $a,b,c,d$ with respect to $\alpha_j$; $\partial$ denotes partial derivative; $j$ indexes a control node; powers and products apply the quotient/product rules.

**Read it this way:** Ask “if I slide node j slightly sideways, how much will the bend at this location change?” The long expression is the ordinary product-and-division rule applied to spline curvature. The helper letters keep it compact. It gives the solver a direction to try efficiently; a large finite edit still needs a rebuilt curve and validation.

**What the objects store and how they combine:**

For a fixed evaluation location and node j, every letter in this displayed expression is a scalar. The subscript j on $a_j,b_j,c_j,d_j$ means sensitivity to node j's offset, not the coordinate of node j. The first fraction describes changes in the curvature numerator; the second accounts for the changing tangent-based denominator. Evaluating this for every sample i and every node j fills a curvature Jacobian with rows = curve samples and columns = adjustable offsets. Entry $(i,j)$ says how curvature at sample i responds to a small edit of node j.

The heading sensitivity used to move body points is:

$$
\frac{\partial\psi}{\partial\alpha_j}
=\frac{a b_j-b a_j}{a^2+b^2}.
$$

**Every symbol:** $\psi$ is spline tangent heading in radians; $\alpha_j$ is node $j$'s lateral offset in meters; $a$ and $b$ are spline x/y first derivatives with respect to parameter; $a_j$ and $b_j$ are their partial derivatives with respect to $\alpha_j$; $\partial$ denotes partial derivative; the denominator is squared tangent magnitude.

**Read it this way:** Ask the companion question: “how much does this node edit rotate the path’s direction here?” The answer matters because the car follows the curve’s heading, not just its position. A small rear-axle movement can rotate the front corner toward a wall. The denominator also shows why a collapsed tangent would be a numerical problem.

**What the objects store and how they combine:**

Here $a,b,a_j,b_j$ are scalars for one curve location and one node. The numerator measures the direction-changing part of the tangent edit; division by tangent magnitude squared converts it to heading sensitivity. Its output is one scalar $\partial\psi/\partial\alpha_j$. Repeating over sample locations and nodes forms a heading Jacobian: one heading output per row and one offset input per column. It stores rates of change, not a table of heading angles.

The body-clearance Jacobian includes both moving the rear axle and rotating the footprint. Ignoring the latter would miss a front-corner collision created by a heading change.

Written explicitly:

$$
\frac{\partial\mathbf{b}_k(u)}{\partial\alpha_j}
=B_j(u)\mathbf{n}_j+
R'(\psi(u))\mathbf{o}_k\frac{\partial\psi(u)}{\partial\alpha_j},
\quad
\frac{\partial d(\mathbf{b}_k)}{\partial\alpha_j}
=\nabla d(\mathbf{b}_k)^\mathsf{T}
\frac{\partial\mathbf{b}_k}{\partial\alpha_j},
\quad
R'(\psi)=
\begin{bmatrix}
-\sin\psi&-\cos\psi\\
\cos\psi&-\sin\psi
\end{bmatrix}.
$$

**Every symbol:** $u$ is spline parameter; $k$ indexes a body footprint point; $j$ indexes a lateral control node; $\mathbf{b}_k(u)$ is that body's map position in meters; $\alpha_j$ is node $j$'s offset in meters; $B_j(u)$ is its periodic spline basis weight; $\mathbf{n}_j$ is its unit lateral normal; $\psi(u)$ is path heading in radians; $R'(\psi)$ is the derivative of the planar rotation matrix with respect to yaw; $\mathbf{o}_k$ is the body-frame footprint offset in meters; $d$ is corrected map clearance in meters; $\nabla d$ is its spatial gradient; $\partial$ denotes partial derivative; superscript $\mathsf{T}$ forms the gradient dot product. The gradient is estimated by centered differences one map cell apart.

**Read it this way:** Track two effects of a node edit: moving the rear axle and rotating each body point around it. Then ask whether that combined movement goes toward or away from blocked space. The clearance gradient acts like a local arrow pointing toward increasing room. Its prediction helps build constraints, while dense clearance queries check the actual edited body positions.

**What the objects store and how they combine:**

| Object | Shape at one location | Contents |
|---|---|---|
| $B_j(u)$ | Scalar | Node j's influence on curve position at u |
| $\mathbf n_j$ | $2\times1$ | Node j's sideways movement direction |
| $R'(\psi)$ | $2\times2$ | Change of the rotation recipe per radian of yaw change |
| $\mathbf o_k$ | $2\times1$ | This footprint point's forward/sideways offset from the rear axle |
| $\partial\psi/\partial\alpha_j$ | Scalar | Heading change per unit offset edit |
| $\nabla d$ | $2\times1$ | Clearance change per meter in map x and map y |

The term $B_j\mathbf n_j$ gives the rear-axle position change per unit edit. The product $R'\mathbf o_k$ gives this body point's displacement per radian of heading change; scaling it by $\partial\psi/\partial\alpha_j$ converts it to displacement per unit offset edit. Adding the two $2\times1$ vectors gives the complete body-point sensitivity.

Finally the $1\times2$ row $\nabla d^\mathsf T$ times that $2\times1$ sensitivity gives one scalar clearance sensitivity: x-gradient times x-movement plus y-gradient times y-movement. R' is a derivative table, not a normal rotation matrix that should be used to place the body directly. Across body points, path locations, and nodes, these scalars become the clearance-constraint Jacobian.

For the geometric seed, the approximate quadratic matrices are:

$$
H=2J_\kappa^\mathsf{T}WJ_\kappa+\lambda I,\qquad
\mathbf{g}=2J_\kappa^\mathsf{T}W\boldsymbol{\kappa},\qquad
W_{ii}=\sigma_i\Delta u.
$$

**Every symbol:** $H$ is the seed QP's quadratic matrix; $\mathbf{g}$ is its gradient; $J_\kappa$ is curvature sensitivity to all lateral offsets; $\boldsymbol{\kappa}$ is the current vector of sampled curvatures; $W$ is a diagonal integration-weight matrix; $W_{ii}$ is its entry for sample $i$; $\sigma_i$ is tangent magnitude at sample $i$, converting parameter distance to arc distance; $\Delta u$ is parameter sample spacing; $\lambda$ is a small positive numerical regularizer; $I$ is the identity matrix; superscript $\mathsf{T}$ means transpose.

**Read it this way:** Combine the current bends and their sensitivities into the local quadratic score. Weighting by physical distance makes a long region count more than a tiny one, rather than letting arbitrary parameter spacing decide importance. The small identity addition stabilizes the numerical problem; it does not supply wall clearance or justify accepting a route without validation.

**What the objects store and how they combine:**

Let m be the curvature sample count and n the node-offset count. Here $J_\kappa$ is the $m\times n$ curvature sensitivity matrix, while $\boldsymbol\kappa$ is the $m\times1$ list of actual sampled bends. W is $m\times m$, diagonal: entry i stores the approximate physical distance represented by sample i, $\sigma_i\Delta u$. I is the n-by-n identity, and $\lambda$ is a scalar regularization strength.

In $J_\kappa^\mathsf TWJ_\kappa$, W first weights sensitivity rows by distance; the transpose then combines pairs of node sensitivities into an n-by-n quadratic table. Entry $(a,b)$ sums the distance-weighted products of how nodes a and b affect each bend. Adding $\lambda I$ adds only to the diagonal, discouraging poorly determined large steps. The factor two comes from differentiating squared error.

In $2J_\kappa^\mathsf TW\boldsymbol\kappa$, W weights the current bends, and the transpose collects their influence into one gradient entry per node. This produces n-by-1 g. H and g are the local score model passed to the QP, not a new curve or the final validation results.

### 14.4 Practical details that make the seed search usable

- The offset trust region begins at 0.08 m.
- The geometric objective is normalized by a positive scale derived from the quadratic matrix diagonal; constraints are not weakened by this normalization.
- Numerically tiny spline/clearance Jacobian entries are set to zero before sparse QP assembly.
- Sparse matrices reduce memory and solver work.
- OSQP uses polishing and explicit numerical tolerances.
- A finite time-limited or iteration-limited answer is a **proposal**, not an automatically accepted solution.
- Candidate step scales are progressively halved.
- Failed full-body points are passed back into subsequent constraints.
- Recovery steps can repair an initially excessive steering requirement privately; only a fully valid line is exported.
- If no validated line exists, the planner stops instead of treating an unsafe centerline as a fallback.

## 15. The speed envelope and the lap-time objective

**The idea in everyday terms:** Give every point on the route a speed limit, then lower those limits until the car can accelerate and slow between them. Imagine writing speed signs around a course, then walking backward from each slow corner to mark where slowing must begin. Grip, steering movement, and acceleration all matter. Because the course is a loop, the last segment must also connect to the first at a reachable speed.

### 15.1 Why path geometry and speed must be optimized together

A wide turn may be longer but permit more speed. A short tight turn may save distance but force braking earlier and delay acceleration afterward. Steering transitions can also limit speed even where curvature magnitude is moderate.

Every accepted timing candidate therefore recomputes its speed envelope. The optimizer does not assign one fixed speed to a “straight” and another to a “corner.”

### 15.2 Cornering acceleration and available grip

The basic relationship is:

$$
a_y=v^2|\kappa|,\qquad
a_{\mathrm{grip}}=\mu g\gamma,\qquad
a_{y,\max}=\min(a_{\mathrm{configured}},a_{\mathrm{grip}}).
$$

**Every symbol:** $a_y$ is lateral acceleration magnitude in meters per second squared; $v$ is forward speed in meters per second; $\kappa$ is geometric curvature in inverse meters; absolute-value bars take curvature magnitude; $a_{\mathrm{grip}}$ is the available combined-acceleration magnitude in meters per second squared; $\mu$ is modeled friction coefficient; $g$ is gravitational acceleration, 9.81 m/s²; $\gamma$ is the dimensionless grip fraction; $a_{y,\max}$ is the allowed lateral acceleration; $a_{\mathrm{configured}}$ is the separately configured cornering-acceleration cap; $\min$ selects the stricter cap.

**Read it this way:** Turning demand grows with the square of speed: taking the same bend twice as fast needs four times the sideways acceleration. The grip model supplies a total budget, while the configured lateral cap can be stricter. Taking the smaller cap ensures that a generous friction setting cannot silently override the separate cornering limit.

**What the objects store and how they combine:**

All are scalars at the location being considered. Speed squared times curvature magnitude produces lateral acceleration demand. Friction coefficient times gravity times grip fraction produces the modeled total acceleration budget. Taking the minimum of that budget and the configured lateral limit produces the allowed sideways budget. No covariance or vector norm is being computed by the speed square here.

For this record, the separate 6 m/s² lateral cap is below the approximately 11.1834 m/s² modeled friction budget. Friction and lateral acceleration are separate knobs; raising an already nonbinding one need not improve anything.

The initial cornering cap is:

$$
v_{\mathrm{corner},i}
=\sqrt{\frac{a_{y,\max}}{\max(|\kappa_i|,10^{-6})}},
\qquad
v_i\leq\min(v_{\max},v_{\mathrm{corner},i}).
$$

**Every symbol:** $i$ indexes an arc-length sample; $v_{\mathrm{corner},i}$ is its cornering speed cap in meters per second; $a_{y,\max}$ is allowed lateral acceleration in meters per second squared; $\kappa_i$ is curvature at sample $i$, in inverse meters; $10^{-6}$ is a small curvature floor in inverse meters; $v_i$ is planned speed in meters per second; $v_{\max}$ is the configured maximum speed; $\max$ and $\min$ select bounds; the square root converts acceleration/curvature to speed.

**Read it this way:** Rearrange the turning relationship into a local speed limit. With the recorded 6 m/s² lateral cap and curvature 1 per meter, the cornering cap is about 2.45 m/s. A nearly straight section gets a large cornering limit, but the overall speed cap still applies. This is a model-based limit, not a measured promise about tire behavior.

**What the objects store and how they combine:**

Each indexed item is one sample's scalar value. Divide allowed lateral acceleration by curvature magnitude with its numerical floor, then take the square root to recover speed units. Compare that result with the overall speed maximum and retain the smaller. Repeating across the route produces a vector of local caps; the formula itself treats each location separately before reachability links neighboring speeds.

An extra turn-speed cap applies where curvature magnitude is at least 0.05 per m, corresponding to radius at most 20 m. This avoids imposing a corner-only cap on an almost straight section with tiny spline noise.

### 15.3 Steering rate can limit speed

The required bicycle steering angle follows curvature:

$$
\delta(s)=\arctan(L\kappa(s)),\qquad
\frac{d\delta}{dt}=v\frac{d\delta}{ds}.
$$

**Every symbol:** $s$ is distance along the path in meters; $\delta(s)$ is physical steering angle in radians; $L$ is wheelbase in meters; $\kappa(s)$ is curvature in inverse meters; $\arctan$ is inverse tangent; $t$ is physical time in seconds; $v=ds/dt$ is forward speed in meters per second; $d/dt$ and $d/ds$ mean time and distance derivatives.

**Read it this way:** Convert how quickly the required steering changes along the road into how quickly it must change in time. Driving faster squeezes the same steering movement into less time. A route can therefore have moderate bends and still require slowing if it switches direction abruptly.

**What the objects store and how they combine:**

The first formula multiplies wheelbase by scalar curvature to obtain a dimensionless tangent-of-angle value, then uses arctangent to obtain steering angle. In the second, spatial steering change per meter times meters traveled per second gives steering change per second. This is the chain rule for derivatives, not a matrix multiplication or an extra steering state.

For a sampled segment:

$$
v_{\delta,i}
=\frac{\dot\delta_{\max}\Delta s_i}
{\max(|\delta_{i+1}-\delta_i|,10^{-12})}.
$$

**Every symbol:** $v_{\delta,i}$ is segment $i$'s steering-rate speed cap in meters per second; $\dot\delta_{\max}$ is maximum steering angular rate in radians per second; $\Delta s_i$ is segment length in meters; $\delta_i,\delta_{i+1}$ are required steering angles at its endpoints in radians; $i+1$ wraps to the first sample at the lap seam; $10^{-12}$ is a small angular-difference floor; absolute-value bars give required angle-change magnitude; $\max$ prevents division by zero.

**Read it this way:** Divide the allowed steering movement per second by the steering movement needed per meter. For example, changing 0.12 rad over 0.5 m at a 1.2 rad/s limit allows about 5 m/s under this segment calculation. If essentially no steering change is needed, the denominator floor avoids dividing by zero; other speed limits still apply.

**What the objects store and how they combine:**

The steering-angle difference and segment length are scalars. Allowed radians per second times segment meters, divided by required radians, gives meters per second. The i/i+1 indices connect neighboring sample values, not rows and columns of a matrix. The denominator floor only protects an almost-zero angle difference.

Both endpoint speeds are limited by adjacent segment caps. A mild bend with a rapid left/right steering reversal can therefore be expensive.

### 15.4 Acceleration, coasting, and the friction circle

Available grip must cover longitudinal and lateral acceleration together:

$$
a_x^2+a_y^2\leq a_{\mathrm{grip}}^2,\qquad
a_{x,\mathrm{available}}=\sqrt{\max(0,a_{\mathrm{grip}}^2-a_y^2)}.
$$

**Every symbol:** $a_x$ is longitudinal acceleration in meters per second squared; $a_y$ is lateral acceleration in the same units; $a_{\mathrm{grip}}$ is modeled total available acceleration magnitude in the same units; $a_{x,\mathrm{available}}$ is the remaining longitudinal magnitude after cornering; $\leq$ enforces the circular budget; $\max$ prevents a negative square-root argument.

**Read it this way:** Picture a shared grip budget for turning and speeding up or slowing down. Using more sideways effort leaves less forward/backward effort. The square-root expression calculates the remainder under a circular model. It is a simplified physical budget; the separate acceleration and coasting limits can impose tighter bounds.

**What the objects store and how they combine:**

Longitudinal and lateral accelerations are scalars. Their squares add as the squared length of a two-component acceleration vector. Subtract the lateral square from the total allowed square, clamp nonnegative, and take a square root to obtain the remaining longitudinal magnitude. This is a circular magnitude budget; it is not covariance propagation, despite also involving squares.

Straight-line constant-acceleration reachability gives:

$$
v_{i+1}^2\leq v_i^2+2a_+\Delta s_i,\qquad
v_i^2\leq v_{i+1}^2+2a_-\Delta s_i.
$$

**Every symbol:** $i$ indexes a segment; $v_i$ and $v_{i+1}$ are endpoint speeds in meters per second; $a_+$ is the available positive forward acceleration in meters per second squared; $a_-$ is the positive magnitude of available coasting deceleration; $\Delta s_i$ is segment distance in meters; squaring converts speed to a quantity linear in distance under constant acceleration; the second inequality enforces ability to slow before the next point.

**Read it this way:** The forward inequality asks how fast the car can reach the next point. The backward one asks how fast it may approach if it must slow to the next point’s limit. For example, reducing from 6 to 3 m/s at 1.7 m/s² needs about 7.94 m in this simple constant-deceleration calculation, before adding any response delay.

**What the objects store and how they combine:**

All terms are scalars per neighboring pair. Multiplying twice the acceleration by segment length produces a squared-speed change. Adding it to the known endpoint's squared speed gives the other endpoint's reachable upper bound. The second inequality runs the same reasoning backward for slowing. Repeated forward/backward passes couple the entire route without requiring a displayed matrix solve.

The backward pass is why braking for a turn begins **before** the turn. The car cannot arrive at a tight bend at straight-line speed and instantaneously adopt the corner speed.

### 15.5 The improved reachable-speed calculation used by minimum_time

The original profile evaluates remaining grip during iterative sequential passes. The sprint/minimum-time strategy instead solves the reachable endpoint squared speed jointly with its grip requirement, avoiding an unnecessarily conservative calculation at an endpoint speed that cannot yet be reached.

For one segment, the closed-form calculation is:

$$
U=v_{\mathrm{start}}^2,\quad
A=1+(2d k)^2,\quad
W_{\mathrm{grip}}=
\frac{U+2d\sqrt{\max(0,A G^2-(kU)^2)}}{A},
\quad
W_{\mathrm{reach}}=
\min(U+2a d,\ \max(U,W_{\mathrm{grip}})).
$$

**Every symbol:** $U$ is starting squared speed in square meters per square second; $v_{\mathrm{start}}$ is starting speed in meters per second; $d$ is segment length in meters; $k$ is the larger absolute endpoint curvature in inverse meters; $A$ is a dimensionless helper; $G$ is the combined grip-acceleration budget in meters per second squared; $W_{\mathrm{grip}}$ is the reachable endpoint squared speed imposed by simultaneous grip and travel distance; $a$ is the separate forward-acceleration or coasting-deceleration magnitude in meters per second squared, depending on pass direction; $W_{\mathrm{reach}}$ is the final reachable squared-speed bound; $\min$, $\max$, and the square root enforce the physical and numerical bounds.

**Read it this way:** Solve for a speed increase that can cover the segment and still leave enough grip at that speed for the bend. This avoids first assuming a very high endpoint speed, charging it too much cornering effort, and then using that effort to underestimate what is reachable. The final minimum also respects the separate acceleration or coasting bound.

**What the objects store and how they combine:**

U, A, G, k, d, a, and both W quantities are scalars for one segment. A here is a dimensionless helper, not a constraint matrix; W here is squared speed, not a least-squares weighting matrix. Build A from curvature-times-distance, evaluate the grip square root, and divide to obtain a reachable squared-speed candidate. Then apply the separate acceleration bound and numerical lower bound. The output is one endpoint bound; route-wide passes repeat and combine these scalar calculations.

To see where it comes from, the grip-limited case solves this equality:

$$
(W-U)^2=4d^2\left(G^2-k^2W^2\right).
$$

**Every symbol:** $W$ is candidate endpoint squared speed; $U$ is starting squared speed; $d$ is travel distance in meters; $G$ is total available acceleration magnitude; $k$ is conservative segment curvature magnitude; the left side is squared change in squared speed, and the right side combines the distance relation with remaining longitudinal grip. The units match on both sides; the admissible root is the increasing-speed root used above.

**Read it this way:** This is the balancing equation behind the previous closed-form answer. The left side describes the requested speed change; the right side describes what remaining grip over the available distance can support. Solving it finds the grip-limited endpoint. Forward and backward loop passes then propagate local limits until the whole speed plan is mutually consistent.

**What the objects store and how they combine:**

W and U are scalar squared speeds. Their difference relates to acceleration over the segment; squaring it produces the left-hand side. The right-hand side subtracts squared lateral demand from squared total grip and scales the remainder by distance squared. Solving this scalar quadratic relation gives the endpoint candidate above. It is not multiplication of the earlier W weight matrix.

The algorithm also caps both endpoints using the larger endpoint curvature. All indexing is cyclic, including the final-to-first segment.

Forward and backward updates are vectorized over the full loop. They monotonically lower squared speeds until maximum change is below $10^{-10}$, with at most twice the sample count in iterations. That number is a convergence tolerance on squared speed, not a time saving. If the improved envelope does not converge, it raises an error rather than exporting an unconverged profile.

### 15.6 Computing estimated lap time

For the final sampled curve:

$$
T_{\mathrm{est}}=
\sum_{i=0}^{N-1}
\frac{2\Delta s_i}{v_i+v_{i+1}}.
$$

**Every symbol:** $T_{\mathrm{est}}$ is estimated lap time in seconds; $N$ is the number of spatial samples; $i$ indexes segments from zero through $N-1$; $\Delta s_i$ is segment length in meters; $v_i$ and $v_{i+1}$ are endpoint speeds in meters per second, with the final endpoint wrapping to sample zero; $\sum$ adds segment times; the denominator divided by two is average endpoint speed.

**Read it this way:** Estimate each short segment’s time as distance divided by average endpoint speed, then add every segment around the lap. A longer route can win if it supports enough extra speed; a higher peak speed can lose if the rest of the lap is slow. This complete sum is the score used to judge timing improvements.

**What the objects store and how they combine:**

Each segment contributes one scalar time: twice its length divided by the sum of endpoint speeds. The summation adds those times around the loop, including the cyclic final segment. Although distances and speeds are stored in arrays in code, this expression is a sum of per-segment divisions, not the dot product of a distance vector with a speed vector.

The objective is time, not distance, peak speed, longest straight, or the count of “straight” points.

## 16. The shared lap-time SQP

**The idea in everyday terms:** Now edit route shape and speed together to reduce total travel time. The solver builds a simplified model around the current solution, suggests a small change, and checks the rebuilt result. It resembles editing a budget using a spreadsheet estimate and then recalculating the actual bill. Bounds restrict each suggestion; dense geometry and speed checks decide acceptance. A promising local score alone cannot replace the best checked route.

### 16.1 The optimization variables

The timing QP changes lateral offsets and squared speeds together. Squared speeds make acceleration constraints much easier to express.

The numerical scaling is:

$$
w_i=v_i^2,\qquad
\Delta w_i=w_i\epsilon_i.
$$

**Every symbol:** $i$ indexes a speed sample; $w_i$ is current squared speed in square meters per square second; $v_i$ is current speed in meters per second; $\Delta w_i$ is proposed change in squared speed; $\epsilon_i$ is a dimensionless relative change.

**Read it this way:** Use squared speeds because acceleration over distance is simpler in those variables. Express their proposed changes as fractions so the speed variables and meter-scale geometry variables have more manageable numerical sizes. A 10% increase in squared speed means about a 4.9% increase in speed, not 10%. Absolute physical limits still apply after this rescaling.

**What the objects store and how they combine:**

For one speed sample, w, v, and epsilon are scalars. Squaring v changes the variable being optimized. Multiplying current w by dimensionless epsilon converts a proposed relative change into an absolute squared-speed change. Collected over samples, the vectors could equivalently be related by a diagonal matrix containing the current w values; there is no mixing between sample indices in this scaling step.

Offset changes are meter-scale while squared speeds can be much larger numerically. Relative speed variables reduce that scaling mismatch in OSQP residuals.

### 16.2 What the local model approximates

For each local step, the code analytically or numerically linearizes:

- Curvature as offsets change.
- Heading as offsets change.
- Segment lengths as nodes move.
- Required steering angle and its spatial change.
- Full-body distance to blocked space.
- Lateral acceleration.
- Forward/backward squared-speed reachability.

The QP includes current corridor bounds and an offset trust region. Relative squared-speed changes are bounded to about ±25% per QP step; absolute speed bounds remain enforced too.

Segment lengths change as the curve moves. Their offset derivative is:

$$
\frac{\partial d_i}{\partial\alpha_j}
=
\frac{(\mathbf{p}_{i+1}-\mathbf{p}_i)^\mathsf{T}
\left(\frac{\partial\mathbf{p}_{i+1}}{\partial\alpha_j}
-\frac{\partial\mathbf{p}_i}{\partial\alpha_j}\right)}{d_i}.
$$

**Every symbol:** $i$ indexes a sampled segment, with cyclic next index $i+1$; $j$ indexes a lateral control node; $d_i$ is segment chord length in meters; $\mathbf{p}_i,\mathbf{p}_{i+1}$ are its map endpoints in meters; $\alpha_j$ is the lateral offset in meters; $\partial$ denotes partial derivative; superscript $\mathsf{T}$ forms a dot product. This term makes the time model aware that a geometry change can change distance as well as speed.

**Read it this way:** A sideways route edit can lengthen or shorten a segment as well as change its turn. This derivative measures the length effect. Without it, the local model might reward a faster bend while overlooking the extra distance it creates. The dot product selects the part of endpoint movement that stretches or shortens the segment.

**What the objects store and how they combine:**

Both endpoint positions are $2\times1$ vectors. Their difference is the segment displacement; its transpose is $1\times2$. The bracketed difference of endpoint sensitivities is another $2\times1$ vector, describing how that displacement changes when node j moves. Their dot product is one scalar that keeps the part of the edit aligned with the segment. Dividing by length normalizes the segment direction. Across all segments and nodes, the resulting scalars fill an m-by-n segment-length Jacobian.

A useful segment-time derivative is:

$$
\frac{\partial \tau_i}{\partial w_i}
=-\frac{d_i}{v_i(v_i+v_{i+1})^2},
\qquad
\tau_i=\frac{2d_i}{v_i+v_{i+1}}.
$$

**Every symbol:** $i$ indexes one segment; $\tau_i$ is its modeled time in seconds; $d_i$ is its length in meters; $v_i=\sqrt{w_i}$ is speed at its first endpoint; $v_{i+1}$ is speed at the next endpoint; $w_i$ is squared speed at the first endpoint; $\partial/\partial w_i$ means sensitivity to that squared speed while holding the other segment quantities fixed; the negative sign means that increasing endpoint speed reduces segment time.

**Read it this way:** Estimate how much time a small speed increase would save on one segment. The negative sign says more speed reduces time when the other quantities stay fixed. The amount saved depends on the current speeds and segment length, so the solver can compare where speed changes are most useful instead of rewarding every increase equally.

**What the objects store and how they combine:**

Length, endpoint speeds, squared speed, and segment time are scalars. The displayed derivative is one entry of the gradient of time with respect to squared speed, computed with the other local quantities fixed. In a full-loop gradient vector, a speed sample gets contributions from both segments that touch it. There is no matrix multiplication in the displayed expression, but these entries become part of the QP's gradient.

Both adjacent segments contribute to the full gradient for a speed sample. The code also includes diagonal and neighbor-coupling second derivatives, rather than assuming each speed sample affects only its own independent cost.

For one segment, those second derivatives are:

$$
\frac{\partial^2\tau_i}{\partial w_i^2}
=\frac{d_i}{2v_i^3(v_i+v_{i+1})^2}
+\frac{d_i}{v_i^2(v_i+v_{i+1})^3},
\qquad
\frac{\partial^2\tau_i}{\partial w_i\partial w_{i+1}}
=\frac{d_i}{v_i v_{i+1}(v_i+v_{i+1})^3}.
$$

**Every symbol:** $\tau_i$ is segment $i$'s travel time in seconds; $d_i$ is its length in meters; $w_i,w_{i+1}$ are endpoint squared speeds; $v_i=\sqrt{w_i}$ and $v_{i+1}=\sqrt{w_{i+1}}$ are endpoint speeds in meters per second; $\partial^2$ denotes a second partial derivative; the first expression is same-variable curvature of the time cost and the second is neighboring-variable coupling.

**Read it this way:** Account for the fact that time savings do not change at a constant rate as speed rises. Also account for neighboring endpoint speeds jointly influencing the same segment time. These second derivatives shape the local curved approximation. They improve the proposed step; they do not remove the need to recompute the complete speed envelope and lap time afterward.

**What the objects store and how they combine:**

Each expression returns one scalar second derivative. The first fills a diagonal contribution of the speed-cost Hessian: how the time sensitivity changes as the same squared-speed input changes. The second fills an off-diagonal contribution linking neighboring squared-speed inputs. Summing contributions from all segments makes a sparse speed-speed block of the full quadratic matrix; neighbor coupling includes the last-to-first seam. These entries are curvatures of the optimization score, not curvatures of the track.

### 16.3 A constraint is linearized, not magically made exact

For example:

$$
\kappa_{\mathrm{new}}\approx \kappa+J_\kappa\Delta\boldsymbol{\alpha},
\qquad
|\kappa+J_\kappa\Delta\boldsymbol{\alpha}|\leq\kappa_{\max}.
$$

**Every symbol:** $\kappa_{\mathrm{new}}$ is curvature after a proposed step; $\kappa$ is current sampled curvature; $J_\kappa$ is the curvature Jacobian with respect to lateral offsets; $\Delta\boldsymbol{\alpha}$ is the offset-change vector in meters; $\kappa_{\max}$ is maximum allowed curvature in inverse meters; $\approx$ marks a local approximation; absolute-value bars and $\leq$ impose the steering bound on that approximation.

**Read it this way:** Predict a new bend by taking today’s bend plus the estimated effect of a small offset edit. It is like estimating a short stretch of a curved road with a tangent line: useful nearby, less trustworthy farther away. The trust region limits the edit, and rebuilding the actual spline reveals whether the approximation was optimistic.

**What the objects store and how they combine:**

For one sampled bend, $J_\kappa$ can be read as a $1\times n$ row of sensitivities and $\Delta\boldsymbol\alpha$ as an $n\times1$ list of node edits. Their dot product adds the predicted bend changes caused by every edited node. Adding current scalar curvature gives predicted new curvature.

For all m samples at once, use the full $m\times n$ Jacobian and an m-by-1 curvature vector. The product gives one predicted change per sample. Absolute value and comparison with the curvature limit then apply to each entry separately. The table contains sensitivities evaluated on the current curve, so it must be recomputed or checked against the rebuilt curve after a step.

The actual spline is rebuilt and independently checked afterward. Trust regions and backtracking reduce how far the algorithm relies on the approximation.

### 16.4 Accepting or rejecting an OSQP step

The timing solver allows at most 3000 QP iterations per call and uses a maximum five-second inner call budget when a deadline exists. A limited call may still return a finite useful direction.

The code tries step scales from one down through repeated halves to 1/128. A timing step must:

1. Respect offset bounds.
2. Pass nonlinear dense geometry validation.
3. Respect actual steering-angle and planned steering-rate checks.
4. Improve recomputed lap time, rather than only the QP's predicted cost.

If every backtracking scale is rejected, the planner can rebuild the QP up to three times with a halved trust region and additional dense body witnesses. It logs those retries.

Private rate-restoration steps can improve a seed's steering-rate violation before it is exportable. They are not labeled safe final results merely because the local QP accepted them.

The algorithm always retains its best fully valid incumbent, so a later worse iterate or timeout cannot replace a faster safe candidate.

## 17. Steering smoothing and learning from rejected steps

**The idea in everyday terms:** A steering wheel can reach a large angle yet still be unable to switch quickly enough between two angles. This stage softens abrupt steering changes that would otherwise force lower speed. If a proposed edit brings a front corner too close to a wall, the validator reports that exact location so the next local model can include it. Smoothing is useful only when the checked lap-time result improves.

### 17.1 Why smoothing can reduce time without reducing peak curvature

A car may be able to reach a steering angle but not move to it fast enough. Smoothing steering variation reduces the rapid transitions that cause the velocity envelope to slow down.

The seed-shaping objective is:

$$
J_p=\int_0^S\left|\frac{d\delta}{ds}\right|^p ds.
$$

**Every symbol:** $J_p$ is the steering-smoothness objective; $s$ is arc length in meters; $S$ is loop length in meters; $\delta$ is required steering angle in radians; $d\delta/ds$ is steering change per meter; absolute-value bars give magnitude; $p$ is the penalty power, two or four in this pipeline; $ds$ is an arc-length integration element.

**Read it this way:** Penalize how abruptly steering changes per meter. Power two discourages variation generally; power four concentrates more strongly on large peaks. Smoothing a peak can remove a steering-rate speed bottleneck even if the largest steering angle barely changes. A smoother score is only a means to a faster validated time, not the final success criterion.

**What the objects store and how they combine:**

The spatial steering derivative is one scalar at each s. Take its magnitude, raise it to power p, and integrate over distance to produce one smoothing score. The symbol $J_p$ names that scalar objective, not a Jacobian. Raising to power four changes how strongly peaks contribute; it does not introduce a four-dimensional state or matrix.

Power two spreads steering variation gently. Power four more strongly targets isolated peaks. Neither objective gets final authority: the accepted result must still reduce recomputed lap time and pass the full validator.

### 17.2 Iteratively reweighted least squares

Higher powers are handled through local weights:

$$
r_i=\frac{\delta_{i+1}-\delta_i}{\sqrt{\Delta s_i}},
\qquad
\omega_i\propto
\max\!\left(\frac{|r_i|}{\sqrt{\Delta s_i}},0.01\right)^{p-2}.
$$

**Every symbol:** $i$ indexes a spatial segment; $r_i$ is its discrete steering-variation residual; $\delta_i,\delta_{i+1}$ are endpoint steering angles in radians; $\Delta s_i$ is segment length in meters; $\omega_i$ is a relative weight used by the local smoothing least-squares model; $p$ is the selected penalty power; $0.01$ is a small steering-variation floor in the corresponding spatial-derivative units; $\propto$ means proportional before normalization; absolute-value bars take magnitude.

**Read it this way:** Give the sharpest steering transitions more attention in the next local least-squares solve. With power two, the relative power term is constant; with power four, larger spatial steering changes receive more weight. Recompute the weights as the curve changes. The floor and normalization prevent tiny or wildly uneven weights from making the numerical problem unnecessarily difficult.

**What the objects store and how they combine:**

Each r and weight is scalar per segment. The residual divides steering change by the square root of distance. Dividing its magnitude by the square root again measures steering change per meter; raising the floored value to p minus two generates the weight. In the associated least-squares model, these weights can form a diagonal W so each segment's residual/sensitivity row is scaled independently, with node interactions entering through the steering Jacobian rather than through off-diagonal weights.

The weights are normalized by their mean to improve numerical behavior. Small regularization and objective scaling keep the QP from becoming needlessly ill-conditioned.

### 17.3 Dense witnesses prevent repeating the same mistake

A sparse QP can miss a collision at a body location between its collocation samples. The validator returns up to eight separated worst path/body-offset witnesses.

Rejected clearance witnesses are added to later smoothing/timing constraints. Duplicates are removed, and the retained set is capped at 24 to bound problem size.

This is not machine learning. It is constraint refinement: “the last approximation missed this exact body point, so explicitly include it next time.”

## 18. Knot redistribution: the decisive final improvement in this plan

**The idea in everyday terms:** Even with the same marked route points, the smooth curve between them depends on how the interpolation is spaced. Think of drawing a smooth line through pins: where the pins are matters, but so does how the curve is shaped between them. Knot redistribution changes that shape, so it needs a fresh validation. The recorded improvement here is a computer estimate, not a separately measured simulator gain.

### 18.1 Why the interpolation parameter matters

Moving reference nodes sideways changes their distances apart. Keeping the old reference chord parameterization can create undesirable curvature and steering-rate behavior even though the node coordinates themselves look reasonable.

Changing the knots of an interpolating cubic spline while holding its node positions fixed can change the **curve between nodes**. This operation is therefore more than changing a plotting label or sampling density.

The candidate knot blend is:

$$
u_i^{\mathrm{trial}}=
u_i^{\mathrm{old}}+
\beta\left(u_i^{\mathrm{chord}}-u_i^{\mathrm{old}}\right).
$$

**Every symbol:** $i$ indexes a spline knot; $u_i^{\mathrm{trial}}$ is its proposed parameter value; $u_i^{\mathrm{old}}$ is its current parameter value; $u_i^{\mathrm{chord}}$ is the value from cumulative chords of the offset racing nodes, rescaled to preserve the loop's parameter period; $\beta$ is a dimensionless blend factor selected from one, 0.75, 0.5, 0.25, 0.125, and 0.0625.

**Read it this way:** Move each internal knot label partway or all the way toward labels based on the edited nodes’ current spacing. A blend of 1 uses the new spacing fully; a blend of 0.5 goes halfway. Although the nodes stay put, the interpolated curve between them can change. That is why this operation needs fresh geometry and timing checks.

**What the objects store and how they combine:**

All knot labels and beta are scalars for knot i. Subtract the old label from the chord-based label to get a proposed label shift, scale that shift by beta, and add it back. In vector form this is componentwise interpolation of two lists. It does not multiply one knot by another or move the control-node coordinates directly.

The corridor rays, node positions, and lateral bounds are preserved during each redistribution. A new periodic basis is frozen before subsequent analytical smoothing derivatives are used.

### 18.2 What happened in the recorded plan

The report records one accepted full chord redistribution:

| Stage | Estimated lap |
|---|---:|
| Best timing result before knot redistribution | 11.3459977526 s |
| After accepted knot blend of 1.0 | 11.1232718366 s |

The approximately 0.2227 s difference is an **estimated** improvement from this numerical path representation change. It is not an isolated measured simulator experiment proving a 0.2227 s real-world gain.

The post-redistribution smoothing lists were empty for this accepted cycle. The report supports crediting the knot change itself here, not inventing additional accepted smoothing steps.

## 19. The newest generator: direct multistart minimum-time search

**The idea in everyday terms:** After building a checked route, try different starting shapes and different amounts of detail to look for a faster one. It is like trying several routes down a landscape rather than assuming the first downhill path leads to the deepest valley. Coarse controls change broad turns; finer controls can adjust smaller details. Every replacement still needs independent checks, and the best validated route survives when the search budget expires.

### 19.1 The generator is a pipeline, not one optimizer call

The minimum_time implementation first runs the shared timing pipeline described above. That creates its feasible incumbent. It then explores different curve shapes with a direct nonlinear optimization.

The direct search's objective is the complete recomputed periodic speed-envelope time. Unlike straight_sprint, it has no added preference for maximizing straight length.

### 19.2 Multistart: try different nearby basins

At the coarsest resolution, it tries:

1. The current best offsets.
2. Half those offsets, closer to the reference.
3. A bounded curvature-biased offset shape.

The third seed is:

$$
\alpha_i^{\mathrm{seed}}
=\operatorname{clip}\left(
\alpha_i^{\mathrm{best}}+0.18\tanh\left(\frac{\kappa_i^{\mathrm{ref}}}{0.2}\right),
\ell_i,u_i\right).
$$

**Every symbol:** $i$ indexes a reference node; $\alpha_i^{\mathrm{seed}}$ is its seeded lateral offset in meters; $\alpha_i^{\mathrm{best}}$ is its best current offset in meters; $\kappa_i^{\mathrm{ref}}$ is reference curvature in inverse meters; 0.18 is a lateral-offset amplitude in meters; 0.2 is a curvature scale in inverse meters; $\tanh$ is the saturating hyperbolic tangent; $\ell_i,u_i$ are lower/upper corridor offset bounds in meters; $\operatorname{clip}$ limits its first argument to those bounds.

**Read it this way:** Create a different starting shape by nudging offsets according to the reference bend direction. The saturating function keeps the extra nudge bounded, and clipping respects each node’s available corridor. This is a generic way to explore another neighborhood of solutions, not a hand-designed racing apex or a guarantee of improvement.

**What the objects store and how they combine:**

Each node's offset and curvature are scalars. Normalize curvature, apply the saturating tanh function, and multiply by the 0.18 m amplitude to get a proposed offset nudge. Add it to the retained offset and clip against that node's bounds. Repeated across nodes this constructs a seed vector; it is not a matrix product that couples the nodes.

This does not prescribe a named corner or a hand-entered apex. It generates a generic alternative starting shape based on the current track geometry.

### 19.3 Multiresolution: change whole turns before tiny details

The control resolutions are 12, 24, 48, and 96, capped by the original node count. Coarse controls adjust broader entry/exit shapes; finer controls adjust local details.

The reduced parameterization is:

$$
\boldsymbol{\alpha}=
\boldsymbol{\alpha}_{\mathrm{anchor}}+B\mathbf{z}.
$$

**Every symbol:** $\boldsymbol{\alpha}$ is the full vector of lateral offsets in meters; $\boldsymbol{\alpha}_{\mathrm{anchor}}$ is the current seed's full offset vector in meters; $B$ is a precomputed periodic cubic interpolation matrix mapping reduced controls to all nodes; $\mathbf{z}$ is the reduced-control increment vector in meters; matrix multiplication spreads a small number of smooth control changes over the full loop.

**Read it this way:** Let a smaller set of broad adjustment handles move many original nodes smoothly. Think of shaping a long flexible strip with a few hands before using finer tools. The interpolation matrix spreads each handle’s effect around the loop. Bounds on the handles alone are insufficient; the resulting full set of offsets must fit every local corridor bound.

**What the objects store and how they combine:**

Let n be the original node count and r the smaller control count. Alpha and its anchor are $n\times1$ vectors storing sideways offsets for every node. z is $r\times1$, storing the adjustable broad-shape controls. B is $n\times r$: row i holds how all reduced controls influence original node i, and column j shows how control j spreads around the original nodes.

The product Bz gives an n-by-1 offset-change vector. Entry i is $\sum_j B_{ij}z_j$, the combined effect of all reduced handles at node i. Adding the anchor produces the full candidate offsets. For example, a row with coefficients 0.75 and 0.25 and illustrative controls 0.10 m and -0.02 m would produce a 0.07 m change. Those numbers teach the weighted sum; they are not a recorded B row or assumptions about all spline weights.

Individual reduced controls are bounded to ±0.6 m, but the full resulting offsets must still pass the tighter node-specific corridor bounds.

### 19.4 Precomputed spline responses

For a fixed seed and resolution:

$$
\mathbf{p}(u;\mathbf{z})
=\mathbf{p}_{0}(u)+G_0(u)\mathbf{z},
\quad
\mathbf{p}'(u;\mathbf{z})
=\mathbf{p}'_{0}(u)+G_1(u)\mathbf{z},
\quad
\mathbf{p}''(u;\mathbf{z})
=\mathbf{p}''_{0}(u)+G_2(u)\mathbf{z}.
$$

**Every symbol:** $u$ is spline parameter; $\mathbf{z}$ is the reduced lateral-control vector; $\mathbf{p}$ is a two-dimensional path position in meters; $\mathbf{p}_0$ is the anchor path; primes denote derivatives with respect to $u$; $G_0,G_1,G_2$ are precomputed position, tangent, and second-derivative response matrices; multiplication by $\mathbf{z}$ gives the change induced by the reduced controls.

**Read it this way:** Precompute how each adjustment handle influences position, direction, and bending at the evaluation locations. Then a new trial combines those responses rather than rebuilding all the spline machinery. This saves repeated work for the fixed setup. The resulting geometry still has to satisfy the same clearance, tangent, steering, and timing requirements.

**What the objects store and how they combine:**

At one parameter location u and r reduced controls, each $G_0,G_1,G_2$ can be read as $2\times r$. Rows correspond to x and y outputs; column j describes reduced control j's effect there. $G_0$ stores position sensitivities, $G_1$ tangent sensitivities, and $G_2$ second-derivative sensitivities. They are different response tables, not three pose covariances.

Each $G_d\mathbf z$ multiplies a response row against the r controls and sums, returning a $2\times1$ change. Add that change to the matching anchor position, tangent, or second derivative. Doing this at m locations produces m-by-2 output tables. The frozen code batches the responses in arrays shaped m-by-2-by-r, then multiplies along the r-control axis. This is the same weighted-sum operation repeated for every location and coordinate, rather than a single giant square matrix.

This avoids reconstructing the full high-dimensional spline basis at every objective/constraint evaluation. It also avoids finite-differencing every original path node just to evaluate the footprint geometry.

### 19.5 Constraints and acceptance

The SLSQP search uses at least 256 collocation locations, or three times the corridor node count. It constrains:

- Lower and upper offset bounds.
- Positive and negative curvature limits.
- Minimum sparse whole-body clearance.
- A tangent-magnitude floor of 0.05 to avoid cusp-like parameterizations.

Its objective and constraint functions cache their last identical control vector, because the nonlinear optimizer may ask for both at the same vector.

A feasible collocation proposal still must improve an independent 0.04 m-sampled lap-time calculation, pass actual angle/rate checks, and pass dense whole-body validation before replacing the incumbent.

The solver's success flag cannot bypass those checks. An unsuccessful search may still have proposed a useful validated iterate, and a “successful” numerical solution need not beat the incumbent.

### 19.6 Budgets and the reporting-only target

The default soft search budget is 180 s. The warm start and direct stages share it. An exception-like budget exit returns the retained validated incumbent.

The configured 6.5 s target is a report comparison only. It does not relax margins, increase grip, alter vehicle dimensions, or make 6.5 s a feasibility requirement on every track.

There is a separate external planning-process timeout, normally 240 s, with the search budget limited to 75% so validation/output work has room. The geometric seed stage also has its own bounded budget. These are distinct limits, so “180 s” is not necessarily the total end-to-end wall time from map loading to finished plots.

## 20. What the actual optimization history says

**The idea in everyday terms:** Read the planning report like a lab notebook. It distinguishes stages that were tried from changes actually kept. In this run, the shared timing and knot stages produced the retained result; the later direct search did not replace it. The plots help explain the geometry and planned speeds, but they do not show measured vehicle motion or prove what one isolated software change contributed on the simulator.

The record's report supports the following account:

| Phase | Recorded result |
|---|---|
| Feasible timing baseline | 12.2445634374 s estimated |
| Quadratic steering smoothing | About 11.7821 s estimated after its accepted sequence |
| Quartic smoothing and timing SQP | Further reductions; retained timing result 11.3459977526 s |
| Knot redistribution | 11.1232718366 s |
| Direct 12-control starts | Explored; none replaced that incumbent |
| Direct 24-control start | Explored; no retained improvement |
| Search termination | Time budget; retained best validated line |
| Direct 48/96-control stages | Not recorded as completed stages in this run |
| Actual accepted Unity lap | 12.1423 s |

Some accepted timing steps came from OSQP calls reporting “run time limit reached” or “maximum iterations reached.” They were accepted because their independently rebuilt curves passed the checks and improved the real envelope objective—not because the solver status was ignored.

The direct-search report contains solver-completion entries but no accepted direct-incumbent improvement events. Its warm-start estimate equals the final estimate. Therefore:

**The minimum_time pipeline produced the route, but this particular route's final improvement came from the shared warm-start/timing/knot stages. The direct multistart phase searched for something better and did not retain a better line before its budget expired.**

The initial geometric line's longest near-straight was about 17.906 m; the selected line's longest was about 14.950 m. The selected estimated lap was nevertheless faster. That is a useful concrete demonstration that maximizing the longest straight is not identical to minimizing lap time.

### 20.1 The actual planning plots

![Initial feasible geometric line versus the retained minimum-time candidate on the saved occupancy map](core_algorithm_assets/record_path_comparison.png)

The orange “Current line” in this historical plot means the **initial input to that planning run**, not today's GUI selection. The blue line is the candidate later tested for the record. Both curves were evaluated with the same limits in this comparison.
White indicates observed free space; black is blocked in the planning mask and can include unknown space as well as occupied cells.

![The retained path colored by its modeled speed, and the initial and candidate speed envelopes versus each curve's normalized lap distance](core_algorithm_assets/record_speed_envelope.png)

The right graph is plotted against each curve's own normalized distance. It is not a synchronized time-domain race comparison. The peak near 7.05 m/s is a planned speed, not the car's measured speedometer trace.

These two images are unmodified copies from the exact generation directory recorded in the profile's evidence. They are kept beside this document so deleting a selectable generated candidate does not remove the illustrations.

## 21. Starting a generated-path race

**The idea in everyday terms:** Before driving, make sure the route, map, car dimensions, and controller settings belong together. This is like checking that a flight plan matches the aircraft and airport charts before departure. The loader reconstructs the stored speed plan rather than trusting its filename. Startup then waits for healthy measurements and checks the actual car position. A valid route does not establish that the car is already aligned with it.

### 21.1 Verify before sending commands

Generated replay checks the selected track/map association, vehicle dimensions, controller strategy, steering authority, tuning metadata, path schema, map fingerprint, geometric validation, and exact speed-envelope arrays.

The loader reconstructs the speed envelope from the stored curve and controller limits and compares the stored sample coordinates and velocities exactly. A matching filename is insufficient.

It obtains encoder conversion from recorded map provenance, not an arbitrary current global fallback. The generated record's map, route, and controller data are copied into the new run directory before driving processes use them. Later deletion of the selectable generated candidate does not rewrite that run's snapshot or a verified archive.

### 21.2 Startup sequence

The supervisor starts the bridge, sensor odometry frontend, EKF, frozen-map localizer, localization monitor, and disabled race driver. It waits for fresh localization/control/velocity/collision/lap information and a stationary car.

The requested full-profile pace is set while the driver is disabled; fresh status must confirm that change before arming.

For exact generated replay, the 12 m/s configured envelope ceiling is preserved. Replacing it with a slightly lower recomputed peak can change the numerical envelope and would violate exact-profile reproduction. A high ceiling does not command the car to travel at that ceiling everywhere.

Arming additionally checks current whole-body clearance and that the initial pose has a heading-consistent projection onto the path.

### 21.3 Gentle capture if the initial pose is misaligned

If initial path error is at least 0.1 m or heading error magnitude is at least 0.12 rad, initial capture limits the target to 0.5 m/s. It releases that cap only after roughly 0.75 s of sustained healthy alignment below those errors, without long status gaps.

If already aligned, capture does not artificially impose a slow startup stage. This record used full pace mode; the optional progressive pace ladder was not its performance strategy.

## 22. Bringing an old matched pose to the present

**The idea in everyday terms:** A position estimate is a photograph of the past. To steer now, move that estimated pose forward using measured motion since the photograph was taken. The same care applies to steering response: a request takes time to arrive and take effect. The calculations below reconstruct recent motion in small steps. Age and continuity limits refuse gaps too large to bridge responsibly with the available data.

### 22.1 Why timestamps matter at racing speed

At 6 m/s, a pose 0.1 s old refers to a position approximately 0.6 m behind the current car. Steering directly from that old position can be wrong even if the scan matcher was accurate at acquisition time.

The controller propagates the accepted rear-axle pose from its acquisition timestamp to the present using timestamped measured motion, rather than relabeling the old pose as current.

This selected map-pose branch is distinct from the alternative odometry/TF state branch and the optional NMPC rollout. Shared telemetry names such as “predicted actuation state” do not mean the pure-pursuit safety checks were deliberately moved into an unobserved future.

### 22.2 Which speed source is trusted?

The preferred source is fresh calibrated wheel speed. If unavailable, recent fused forward speed can supply fallback motion.

Recent independent scan-ground speed can be used when wheels are stale, while stopping, or when wheels report near zero but scan motion indicates the chassis is moving. This is asymmetric: a single low scan-motion observation does not automatically replace fresh positive wheel speed and make the controller accelerate a moving car.

The distinction protects against wheel lock and repeated/uneven scan updates, but cannot make every bad sensor estimate correct.

### 22.3 Steering history is time-aligned too

Stamped steering feedback is buffered. A tiny allowance admits packet/clock ordering differences; genuinely future data is not used causally.

When a requested time is beyond the latest feedback sample but within its valid age, steering is predicted with a first-order response:

$$
\delta_{\mathrm{next}}=
\delta_{\mathrm{old}}+
\left(1-e^{-h/\tau_\delta}\right)
\left(\delta_{\mathrm{target}}-\delta_{\mathrm{old}}\right).
$$

**Every symbol:** $\delta_{\mathrm{next}}$ and $\delta_{\mathrm{old}}$ are predicted physical front-wheel angles in radians; $h$ is the prediction substep in seconds; $\tau_\delta$ is steering time constant, 0.03 s in the record; $\delta_{\mathrm{target}}$ is the historically applicable steering request after accounting for the 0.065 s input delay; $e$ is the base of the natural exponential; the expression is the exact first-order response over a constant-target substep.

**Read it this way:** Let predicted steering move partway from its old angle toward the applicable delayed request. The fraction depends on elapsed time and the response time constant. In one 0.03 s time constant, the model covers about 63% of the remaining difference. This estimates actuator lag; timestamp and history limits keep it from inventing an arbitrarily long response history.

**What the objects store and how they combine:**

Every angle, duration, and time constant is scalar. The exponential term produces a dimensionless fraction between zero and one for a positive substep. Multiply the target-minus-old angle by that fraction to obtain the angle change, then add the old angle. It is a scalar dynamic response update, not a filter covariance calculation.

Substeps are at most 0.025 s. Requests come from what was actually published, including supervisor coast commands, not just the last successful planner proposal.

### 22.4 Pose propagation

When gyro data is recent and continuous, its measured yaw rate is used. Otherwise, the bounded kinematic fallback is:

$$
r=\frac{v\tan\delta}{L}.
$$

**Every symbol:** $r$ is yaw rate in radians per second; $v$ is measured nonnegative forward speed in meters per second; $\delta$ is effective steering angle in radians at the queried timestamp; $L$ is wheelbase in meters; $\tan$ is tangent. This assumes bicycle-like no-slip kinematics and is not a measurement of tire slip.

**Read it this way:** When a recent measured turn rate is unavailable, estimate how fast the car rotates from its speed, wheelbase, and steering angle. Faster travel with the same angle produces faster heading change. This fallback assumes bicycle-like motion without tire slip, which is why it cannot replace fresh gyro evidence in every situation.

**What the objects store and how they combine:**

Speed and wheelbase are scalars, as is the tangent of steering angle. Multiplying speed by tangent and dividing by wheelbase gives scalar yaw rate. Multiplication expresses the physical relationship between travel speed and turning geometry. It does not rotate a position vector; that happens in the next integration step.

The pose integrator uses midpoint heading and substeps no larger than 0.01 s:

$$
x_{k+1}=x_k+h v_k\cos(\psi_k+\tfrac12h r_k),\quad
y_{k+1}=y_k+h v_k\sin(\psi_k+\tfrac12h r_k),\quad
\psi_{k+1}=\psi_k+h r_k.
$$

**Every symbol:** $k$ indexes propagation substeps; $x_k,y_k$ are rear-axle map coordinates in meters; $\psi_k$ is yaw in radians; $h$ is substep duration in seconds; $v_k$ is interpolated measured forward speed in meters per second at the substep midpoint; $r_k$ is measured or fallback yaw rate in radians per second; $\sin,\cos$ project forward motion along midpoint heading; index $k+1$ denotes the updated pose.

**Read it this way:** Move forward a tiny distance using the heading halfway through that step, then update the heading. Using the midpoint follows a turn better than treating each whole step as if it began and ended in the same direction. Small substeps reduce numerical integration error; they cannot repair missing or wrong motion measurements.

**What the objects store and how they combine:**

The stored pose has three components x, y, yaw, but each displayed update uses scalar arithmetic. Multiply yaw rate by half the substep to get a midpoint heading change. Multiply substep duration by speed to obtain travel distance, then cosine/sine split it into x/y increments. Add those increments to the old coordinates; add duration-times-yaw-rate to old yaw. This is the state update itself, distinct from multiplying Jacobians around covariance tables to propagate uncertainty.

Inputs must bracket the requested motion history within explicit extrapolation limits. A wheel/steering gap above 0.3 s crossing the propagation interval is rejected. The selected maximum map-pose prediction age is 0.9 s; allowing that older global anchor does not permit stale local motion.

### 22.5 Rear axle and center of mass are converted explicitly

The shared seven-state tracker interface uses center-of-mass position:

$$
\mathbf{p}_{\mathrm{CoM}}
=\mathbf{p}_{\mathrm{rear}}+
l_r
\begin{bmatrix}\cos\psi\\\sin\psi\end{bmatrix}.
$$

**Every symbol:** $\mathbf{p}_{\mathrm{CoM}}$ is the center-of-mass map position in meters; $\mathbf{p}_{\mathrm{rear}}$ is rear-axle map position in meters; $l_r$ is rear-axle-to-center distance, 0.165 m; $\psi$ is yaw in radians; $\sin,\cos$ form the unit forward direction.

**Read it this way:** Move the reference point forward along the car’s heading to go from rear axle to center of mass. It is the same rigid car described from two different points. Pure pursuit needs the rear axle again, so conversion must happen exactly where required. Applying the offset twice would introduce a position error that is purely bookkeeping.

**What the objects store and how they combine:**

The rear and center-of-mass positions are $2\times1$ vectors. The cosine/sine column is a $2\times1$ unit forward direction, and $l_r$ is a scalar distance. Scaling that direction gives a map-axis forward displacement. Adding it to rear-axle position gives center position. There is no matrix inverse; reversing the point conversion subtracts the same forward displacement at the same heading.

Pure pursuit converts it back to the rear axle before its geometric calculation. A logged estimated rear-axle pose must not be shifted backward a second time during debugging.

The seven components are center x, center y, yaw, longitudinal speed, lateral speed, yaw rate, and steering angle. In map-pose mode, lateral CoM velocity is initialized consistently with the rear-to-center rotational lever arm.

## 23. Finding progress on the path

**The idea in everyday terms:** The controller needs a bookmark on the route: where around this lap are we? Choosing the nearest dot can fail when two track legs pass close together. Heading and recent progress help identify the right branch. The bookmark also counts past the start line without jumping backward a lap. After a short interruption, a larger search is allowed only if physically plausible travel and alignment checks support it.

### 23.1 Nearest position is not always the correct branch

Race tracks can have nearby parallel legs. A global nearest-point query alone can jump to the wrong leg or the wrong lap.

The reference builds a KD-tree over approximately 0.04 m-spaced points. Projection considers up to 24 nearest candidates, rejects heading disagreement above 90 degrees, and applies a local progress-continuity window.

The candidate score is:

$$
J_{\mathrm{proj}}=
\|\mathbf{p}_{\mathrm{sample}}-\mathbf{p}_{\mathrm{rear}}\|^2
+0.02\,e_\psi^2,
\qquad
e_\psi=\operatorname{atan2}
\left(\sin(\psi_{\mathrm{car}}-\psi_{\mathrm{path}}),
\cos(\psi_{\mathrm{car}}-\psi_{\mathrm{path}})\right).
$$

**Every symbol:** $J_{\mathrm{proj}}$ is the heuristic projection score; $\mathbf{p}_{\mathrm{sample}}$ is a candidate path point in map meters; $\mathbf{p}_{\mathrm{rear}}$ is current rear-axle map position in meters; norm bars measure Euclidean distance; $e_\psi$ is wrapped heading error in radians; $\psi_{\mathrm{car}}$ and $\psi_{\mathrm{path}}$ are car and candidate-path headings; $\operatorname{atan2}$ wraps their sine/cosine difference into the principal angle range; 0.02 is a numerical weight balancing squared position and heading error.

**Read it this way:** Prefer a route point that is close and points in a compatible direction. Angle wrapping treats 359 degrees and 1 degree as close directions rather than almost a full turn apart. The score ranks candidates, while hard heading rejection and progress-continuity bounds help prevent jumping to a neighboring leg of the track.

**What the objects store and how they combine:**

Subtracting the two $2\times1$ position vectors gives x/y displacement. Its squared norm is $\Delta x^2+\Delta y^2$, one scalar distance penalty; it could also be written as the displacement's transpose times itself. Separately compute the scalar wrapped heading error and its weighted square. Add the two scalar penalties. The norm reduces two coordinates to one score; it does not return a new position.

### 23.2 Unwrapped progress and the seam

The path phase wraps each lap, but total progress keeps increasing:

$$
\Delta s=
\left(s_{\mathrm{phase}}-s_{\mathrm{prev}}+\frac{S}{2}\right)\bmod S-\frac{S}{2},
\qquad
s_{\mathrm{new}}=s_{\mathrm{prev}}+\Delta s.
$$

**Every symbol:** $s_{\mathrm{phase}}$ is the candidate's within-lap distance in meters; $s_{\mathrm{prev}}$ is prior unwrapped progress in meters; $S$ is loop length in meters; $\bmod$ is nonnegative modulo; $\Delta s$ is the shortest signed cyclic progress change in meters; $s_{\mathrm{new}}$ is updated unwrapped progress.

**Read it this way:** Keep a lap counter hidden inside the distance coordinate. On a 46 m loop, moving from phase 45.8 m to phase 0.2 m means advancing 0.4 m, rather than reversing 45.6 m. The modulo expression finds that short signed change. Separate progress bounds then reject implausibly large changes.

**What the objects store and how they combine:**

Phase, total progress, and loop length are scalar distances. Add half a loop before modulo and subtract it afterward to choose the nearest signed cyclic difference. Adding that scalar difference to prior unwrapped progress updates the running bookmark. The modulo operation is not a matrix operation and does not determine vehicle pose by itself.

Ordinary allowed change is from -0.35 m to +1.0 m. That allows limited localization noise without permitting an arbitrary jump around the course.

### 23.3 Bounded reacquisition after an interruption

If the ordinary projection fails after a real interruption of more than 0.3 s and at most one second, a fresh matched pose can request a larger physically bounded window:

$$
d_{\mathrm{plausible}}
=\max(v_{\mathrm{now}},v_{\mathrm{last}})\Delta t
+\frac12 a_+\Delta t^2+0.35.
$$

**Every symbol:** $d_{\mathrm{plausible}}$ is an upper travel estimate in meters; $v_{\mathrm{now}}$ is current measured speed and $v_{\mathrm{last}}$ is speed at the last successful projection, both in meters per second; $\Delta t$ is time since that projection in seconds; $a_+$ is configured forward acceleration in meters per second squared; 0.35 is a fixed progress allowance in meters; $\max$ selects the larger speed.

**Read it this way:** After a short real interruption, estimate a generous travel distance from recent speed, possible acceleration, and a fixed allowance. Use that estimate to widen the search only within the stated caps. It is permission to look farther ahead, not permission to accept any point there: heading, cross-track distance, freshness, and recovery conditions must also pass.

**What the objects store and how they combine:**

Take the larger of two scalar speed estimates, multiply by the elapsed time to estimate travel, add the acceleration-times-time-squared allowance, then add a fixed distance allowance. The final scalar bounds a search distance. The factor one-half comes from constant-acceleration distance reasoning, not averaging two covariance matrices.

The forward projection limit is then bounded by 4 m and one-quarter lap, and cannot be smaller than the ordinary one-meter window. Reacquisition requires cross-track distance at most 0.25 m and heading error at most 0.5 rad. It is refused during old-map-pose recovery.

Both the supervisor's projection state and pure pursuit's internal projection state are synchronized after successful reacquisition; the steering-speed median is cleared. Otherwise one part could resume while the other remained stuck on old progress.

One second of repeated typed projection failures latches an explicit stop. This watchdog is specific to projection failures; it is not a universal watchdog for every unhealthy input reason.

## 24. Pure pursuit, feedforward, and steering actuation

**The idea in everyday terms:** Pure pursuit steers toward a point ahead by imagining a circle from the car to that point. Looking farther ahead at higher speed makes this geometric decision less twitchy. Feedforward adds the turn shape expected from the route, while feedback still responds to where the car actually is. Finally, angle, movement-rate, and command-unit limits turn the mathematical request into an actuator command the interface can accept.

### 24.1 The geometric question

Pure pursuit asks: “What circle, starting tangent to the car, would pass through a point farther along the reference?”

That is a geometric steering calculation, not an online optimization over a multi-step control sequence.

The tracker uses the median of its last three nonnegative speed measurements for steering geometry:

$$
v_{\mathrm{steer}}=\operatorname{median}(v_{k-2},v_{k-1},v_k),
\qquad
\ell=0.6+0.25\,v_{\mathrm{steer}}.
$$

**Every symbol:** $v_{\mathrm{steer}}$ is the steering-only robust speed in meters per second; $v_k,v_{k-1},v_{k-2}$ are the most recent available nonnegative forward-speed samples; $\operatorname{median}$ takes their middle value, using the available subset at startup; $\ell$ is lookahead distance in meters; 0.6 is the base distance in meters; 0.25 is the recorded speed-lookahead coefficient in seconds.

**Read it this way:** Choose a farther target as speed rises. At 4 m/s, the lookahead is 1.6 m. Using the middle of three recent speed readings makes one isolated spike less likely to move the steering target abruptly. This filtering affects pursuit geometry; the speed controller still uses its own measured-speed input.

**What the objects store and how they combine:**

The recent speeds are a short list of scalars. Median selects their middle value rather than taking a matrix product. Multiplying that selected speed by 0.25 s gives a distance; adding the 0.6 m base distance gives lookahead. The output is one length used to select a target point, not a steering angle or covariance.

The measured speed used by the longitudinal controller is **not** replaced with that median. This filter specifically limits isolated velocity spikes in pursuit geometry.

### 24.2 The circle-to-target curvature

The target is sampled at current progress plus lookahead distance. In car-local coordinates:

$$
y_{\mathrm{local}}=
-\sin\psi\,(x_t-x_r)+\cos\psi\,(y_t-y_r),
\qquad
\kappa_{\mathrm{PP}}=
\frac{2y_{\mathrm{local}}}
{\max\left((x_t-x_r)^2+(y_t-y_r)^2,0.01\right)}.
$$

**Every symbol:** $x_r,y_r$ are rear-axle map coordinates in meters; $x_t,y_t$ are target map coordinates in meters; $\psi$ is current vehicle yaw in radians; $y_{\mathrm{local}}$ is the target's lateral coordinate relative to the rear axle in meters; $\kappa_{\mathrm{PP}}$ is pure-pursuit curvature in inverse meters; $\sin,\cos$ rotate the target displacement; 0.01 is a squared-distance floor in square meters; $\max$ prevents an unstable near-zero denominator.

**Read it this way:** Measure how far sideways the target lies in the car’s own viewpoint, then choose the circle that would reach it. More sideways displacement asks for a tighter turn. The squared straight-line distance to the target matters, rather than the route distance used to select it. The denominator floor avoids extreme requests if the target is almost coincident with the car.

**What the objects store and how they combine:**

The target-minus-rear coordinates form a two-component displacement. The row $[-\sin\psi,\cos\psi]$ dotted with that displacement gives its scalar lateral coordinate in the car's axes. This is one row of a map-to-car rotation. The denominator adds the squared x/y displacement components, producing squared chord distance. Dividing twice the lateral coordinate by that value returns scalar pursuit curvature. Thus the numerator selects sideways error while the denominator accounts for target distance.

The denominator uses actual chord distance to the target, not the square of arc-length lookahead. Those are close on a straight but differ in a bend.

### 24.3 Why plain pursuit has a changing-curvature bias

On a constant-radius circle, the chord-to-target geometry is compatible with the required circle. On a curve whose curvature changes rapidly, the forward chord averages future shape. Even a perfectly on-path car can request a curvature that differs from the local path curvature.

The active feedforward modification computes the pursuit curvature that an ideal on-path car would produce at the same progress, subtracts that nominal chord effect, and adds the path's actual upcoming curvature:

$$
\kappa_{\mathrm{cmd}}
=\kappa_{\mathrm{PP,actual}}
-\kappa_{\mathrm{PP,nominal}}
+g_f\,\kappa_{\mathrm{path}}(s+v_{\mathrm{steer}}\tau_f).
$$

**Every symbol:** $\kappa_{\mathrm{cmd}}$ is requested geometric curvature in inverse meters; $\kappa_{\mathrm{PP,actual}}$ is pursuit curvature computed from the actual car pose; $\kappa_{\mathrm{PP,nominal}}$ is pursuit curvature computed from the path position and heading at the same current progress; $g_f$ is feedforward multiplier, 1.0 here; $\kappa_{\mathrm{path}}$ is reference curvature as a function of distance; $s$ is current progress in meters; $v_{\mathrm{steer}}$ is the median steering speed in meters per second; $\tau_f$ is feedforward preview time, 0.065 + 0.03 = 0.095 s in the record.

**Read it this way:** Separate the steering needed to correct position error from the turn shape already expected on the route. If the car is exactly on-path and aligned, actual and nominal pursuit cancel; the previewed path curvature remains. If the car drifts away, their difference supplies a correction. This makes anticipation and error correction work together.

**What the objects store and how they combine:**

All three curvatures and the gain are scalars. Subtract nominal pursuit from actual pursuit to isolate the error-correction part. Multiply the previewed path curvature by the gain and add it to that difference. Inside the path lookup, speed-times-preview-time produces a distance; adding current progress selects where along the curve to read curvature. Neither the path lookup nor the feedforward gain is a hidden matrix operation.

The difference between actual and nominal pursuit remains error feedback. The added path curvature supplies the expected turn shape. Feedforward is therefore not “ignore where the car is and blindly send the planned steering.”

### 24.4 Curvature becomes physical steering

$$
\delta_{\mathrm{geom}}=\arctan(L\kappa_{\mathrm{cmd}}).
$$

**Every symbol:** $\delta_{\mathrm{geom}}$ is geometric front-wheel steering request in radians; $L$ is wheelbase, 0.33 m; $\kappa_{\mathrm{cmd}}$ is requested curvature in inverse meters; $\arctan$ is inverse tangent.

**Read it this way:** Translate requested path bending into a front-wheel angle using the bicycle geometry. The wheelbase connects “how tight a circle?” to “how far should the wheels turn?” This is still a geometric request. Angle and movement-rate limits are applied next, and the actual vehicle can respond differently if the simplified no-slip model is inaccurate.

**What the objects store and how they combine:**

Wheelbase times requested scalar curvature is dimensionless. Arctangent converts that value into scalar steering angle. The output has one component because the bicycle representation summarizes front steering with one effective angle, rather than a matrix of separate tire forces.

An optional achieved-yaw feedback correction also exists, but its gain was zero in this record. It did not add an active yaw-control term to these laps.

The angle and slew limits are:

$$
\delta_{\mathrm{angle}}
=\operatorname{clip}(\delta_{\mathrm{geom}},-\delta_{\max},\delta_{\max}),
\qquad
\delta_{\mathrm{out}}=
\operatorname{clip}\!\left(
\delta_{\mathrm{angle}},
\delta_{\mathrm{prev}}-\dot\delta_{\max}\Delta t_\delta,
\delta_{\mathrm{prev}}+\dot\delta_{\max}\Delta t_\delta\right).
$$

**Every symbol:** $\delta_{\mathrm{angle}}$ is the angle-limited request in radians; $\delta_{\mathrm{geom}}$ is the geometric request in radians; $\delta_{\max}$ is the physical angle limit, 0.52 rad; $\delta_{\mathrm{out}}$ is the final physical steering request; $\delta_{\mathrm{prev}}$ is the previous physical steering request; $\dot\delta_{\max}$ is the steering slew limit, 1.2 rad/s; $\Delta t_\delta$ is the allowed actual steering interval in seconds, capped by sensor timeout; $\operatorname{clip}$ applies lower and upper bounds.

**Read it this way:** Apply two different restrictions: how far the steering can turn, then how far it may move since the previous request. At 1.2 rad/s over 0.05 s, the allowed request change is 0.06 rad. A sudden large request therefore takes several updates. Rate limiting can leave tracking error, which supervision must still monitor.

**What the objects store and how they combine:**

Each angle and limit is scalar. The first clipping operation bounds total steering angle. Multiplying allowable angular rate by elapsed interval produces an allowable angle change; subtract/add that change around the previous angle to build the second clipping interval. The output is one bounded steering request. These limits constrain a command; they do not update any covariance matrix.

The worker checks finite state shapes, valid periods, and generation identity. A generation change resets internal progress/median history so a stale result cannot be reused after supervision changes mode.

### 24.5 Steering command units differ from feedback units

The outgoing normalized command is:

$$
u_\delta=
\operatorname{clip}\left(\frac{\delta_{\mathrm{out}}}{g_{\mathrm{cmd}}},-1,1\right),
\qquad
\delta_{\mathrm{measured}}=g_{\mathrm{fb}}\,z_\delta.
$$

**Every symbol:** $u_\delta$ is the dimensionless simulator steering command; $\delta_{\mathrm{out}}$ is the physical steering request in radians; $g_{\mathrm{cmd}}$ is command-to-angle conversion, 0.5074420668 rad per normalized command; $\delta_{\mathrm{measured}}$ is effective measured steering angle in radians; $z_\delta$ is simulator steering feedback in its feedback units; $g_{\mathrm{fb}}$ is its separate conversion gain, 0.97; $\operatorname{clip}$ saturates the command between -1 and 1.

**Read it this way:** Translate physical steering angle into the simulator’s command scale, and translate feedback using its own calibrated scale. Think of two instruments with different graduations: their numbers cannot be interchanged just because both relate to steering. Clipping ensures an outgoing normalized request stays within the interface bounds, even when the geometric request is larger.

**What the objects store and how they combine:**

The command calculation divides one scalar physical angle by its calibration gain and clips the scalar result to normalized bounds. The feedback calculation multiplies a separate scalar sensor value by its own gain. These are two one-dimensional conversions with different coefficients, not two inverse applications of a common rotation matrix.

Using one gain for both directions would change the calibrated control loop. The normalized command may saturate even when the nominal geometric angle bound is slightly larger than the angle represented by command magnitude one.

## 25. The longitudinal PI controller

**The idea in everyday terms:** Steering decides where to aim; the speed controller decides how much throttle to request. Think of gently adjusting your foot to match a desired speed while anticipating a bend. The desired speed passes through several limits before the proportional–integral, or PI, calculation uses it. The integral remembers persistent error, but must be prevented from storing an impossible demand. Stop branches have separate authority to request zero throttle.

### 25.1 There are several speed layers

For this record, profile trust is off. The actual longitudinal request can therefore differ from the offline envelope because of:

1. Upcoming-envelope preview.
2. Initial path-capture cap.
3. Old-pose recovery cap.
4. The geometric worker's target-change limit.
5. The PI controller's own corner cap and continuous reference dynamics.
6. Obstacle or freshness supervision forcing zero throttle.
7. Maximum throttle and throttle slew limits.

The offline speed profile is a planning reference, not a bypass around the entire online controller.

### 25.2 Preview only lower upcoming speeds

The runtime takes the minimum cached envelope speed from current progress to a short distance ahead:

$$
v_{\mathrm{preview}}=
\min_{\zeta\in[s,\ s+\max(0,v)\tau_v]}v_{\mathrm{profile}}(\zeta).
$$

**Every symbol:** $v_{\mathrm{preview}}$ is preview-limited target speed in meters per second; $s$ is current progress in meters; $v$ is current measured forward speed in meters per second; $\tau_v$ is speed-reference preview time, 0.12 s; $\zeta$ is a distance coordinate over the preview interval; $v_{\mathrm{profile}}(\zeta)$ is the cached periodic speed envelope; $\min$ selects its lowest sampled/interpolated speed and $\max$ prevents a negative preview distance.

**Read it this way:** Look a short way ahead and take the lowest planned speed in that window. It is like noticing a lower speed sign before reaching it. At 4 m/s, a 0.12 s preview covers 0.48 m. A faster region ahead does not authorize early acceleration through a currently slower region.

**What the objects store and how they combine:**

The profile is a scalar speed function of distance. Speed-times-preview-time gives the forward interval length; the minimum operation selects the lowest speed among the cached/interpolated values in that interval. Even though a list of speeds is inspected, there is no weighted sum or matrix multiplication between those speeds.

The implementation includes both interval endpoints and interior samples at approximately 0.04 m spacing, wrapping at the seam. It anticipates slowing, not future acceleration.

### 25.3 Worker target ramp

The geometric worker limits ordinary desired-speed changes using configured acceleration/deceleration and its nominal 0.05 s control period. After a brief coast, it can use actual rolling speed as the ramp base rather than pretending the chassis speed became zero.

The worker never raises the desired request above the current envelope target. Steering rate uses the actual supplied interval, whereas this target ramp uses the nominal control period. That distinction matters when control cadence becomes irregular.

### 25.4 The PI loop's extra corner/stopping bounds

The general-purpose speed controller derives a stopping cap and a steering-based corner cap:

$$
d_{\mathrm{usable}}=\max(0,c_{\mathrm{free}}-m_{\mathrm{stop}}-\max(v,0)\tau),
\quad
v_{\mathrm{stop}}=\sqrt{2a_c d_{\mathrm{usable}}},
\quad
v_{\mathrm{turn}}=\sqrt{\frac{a_{\ell}}{\max(|\kappa_\delta|,10^{-6})}}.
$$

**Every symbol:** $d_{\mathrm{usable}}$ is remaining usable free distance in meters; $c_{\mathrm{free}}$ is the supplied clearance distance in meters; $m_{\mathrm{stop}}$ is the controller's stop-margin distance; $v$ is measured speed in meters per second; $\tau$ is its latency allowance in seconds; $v_{\mathrm{stop}}$ is stopping-distance speed cap; $a_c$ is positive coasting-deceleration magnitude in meters per second squared; $v_{\mathrm{turn}}$ is steering-derived corner speed cap; $a_{\ell}$ is configured lateral acceleration in meters per second squared; $\kappa_\delta$ is curvature inferred from the supplied steering angle, in inverse meters; $\max$ enforces nonnegative distance and numerical floors.

**Read it this way:** For the general speed-controller interface, reserve distance for margin and reaction delay, then calculate a stopping-related cap. Also infer a corner cap from the supplied steering. In this racing call, the clearance input is 100 m, so that stopping-distance cap is normally inactive. The separate LiDAR guard supplies the relevant obstacle supervision.

**What the objects store and how they combine:**

All operations are scalar. Subtract the stop margin and delay-travel distance from supplied free distance, floor at zero, and convert the remainder to a stopping-related speed by a square root. Separately divide lateral acceleration by steering-derived curvature magnitude and take a square root for turn speed. The two results are caps for later comparison, not entries of a state-transition matrix.

In the racing call, supplied clearance is **100 m**, so this particular distance cap is ordinarily nonbinding. That must not be confused with the separate active LiDAR obstacle guard.

The racing call supplies physical steering divided by 0.52 to the speed controller's normalized-steering interface. That interface reconstructs angle using its 0.52 rad maximum before taking tangent over wheelbase. This convention is separate from the calibrated 0.507442 command gain used to transmit steering.

### 25.5 Continuous reference limiting

With trust off:

$$
v_d=\min(v_{\mathrm{target}},v_{\mathrm{stop}},v_{\mathrm{turn}}),
\qquad
v_{\mathrm{ref}}^{+}
=\max\left(
\min(v_d,v_{\mathrm{ref}}^{-}+a_+\Delta t),
v_{\mathrm{ref}}^{-}-a_c\Delta t\right).
$$

**Every symbol:** $v_d$ is the locally desired speed in meters per second; $v_{\mathrm{target}}$ is the geometric worker's target speed; $v_{\mathrm{stop}}$ and $v_{\mathrm{turn}}$ are stopping and corner caps; $v_{\mathrm{ref}}^{-}$ and $v_{\mathrm{ref}}^{+}$ are the old/new internal PI speed references; $a_+$ is positive reference-rise acceleration in meters per second squared; $a_c$ is positive reference-fall/coasting limit in the same units; $\Delta t$ is actual PI update interval in seconds; $\min,\max$ apply those bounds.

**Read it this way:** First select the strictest local desired speed, then move the PI loop’s internal reference toward it at bounded rise and fall rates. Think of sliding a target marker instead of teleporting it. During ordinary slowing, the internal reference can briefly remain above the newly lower target. Explicit stop branches bypass ordinary gradual command reduction.

**What the objects store and how they combine:**

All speed references and caps are scalars. The first minimum selects a desired speed. Acceleration-times-duration and coasting-deceleration-times-duration are scalar permitted speed changes. The inner minimum limits upward movement toward the desired value, and the outer maximum limits ordinary downward movement. Superscripts minus/plus mean old/new values, not signs or matrix inverses.

This expression describes the continuous, non-near-zero branch. A near-zero desired speed takes the explicit stop branch.

Because the reference also falls gradually, it can temporarily exceed a newly lower target. “Continuous” is not identical to “instantly obey every lower target.” The obstacle/freshness stop branches are separate and force zero throttle.

### 25.6 PI plus feedforward

The basic speed-control calculation is:

$$
e_v=v_{\mathrm{ref}}-v,\qquad
I_{\mathrm{trial}}=\operatorname{clip}(I_{\mathrm{old}}+e_v\Delta t,-3,3),
\qquad
u_{\mathrm{raw}}=b_f+k_fv_{\mathrm{ref}}+k_pe_v+k_iI_{\mathrm{trial}}.
$$

**Every symbol:** $e_v$ is speed error in meters per second; $v_{\mathrm{ref}}$ is internal reference speed and $v$ is measured speed, both in meters per second; $I_{\mathrm{trial}}$ is the proposed integral of speed error; $I_{\mathrm{old}}$ is its previous value; $\Delta t$ is update interval in seconds; $\operatorname{clip}$ limits the integral to the configured numerical bounds -3 and 3, in integrated-error units; $u_{\mathrm{raw}}$ is the unsaturated dimensionless throttle; $b_f$ is feedforward offset; $k_f$ is speed feedforward gain; $k_p$ and $k_i$ are proportional and integral gains with units converting their respective terms to normalized throttle.

**Read it this way:** Add an approximate baseline throttle, a response to today’s speed error, and a response to accumulated past error. The proportional part reacts now; the integral part removes a persistent shortfall or excess. Clipping the trial integral limits its memory, while the later anti-windup rule decides whether that proposed memory update should actually be kept.

**What the objects store and how they combine:**

The error, integral, gains, and throttle are scalars. Error-times-duration is the new contribution to accumulated error; clipping restricts the trial memory. The feedforward gain converts desired speed into a throttle contribution, the proportional gain converts current error, and the integral gain converts accumulated error. Adding those three contributions and the offset gives raw throttle. No gain matrix mixes state coordinates here: each gain acts on its own scalar input.

The inherited SpeedConfig values used here are feedforward offset 0.008, speed feedforward gain 0.04, proportional gain 0.06, and integral gain 0.08. The racing node overrides limits such as maximum throttle, acceleration, lateral acceleration, and coasting deceleration, but does not replace those four PI/feedforward defaults.

Feedforward supplies approximate throttle for the requested speed. Proportional action reacts to current error. Integral action corrects persistent mismatch.

### 25.7 Throttle slew and anti-windup

Normal continuous-control throttle is bounded by:

$$
u_{\min}=\max(0,u_{\mathrm{prev}}-r_-\Delta t),
\qquad
u_{\max}=\min(u_{\mathrm{physical}},u_{\mathrm{prev}}+r_+\Delta t),
\qquad
u=\operatorname{clip}(u_{\mathrm{raw}},u_{\min},u_{\max}).
$$

**Every symbol:** $u$ is transmitted throttle before bridge quantization; $u_{\mathrm{raw}}$ is the unsaturated PI/feedforward request; $u_{\mathrm{prev}}$ is previous throttle; $u_{\min},u_{\max}$ are allowable command bounds; $u_{\mathrm{physical}}$ is maximum normalized throttle, 0.6; $r_+$ is throttle rise rate, 0.1 normalized units per second; $r_-$ is normal continuous throttle fall rate, 0.12 normalized units per second; $\Delta t$ is actual update interval in seconds; $\min,\max,\operatorname{clip}$ apply the bounds.

**Read it this way:** Keep throttle within the physical cap and within a small change from its previous value. At a 0.05 s update, normal rise and fall bounds allow changes of 0.005 and 0.006 respectively. If throttle is already limited, avoid integrating an error that demands still more unavailable throttle. Explicit stops can request zero without waiting for this normal ramp.

**What the objects store and how they combine:**

Rise/fall rates times elapsed time produce scalar throttle changes. Add or subtract them around previous throttle, combine with physical bounds, then clip the raw request to that interval. The output is scalar throttle. Although the variable names use min and max subscripts, they are command bounds, not minimum/maximum eigenvalues of a matrix.

The integral is committed only when unsaturated or when the error would move it back out of saturation. This anti-windup prevents the controller from accumulating a large hidden demand that cannot be applied.

Invalid/nonfinite input, negative reverse speed beyond tolerance, or an interval outside zero to 0.25 s resets the speed loop and returns zero throttle. A supervisor obstacle or freshness stop bypasses gradual normal throttle-fall behavior.

## 26. Supervision, obstacle evidence, and stopping

**The idea in everyday terms:** Supervision keeps asking whether ordinary tracking is still appropriate. It checks the estimated current car body, recent obstacle evidence, and the information needed to drive. Picture a second observer who can interrupt the pace plan when conditions no longer support it. These checks use their own thresholds and timing rules. Zero throttle requests coasting; it does not instantly erase momentum or guarantee a safe stopping path.

### 26.1 Current body clearance versus planning clearance

Planning validates a complete future path with the approximately 0.1950 m sampling-adjusted requirement. Runtime checks the estimated current body against a separate hard margin.

The runtime margin calculation is:

$$
m_{\mathrm{preferred}}=m_s+m_\ell,
\qquad
m_{\mathrm{hard}}=m_{\mathrm{preferred}}-m_{\mathrm{slack}}.
$$

**Every symbol:** $m_{\mathrm{preferred}}$ is the preferred current-body clearance in meters; $m_s$ is wall safety margin, 0.06 m; $m_\ell$ is localization allowance, 0.10 m; $m_{\mathrm{slack}}$ is allowed consumption of localization allowance, 0.08 m in this controller; $m_{\mathrm{hard}}$ is the resulting runtime hard threshold, 0.08 m.

**Read it this way:** Runtime clearance uses a preferred extra margin and permits a bounded amount of the localization allowance to be consumed. Here 0.16 m minus 0.08 m leaves a hard threshold of 0.08 m. This does not shrink the car, whose footprint is already checked, or replace the larger sampling-adjusted planning requirement.

**What the objects store and how they combine:**

The margins are scalar distances. Add safety and localization allowances, then subtract the permitted slack to obtain the hard threshold. Slack is a distance budget in this formula, not an optimized matrix or a reduction of the footprint dimensions. The computed threshold is compared with current-body clearance elsewhere.

Slack is constrained not to exceed the localization allowance; it cannot consume arbitrary physical body size or all safety margin. Pure pursuit does not solve for online MPC slack, but it still uses the shared hard-threshold computation.

If an accepted map anchor is older than the ordinary sensor timeout, the controller marks localization recovery and adds uncertainty:

$$
\rho_p=0.015+0.06(a_p-0.3)+0.02v a_p.
$$

**Every symbol:** $\rho_p$ is additional position-uncertainty radius in meters during recovery; $a_p$ is current accepted-map-pose age in seconds, above 0.3 s in this branch; $v$ is measured speed in meters per second; 0.015 is a base radius in meters; 0.06 is uncertainty growth in meters per second; 0.3 is the ordinary timeout in seconds; 0.02 is a dimensionless speed-distance scaling coefficient.

**Read it this way:** When the last accepted map anchor is older, reserve extra room because carrying it forward becomes less certain. Both elapsed time and speed-distance contribute. For example, at age 0.5 s and speed 4 m/s, this recovery formula adds 0.067 m. That is a designed uncertainty allowance, not a direct measurement of the actual position error.

**What the objects store and how they combine:**

The output is a scalar additional radius. Age beyond the timeout times the growth coefficient gives one extra distance. Speed-times-full-age times its dimensionless coefficient gives another. Add both to the base radius. This is a conservative allowance formula, rather than the covariance update $FPF^\mathsf T+Q$; it does not store separate x/y variances or correlations.

Outside recovery this additional radius is zero. The current-body hard margin increases by this radius.

A tracking-error magnitude above 0.65 m, heading error above 1.2 rad, or body clearance below the adjusted hard threshold latches a stop. Arming also requires fresh localization and body clearance; a map-valid path does not imply the current starting pose is valid.

### 26.2 Obstacles are checked at the scan's own time

The obstacle guard finds a recent scan with its corresponding accepted map pose, or a bounded propagated map pose at the scan timestamp. It waits briefly for registration rather than projecting an old scan from the current car pose.

If no suitable timestamped scan is available, it can coast while reporting that reason. That is an active runtime behavior outside the offline velocity profile.

### 26.3 Distinguishing a mapped wall from new obstacle evidence

LiDAR endpoints are transformed into the map. Known wall returns within registration uncertainty are filtered out:

$$
\epsilon(d)=\epsilon_t+2d\sin(\epsilon_\psi/2).
$$

**Every symbol:** $\epsilon(d)$ is endpoint registration-uncertainty distance in meters; $d$ is range from the scan origin in meters; $\epsilon_t$ is translation tolerance in meters, built here from 0.12 m plus localization margin and current recovery uncertainty; $\epsilon_\psi$ is yaw tolerance, 0.03 rad; $\sin$ gives the displacement bound induced by angular error; 2 is the chord-geometry factor.

**Read it this way:** A small heading error moves a distant laser endpoint farther sideways than a nearby one. Combine that range-dependent effect with translation tolerance before deciding whether a return could be an ordinary mapped wall. This reduces false obstacle alarms from imperfect registration, but also means the filter has an uncertainty region rather than perfect knowledge of what every return represents.

**What the objects store and how they combine:**

Translation tolerance and range are scalar distances; yaw tolerance is a scalar angle. The sine term converts half that angle into the chord factor, and twice range times that factor gives the possible endpoint displacement due to rotation. Add the translation tolerance to obtain a scalar registration tolerance. The addition combines allowances, not error covariance matrices.

Only returns sufficiently deep inside mapped free space survive as novel obstacle evidence. This does not prove that all discarded returns are harmless, nor that every surviving return is a real obstacle; bad registration can still create false evidence.

### 26.4 Route-tube preview

The stopping preview is:

$$
d_{\mathrm{preview}}=\frac{v^2}{2a_c}+0.55v+0.4.
$$

**Every symbol:** $d_{\mathrm{preview}}$ is forward obstacle-preview distance in meters; $v$ is measured forward speed in meters per second; $a_c$ is positive configured coasting-deceleration magnitude in meters per second squared; 0.55 is a delay/confirmation allowance in seconds; 0.4 is an extra distance allowance in meters.

**Read it this way:** Look far enough ahead to cover modeled coasting distance, delay/confirmation travel, and an extra buffer. With 4 m/s and 1.7 m/s² coasting deceleration, this is about 7.31 m. That is the preview horizon used by the guard under those illustrative conditions, not a measured guarantee that the car stops within that distance.

**What the objects store and how they combine:**

Speed squared divided by twice the positive coasting deceleration estimates slowing distance. Multiplying speed by 0.55 s adds delay/confirmation travel; 0.4 m adds a fixed distance allowance. Their scalar sum sets preview length. The squared speed is used for a stopping model and does not denote uncertainty variance.

The preview checks a conservative tube around the route, not a single straight laser ray. Its radius includes physical half-width, safety allowance, discretization allowance, and an extra bend/vehicle-overhang term.

The bend allowance is:

$$
b_{\mathrm{bend}}=
\frac{\tfrac12\kappa_{\mathrm{peak}}r_o^2}
{\max(0.1,1-\kappa_{\mathrm{peak}}b)},
\qquad
r_{\mathrm{tube}}=b+m_s+0.04+b_{\mathrm{bend}}+0.02.
$$

**Every symbol:** $b_{\mathrm{bend}}$ is an overhang-related tube allowance in meters; $\kappa_{\mathrm{peak}}$ is maximum absolute route curvature in inverse meters; $r_o$ is the larger longitudinal overhang distance from the rear axle, in meters; $b$ is body half-width in meters; $r_{\mathrm{tube}}$ is obstacle-tube radius in meters; $m_s$ is wall safety margin in meters; 0.04 and 0.02 are additional distance allowances in meters; 0.1 is a dimensionless denominator floor; $\max$ selects that floor or the curvature/width factor.

**Read it this way:** Widen the obstacle-check corridor to represent the whole body and extra sideways sweep in bends. A long front overhang does not follow the rear-axle centerline exactly. The bend term accounts conservatively for that difference. The tube is an efficient geometric approximation used for preview; it is distinct from dense full-footprint planning validation.

**What the objects store and how they combine:**

All inputs and outputs are scalars. Curvature times longitudinal-overhang distance squared produces a distance-scaled bend allowance; the denominator adjusts it using width and curvature, with a numerical floor. Add that result to physical half-width and the other allowances to obtain one tube radius. A tube around a curve is a geometric region, not a covariance ellipse or a matrix of body points.

A KD-tree maps each return to the cached route samples. Cyclic phase then selects points in the forward stopping region plus a bounded rear-body region. Work is bounded primarily by LiDAR return count rather than thousands of repeated swept-body poses; a stopping distance longer than a lap does not repeatedly scan the loop.

### 26.5 Confirmation is independent evidence, not repeated control ticks

Normally, two different scans must show nearby relevant obstacle points. Their gap must be at most 0.25 s and their points within 0.2 m. A return within 0.65 m of the scan origin bypasses the ordinary confirmation wait.

Reusing the same scan on several control ticks does not create multiple confirmations.

The guard can force zero throttle without altering the stored velocity profile. That distinction is essential when investigating inconsistent corner entry or lap times.

### 26.6 Stopping while the chassis is still moving

Zero wheel rotation does not always mean zero chassis motion. The stop path compares independent scan/fused speed indications and can keep steering along the saved curve with zero throttle.

Path-guided coasting is bounded to three seconds and ends below about 0.15 m/s. If current state is unavailable, a brief steering hold is allowed only with fresh motion/scan feedback and at most about 0.25 s since its last valid update.

Collision/reset/epoch-change stops cancel this continuation. It is a bounded steering behavior while coasting, not a guarantee of a collision-free stopping trajectory.

### 26.7 Known non-terminal unhealthy states

The frozen runtime can remain enabled but unhealthy with zero throttle and no terminal fault for some persistent input/localization failures, such as an expired accepted map pose. The supervisor normally exits on a fault, child failure, or completion; a null fault can therefore leave it waiting.

The projection-specific watchdog does not cover all these reasons. This known limitation explains why “the car froze” can occur without a collision and without a traceback.

## 27. Timing, watchdogs, and performance optimizations

**The idea in everyday terms:** A correct decision can become wrong if repeated twice for the same instant, delivered too late, or sent by the wrong controller. Timing and ownership rules address those problems. A command lease is permission to keep using a recent command for a bounded time; a heartbeat refreshes it only under stated conditions. These rules control freshness and authority rather than creating new sensor information.

### 27.1 Duplicate physics ticks do not advance control

ROS simulation timers can fire more than once after one clock update. If elapsed physical time is at most one microsecond, the tracker skips another control-state update. It must not advance steering/reference ramps twice or feed zero elapsed time to the PI loop, whose invalid-period branch resets it.

A backward physics-clock step beyond roundoff latches a reset/relocalization stop.

### 27.2 The steady heartbeat is a lease refresh

A separate approximately 0.05 s steady-time heartbeat refreshes the bridge's command pair only while the cached command is still recent in physics time and scan/steering feedback are fresh.

It does not recompute steering, advance progress, or pretend another physical measurement happened. Its cached-command physics-age bound is 0.15 s.

This separates “the command is still current but physics time has not advanced” from “the controller has disappeared.” It cannot recover measurements never delivered.

### 27.3 Bridge ownership and command freshness

Exactly one publisher per throttle/steering topic must belong to the same required owner, normally /race_driver. DDS writer identities are checked as well as node names. Publisher topology changes invalidate both cached channels until a fresh pair arrives.

Commands must be finite and within normalized bounds. Source-age checks account for transport delay rather than renewing a stale command merely because it arrived now.

The bridge uses a monotonic wall-clock timeout, default 0.25 s. If either channel expires, both outgoing commands become zero. Reconnect/disconnect also invalidates the pair.

Accepted actuator values are rounded to three decimal places in the safety gate. This is command quantization; neither the planner's floating-point precision nor the physical response is transmitted at infinite resolution.

### 27.4 Result age and generation identity

The shared tracker checks result generation against the current control generation and rejects stale results. Accepted results must be young enough; continued use also has a bounded command lease.

Mode transitions increment the generation and clear cached results. An old result from before a stop cannot silently restart motion.

### 27.5 Compute budget and I/O choices

The system contains several distinct optimizations:

- Disable camera decoding when images are not needed.
- Avoid publishing simulator world/wheel transforms that could conflict with sensor-only frames.
- Precompute static-map distance fields, wall geometry, route samples, and KD-trees.
- Publish the immutable racing map once with transient-local delivery.
- Keep small sensor queues and reject old backlog.
- Fit at most one map scan per processing callback.
- Use 3-D pose solves for scan alignment, not a huge online graph during racing.
- Use deterministic geometric pure pursuit rather than the optional online optimizer for this lap.
- Limit linear-algebra thread counts in launch/replay environments to avoid oversubscription.
- Use sparse QPs and scaled variables offline.
- Reuse reduced spline responses and identical-control evaluation caches.
- Atomically replace progress/checkpoint files instead of exposing partly written previews.
- Stream planner output and flush diagnostic lines so long stages remain observable.

These choices reduce overhead or improve numerical behavior. They are not all independently benchmarked contributors to a particular number of milliseconds saved.

## 28. What makes a lap verified and replayable

**The idea in everyday terms:** A displayed fast time is only a candidate. Qualification asks whether the whole lap had acceptable tracking and inputs, then archive promotion waits for the session to finish normally. The saved profile is like a sealed experiment folder containing the ingredients and evidence. Checksums detect changed bytes. They help reproduce the software setup, while simulator timing and physical response can still vary.

### 28.1 Clean-lap selection is stricter than the display's “best lap”

The CleanLapBest state machine watches atomic lap telemetry and control status. It skips the first crossing, tracks the interval between later crossings, and rejects laps spanning:

- A collision-counter change.
- A reset/epoch change or decreasing lap counter.
- Invalid or out-of-order physical time.
- Missing whole lap counts.
- Localization recovery.
- Startup path acquisition.
- A control fault or unavailable inputs.
- A pace change.
- Tracking error at or above 0.15 m.

Unity's reported completed-lap duration must agree with the observed crossing interval:

$$
|T_{\mathrm{Unity}}-T_{\mathrm{cross}}|
\leq\max(0.15,\ 0.02T_{\mathrm{Unity}}).
$$

**Every symbol:** $T_{\mathrm{Unity}}$ is Unity's reported last completed-lap time in seconds; $T_{\mathrm{cross}}$ is the interval between corresponding observed lap crossings in seconds; absolute-value bars take duration discrepancy; 0.15 is a fixed tolerance in seconds; 0.02 is a dimensionless relative tolerance; $\max$ allows the larger tolerance.

**Read it this way:** Compare two descriptions of the same completed lap: Unity’s reported duration and the time between observed crossings. For 12.1423 s, the relative allowance is about 0.243 s, larger than the fixed 0.15 s allowance. Agreement supports timing consistency, but collision, tracking, input-health, and normal-session-completion checks are still required.

**What the objects store and how they combine:**

Both lap durations are scalars. Subtract them and take magnitude. Multiply Unity duration by the relative tolerance and compare it with the fixed tolerance, keeping the larger. The inequality then returns one consistency decision. It combines two timing descriptions; it does not average their values to produce a replacement lap time.

The recorded 12.1423 s candidate occurs at lap count two. Its startup/joining partial lap is not used as the record.

### 28.2 Promotion happens after a normal finish

A completed clean candidate is promoted only if the session finishes normally and it beats the selected track's previous verified best. A quick lap followed by a failed session is not automatically treated as a verified new profile.

The archive operation stages a new directory, validates its contents, writes checksums, and renames it into the library. It never overwrites the old record in place.

### 28.3 What is frozen

The profile includes:

- Map YAML and image, plus available serialized mapping data.
- Curve/control nodes and spline knots.
- Route/report/corridor files.
- Exact sampled speed-envelope arrays.
- Effective controller and input/localizer parameter files.
- Recorded encoder conversion and explicit calibration snapshot.
- Python runtime source copied at archive creation.
- Dependency-version metadata available to the archiver.
- Session, generated-run, candidate, and evaluation evidence.
- SHA-256 checksums.

The frontend is normalized to an explicit scale, no external mutable calibration path, and disabled scale refinement. Future promotion prefers the run-local effective calibration output.

The replay shell puts the frozen runtime ahead of the installed package in Python's import path. Updating current source or rebuilding a package therefore does not silently rewrite an existing profile's controller implementation.

### 28.4 What is not frozen

An archive is not a complete simulator/OS/hardware snapshot. It does not force identical frame rate, CPU scheduling, network delivery, tire transients, graphics settings, initial reset accuracy, or every system library binary.

The same bytes and settings are a necessary reproducibility tool, not a guarantee of the same physical feedback sequence or exact lap time.

## 29. Why the estimate and the actual lap differ

**The idea in everyday terms:** A travel plan assumes ideal execution of its simplified model; an actual driver deals with delays, imperfect position estimates, and actuator limits. The same distinction applies here. The estimated and measured times answer different questions. Their difference is useful evidence that the model and full closed loop differ, but it does not tell us which one effect caused how much of the gap.

The model predicted 11.1233 s; the accepted lap was 12.1423 s. The roughly 1.0190 s gap does not by itself identify one bug.

The planner assumes its speed-envelope model can be followed along the validated curve. The real closed loop additionally includes:

- Measured rather than ideal position and speed.
- Limited sampling/processing cadence.
- Pose propagation error and possible slip.
- Calibrated steering response and transport delay.
- Pure-pursuit path error and corner transitions.
- Throttle dynamics and finite available commands.
- Preview, reference ramps, and steering-derived speed caps.
- Obstacle and localization supervision.

The planned reference length is not necessarily the exact distance traveled by the real car, so dividing its length by measured lap time is only a descriptive average relative to the planned route.

There is no experiment here that cleanly attributes the actual record to one parameter change. The report supports the planning-stage estimated improvements; the session evidence supports the measured clean result. Those are different types of evidence.

## 30. One complete control-cycle walkthrough

**The idea in everyday terms:** Follow one decision all the way from a sensor packet to the next motion. Each stage passes information to the next, while checks can interrupt normal driving. The example numbers are teaching aids. In the running system these jobs have different update timings, so the ordered walkthrough explains dependencies rather than promising that every sensor produces a new reading on every control tick.

The following is the actual branch structure in conceptual order, with illustrative values rather than a fabricated telemetry row:

1. **A new simulator packet arrives.** Its sensors receive one physical timestamp; the bridge publishes them.
2. **The odometry frontend updates buffers.** It pairs encoders, validates gyro input, and aligns recent scans when available.
3. **The localizer fits a timestamp-matched scan.** An accepted fit produces a rear-axle map pose at that scan's acquisition time.
4. **The control tick sees genuinely newer physics time.** A duplicate timestamp would skip state advancement.
5. **Input health is checked.** Missing/stale motion, scan, steering, odometry health, or localization can prevent a normal tracking command.
6. **The old map pose is propagated to now.** Suppose the car is traveling about 4 m/s; this uses measured historical speed and yaw/steering, not a guess that the old position is current.
7. **Progress is projected.** Heading and continuity prevent a neighboring track-leg jump.
8. **The current full body is checked.** Excess error or insufficient clearance latches a stop.
9. **The obstacle guard checks recent registered scans.** A confirmed novel return inside the route preview can request coasting.
10. **The speed target is chosen.** Cached envelope preview, capture, and recovery limits are applied.
11. **Pursuit chooses a target.** At a 4 m/s steering median, the recorded lookahead is 1.6 m. The target is that far ahead in arc length, not necessarily 1.6 m away in a straight chord.
12. **Curvature feedback/feedforward is combined.** The actual/nominal pursuit difference responds to path error; previewed reference curvature supplies turn shape.
13. **Angle and slew bounds are applied.** A mathematically requested turn is not allowed to instantaneously move the steering rack.
14. **The PI loop compares target with measured speed.** Feedforward, proportional/integral action, anti-windup, and actuator slew limits produce throttle.
15. **Commands are published and recorded.** The command history records the applied request used by future actuator-state reconstruction.
16. **The bridge applies ownership/freshness checks and quantization.** Only its valid paired command reaches Unity.
17. **Motion changes the next observations.** This closes the feedback loop.
18. **Lap and status monitors update evidence.** A full qualified lap may become a clean candidate; normal completion can later freeze a record.

This is why the algorithm cannot be reduced to “run a spline at its speed profile.” State estimation, actuation, timing, and supervision continuously affect execution.

## 31. Microoptimization and validation inventory

**The idea in everyday terms:** Use this inventory as an index after you understand the main story. Some entries save computation; others protect data consistency or reject unsafe proposals. Those are different benefits. A smaller matrix can make a decision cheaper, but the validation rules still decide whether it is acceptable. The numerical tolerance table records software thresholds, not the number of physically accurate digits in a sensor reading.

This inventory is deliberately explicit. “Active” means the frozen code/configuration contains and selects the behavior; it does not claim that its exceptional branch triggered during the record.

| Piece | What it changes or avoids | Authority/limitation |
|---|---|---|
| Every-third-beam scan points | Fewer points in correspondence work | Quality/overlap thresholds still required |
| Minimum pooling for mapping scans | Reduces reactive-control beam count conservatively | Nearby obstacle return wins over a longer neighbor |
| Nearest-neighbor KD-trees | Avoid all-pairs wall/route comparisons | Does not solve correspondence ambiguity by itself |
| Bounded timestamp buffers | Limits memory and supports interpolation | Missing brackets remain missing |
| Same-window encoder/scan comparison | Avoid false disagreement from unlike averaging windows | Weak geometry disables unsupported comparisons |
| Midpoint timestamp for averaged scan velocity | Represents the measurement's real interval | Does not eliminate its averaging delay |
| Partial-geometry eigenspace solve | Avoid false forward fixes from parallel walls | Carries uncertainty rather than inventing observability |
| Independent scan-match retry seed | Distinguishes a bad initial guess from a bad scan | Original validation gates remain |
| Static occupied-wall contours | Avoid fitting free/unknown boundaries as walls | Depends on map quality |
| Map-normal diversity and hysteresis | Suppresses pixel-induced false longitudinal correction | Not a global localization guarantee |
| Three distinct correction confirmations | Rejects isolated large pose jumps | Can delay or refuse a genuinely needed correction |
| One map fit per callback | Avoid old-work bursts competing with control | Some old scans are deliberately dropped |
| Small racing scan queue | Keeps processing near current observations | Very long transport gaps still cannot be repaired automatically |
| Immutable retained map publication | Avoid repeated raster copies and rebuilds | Racing map stays fixed |
| Precomputed map distance transform | Fast many-point body checks | Conservative correction and raster limitations remain |
| Start-seeded component selection | Ignore disconnected exterior free patches | Selected loop must still pass topology gates |
| Unknown-pixel sentinel handling | Prevent accidental unknown-to-free reclassification | Intentionally conservative |
| Periodic spline interpolation | Smooth position/tangent/curvature at seam | Between-node geometry still needs checking |
| Dense distance-to-parameter lookup | Fast arc-length queries at runtime | Numerical approximation, not symbolic inversion |
| Analytical curvature/heading Jacobians | Avoid perturbing every node for these derivatives | Exact for the fixed spline basis being linearized |
| Sparse QP blocks | Lower storage/solve overhead | Numerical tolerances still matter |
| Drop negligible Jacobian tails | Preserve practical sparsity | Uses very small numerical thresholds |
| Positive objective normalization | Avoid arbitrary objective scale stalling dual residuals | Does not relax constraints |
| Relative squared-speed variables | Improve geometry/speed variable scaling | Actual nonlinear envelope remains final objective |
| Five-second inner solver caps | Bound a QP call's consumption of search time | Limited status is neither proof of infeasibility nor acceptance |
| Backtracking | Try smaller nonlinear steps | Requires actual descent/validation |
| Three QP rebuild retries | Refine a rejected local model | Bounded; not endless retrying |
| Up to eight dense critical witnesses | Expose missed path/body locations | Diagnostics augment the next model |
| At most 24 retained rejected witnesses | Learn clearance constraints without unbounded growth | Dense validation still checks everything |
| Quadratic/quartic steering shaping | Reduce expensive steering variation/peaks | Must improve real envelope time |
| Knot blending | Improve between-node geometry without moving corridor rays | It changes the spline, so it must be revalidated |
| Reduced direct controls | Search broad shapes with fewer variables | Local multistart search, not global optimality |
| Precomputed direct geometry responses | Avoid rebuilding full bases repeatedly | Specific to the current resolution/anchor |
| Last-evaluation direct cache | Reuse objective/constraints at identical controls | Cache invalidates when controls change |
| Vectorized squared-speed envelope | Efficient forward/backward grip reachability | Raises if convergence is not reached |
| Whole-loop cyclic passes | Handle braking/acceleration across the seam | No arbitrary zero-speed start constraint in a rolling lap |
| Best validated incumbent retention | Keep a faster safe candidate despite later rejection/timeout | No unsafe-reference fallback |
| Atomic best-path checkpoint | GUI does not read a half-written preview | Preview is diagnostic, not a verified racing record |
| Flushed stage/rejection diagnostics | Show whether work is search, validation, retry, or output | Log wording does not replace actual validation |
| Pure pursuit selected for runtime | Avoid online nonlinear optimization for this lap | Geometric feedback has its own tracking limitations |
| Three-sample steering-speed median | Reject isolated steering-geometry speed spikes | Longitudinal loop still gets its measured speed |
| Curvature feedforward minus nominal chord | Reduce changing-curvature pursuit bias | Does not remove pose error or tire limits |
| Separate command/feedback steering gains | Preserve identified actuator conventions | Not interchangeable with the 0.52 angle bound |
| Measured-motion pose propagation | Account for old scan-pose acquisition time | No propagation through arbitrary gaps |
| Gyro/kinematic yaw choice | Prefer achieved rotation where timestamp quality allows | Kinematic fallback is not a slip model |
| Duplicate-clock guard | Avoid double ramp/integral advancement | Does not invent a new physical sample |
| Steady command heartbeat | Keep a still-valid command lease during timer scheduling gaps | Bounded by physical age and fresh feedback |
| DDS publisher ownership | Avoid competing controllers on one car | Ambiguity causes zero commands |
| Wall-time command expiry | Stop stale transport/controller output | Zero throttle means coast |
| Command generation IDs | Reject results from a previous tracking mode | Must agree with the current supervisor generation |
| Startup alignment cap | Join a route gently if initially misaligned | Not active forever after sustained alignment |
| Runtime profile preview | Cover response delay before a lower envelope target | Does not anticipate acceleration |
| PI anti-windup | Avoid storing unappliable throttle demand | Cannot correct a persistently wrong speed measurement |
| Throttle rise/fall limits | Smooth ordinary commands | Explicit stop branches bypass normal ramping |
| Route-tube obstacle check | Bounded work for curved stopping preview | Conservative geometric approximation |
| Registration-aware novel-return filter | Suppress mapped-wall evidence within uncertainty | Raw scans are needed to diagnose false positives conclusively |
| Distinct-scan obstacle confirmation | Avoid counting one scan repeatedly | Urgent close returns bypass ordinary confirmation |
| Path-guided zero-throttle coasting | Avoid instantly straightening in a turn during a bounded stop | Not guaranteed braking/stopping safety |
| Clean-lap state machine | Exclude startup, reset, mixed-pace and failed laps | Relies on observed telemetry and configured gates |
| Exact profile reconstruction | Detect route/controller/envelope mismatch before arming | Does not freeze timing or simulator dynamics |
| Explicit archived encoder conversion | Avoid later global-calibration drift in replay | New unrelated workflows may use different calibration |
| Staged immutable archives and hashes | Preserve evidence and old records | Source/parameter reproducibility is not full-system determinism |
| Owned-process cleanup | Avoid stale bridge/controller children after shutdown | Process ownership is checked; unrelated processes are not arbitrary cleanup targets |

### 31.1 Checks that are easy to misinterpret

- **“QP runtime limit reached”** can still yield a useful direction; subsequent nonlinear validation decides.
- **“Solver success”** does not imply a faster or safe exported path.
- **“tracking_valid”** and the most recent match's **“valid”** are not identical fields; a brief rejected fit can coexist with a still-recent accepted correction.
- **“speed_m_s = 0” in a nontracking status** can be a default status value, not proof the physical car is stationary. Check independent measured-motion fields.
- **“pace = 12”** is a ceiling; the record's planned peak was about 7.05 m/s.
- **“nmpc_tracker”** is a node/class family name; the active backend was pure pursuit.
- **“simulation_validated = false” in generation metadata** describes the offline candidate's origin. The later verified profile carries its measured race evidence separately.
- **A millimeter-scale clearance rejection** can be a real configured-margin failure, even if visually insignificant. It is not permission to silently weaken the gate.
- **A low ICP residual on a straight** does not establish accurate forward localization.
- **A command watchdog stop** does not imply a geometric collision.

### 31.2 Numerical tolerances and smaller guards

The distinctions below matter when reading optimization logs. A tiny QP tolerance and a physical wall margin solve different problems; one should not be substituted for the other.

| Location | Numerical or structural detail | Purpose |
|---|---|---|
| Periodic path construction | At least eight finite 2-D nodes; consecutive/cyclic edges at least about one micrometer | Reject duplicate/degenerate controls |
| Path evaluation | Tangent magnitude below about 0.00001 is rejected | Prevent unstable curvature at a cusp |
| Curvature linearization | Squared tangent magnitude below 0.00000001 is rejected | Prevent singular analytical derivatives |
| Corridor input | Offset shape, width shape, and unit normals checked; normal norm tolerance about 0.00001 | Avoid silently optimizing malformed geometry |
| Standalone component selection | Largest unseeded component must cover at least 98% of observed free space | Reject ambiguous disconnected maps |
| Topology | Exactly one infield over 0.5 m²; track must not touch raster border | Restrict input to a supported closed circuit |
| Boundary ray sampling | One-third raster-cell increments | Resolve width without assuming interpolated free space |
| Arc sampling | At least 4000 dense intervals, or twenty per path node | Build stable distance/parameter lookup |
| Dense body witnesses | Up to eight limiting poses, separated cyclically by about 0.15 parameter units | Avoid filling the witness set with the same location |
| Seam validation | Position and first/second derivative discrepancy below 0.0000001 | Reject a discontinuity at the loop boundary |
| Geometric seed QP | Absolute/relative tolerance 0.000001; at most 20,000 QP iterations | Numerical solve settings, not acceptance authority |
| Geometric regularizer | Quadratic identity addition 0.00002 before positive normalization | Reduce numerical singularity |
| Smoothing QP | Absolute/relative tolerance 0.000001; at most 10,000 QP iterations | Shape a smooth seed efficiently |
| Smoothing regularizer | Identity addition 0.001 before normalization | Stabilize the local least-squares model |
| Timing QP | Absolute/relative tolerance 0.0001; at most 3000 QP iterations | Balance local direction accuracy with bounded work |
| Timing speed positivity | Squared-speed lower floor 0.01 | Keep time derivatives away from zero-speed singularities |
| Sparse Jacobian pruning | Geometric/smoothing entries below about 0.00000001; timing block entries below about 0.000000001 | Remove numerically irrelevant matrix tails |
| OSQP adaptation | Adaptive-rho interval 50 and polishing enabled | Numerical solver convergence aids |
| Geometric/smoothing line search | Scales one through 1/64 by halving | Reduce reliance on a bad full local step |
| Timing line search | Scales one through 1/128 by halving | Extra opportunities for a small valid time descent |
| Rebuild retries | At most three; only while trust region exceeds about 0.005 m and budget/iterations remain | Bound rejection recovery |
| Steering smoothing acceptance | Actual estimated improvement above about 0.00001 s | Avoid claiming insignificant numerical changes as progress |
| Direct incumbent acceptance | Improvement above about 0.00001 s, then independent validation | Retain only a useful checked candidate |
| Direct SLSQP | Objective tolerance 0.000002 and finite-difference control step 0.00002 | Local nonlinear search settings |
| Direct geometry collocation | At least 256 poses or three per original control node | Search guidance before dense validation |
| Direct tangent constraint | Tangent magnitude at least 0.05 in its parameterization | Keep search away from collapsed tangents |
| Sprint/minimum-time envelope | Squared-speed change below 0.0000000001 | Convergence test before returning the envelope |
| Input freshness | Ordinary timeout 0.3 s; frozen map anchor prediction cap 0.9 s | Distinguish recent local motion from an older global anchor |
| Gyro propagation | Latest yaw data about 0.12 s old at most, no relevant gaps above about 0.15 s | Prefer measured rotation only while supported |
| Causal measurement ordering | About 0.005 s clock-order allowance | Accommodate packet delivery order without arbitrary future data |
| Stamped steering | Correct base frame/name, one finite position, magnitude within one, bounded timestamp offset | Reject malformed or unrelated actuator feedback |
| Arming body check | About 0.001 m numerical tolerance below the computed hard threshold | Initialization tolerance, not a new planning margin |
| Result acceptance | Matching generation and result age below about 0.30 s | Reject stale computation |
| Continued command use | Lease derived from solve deadline plus model timestep plus 0.05 s | Prevent indefinite reuse of an old result |
| PI update | Positive interval no larger than 0.25 s | Reject an invalid integration step rather than winding up |
| Bridge values | Finite normalized commands within [-1, 1], checked source age, single paired owner | Constrain what actually leaves the bridge |
| Path-file loading | Schema version, map frame, validation flag, map hash; NumPy pickle loading disabled | Prevent mismatched/unsafe artifact interpretation |
| Startup stack check | Refuse conflicting bridge/controller/localizer/SLAM owners | Avoid two active control stacks |

For tiny numerical tolerances, the stated decimal values describe implementation checks in their relevant variable units. They do not make sensor measurements physically accurate to that many decimal places.

## 32. Other selectable or unused pieces

**The idea in everyday terms:** The repository contains several alternative tools, like a workshop containing more than the tools used for one repair. This section separates what each option does from whether it contributed to this record. That distinction is especially useful for names such as NMPC and straight sprint: a sophisticated algorithm being available does not make it the active steering method or the source of the retained route.

The following is intentionally a shorter inventory than the main pipeline explanation.

| Piece | What it does | Relationship to 12.1423 s |
|---|---|---|
| Original generator | Minimum-curvature seed plus shared lap-time refinement and original speed-envelope strategy | Selectable alternative; not this record's selected strategy |
| Straight-line sprint | Adds a straightness-seeking local merit term, then time refinement; uses improved grip envelope | Selectable alternative; not this record's generator |
| Conservative corridor/reference output | Builds geometry without normal racing-line optimization | Planning/debug option; not the final record curve |
| Direct multistart refinement | Additional reduced-control SLSQP after the shared warm start | Selected pipeline stage, but no retained improvement in this specific run |
| Realtime nonlinear MPC | Warm-started model rollout, condensed Gauss–Newton/SQP, OSQP control step, nonlinear validation | Optional tracking backend; inactive for this record |
| Offline nonlinear/IPOPT comparator | More expensive model-based comparison in nonlinear_mpc | Diagnostic/comparison machinery, not the record's online steering |
| Blended/dynamic bicycle model | Tire-force-related state model, mass/inertia/stiffness parameters | Relevant to alternate model-based control; not an active tire-force optimizer in pure pursuit |
| odometry_tf state source | Use filtered odometry plus TF and model propagation | Selectable alternative; record used map_pose |
| Yaw-rate steering feedback | Correct geometric steering using achieved turn rate | Available; recorded gain zero |
| Feedforward multiplier tuning | Scale path-curvature feedforward | Available; record used one |
| Trust planned speed profile | Bypass optional preview/capture/recovery/reference/corner limiting while keeping hard supervision and actuator constraints | Available; off in this record |
| Disable LiDAR obstacle guard | Skip the independent route-obstacle guard | Available; guard was on in this record |
| Progressive pace schedules | Increase a speed ceiling after qualified tracking/laps | Available; record ran full mode |
| Mapping reactive gap/arc driver | Drive before a racing path exists | Mapping prerequisite, not racing controller |
| Legacy gap and wall-follow controllers | Older reactive-driving approaches | Alternate/legacy nodes, not the record's path following |
| Teleoperation | Manual keyboard commands | Not autonomous racing logic |
| Sensor and replay diagnostics | Test timing, calibration, estimators, and recorded inputs | Development/evidence tools |
| Camera publication | Provide images through the bridge | Disabled and unused by this record's racing stack |
| Ground-truth/IPS evaluation | Compare against simulator state and log performance | Evaluation only; not a racing pose input |
| Saved-map library | Retain maps and regenerate candidates without driving | Used as the source workflow for this path |
| Generated-path library | Keep unverified alternatives separate from measured records | The route was tested through this workflow |
| Verified-profile library | Freeze and replay measured clean results | Contains the 12.1423 s archive |
| GUI previews and parameter viewer | Inspect maps, curves, stored tuning and controller YAML | Operator tools; parameter-view features were added after this lap |
| Parameter advisor | Use completed measured outcomes to propose local experiments | Added after the record; not the optimizer that originally produced it |
| Move/delete actions | Reassign saved laps or recoverably remove candidates | Library management, not racing dynamics |

### 32.1 The straight-sprint preference, for comparison

Its extra local merit term has the form:

$$
J_{\mathrm{sprint}}=
T+0.03\sum_i d_i\log\left(1+\left(\frac{\kappa_i}{0.1}\right)^2\right).
$$

**Every symbol:** $J_{\mathrm{sprint}}$ is the sprint search's combined merit; $T$ is estimated lap time in seconds; $i$ indexes spatial segments; $d_i$ is segment length in meters; $\kappa_i$ is curvature in inverse meters; 0.1 is a curvature scale in inverse meters; $\log$ is natural logarithm; 0.03 is the implementation's merit-weight coefficient with the units needed to combine this spatial penalty with time; $\sum$ adds the segment penalties.

**Read it this way:** During straight-sprint exploration, add a penalty for bending to the time score. Squaring treats left and right alike, and the logarithm makes the extra penalty grow more gently at large curvature. This biases where the search looks. It is not this record’s minimum-time objective, and it does not authorize retaining a slower final route.

**What the objects store and how they combine:**

Each segment's curvature, length, and time contribution is scalar. Divide curvature by its reference scale, square, add one, and take the logarithm to obtain a local bending penalty. Multiply by segment length, sum around the lap, and scale the sum before adding estimated time T. $J_{\mathrm{sprint}}$ is one combined search score, not a Jacobian matrix despite starting with J.

This is a search preference, not the final acceptance condition for a slower route. It was **not** added to the minimum_time objective used by this record.

## 33. Tuning advice and features added after this record

**The idea in everyday terms:** The later tuning advisor helps choose a next experiment from comparable completed runs. It is like keeping a training notebook and changing one bounded setting at a time. It separates successful clean evidence from failures and missing information. Its suggestions are hypotheses to test, not explanations retroactively responsible for this earlier record or proof that a particular parameter caused an outcome.

The current tuning advisor inspects completed results for the selected map, generator, calibration, and compatible non-tunable controller context. It distinguishes successful clean laps, actual collision-counter increases, clearance/tracking stops, input/localization failures, and unscored data.

It groups repeated configurations and compares medians of each successful run's best clean lap. It can continue from the current GUI values when they have clean stable evidence, otherwise it explains a fallback. It proposes one bounded parameter change, avoids configurations already run/generated/suggested, and reduces steps toward known comparable failure boundaries.

It is a local experimental heuristic, not Bayesian optimization, a learned vehicle model, or proof that a parameter caused a failure. It does not score an unrun estimated lap as a measured success.

These advisor and parameter-inspection features were added **after** the 12.1423 s run. Their purpose is to choose later experiments, not explain away the original result.

Likewise, archive/runtime isolation means a later improvement in current launcher or advisor source does not retroactively become part of a frozen lap's controller.

## 34. Source map and limits of the explanation

**The idea in everyday terms:** Treat the source map as the set of receipts behind the explanation. Frozen files show what the archived run used; current tools may contain later improvements. The limits at the end tell you where a useful model stops being a guarantee. Analogies in this guide help build intuition; the stated equations, implementation checks, and recorded artifacts establish what the software actually does.

### 34.1 Where to verify the main claims

All relative links below resolve from this document's directory.

| Topic | Primary local source |
|---|---|
| Exact record identity, time, calibration, source run | [Frozen manifest](saved_profiles/track_2_12p1423s_20261029T041753Z/manifest.json) |
| Actual controller/backend selection | [Frozen controller YAML](saved_profiles/track_2_12p1423s_20261029T041753Z/controller.yaml) |
| Generated path and runtime override provenance | [Generated-run evidence](saved_profiles/track_2_12p1423s_20261029T041753Z/evidence/generated_run.json) |
| Start, localization, race, normal finish | [Session evidence](saved_profiles/track_2_12p1423s_20261029T041753Z/evidence/session.jsonl) |
| Accepted clean measured candidate | [Candidate evidence](saved_profiles/track_2_12p1423s_20261029T041753Z/evidence/best_candidate.json) |
| Optimization stages, metrics, limits, validation | [Frozen planner report](saved_profiles/track_2_12p1423s_20261029T041753Z/route/report.json) |
| Original map's mapping provenance | [Older source-map profile](saved_profiles/track_2_12p6165s_20261028T023416Z/manifest.json) |
| Actual original SLAM settings | [Source mapping SLAM parameters](saved_profiles/track_2_12p6165s_20261028T023416Z/parameters/slam_parameters.yaml) |
| Racing sensor frontend settings | [Frozen frontend parameters](saved_profiles/track_2_12p1423s_20261029T041753Z/parameters/frontend_parameters.yaml) |
| Fusion input masks, covariances, frames | [Frozen EKF parameters](saved_profiles/track_2_12p1423s_20261029T041753Z/parameters/ekf_parameters.yaml) |
| Bridge selected options | [Frozen bridge parameters](saved_profiles/track_2_12p1423s_20261029T041753Z/parameters/bridge_parameters.yaml) |
| Sensor matching, calibration, timed buffers | [Frozen local_odometry.py](saved_profiles/track_2_12p1423s_20261029T041753Z/runtime/autodrive_roboracer/local_odometry.py) |
| Sensor validation, windowed speeds, rejection handling | [Frozen local_odometry_node.py](saved_profiles/track_2_12p1423s_20261029T041753Z/runtime/autodrive_roboracer/local_odometry_node.py) |
| Map alignment and innovation gates | [Frozen map_matching.py](saved_profiles/track_2_12p1423s_20261029T041753Z/runtime/autodrive_roboracer/map_matching.py) |
| Matching scan/pose timestamps and map TF | [Frozen map_localization_node.py](saved_profiles/track_2_12p1423s_20261029T041753Z/runtime/autodrive_roboracer/map_localization_node.py) |
| Map/corridor/path/body representation | [Frozen track_geometry.py](saved_profiles/track_2_12p1423s_20261029T041753Z/runtime/autodrive_roboracer/track_geometry.py) |
| Arc sampling and geometric artifact writing | [Frozen track_planning.py](saved_profiles/track_2_12p1423s_20261029T041753Z/runtime/autodrive_roboracer/track_planning.py) |
| Geometric SQP and exact curvature Jacobian | [Frozen minimum_curvature.py](saved_profiles/track_2_12p1423s_20261029T041753Z/runtime/autodrive_roboracer/minimum_curvature.py) |
| Timing SQP and seed scoring | [Frozen lap_time_sqp.py](saved_profiles/track_2_12p1423s_20261029T041753Z/runtime/autodrive_roboracer/lap_time_sqp.py) |
| Steering shaping, critical witnesses, knots | [Frozen steering_smoothing.py](saved_profiles/track_2_12p1423s_20261029T041753Z/runtime/autodrive_roboracer/steering_smoothing.py) |
| Direct multistart minimum-time search | [Frozen minimum_time.py](saved_profiles/track_2_12p1423s_20261029T041753Z/runtime/autodrive_roboracer/minimum_time.py) |
| Speed envelope and projection | [Frozen racing_reference.py](saved_profiles/track_2_12p1423s_20261029T041753Z/runtime/autodrive_roboracer/racing_reference.py) |
| Pure pursuit, nominal-chord subtraction, feedforward | [Frozen geometric_tracker.py](saved_profiles/track_2_12p1423s_20261029T041753Z/runtime/autodrive_roboracer/geometric_tracker.py) |
| Actual measured-speed PI implementation | [Frozen mapping_controller.py](saved_profiles/track_2_12p1423s_20261029T041753Z/runtime/autodrive_roboracer/mapping_controller.py) |
| Time-coherent map-pose propagation | [Frozen coherent_state.py](saved_profiles/track_2_12p1423s_20261029T041753Z/runtime/autodrive_roboracer/coherent_state.py) |
| Shared limits, steering conversions and actuator history | [Frozen nonlinear_mpc.py](saved_profiles/track_2_12p1423s_20261029T041753Z/runtime/autodrive_roboracer/nonlinear_mpc.py) |
| Online branch selection and supervision | [Frozen nmpc_tracker_node.py](saved_profiles/track_2_12p1423s_20261029T041753Z/runtime/autodrive_roboracer/nmpc_tracker_node.py) |
| Novel returns and distinct-scan confirmation | [Frozen obstacle_evidence.py](saved_profiles/track_2_12p1423s_20261029T041753Z/runtime/autodrive_roboracer/obstacle_evidence.py) |
| Zero-throttle route-following stop | [Frozen coast_stop.py](saved_profiles/track_2_12p1423s_20261029T041753Z/runtime/autodrive_roboracer/coast_stop.py) |
| Exclusive fresh command pair | [Frozen command_safety.py](saved_profiles/track_2_12p1423s_20261029T041753Z/runtime/autodrive_roboracer/command_safety.py) |
| Physics clock reconstruction | [Frozen simulator_clock.py](saved_profiles/track_2_12p1423s_20261029T041753Z/runtime/autodrive_roboracer/simulator_clock.py) |
| Clean-lap qualification | [Frozen race_records.py](saved_profiles/track_2_12p1423s_20261029T041753Z/runtime/autodrive_roboracer/race_records.py) |
| Archive creation and replay preparation | [Frozen race_presets.py](saved_profiles/track_2_12p1423s_20261029T041753Z/runtime/autodrive_roboracer/race_presets.py) |
| Current operator controls and history advisor | [GUI guide](GUI_PLANNING.md), [current tuning advisor](autodrive_roboracer/tuning_advisor.py) |

### 34.2 What was checked while writing this document

- The manifest, controller, original mapping parameters, generated-run evidence, session, and planner report were read directly.
- The report's timing sequence was inspected rather than inferring it from the generator name.
- The frozen core planning, path, matching, propagation, pure-pursuit, PI, and tracker modules were compared with their current counterparts during the audit. Those compared core modules matched at documentation time.
- Source definitions were followed to recover constructor defaults missing from YAML, including pursuit base lookahead and PI gains.
- No simulator trial or parameter retuning was performed to write the document.

### 34.3 Scope of “every little piece”

The detailed explanation covers the repository's custom core decision chain and its numerical, timing, validation, and data-handling details. External libraries still implement cubic interpolation, KD-tree operations, OSQP, SLSQP, Ceres, ROS middleware, and the robot_localization EKF. Reimplementing every line of those libraries would be a separate set of books.

Where a standard equation teaches an external component, it is labeled as a conceptual or standard formulation rather than falsely claimed to be that component's exact internal residual layout.

### 34.4 Remaining limitations

- A local nonlinear search does not establish a global minimum lap time.
- Finite sampling and conservative allowances are not a formal continuous collision proof.
- The speed envelope is a model of grip and coasting, not an experimentally complete tire/actuator model.
- Long parallel walls can leave forward position weakly observable.
- Pose propagation assumes sufficiently continuous, correct motion inputs.
- Pure pursuit and first-order actuation models do not fully describe tire slip.
- A faster estimate does not guarantee a faster measured lap.
- A clean archived lap does not guarantee that every replay will be clean.
- Some persistent unhealthy states can still coast indefinitely without a terminal fault in the frozen runtime.
- Historical mapping and later GUI/advisor improvements must not be confused with the frozen record's actual racing behavior.

The 12.1423 s result is evidence that this specific map, planned curve, stored settings, and closed-loop stack completed an accepted clean session. The archived artifacts make its mechanism inspectable; the limitations explain why measured testing remains necessary.
