# CSE 276A HW5: Roomba-Style Coverage with Virtual Walls

Video: Video link pending.

## 1. Environment

The arena is 2.0 m × 3.0 m. The largest space available to me is the one I used for HW4, which is smaller than the 10 ft × 10 ft (3.05 m × 3.05 m) in the handout. The code takes the arena size as a parameter and was also run in simulation on the full 10 ft square. The origin is the bottom-left corner, +x runs along the 2 m side and +y along the 3 m side. Positions refer to the rover's turning center.

Twelve landmarks stand on the walls, three per side, in the LM1/LM2 pattern of the handout:

- **LM1, eight AprilTags.** These are the HW3/HW4 36h11 tags with a 15.1 cm black square, ids 0–3, two copies of each. Each tag center is 5 cm outside the border line. The two copies of an id sit on opposite walls, at least 2.1 m apart. The HW4 data association matches each sighting to the copy with the lowest normalized innovation squared (NIS), and skips a sighting that both copies explain.
- **LM2, the four HW2 objects:** water bottle, toilet paper, cereal box and toy dog. They are placed for the layout but left out of the EKF map. In the first rover test they caused every rejected sighting. The water bottle read 14 cm short at 2.75 m, beyond the 2 m range the HW2 range model was fitted to. The dog and cereal box were also detected where they were not (Section 5).

| Landmark | Detector class | Wall | Figure label | x (m) | y (m) | Used by EKF |
| --- | --- | --- | --- | ---: | ---: | --- |
| tag_0 | tag_0 | bottom | LM1 | 0.500 | -0.050 | yes |
| cereal_box | cereal_box | bottom | LM2 | 1.000 | -0.070 | no |
| tag_1 | tag_1 | bottom | LM1 | 1.500 | -0.050 | yes |
| tag_2 | tag_2 | right | LM1 | 2.050 | 0.750 | yes |
| toilet_paper | toilet_paper | right | LM2 | 2.085 | 1.500 | no |
| tag_3 | tag_3 | right | LM1 | 2.050 | 2.250 | yes |
| top_tag_0 | tag_0 | top | LM1 | 1.500 | 3.050 | yes |
| water_bottle | water_bottle | top | LM2 | 1.000 | 3.083 | no |
| top_tag_1 | tag_1 | top | LM1 | 0.500 | 3.050 | yes |
| left_tag_2 | tag_2 | left | LM1 | -0.050 | 2.250 | yes |
| dog_plushie | dog_plushie | left | LM2 | -0.085 | 1.500 | no |
| left_tag_3 | tag_3 | left | LM1 | -0.050 | 0.750 | yes |

![Planned lanes, virtual fence and guaranteed area](planned.svg)

## 2. Architecture and motivation

The rover has no sensor for walls or obstacles, so every boundary is a virtual wall in the localization frame. Situational awareness therefore depends entirely on the pose estimate and on knowing how uncertain that estimate is. The system has two parts:

1. **Localization, from HW2–HW4.** An EKF estimates (x, y, θ). It predicts from the gyro and the commanded speed, and updates with AprilTag range and bearing against the measured map, behind a chi-square gate. Sightings are skipped during a turn and for 0.5 s after a turn or stop, because each camera frame is about 0.3 s old.
2. **A subsumption stack of five behaviors.** The layers are ordered by priority. The highest active layer acts, and its output suppresses everything below it.

![Control flow](control_flow.svg)

I chose subsumption for three reasons:

- **Safety does not depend on the coverage logic.** Fence and Relocalize know nothing about lanes, so the virtual wall holds whatever Cover decides.
- **Layers are added and tested one at a time.** Cover alone is a lawnmower. Fence adds the walls, Relocalize adds awareness of the robot's own uncertainty, and Home adds docking. Each was tested in simulation before the rover runs.
- **Interrupts are fast.** One lane takes about 8 s. During a drive, the primitive calls `guard()` on every control tick, which checks the interrupt conditions of Halt, Relocalize and Fence and stops the drive as soon as one fires.

## 3. Behaviors and modules

| Layer | Fires when | Action |
| --- | --- | --- |
| 0 Halt | run time exceeds `max_time_s`, or Relocalize gives up | stop the run and save the logs |
| 1 Relocalize | position σ = √(σx² + σy²) exceeds 8 cm. It releases below 6 cm and cuts a running drive only above 10.4 cm. | stop and look for 1.5 s. If σ is still high, turn to the heading where the map predicts the most tags in view, and look again. After 6 attempts, give up and let Halt stop the run. |
| 2 Fence (avoid) | the estimate leaves the fence rectangle, or will within the stopping distance along its heading | drive straight back to 5 cm inside the safe rectangle |
| 3 Cover | lanes remain, or estimated coverage is below the 97% goal | drive to the next lane end. After the last lane, drive to the nearest uncovered cell. |
| 4 Home | coverage is done | drive to the start position and turn to the start heading |

**Three nested rectangles.** All three are inset from the border:

- The *fence* is the virtual wall: robot radius + 3 cm.
- The *safe* rectangle holds every goal: robot radius + 12 cm. The 9 cm between safe and fence absorbs ordinary tracking error without false alarms.
- The *guaranteed* rectangle is the area the lane plan covers provably (Section 6).

**Motion primitives.** Each primitive is a method of the robot object. The rover node and the simulator implement the same interface, so both run the same controller code.

- `turn_to` turns in place in one continuous motion, as in HW4, then stops and looks. A turn larger than 150° is split in two.
- `look` stands still for 1.5 s and fuses sightings.
- `drive_to` follows the lane *line* rather than the bearing to its end. Pure pursuit with a 0.5 m lookahead picks the heading. A PI controller steers to it, and its integral term learns the leftover wheel trim.

**Localization changes for minute-long runs.** HW4 runs lasted 15–22 s; a coverage run lasts about 5 minutes. Two HW4 rules had to change:

- **Rejections.** HW4 aborted after three rejected sightings in a row. Here, that event widens the covariance by 8 cm and 10°. Relocalize then takes over, and the next sightings can correct the estimate. The run aborts only after the fourth such recovery fails.
- **Frozen-gyro check.** HW4 treats five identical gyro samples as a frozen IMU and adds heading noise. That check is now off while the wheels are stopped, because a still gyro legitimately repeats its reading.

**Coverage grid.** The grid has 5 cm cells. The tool footprint is a disk the width of the car (18 cm), swept along the EKF pose. A cell is marked only while σ ≤ 8 cm, so the rover never claims area it cannot place. After the lanes, Cover visits the remaining uncovered cells, nearest first, at most twice each and at most 30 goals in total.

| Parameter | Value |
| --- | ---: |
| Arena | 2.000 × 3.000 m |
| Robot radius r | 0.160 m |
| Tool width w | 0.180 m |
| Cross-track bound e | 0.040 m |
| Tracking margin m | 0.120 m |
| Fence margin | 0.030 m |
| Lane spacing s (max w − 2e = 0.100) | 0.096 m |
| Lanes | 16 |
| Planned path length | 40.65 m |
| Expected time | 291 s |
| Guaranteed rectangle | 0.230, 0.230, 1.770, 2.770 m |
| Guaranteed fraction of the arena | 65.2% |

## 4. Performance

Source: **rover**, status **completed**, 306 s.

![Coverage and trajectory](coverage.svg)

![Coverage over time](coverage_time.svg)

| Metric | Value |
| --- | ---: |
| Coverage of guaranteed area (EKF) | 98.9% |
| Coverage of whole arena (EKF) | 74.0% |
| Path length (EKF) | 50.91 m |
| Max. position sigma | 0.105 m |
| Smallest EKF gap to the fence (negative: estimate past it) | -0.162 m |
| Sightings used / rejected | 565 / 13 |
| Fence interrupts | 11 |
| Cleanup goals | 0 |
| Cross-track error from lane lines (EKF), median / 95th pct. | 1.2 / 4.0 cm |
| Time to 50% / 90% / 95% | 134 / 235 / 249 s |
| Time per layer | cover 225 s, relocalize 46 s, fence 19 s, home 15 s |

Simulation, 12 seeds (12 completed):

| Metric | Mean | Min | Max |
| --- | ---: | ---: | ---: |
| True coverage, guaranteed area | 100.0% | 99.9% | 100.0% |
| True coverage, arena | 69.9% | 68.1% | 72.0% |
| Time (s) | 240 | 235 | 250 |
| Max. EKF error (m) | 0.062 | 0.051 | 0.097 |
| Closest body-to-wall gap (m) | 0.086 | 0.068 | 0.103 |

**Interpretation.** The rover covered 98.9% of the guaranteed area in 306 s and returned to its start pose. That is 74.0% of the whole floor; the guarantee promises 65.2%. Cover was in control 74% of the time. The safety layers took the rest: Relocalize acted 17 times (46 s) and Fence 12 times (19 s), most of them at lane ends next to the top and bottom walls. No lane goal was skipped and no cleanup trip was needed, so the lanes alone gave full coverage. The 95th-percentile lane-following error, 4.0 cm, matches the e = 4 cm assumed when spacing the lanes. The run took 28% longer than the simulated mean (240 s), mostly in those lane-end stops, which the simulator does not reproduce.

## 5. Development on the rover

Three runs led to the final one. Each failure traced to a specific cause, which I fixed in the code or the map.

**60 s test (test_01): aborted at 63 s.** Every rejected sighting came from a YOLO object: the water bottle read 14 cm short at 2.75 m, and the toy dog and cereal box were detected where they were not. The bottle's bias also pulled the estimate 6 cm toward the top wall. Once the estimate was off and still confident, correct tag sightings failed the gate, and three in a row stopped the run. Fixes: the objects were taken out of the EKF map, and three rejections now widen the covariance instead of aborting.

**First full run (run_01): aborted at 193 s after 21 of 32 lane goals, 71% covered.** There were two causes, and the map needed one correction:

- Relocalize asked for a turn of exactly 180°. At ±180°, the sign that picks the turn direction and the sign in the loop's stop test disagreed, the loop exited without moving, and the turn check aborted the run. Fix: split turns larger than 150°.
- The frozen-gyro check fired while the rover stood still. It added about 11°/s of heading uncertainty during every look, which kept re-triggering Relocalize. Fix: skip the check while the wheels are stopped.
- The map also put the tags 3.5 cm outside the border; they were 5 cm outside. A pose fit to a stationary check left 1.2 cm range error after correcting the map, and adding a range-scale factor did not improve it.

**Final run (run_02): completed** (Section 4).

## 6. Coverage guarantee (extra credit)

**Notation.**

- W × H: the arena, here 2.0 × 3.0 m.
- r: robot radius, 0.16 m.
- m: tracking margin, 0.12 m. Let a = r + m.
- w: tool width, the car width of 0.18 m.
- e: a bound on the true cross-track error, 4 cm.

**Lane plan.** Lanes run along the longer side, y. They sit at x_k = a + k·s for k = 0…n, with n = ceil((W − 2a)/(w − 2e)) and spacing s = (W − 2a)/n ≤ w − 2e. Each lane runs from y = a to y = H − a.

**Claim.** Suppose that along every lane the true path of the turning center stays within e of the lane, and reaches each lane end within e along the lane. Then every point of G = [a − (w/2 − e), W − a + (w/2 − e)] × [a − (w/2 − e), H − a + (w/2 − e)] lies within w/2 of the path, so the footprint covers it.

**Proof.** Take a point p in G.

- **Between lanes k and k + 1:** the nearer lane is at most s/2 away in x. At that y, the true path is within e of that lane, so p is at most s/2 + e ≤ (w − 2e)/2 + e = w/2 from the path.
- **Outside the first lane:** p is at most (a − p_x) + e ≤ (w/2 − e) + e = w/2 from the path.
- **Beyond a lane end:** the same argument holds, using the along-lane bound instead.

So the footprint covers all of G. G covers (W − 2a + w − 2e)(H − 2a + w − 2e)/(WH) = 65.2% of this arena. The band left out is a − w/2 + e = 23 cm wide along each wall. It is excluded on purpose: the footprint plus the tracking margin cannot enter it without risking contact with the landmarks. In the 10 ft square the same parameters guarantee 72% of the floor.

**Termination.** The controller stops in finite time:

- Each of the 2(n + 1) lane goals is abandoned after 3 short drives or 4 interruptions.
- Cleanup is capped at 30 goals, at most 2 per cell.
- Relocalize gives up after 6 attempts, and covariance recovery after 4.
- Halt fires at `max_time_s`.

The expected duration is L/v + N_turns·(t_turn + t_look), where L is the planned path length and v = 0.31 m/s.

**Checking the assumption on e.** The bound needs the *true* path within e of each lane, so e must cover both estimation error and control error. On the rover, the EKF cross-track error from the lane lines over all lane driving was 1.2 cm median and 4.0 cm at the 95th percentile (1174 samples), which matches the e = 4 cm used to space the lanes. Relocalize keeps σ under 8 cm before a drive starts.

The grid adds a closed-loop check that does not rely on e: Cover does not finish until the grid swept by the EKF pose reaches the goal. If the estimate is within δ of the truth, the true swept area contains the estimated sweep shrunk by δ. In simulation, where the truth is known, estimated and true coverage agree to within 1%.

## 7. Limitations

- **The walls are virtual.** A wrong map, or a confident but wrong EKF, moves the walls with it. The NIS gate and the covariance recovery are the defenses.
- **The estimate jumps at lane ends.** On the rover, the estimate jumped past the fence while the rover stood at a lane end close to the top or bottom wall: up to 12 cm past at the top and 10 cm at the bottom. In the video the rover never touched a tag or crossed the tape. These were estimate jumps from tags seen at close range and steep angles, which the Fence layer answered by driving back in. They cost time, but they did not cause contact.
- **The gyro still repeats values while driving.** It did so for 80 s of the 306 s run. During those stretches the heading comes from the wheel-command model, and its uncertainty grows, which is why Relocalize fired 17 times.
- **The guarantee leaves a 23 cm band** along each wall. A wall-following pass with a smaller margin could reach part of it, with less margin for error.

## 8. Code

- `robot_control/robot_control/coverage.py`: behaviors, arbiter, lane planner, coverage grid and guarantee. It has no ROS dependency.
- `robot_control/robot_control/coverage_navigator.py`: the ROS 2 node. It builds on the HW4 `EkfNavigator`.
- `docs/hw5/hw5.py`: `plan`, `simulate`, `batch`, `run`, `analyze`, `report` and `tags` commands.
- `docs/hw5/hw5_sim.py`: a simulated rover with the same interface as the node.
- `robot_control/test/test_coverage.py`: unit tests.
- `docs/hw5/work/`: measured arena, plan, rover logs and analysis.
