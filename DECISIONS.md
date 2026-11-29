# Decisions

Format: what I chose, what else I could have chosen, why, and my own evidence. "Not tested" means exactly that.

## 2026-11-02 - Chose: `headless:=true` as an option (default off)
Alternatives: always show the Gazebo window; always run headless.
Why: the Gazebo window costs CPU. I want it off for batches, and on for watching the robot and recording the GIF.
Evidence:
- Sim speed from raw sim and real timestamps (the `real_time_factor` field matched nothing, so I ignored it): about 0.72x with Gazebo alone (window on), about 0.62x with Nav2 and RViz running (window on), about 0.84x with Nav2 and RViz running (window off).
- I first believed headless also reduced `collision_monitor` stops. Later data did not support that: since Oct 26, 2 of 55 batch runs had stops, in different setups (headless + RViz, and window + RViz), so the setup did not predict them.
Limits: headless runs cannot show a collision.
Not tested: why the stops happen.

## 2026-11-02 - Chose: `inflation_radius` 0.4 (was 0.7), local and global costmap
Alternatives: keep 0.7 (the TurtleBot3 default in my params file); other values (not run).
Why: at 0.7, my calculation says the inflated zones of the unmapped box and the partition leave about 0.04 m of cost-free gap (the physical gap is 1.44 m), so the planner took the long way around the -y side. At 0.4 that gap is about 0.64 m.
Evidence:
- 0.7: 25 counted runs (5 gate, 10 headless without RViz, 10 headless with RViz). All went -y. The clean batch took 11-12 s.
- 0.4: 35 runs (10 headless, 5 window, 10 scripted headless, 10 scripted window + RViz). All SUCCEEDED, all went +y, 8-10 s.
- Sideways excursion (AMCL poses from the feedback, map frame): about 1.01 m at 0.7, about 0.69 m at 0.4.
Risks: less margin around obstacles. Collisions were checked by eye only in the gate runs and in 5 window runs at 0.4. One world, one goal, one obstacle.
Not tested: other inflation values; narrow corridors; whether the planner chose +y because of the gap (I never looked at the costmap).

## 2026-11-02 - Chose: keep MPPI (the controller in my params file)
Alternatives: DWB; Regulated Pure Pursuit.
Why: honestly, I did not choose it. It came with Nav2's TurtleBot3 params. What I know: it samples 2000 noisy trajectories of 56 steps x 0.05 s (2.8 s ahead), scores them with critics, and averages them with weights set by a temperature (0.3). The Nav2 docs say it can use cost functions that are not convex or differentiable.
Evidence: none comparing controllers. It reached the goal in every counted run since Oct 20.
Not tested: DWB and Regulated Pure Pursuit. The Week 5 warnings ("Optimizer fail to compute path", "control loop missed its desired rate") are not explained.
Next: run the same test with Regulated Pure Pursuit, if time allows.

## 2026-11-02 - Chose: `launch/bringup.launch.py` instead of splitting the repo into packages
Alternatives: split into `diffdrive_description` and `diffdrive_bringup` (the plan's suggestion); keep the manual three-terminal start.
Why: a split moves files and changes the package name in every command, which could break the setup that passed the gate and the batches. A launch file gives a one-command start without moving anything.
Evidence: 3 test runs with the launch file reached the goal: window on (about 9 s), headless (about 9 s), window + RViz (17 s, at least 14 `collision_monitor` stops).
Limits: Nav2 starts after a fixed delay, it does not wait for Gazebo to be ready. Startup timing differs from the batch runner, so these runs are not in the results tables. `scripts/run_batch.sh` still uses the manual start.
Not done: the split. It may still make sense when the C++ packages arrive.

## 2026-11-04 - Chose: add a front caster
Alternatives: shift the centre of mass rearward; a front caster raised 1-2 mm above the floor; limit braking deceleration.
Why: it removes the tilt completely with one small URDF change and no change to `base_footprint`.
Evidence:
- Before (old robot, 3 runs, window + RViz): nose-down 4.5-8.2 deg after braking in all 3 runs; in run 2 the lidar hit the floor at 1.0-1.5 m (straight-ahead range 0.99 m vs 1.97 m in the flat scan before, predicted floor 1.04 m).
- After (pitchB, 2 valid runs): tilt ~0.015 deg. These runs were slow (25-26 s, 34-37 stops, sim ~0.5x, recorder running).
- calB (headless, no RViz): 10/10 SUCCEEDED, 9 s, 0 runs with stops, +y.
- vizC (window + RViz, no recorder): 5/5 SUCCEEDED, 9-10 s, 1 run with stops.
Limits: 4 contact points on a flat sim floor; no real-robot test.

## 2026-11-25 - Chose: prediction horizon 3.0 s (was 1.5 s)
Alternatives: keep 1.5 s; other values (not run).
Why: At 1.5 s the prediction marked only ~0.4 m ahead of the box, but crossing the box's lane takes the robot ~2 s, so the prediction did not reach the lane before the robot committed. Reasoning, not measured. I did not compare it with 1.5 s in a run.
Evidence: no run compares 1.5 and 3.0. Every counted run with the layer on used 3.0: all 5 ON `abT` runs log "horizon 3.00 s" for both costmaps. `gpred_02` (not a counted run) does too.
Risks: a longer smear is more wrong after a turnaround (constant velocity), and in a 2D costmap a cell marked for 3 s ahead also costs now.
Not tested: any other horizon in a comparison.

## 2026-11-25 - Chose: contact detection with a gz TouchPlugin on the moving box
Alternatives: the raw gz contact sensor read by the Python script (commit ff8adb4, same day); a distance threshold between true poses; by eye (not possible headless).
Why: headless runs can't show contact, so the run needs a contact signal. The raw contact stream is about 1 kHz, and reading it in the script was expensive. TouchPlugin only reports "touching the robot".
Evidence:
- CPU: measured once with `top` during the Nov 25 session: 18-20% -> about 3% of one core (the script only). No log saved.
- `abCal0_01`-`03`: contact 3/3. `abT_01`-`10`: 7/10 runs cancelled by contact, each with detector "touch_plugin" in its events file; closest centre distance in those 7 runs 0.333-0.394 m.
Limits: only box-robot contact. Not checked against a second contact method.

## 2026-11-26 - Chose: predictive layer in the global costmap too (not only local)
Alternatives: local costmap only (as before); other planners or faster replanning (not tried).
Why: my hypothesis from hand-driven runs (no run logs): with predictions only in the local costmap, NavFn plans around where the box is now, and the short way around a crossing box is usually the side it moves into; MPPI follows that path. Tracks are in `odom` and the global costmap is in `map`, so the layer looks up `odom -> map` (at the track stamp, else the latest).
Evidence:
- `gpred_02` (1 run, before the tracker filter, SUCCEEDED in 16.2 s): while the box moved steadily, 6/6 global plans that crossed its line passed behind it. After it turned, the next 7 such plans (about 3.4 s) stayed on the old side. Post-hoc check, box position from the tracker.
- `abT` (post-hoc): first-crossing contact 0/5 ON vs 5/5 OFF; both ON contacts (`abT_01`, `abT_05`) came after the box turned.
Limits: one `gpred` run checked; global costmap at 1 Hz; the with/without verdict is inconclusive.
Not tested: local only vs local + global in a counted test (`abT` compared both vs none).

## 2026-11-26 - Chose: publish a track only after 4 matches in a row, and only at 0.1-1.5 m/s
Alternatives: publish every track above 0.1 m/s (before); 3 matches (tried first); 5 or more matches; a 0.6 m/s cap; filter detections against the map (not built).
Why: wall pieces that appear and vanish as the robot moves made short false tracks, some very fast. I started with 3 matches. The false track in `tfix_01` reached 2 in a row, only one short, so I raised it to 4. 1.5 m/s is about walking pace, so a walking person is still published. A 0.6 m/s cap was rejected: it would hide people and is fitted to this test world.
Evidence:
- `ftrk_02` (before the filter): false track up to 2.24 m/s, published 6 times. Replay with the new filter: 0 times.
- `tfix_01` (live, 3-match version): blocked a false track that the old filter would have published at up to 1.01 m/s, 10 times. Replay with 4 matches: 0 times. The goal timed out after 90 s; cause not established.
- `tfix_02` (live, 4 matches, 1.5 m/s cap): a false track got through (9 matches in a row, up to 0.56 m/s, published 10 times). The run ended with box contact. No plans were saved, so its effect on the path is unknown. By the same session's analysis, N = 5 would not reduce its 10 messages (N alone would need at least 10), and a 0.6 m/s cap would not block it.
- 6 new gtest tests (13 tracker tests in total).
- `abT_01`-`10`: each run still had 1 non-box track (`track_ids_not_box=1`).
- The replay results, match counts and `tfix_02` analysis come from the Nov 26 Claude Code session; no replay log is in `~/run_logs`.
Limits: sliding wall points still get through. The 1.5 m/s cap also hides real objects that move faster. A new object is published later: about 0.4 s after it is first seen at 10 scans a second (calculated, not measured).
Not tested: other speed caps; a live run that separates the effect of the cap from the 4-match rule.

## 2026-11-27 - Chose: with/without test design: calibration, alternating runs, rule written first
Alternatives: pick the box timing by hand; all ON runs then all OFF runs; decide what counts after seeing the data.
Why:
- Calibration: if OFF never gets into conflict, "no contact with ON" says nothing.
- Alternating: spreads changes in machine state over both modes.
- Rule first: I can't move the bar after seeing the results.
Evidence:
- Pass rule in commit fe0aef3 (Nov 27 16:59), before the runner commit 54b9655 and before every `ab` run. Extra invalid-run rules were added in 54b9655, before calibration.
- Runner checked with `abE2E` and `abE2E2` (1 ON + 1 OFF each, not counted).
- Calibration `abCal0_01`-`03` (Nov 29): OFF contact 3/3 at delay 0.0, frozen (commit da9ebee).
- Counted runs `abT_01`-`10`: all valid, none repeated. Verdict: inconclusive (ON 2/5, OFF 5/5).
Limits: 5 runs per mode. Known bias against ON (false wall tracks), stated before the runs. Post-hoc observations do not change the verdict.
