# Formal Ripple simulation benchmark

Run these scripts from an environment that can already start the project's MuJoCo simulator and offline back end. The reference environment used CPython 3.12.15, MuJoCo 4.2.0, NumPy 2.5.5, Matplotlib 3.11.2 and pyserial 3.5. The runner records versions and source hashes. It uses a separate process per trial. OS scheduling can change exact probe timing and occasionally the outcome for a fixed seed.

With these files in `benchmarks/formal_lap`, the following commands compare the current checkout with the reference controller. Windows PowerShell accepts these commands.

```shell
git worktree add --detach ../hexpod-baseline 1d564b7
python benchmarks/formal_lap/run.py ../hexpod-baseline ../results-baseline
python benchmarks/formal_lap/run.py . ../results-candidate
python benchmarks/formal_lap/grade.py ../results-baseline
python benchmarks/formal_lap/grade.py ../results-candidate
```

Use `--ids main01` on the runner for a single case. The grader prints the number of scored cases. A complete comparison has 20 primary cases and 3 delayed-loss diagnostics per revision. Join the outputs on `id`. A fresh output directory records a new repetition.

## Trials

`cases.json` gives each polygon's edge lengths in cm and clockwise exterior turns in degrees. Six independently drawn polygons include oblique and reflex corners. The first edge corresponds to the chosen starting wall. Starting wall, distance along it, clearance, heading and room rotation are fixed per case. The plant has a common mechanical bias model. Friction is prescribed across uniform, striped and anisotropic floors. Geometry, friction and true poses are available to the plant and the external grader. The formal estimator receives the simulated robot telemetry and operator commands.

| Cases | Conditions |
| --- | --- |
| main01–main12 | Two start, floor and seed combinations for each of six polygons |
| stress13–stress18 | Three matched pairs. Each pair has an ordinary sensor and a sensor that loses two of every five otherwise positive side readings, counted separately for compact and full strokes |
| force19–force20 | One unchanged course, start and seed with independent force-rise proxies of 1.5 N and 3 N |
| walkloss1–walkloss3 | Same three stress configurations. Readout loss starts after eight completed nonzero walk commands |

At an injected miss, the physical toe finishes its scheduled extension and retracts. Compact and full counters include A, P, L and the lateral reach phase of S. Compact means a request below the 95 mm full limit. For S the tested lateral reach is recorded separately from the longitudinal sweep extension. Printed contact-loss counts describe actual suppression events. A run that stops before a type of stroke occurs provides no evidence about recovery from a lost reading of that type.

The separate reserve in `reserve.json` contains four further polygons. Each appears in a clean trial and a matched intermittent-loss trial. The disturbance starts after five completed walks and suppresses one of seven otherwise positive observations in each extent class. The exact schedule is recorded in `reserve_protocol.json`. Select this set with `--reserve` for both commands and a new output directory. A second independent set uses eight additional polygons under the same intermittent-loss rule. Select it with `--reserve2`.

## Controller and plant

The simulated controller uses the formal Ripple entry point, the motion table, side-gap EKF, left and right front checks and the normal offline back end. The harness turns off the viewer and imposes a 240-pass simulation evaluation budget. No geometry is passed via the estimator's `--truth` option. A controller stop just after launch can also leave too few contacts for the back end.

`stroke_protocol.py` reproduces the commanded low-height probe trajectories of the firmware at 50 Hz, including the S reach and baseline reset, two-speed extension and ordered retraction. A physical toe force in newtons supplies a proxy for the change above the ten-sample baseline, with two consecutive samples required to report a hit. The hardware instead measures whole-robot servo current in mA. The benchmark cannot infer electrical false positives, missing current samples, the firmware's hard-current guard, servo failure, or the correct physical current threshold. Its low-height scope excludes shifted high wall-height probing. The reference `sim.run_lap` implementation alone uses a different sensing and timing model.

## Grading

`scores.csv` records controller declarations, independent physical return, correct corner sequence, the number of correct initial transitions, stop reason and simulated time. The primary success column is `strict`. Every wall must be visited in order, including the first wall and its outgoing neighbor on return. Each visit must place the body beside the finite segment, with leftward clearance of 205–385 mm and heading error at most 15°. The stop must be within 180 mm of the first outgoing-wall body observation, before proceeding along another wall. The estimator must declare closure and commit exactly one corner per transition, with the correct convex/concave type, location and heading. All dimensions are evaluation tolerances. A physical first return alone does not certify correct corner recognition.

`side_strokes.csv` records reported hits, actual toe-to-wall contact during sensing, natural misses on physical contact, deliberately masked hits and reports without physical contact. It also reports the independent model prediction that a fixed body could reach a wall with at least 8 mm clearance from both stroke limits. For reports, the commanded toe point at the reporting pose is compared with the finite physical wall. Signed outward displacement and maximum displacement use physical body poses. They include the motion that occurs during that stroke. Stroke outcomes within a run are correlated.

`association.csv` counts side hits on an unintended wall during an independently verified tracking prefix and stationary three-hit A/P/L groups that sample multiple distinct wall faces. A positive force reading at a real obstacle can still be assigned to the wrong wall by the mapping system.

## Isolated recoil measurement

Run `python benchmarks/formal_lap/recoil.py . ../recoil.csv` for the wall-versus-air fixture. Each matched pair receives identical toe targets until the wall robot's stroke ends. The file reports differences in outward body movement during the stroke and after 25 settling frames. The fixture varies nominal foot clearance, prescribed friction, force-rise proxy and stroke geometry independently of the full-lap controller.

## Startup middle-probe loss

Run this paired fixture against each checkout. Omit `--output` to create a fresh temporary directory automatically.

```shell
python benchmarks/formal_lap/startup.py --repo ../hexpod-baseline --output ../startup-baseline
python benchmarks/formal_lap/startup.py --repo . --output ../startup-candidate
```

A rectangle and a five-wall room with a diagonal face are each tested at friction coefficients of 0.18 and 0.55. Each room and seed has an ordinary trial and a matched trial that withholds every genuine middle (L) threshold report through control pass 1. The foot completes and retracts from that stroke. Other probes keep their physical force-based readout. The evaluation allows 130 control passes per trial. These four synthetic settings specifically exercise a missing middle reading during initial alignment.

`startup_results.csv` records alignment, actual suppressed threshold reports and the strict lap result. In addition, `verified_return` requires that the logged probes match the physical stroke records in sequence, with side contacts physically touching the starting wall and its outgoing neighbor on the return. Each trial retains the raw contact records and the full trajectory. An aligned start alone earns no credit for a closed lap.

## Recorded comparison for the side-probe candidate

The controller revision is `858cbc7`. The reference is `1d564b7`. Two earlier revisions, `39b4d00` and `826ed9b`, tested alternative recovery sequences. The release includes the scores from failed attempts. The controller receives the current run's toe and gyro observations and uses its existing simulation motion table for translation. Friction and true wall identities are used by the simulation and grader only.

In the targeted startup fixture, all four ordinary reference runs and all four candidate runs returned to the correct physical walls. When actual L threshold crossings were suppressed during startup, the reference aligned in 0/4 and returned in 0/4. The candidate aligned in 4/4 and returned in 4/4. This fixture isolates a failure of the middle stroke. The other positions of the left-middle leg can still sense contact. The startup comparison is recorded in [startup_outcomes_20261230.csv](startup_outcomes_20261230.csv).

On the original 20-case panel the candidate met the strict lap criterion in 12/20. The reference scored 13/20 on the first execution and 11/20 on a repeat of the same inputs. Both controllers scored 0/3 in the separate delayed multi-position loss tests. The first independent eight-case reserve scored 3/8 for the candidate and 3/8 for the reference. The second independent eight-case reserve scored 3/8 for each controller. The full comparison, with stops and repetitions kept separate, is recorded in [outcomes_20261230.csv](outcomes_20261230.csv). Simulation results do not establish terrain-independent physical completion.

On the first reserve the candidate declared two additional closures that failed the prespecified stop test. Both had followed all eight walls and made all nine required corner commits. In one case the final pose was 20.3 mm from the first committed corner pose, but 344 mm from the earlier reference used by the grader. In the other case it was 244 mm from the first committed corner pose and outside the outgoing-wall pose gate. Both remain strict failures in the CSV.
