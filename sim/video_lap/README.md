# Overhead-video truth for run exp4_formal_20261212_200126 (tripod, Dec 12, "Movie on 12-12-26 at 8.02 PM.mov")

Scratch analysis scripts (paths are those of the analysis machine). Pipeline:
1. track2.py on the Mac VM (not here): background-median subtraction + floor mask, body = distance-transform max -> t2_*.json
2. ana.py: homography from 8 course corners (fit residual 5-10 cm), log sync (offset 0 s), saves P.npy / T.npy / F.npz
3. dec7.py: per wall-follow cycle (forward walk call + G probe), true motion in the body frame (gyro heading)
4. dec8.py: time profile of true vs odometry, aligned at the walk-call start

Results (118 cycles, odometry median 45 mm per call):
- cycle (walk + probe) true - odometry: median +14.5 mm [95% CI 8.6, 17.7], sum ratio 1.24
- during the probe after the walk (no command): body keeps moving forward ~+3 mm median, profile +7 mm over ~3 s
- walk itself: +3..7 mm; sideways +10.7 mm left per call
