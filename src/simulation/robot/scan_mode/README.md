# MID-360 scan directions

`mid360.csv` is vendored unchanged from
https://github.com/LihanChen2004/livox_laser_simulation_ros2
commit `cee09dc9eea6e0a9822735bbc98c925441bbb019`, `scan_mode/mid360.csv`.
The upstream MIT license is retained in `LICENSE`.

The first column contains sequential sample indices despite its `Time/s`
heading. The plugin uses a configured 200,000 firings/s, not that column as
seconds. Azimuth is in degrees; elevation is `90 - zenith` degrees.
800,000 samples provide four seconds before wrapping. This community scan
table has not been independently verified against an individual physical unit.
Samples outside the nominal -7 to +52 degree FOV consume a firing slot but
produce no return. Missing hits also produce no return; 20,000 is the number
of attempted firings/frame, not a guaranteed valid point count.
