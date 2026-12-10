# FishBot description parameters

The approximate dimensions are stored in `urdf/fishbot.urdf`:

- body length: 0.280 m
- body width: 0.185 m
- chassis height: 0.150 m
- wheel track: 0.170 m
- laser height from ground: 0.145 m

The laser is 0.23 m behind the nose of the 0.28 m long chassis:
`laser_x = 0.28 / 2 - 0.23 = -0.09 m`. Lateral offset and yaw are
provisionally zero (centred left/right, facing forward). Launch arguments
`laser_x`, `laser_y`, `laser_z` and `laser_yaw` override its mount (metres,
radians). `laser_z` is measured from ground to the scan plane.

The 0.15 m chassis height is used as an approximate display envelope;
the user has not distinguished deck height from body thickness. Wheel
radius 0.03 m, wheel width 0.02 m and front/rear offsets 0.10 m are visual
estimates, not measured hardware parameters. They do not change firmware.

Only this node should publish `odom -> base_footprint`. Disable it if a
future localization/filter node publishes that same edge. `map -> odom`
must come from SLAM or AMCL, not a static transform.
