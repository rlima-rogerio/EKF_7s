# Coding Style

## New code

Use `snake_case` for variables and functions in new host/test/support code:

- variables: `sample_time`, `gyro_bias`, `gps_velocity_ned`;
- functions: `ekf_host_step`, `read_sensor_csv`;
- constants/macros: `EKF_HOST_PI`, `MATRIX_MAX_ROWS`;
- structs/types: `EkfHostState`, `EkfSensorSample`.

## Legacy firmware

The F28335 firmware still contains some original naming mix (`CamelCase`, `PascalCase`, abbreviations and Portuguese names). The EKF/NMEA files have been renamed to `snake_case`; keep future new files in that style. Avoid broad driver renames until automated tests cover the behavior, because the CCS project and interrupt/linker integration are fragile.

When touching a legacy function, prefer:

- keep the public symbol name unless there is a clear migration step;
- add a short function header documenting inputs, outputs and return value;
- move hardware-independent logic toward a future EKF core module;
- keep hardware register code in the F28335 platform layer.
