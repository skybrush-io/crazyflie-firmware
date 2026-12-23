# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/).

## 20261222

### Added

- Added support for the Crazyflie 2.1 Brushless. The firmware is now built in
  six variants: `cf2-lh`, `cf2-marker`, `cf2-uwb`, `cf21bl-lh`, `cf21bl-marker`
  and `cf21bl-uwb`, which also includes two variants for positioning with the
  active marker deck (the ones ending with `...-marker`).

- Added support for the Color LED deck. Show lights are now sent through the
  generic LED deck controller (`led_deck_ctrl.rgb888`), which drives both the
  LED ring and the Color LED deck.

- The `system.highlight` parameter now flashes the Color LED deck as well as
  the LED ring.

- Added the `SHOW_TDOA_LARGE_AREA` configuration option for UWB flight volumes
  with more than 8 anchors. It raises the TDoA measurement standard deviation
  and relaxes the Kalman filter convergence threshold of the preflight checks.

- Added the `SHOW_STEALTH_MODE` configuration option, which turns off the
  onboard status LEDs during the show.

- Added configuration options for the home position preflight check:
  `PREFLIGHT_ENABLE_HOME_POSITION_CHECK`,
  `PREFLIGHT_MAX_HOME_POSITION_DISTANCE_XY_CM` and
  `PREFLIGHT_MAX_HOME_POSITION_DISTANCE_Z_CM`. The default limit is 50 cm in
  both directions for all variants except the Lighthouse, which uses 20 cm.

- Added a preflight check for the internal Crazyflie supervisor. It fails if
  the supervisor does not allow the drone to arm.

- The show status packet has new status flags: bit 7 of the flags byte
  reports a crash detected by the supervisor, and a new byte reports whether
  the motors are running.

### Changed

- Updated upstream firmware from 2022.05 to 2026.08, plus later fixes from the
  upstream development branch. The release ZIPs contain the radio, bootloader
  and deck firmware images of the official 2026.10 release.

- Release ZIPs no longer contain the AI deck firmware, which roughly halves
  their size.

- Lighthouse variants now support up to 6 base stations.

- After landing, the drone is disarmed explicitly on platforms that require
  arming (`CONFIG_MOTORS_REQUIRE_ARMING`), such as the Crazyflie 2.1
  Brushless.

- Landing due to low battery now shows a slow orange breathing pattern on the
  LEDs instead of the error pattern.

- The error light pattern is now shown only in actual error states. In other
  states without a dedicated light pattern, the LEDs are off.

- The initial yaw standard deviation of the Kalman filter is raised from
  0.01 rad to 0.2 rad.

- The AI, Buzzer, WiFi camera, BigQuad and Obstacle Avoidance deck drivers are
  no longer compiled into the firmware.

### Fixed

- Fixed the propeller test not spinning the motors on drones with DSHOT ESCs,
  such as the Crazyflie 2.1 Brushless.

### Removed

- Removed the `show-proto-v2-lh` and `show-proto-v2-uwb` firmware variants.

## 20220703

- Added configuration option to reduce the brightness of the LED ring.

- Changed build system to use Kconfig, following upstream.

- Updated upstream firmware to 2022.05.

- Battery low voltage threshold during show is now derived from the
  pm.criticalLowVoltage parameter (+ 0.1V) instead of being hardcoded.

## 2021.11 - 2021-11-10

This is the release that serves as a basis for changelog entries above. Refer
to the commit logs for changes affecting this version and earlier versions.
