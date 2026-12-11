# Static alignment continuity and optional startup qualification

The adapter previously collected static means before checking the IMU time interval.
Missing/non-finite samples and timestamp regressions did not clear pending evidence;
a forward gap or sub-minimum interval could even finish alignment. Calibration now
checks timestamps first, clears pending collection on rejected input, and re-anchors
forward gaps without integrating or collecting the gap sample. Completed calibration
and its learned biases are preserved by later integrity failures.

Three opt-in configuration fields add a continuous stationary settling interval and
per-axis gyro/acceleration sample standard-deviation limits. Settling samples never
enter the seed means; a noisy window is discarded before any attitude/bias seed is
applied. The next attempt requires fresh settling and a full collection window.
M2 accumulation uses Welford updates. Zero defaults retain the previous duration and
noise policy for existing callers; structs changed, so rebuild all consumers.

This is startup prevention, not autonomous bias recovery. A constant yaw rate is
indistinguishable from bias with an IMU alone: callers must establish physical
stationarity. Runtime ZARU gates and API behavior are unchanged. Do not interpret
these checks as a heading reference or as a guarantee of zero long-term drift.

Validation: new continuity regressions failed 10 assertions on the old implementation.
Updated tests cover non-finite input, backward/too-small/too-large timestamps, fresh
window reacquisition, quarantine exclusion, gyro/acceleration scatter rejection and
subsequent clean alignment. All 18 portable CTest targets passed, including the input
integrity campaign. The integrating FCOne repository records board verification.
