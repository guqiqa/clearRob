# Wheel Speed Control Parameters

This document describes the common speed and safety parameters in `config.xml`.
Current units are 10 mA/count for current, wheel RPM for speed, and milliseconds for time.

## Speed parameters

- `Run_RPM`: base driving speed limit.
- `Rotate_RPM`: in-place rotation target speed.
- `Speed_Accel_RPM_s`: forward target acceleration.
- `Reverse_Speed_Accel_RPM_s`: reverse target acceleration; 0 uses the forward value.
- `Speed_Decel_RPM_s`: target deceleration.
- `Speed_Feedback_Timeout_ms`: wheel feedback timeout threshold.

## Current and safety parameters

- `Wheel_Max_Current`: driving current limit.
- `Rotate_Max_Current`: in-place rotation current limit.
- `Wheel_Overspeed_RPM`: wheel overspeed protection threshold.
- `Wheel_Start_Timeout_ms`: startup confirmation timeout.
- `Failsafe_ms`: remote input timeout stop threshold.

After changing runtime parameters, run the configuration check and perform unloaded and field safety verification.
