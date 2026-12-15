# Current PWM upload status

This status supersedes older source-only / not-uploaded statements in copied project documents.

## Installed on UNO R4 WiFi B43A45355BE4

- Linear PWM: 25..40 (previously20..35).
- Angular PWM: 50..65 (previously45..60).
- Normal AmrRosBase build, core arduino:renesas_uno1.6.0.
- Compile:142400 bytes flash,23216 bytes globals; uploader wrote142408-byte binary.
- Six native suites and nine Python tests passed before upload.
- Installed through verified /dev/ttyACM0 with motor battery last confirmed disconnected. The first by-id uploader attempt returned Device unsupported; actual ACM node upload completed successfully after checking VID/PID/serial.
- Agent restarted; passive B1/I1/S1 telemetry verified. Startup UNCALIBRATED, faultNONE, session0, targets/PWM0, encoder counts0.
- No post-upload ARM, WHEELS, ANGLE, calibration, fault-clear or powered test was sent. No automatic teleop bridge was restarted.

Encoder-missing checks, PWM-off STOP behavior, direction/session gates, watchdogs and sensor acceptance remain intact. The higher PWM floor is an unvalidated tuning change, NOT proof that the intermittent powered left-wheel drive/feedback loss is repaired. The earlier turn initially moved the left encoder97 to44 before edge loss; static manual left encoder checks worked both directions. Root cause still needs physical drive/encoder investigation and separately supervised validation.

Keep motor battery disconnected. Stationary gyro calibration is required after this upload reset. The sticky keyboard entry point is installed but cannot arm uncalibrated firmware. Historical pulse harnesses that enforce the old35-PWM linear ceiling must be reviewed before reuse.

Evidence: results/setup/pwm-plus5-upload-validation.json; pwm-plus5-upload-acm.log; pwm-plus5-postupload-passive.json; pwm-plus5-upload-evidence-sha256.txt. Pre-change firmware and source backups remain in backups/. Laptop firmware source was not modified.
