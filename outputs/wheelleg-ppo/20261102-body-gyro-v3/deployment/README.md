# Body gyro compatibility deployment

This v3 artifact corrects the input contract of the frozen trained v2 policy. No network nodes, weights, motor signs, torque scales or MCU protocol changed.

Telemetry gyro remains base_link body-frame rad/s. The shared observation builder applies the model-specific body_to_policy rotation into the historical inertial principal-axis frame BEFORE scaling and clipping. Do not rotate telemetry upstream or apply the adapter twice. ONNX metadata binds the rotation digest to the spec.

The PPO checkpoint is unchanged and must also use this v3 preprocessing when loaded. This is a compatibility adapter, not retraining in a new coordinate system.

Run `python infer_sample.py` for offline inference. The parent directory contains validation.json and hardware-replay.json. Replay changes one input contract on recorded states; it does not demonstrate a stable corrected hardware trajectory. The limited simulation checks preserve historical behavior; controlled hardware validation is still pending.
