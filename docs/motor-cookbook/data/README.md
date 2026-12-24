# Data used by the cookbook demos

| folder | content | source and licence |
|---|---|---|
| `u8_kv100_dyno/` | T-motor U8Lite KV100 dyno map (processed: torque, speed, current setpoint, efficiency, loss, temperature at 24 V and 36 V) | T.-H. Hsieh, S. H. Yeon, H. Herr, *Actuators* 12(8):318, 2023, doi:10.3390/act12080318; [github.com/thhsieh/U8-Kv100-Dyno-Data](https://github.com/thhsieh/U8-Kv100-Dyno-Data) (commit 757b14b, "Processed Data"); CC BY 4.0 |
| `u8_kv100_dyno/raw/phasors_v2.npz` | current and voltage phasors per operating point, computed by `code/ch23_u8_raw.py` from the raw logs (10, 30, 50 A) | derived from the same dataset; the 1.1 GB of raw logs are not included (download them from the repository above into `raw/24V`, `raw/36V` to recompute) |
| `anydrive/sea_params_anydrive_grandtour.json` | series-elastic actuator parameters of ANYmal's ANYdrive, fitted on GrandTour recordings | our own fit of a series-elastic actuator model (motor side, spring, torque loop) |

Not included: the PACE single-drive data (Tytan; `pace.zip` from the PACE authors). Put it at
`data/pace/single_drive/` or set `MOTOR_COOKBOOK_DATA`; the demos that need it print `skipped` otherwise.
