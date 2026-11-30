# RT model

Expected file: `QD2_DroneStack_PID_2021a.rt-linux_qdrone2`

## Build

1. Open `QD2_DroneStack_PID_2021a.slx` (MATLAB R2021a + QUARC, `Motor_Mapping_7_Inch.m` on the path).
2. Keep the active configuration `Linux64 Configuration` (`quarc_linux_qdrone2.tlc`, 1 ms).
3. QUARC > Build. Copy `QD2_DroneStack_PID_2021a.rt-linux_qdrone2` into this folder (or pass `model_file:=` to the launch), then rebuild the workspace so it is installed.

No change to the model is needed: the Stream Client URI comes from the `URI_Host` model argument, which the launch sets to the node's `uri`.

## Run

The launch does this; by hand on the drone:

```bash
quarc_run -q -t tcpip://localhost:17000 QD2_DroneStack_PID_2021a
quarc_run -r -t tcpip://localhost:17000 QD2_DroneStack_PID_2021a.rt-linux_qdrone2 -d %d -uri tcpip://%m:17001 -URI_Host tcpip://localhost:18001
# stop
quarc_run -q -t tcpip://localhost:17000 QD2_DroneStack_PID_2021a
```
