# Hardware Interface

Controllers depend on `HardwareBackend`, which exposes lifecycle, state and
wrench reads, joint commands, and an emergency stop. `MockHardwareBackend`
supports deterministic tests; `MujocoHardwareBackend` adapts a simulation;
`URRobotBackend` reserves the real-robot transport boundary and refuses to
connect until an explicit transport object is supplied.

`KunweiForceSensor` in `kunwei.py` is a separate TCP reader for the Kunwei
six-axis box. It is not the arm transport and is not wired into
`control/force`. Default address is `192.168.50.25:5152`. The start command
is `48 AA 0D 0A`, the stop command is `43 AA 0D 0A`, and each frame is 28
bytes: header `48 AA`, six little-endian floats, tail `0D 0A`.
`get_latest_force()` returns `(Fx, Fy, Fz, Mx, My, Mz)` in device units.
The standalone print labels `Fz` as Kg; confirm newtons before any force loop
uses the sample.

```powershell
D:\anaconda\envs\pytorch-gpu\python.exe -m control.hardware.kunwei
```
