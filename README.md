# Chai3D Tracking Tool Library

This folder contains two tracking toolkits distilled from the Soft Haptic Control project, representing two different tracking approaches used during development. Curated and consolidated by Jiaji Su. Validation results indicate EM tracking achieves millimeter-level accuracy, while MT tracking reaches sub-millimeter accuracy. EM offers better stability and a larger working volume, with a maximum update rate over 200 Hz. MT can only track reliably within certain viewing angles, with a peak rate around 55 Hz. Registering the MT marker as a multifacet marker can expand the allowable rotation range of the tracked object.

## Contents

- `Chai3D_EMTracking.hpp` / `Chai3D_EMTracking.cpp`
  - EM (Polhemus Viper) tracking wrapper
  - Boresight, raw pose, and relative pose (sensor2 in sensor1) helpers
- `Chai3D_MTTracking.hpp` / `Chai3D_MTTracking.cpp`
  - MicronTracker optical tracking wrapper
  - Base reference, rigid body calibration, zero calibration, and top-in-bot computation
- `example_em_tracking.cpp`
- `example_mt_tracking.cpp`

## Dependencies

### Common
- CHAI3D headers and libs
- C++17 (or C++14) compiler

### EM Tracking (Polhemus)
- Polhemus Viper SDK headers and libs (`VPcmdIF.h`, `VPtrace.h`)
- USB device access to the tracker

### MT Tracking (MicronTracker)
- MicronTracker SDK v4.x
- `MicronTrackerWrapper.hpp` (already in the parent directory)
- MTHome set (registry on Windows)
- Marker templates in `MTHome/Markers`

## Folder Layout

```
repo/
  Chai3D_EMTracking.hpp
  Chai3D_EMTracking.cpp
  Chai3D_MTTracking.hpp
  Chai3D_MTTracking.cpp
  example_em_tracking.cpp
  example_mt_tracking.cpp
```

## EM Tracking API (Chai3D_EMTracking)

Namespace: `chai3d_tracking`

Main class: `EMTracker`

### Typical flow
1. `connect()`
2. `configure()`
3. `start()`
4. In your loop: `update()` then `getSensorPose(...)` or `getSensor2InSensor1(...)`
5. `stop()` and `disconnect()`

### Key methods
- `bool connect()` / `void disconnect()`
- `bool configure(int frameRateEnum = -1, bool enableTimestamp = true)`
- `bool start()` / `bool stop()`
- `bool update()`
- `bool getSensorPose(int sensorIndex, cVector3d& pos_m, cMatrix3d& rot)`
- `bool getSensorPoseRaw(int sensorIndex, PNODATA& out)`
- `bool getSensor2InSensor1(cVector3d& pos_m, cMatrix3d& rot)`
- `bool boresightSensor1()` / `bool boresightSensor2()`
- `bool clearBoresightSensor1()`
- `void setPositionOffset(const cVector3d& offset_m)`

### Coordinate/units notes
- Position units are converted to meters internally.
- Default configuration is `POS_CM` + `ORI_QUATERNION`.
- `getSensor2InSensor1(...)` uses quaternion math equivalent to your original `frameTrans` logic.

## MT Tracking API (Chai3D_MTTracking)

Namespace: `chai3d_tracking`

Main class: `MTTracker`

### Typical flow
1. `init()`
2. `initBaseReference()` (requires `base` marker)
3. Load calibration file or collect samples
4. In your loop: `computeTopInBotFromMarkers(...)`
5. Optionally apply zero calibration and convert to control frame

### Key methods
- `bool init(const std::string& mtHome = {})`
- `bool initBaseReference()`
- `bool getMarkerTransform(const std::string& markerName, cTransform& out)`
- `bool setCalibrationSample(MarkerType type)`
- `bool finalizeRigidCalibration()`
- `bool saveCalibration(const std::string& filename)`
- `bool loadCalibration(const std::string& filename)`
- `bool computeTopInBotFromMarkers(cVector3d& top_in_bot_m)`
- `void startZeroCalibration(int sampleCount = 10, double h0_m = 0.02945)`
- `bool updateZeroCalibration(const cVector3d& top_in_bot_raw_m)`
- `cVector3d applyZeroOffset(const cVector3d& top_in_bot_raw_m)`
- `cVector3d toControlFrameMm(const cVector3d& top_in_bot_m, bool round_0p1mm = true)`

### Marker names
The wrapper expects marker names to match your MicronTracker templates:

- `base`
- `finger`
- `bot`
- `actuator`
- `top`

## Calibration Details (MT)

### Rigid body calibration
Steps:
1. Call `setCalibrationSample(MarkerType::Finger)`
2. Call `setCalibrationSample(MarkerType::Bot)`
3. Call `setCalibrationSample(MarkerType::Actuator)`
4. Call `setCalibrationSample(MarkerType::Top)`
5. Call `finalizeRigidCalibration()`
6. Save with `saveCalibration("rigid_body_calibration.txt")`

This computes:
- `T_finger_to_bot`
- `T_actuator_to_top`
- Reference `top_in_bot` at calibration

### Zero calibration
1. `startZeroCalibration(sampleCount, h0_m)`
2. Each frame, compute raw `top_in_bot` and call `updateZeroCalibration(raw)`
3. After success, call `applyZeroOffset(raw)` in subsequent frames

### Control frame conversion
Use `toControlFrameMm(...)` to match your existing control logic:
- x, y, z in mm
- z sign flipped
- optional rounding to 0.1 mm

## Example Usage

See:
- `example_em_tracking.cpp`
- `example_mt_tracking.cpp`

These are minimal command-line examples. You can embed the tracking updates in a CHAI3D haptics loop or a render loop.

## Integration Notes

- Include headers using relative paths or add `repo/` to your include paths.
- Link against CHAI3D and the tracker SDKs.
- On Windows, ensure the tracker SDK DLLs are on PATH.

## Notes / Constraints

- EM tracking uses FIFO reads; `update()` should be called frequently to avoid stale frames.
- MT tracking requires marker visibility and correct template names.
- `initBaseReference()` must succeed before `getMarkerTransform()`.
- Rigid-body calibration must be valid before computing `top_in_bot`.

## Quick Start (EM)

```cpp
#include "Chai3D_EMTracking.hpp"

chai3d_tracking::EMTracker tr;
tr.connect();
tr.configure();
tr.start();

while (running) {
  if (!tr.update()) continue;
  chai3d::cVector3d pos;
  chai3d::cMatrix3d rot;
  if (tr.getSensorPose(0, pos, rot)) {
    // use pos, rot
  }
}
```

## Quick Start (MT)

```cpp
#include "Chai3D_MTTracking.hpp"

chai3d_tracking::MTTracker tr;
tr.init();
tr.initBaseReference();
tr.loadCalibration("rigid_body_calibration.txt");

while (running) {
  chai3d::cVector3d top_in_bot;
  if (!tr.computeTopInBotFromMarkers(top_in_bot)) continue;
  chai3d::cVector3d zeroed = tr.applyZeroOffset(top_in_bot);
  chai3d::cVector3d ctrl_mm = tr.toControlFrameMm(zeroed);
  // use ctrl_mm
}
```

## License

Same as your project unless you add a separate license here.
