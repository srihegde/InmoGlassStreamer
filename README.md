# 3DRecon: Real-Time 3D Reconstruction and Visiualization in AR

Streams video and motion data from Inmo Air 2 smart glasses to an Android phone over Bluetooth. The phone
reconstructs a 3D point cloud of the room (ORB-SLAM3 tracking plus Metric3D depth) and sends it back to the
glasses, which show it world-locked in AR.

| Module | What |
|---|---|
| `glass-transmitter` | Glasses app ("3DRecon"): camera and IMU streaming, AR viewer |
| `phone-reconstruction` | Phone app: tracking, depth, fusion, sending the model to the glasses |
| `stream-core` | Wire format shared by both apps |
| `phone-receiver` | Part A's first receiver app (superseded by `phone-reconstruction`) |

## Dependencies

- **Android Studio** (recent), with its bundled JDK.
- **Android SDK** (Android Studio, SDK Manager): Platform 37, **NDK 30.0.16248370** and **CMake 4.1.2**.
- **Host tools**, for the one-time ORB-SLAM3 setup: `brew install cmake eigen@3 opencv@4`
- **Python 3**, only for the Mac tools (calibration, replay, evaluation).
- **Devices:** a phone running Android 12+ on arm64 (tested on a Pixel 8a) and Inmo Air 2 glasses, both with
  USB debugging on and paired over Bluetooth.

Gradle downloads everything else, including Inmo's AR SDK from Inmo's Maven repository.

## Setup

1. **Clone and fetch the large assets.** These are git-ignored, and the phone app's build fails without them.
   Run from the repository root:

   ```sh
   tools/third_party/fetch_orbslam3.sh   # ORB-SLAM3 sources (patched) and assets/ORBvoc.bin
   tools/models/fetch_metric3d.sh        # Metric3D v2 depth model, assets/metric3d_fp16.tflite
   ```

2. **Open the project in Android Studio** (File, Open, the repository root) and let Gradle sync.

3. **Build and install the phone app.** Plug in the phone, select the **`phone-reconstruction`** run
   configuration and the phone, then click Run. From a terminal:

   ```sh
   ./gradlew :phone-reconstruction:installDebug
   ```

4. **Build and install the glasses app.** Plug in the glasses, select **`glass-transmitter`** and the glasses,
   then click Run. From a terminal:

   ```sh
   ./gradlew :glass-transmitter:installDebug
   ```

5. **Calibrate the glasses' camera** (once per device and resolution) and install the calibration on the
   phone; see `tools/calibration/README.md`. Tracking glasses video needs it:

   ```sh
   python3 -m venv tools/replay/.venv && tools/replay/.venv/bin/pip install -r tools/replay/requirements.txt
   tools/calibration/install.sh ~/calibration/<deviceId>_640x480.json
   ```

6. **Pair** the glasses with the phone in Android's Bluetooth settings.

**More:** replaying datasets without the glasses (`tools/replay/README.md`) and the run-log format
(`tools/replay/RUN_FOLDER.md`).

## Capture and view in AR

1. **Connect.** Open 3DRecon on the glasses, then the phone app. In the phone app's Settings, choose Input
   Glasses and Tracking Camera only.
2. **Capture.** Face a textured area 2–3 m away and press **Start**. Walk slowly sideways until "Measuring
   scale: keep moving" clears, then walk around slowly. Avoid fast head turns, plain walls and windows.
3. **Save.** Press **Stop**. The model is saved on the phone.
4. **Send.** Tap **Send to glasses**. A model of about 100k points arrives in about 5 s.
5. **View.** On the glasses, look where you want the model and **tap** the touchpad to place it. To adjust its
   height, distance, turn and size: **swipe** to change a value, **tap** for the next one, **double-tap** when
   done. Walk around it. A two-finger long press closes the viewer.
