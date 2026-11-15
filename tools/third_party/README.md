# Third-party code

## ORB-SLAM3

The phone tracks the glasses with [ORB-SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3) in monocular
mode, its metric scale from the depth model (Settings: Tracking, Camera only, the default), or in
monocular-inertial mode (Camera + motion sensors). Its sources aren't kept in git. `fetch_orbslam3.sh` downloads them at a pinned
commit, applies the patches in `orbslam3-patches/`, and converts the vocabulary:

```sh
brew install cmake eigen@3 opencv@4   # host toolchain; the converter is built from the patched sources
tools/third_party/fetch_orbslam3.sh
```

| Output (git-ignored) | What |
|---|---|
| `phone-reconstruction/src/main/cpp/slam/third_party/ORB_SLAM3` | the patched sources (only the library, the licences and the EuRoC settings are extracted) |
| `phone-reconstruction/src/main/assets/ORBvoc.bin` | the vocabulary in binary form, 49 MB (the text `ORBvoc.txt` is 145 MB and loads in 3.6 s; this loads in 0.09 s on the Mac) |
| `build/downloads/ORB_SLAM3-<commit>.tar.gz` | the cached archive |

The script pins commit `4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4` (master, V1.0 of 22 Dec 2021 plus a
documentation change) and checks the archive's and the vocabulary's SHA-256. It skips what is already
there and current; `FORCE=1` redoes everything.

Then build and run on the Mac (see `docs/superpowers/notes/2026-10-30-orbslam3-spike.md`):

```sh
cmake -S phone-reconstruction/src/main/cpp/slam -B build/host-slam -DCMAKE_BUILD_TYPE=Release
cmake --build build/host-slam -j
build/host-slam/run_euroc_mono_inertial phone-reconstruction/src/main/assets/ORBvoc.bin \
    phone-reconstruction/src/main/cpp/slam/third_party/ORB_SLAM3/Examples/Monocular-Inertial/EuRoC.yaml \
    ~/datasets/euroc/V1_01_easy recordings/v101.txt
tools/replay/.venv/bin/python tools/replay/trajectory.py --est recordings/v101_final.txt \
    --gt ~/datasets/euroc/V1_01_easy/mav0/state_groundtruth_estimate0/data.csv --gt-format euroc
```

`tools/datasets/fetch_euroc.sh` downloads EuRoC V1_01_easy into `~/datasets/euroc`.

On Android the app's CMake build compiles the same sources into `liborbslam3_jni.so`, behind
`tracking/NativeSlam.kt` (OpenCV from the `org.opencv:opencv` package's prefab, Eigen fetched by CMake).
The build fails early if `ORBvoc.bin` is missing or isn't the pinned one. Its instrumented test,
`NativeSlamTest`, needs a EuRoC segment in `src/androidTest/assets/euroc` (git-ignored):

```sh
tools/replay/.venv/bin/python tools/replay/make_slam_test_assets.py   # V1_01_easy, 40 s from 4 s in
./gradlew :phone-reconstruction:assembleDebug :phone-reconstruction:assembleDebugAndroidTest
export ANDROID_SERIAL=<phone>   # adb install -r keeps the app's data, which connectedAndroidTest removes
adb install -r -t phone-reconstruction/build/outputs/apk/debug/phone-reconstruction-debug.apk
adb install -r -t phone-reconstruction/build/outputs/apk/androidTest/debug/phone-reconstruction-debug-androidTest.apk
adb shell am instrument -w -e class com.example.reconstruction.tracking.NativeSlamTest \
    com.example.inmoglassstreamer.reconstruction.test/androidx.test.runner.AndroidJUnitRunner
adb logcat -d -s NativeSlamTest   # timings and memory; -e frameStep 2 feeds every other frame
```

### Patches

Applied in order with `patch -p1 -F0` (no fuzz), so a patch that no longer fits fails loudly.

| Patch | Change |
|---|---|
| `0001-remove-pangolin-viewer.patch` | Drops the Pangolin viewer and map drawer from `System` and `Tracking`, and Pangolin's OpenGL types from `Map`. `bUseViewer` is ignored. The frame drawer (OpenCV only) stays. |
| `0002-optional-boost-serialization.patch` | Puts all Boost serialization (atlas save and load, and its OpenSSL MD5 checksum) behind `ORBSLAM3_WITH_SERIALIZATION`. CMake option of the same name, off by default; a settings file that asks to load an atlas then stops with a message, and saving one is skipped with a message. |
| `0003-binary-vocabulary.patch` | Adds `loadFromBinaryFile`/`saveToBinaryFile` to DBoW2's vocabulary (format in the patch), makes `System` load a vocabulary path ending in `.bin` with it, and adds `Tools/bin_vocabulary.cc`, which converts `ORBvoc.txt` and checks that the result matches (every word, its parents, and the words 1000 random descriptors land on). It also makes the text loader skip blank lines: upstream turned the file's trailing newline into a phantom node with an uninitialised leaf flag and descriptor. |
| `0004-cpp17-clang-build-fixes.patch` | What C++17 with clang and libc++ needs: `<cstdint>` for the GCC-only `<stdint-gcc.h>`, `std::` for g2o's `std::tr1::`, a static `g2o/config.h` (no OpenMP) in place of the one g2o's CMake generates, and `LoopClosing::mnFullBAIdx` as `int` instead of `bool` (C++17 forbids `++` on a bool; it is a counter, as in ORB-SLAM2). |
| `0005-sim3-degenerate-rotation.patch` | Upstream crash fix. `Sim3Solver::ComputeSim3` divided by the norm of the quaternion's imaginary part, which is 0 when the two point sets differ by no rotation. The NaN made Sophus abort the process from the loop-closing thread (1 run in 14 on EuRoC V1_01_easy). It now uses the identity rotation there, and the RANSAC inlier check rejects the hypothesis if it's wrong. |
| `0006-active-map-status.patch` | `System::GetActiveMapStatus()`: for the most recent frame, the active map's id, its IMU-initialisation stage (initialised, VIBA 1 finished, VIBA 2 finished) and the current pose of its first keyframe, and whether the frame was tracked. Upstream's `GetIniertialBA1/2` turn on when a VIBA starts, so `Map` gets flags set when each one has finished. `Tracking::Track` records the status as it returns, while it still holds the map's update lock, so the first keyframe's pose matches the frame's pose even when local mapping moves the map right after. |
| `0007-shutdown-and-destructor.patch` | `System::Shutdown()` joins the loop-closing thread, then any global BA thread it started, then the local-mapping thread (in that order: loop closing can wait for local mapping to stop), and does nothing if called again. A new `~System()` shuts down and frees the vocabulary, the keyframe database, the atlas with the keyframes and map points in its maps, the tracker, local mapper, loop closer and frame drawer, and resets the static ids and the frame grid, so another `System` can be created in the same process. Keyframes and map points culled earlier stay allocated, as upstream. It also clears `LoopClosing::mpThreadGBA` after deleting a detached global BA thread, which upstream left dangling. |
| `0008-frame-pose-and-viba-completion.patch` | Two fixes to 0006. The status also holds the frame's own pose, read in `RecordActiveMapStatus` under the map's update lock with the first keyframe's: local mapping changes the current frame too (`UpdateFrameIMU`), so the pose `TrackMonocular` returns, read after the lock is released, could come from the other side of a map change. One of `InitializeIMU`'s `UpdateFrameIMU` calls writes the current frame outside that lock (upstream), so that race remains, but the frame's pose and the first keyframe's are still read together. And the VIBA 1 and VIBA 2 "finished" flags are set only when `InitializeIMU` actually finished: it now returns false from its early returns (reset requested, fewer than 10 keyframes, under 2 s of keyframes, scale too small). Then the VIBA's "started" flag (`SetIniertialBA1/2`, still set before it runs, for the readers in Tracking and LoopClosing) is cleared again with the new `Map::ClearIniertialBA1/2`, so local mapping tries that VIBA again at a later keyframe; upstream never retried it. A retry that ends in "scale too small" has already rewritten the keyframes' velocities and biases inside `Optimizer::InertialOptimization` (upstream's first IMU initialisation does the same); there is no retry cap, since upstream runs the VIBA block only while `mTinit < 50 s` (at most one attempt per new keyframe), and a cap that gave up would leave the map initialising for good. Loop closing's local merge, which initialises a not yet fully initialised map's IMU itself (`MergeLocal2`) and marks both VIBAs started, also marks them finished. |
| `0009-tracked-map-points.patch` | For camera-only tracking's depth scale: when asked (`System::SetRecordTrackedPoints`, off by default), the active map status also holds the frame's tracked map points, each as its undistorted keypoint (u, v, pixels of the calibration's pinhole camera) and its depth in the frame's camera (z), recorded in `RecordActiveMapStatus` with the frame's pose, under the map's update lock, skipping outliers and bad points. At most 1000, spread evenly over the keypoints when there are more. `slam_jni.cpp` asks for them in monocular mode and returns them with each tracked frame. |
| `0010-map-merge-status.patch` | For resuming fusion after a map merge: the active map status also holds loop closing's latest merge of the active map into an earlier map (`Atlas::NoteMergeStarted`/`NoteMergeFinished`, recorded by `MergeLocal` (monocular) and `MergeLocal2` (inertial)): how many merges have started, whether the latest has finished, the two maps' ids before it, the merge's change of units (a distance in the merged map over the same one in the active map before: `1/s` of `MergeLocal`'s Sim3, `s` of `MergeLocal2`'s), and the current poses of both maps' first keyframes from before the merge, wherever they are, while they aren't bad, read in `RecordActiveMapStatus` (in the active map under its update lock; a stored map's keyframes no longer move). Upstream's monocular merge keeps the earlier map's object (its frame, scale and first keyframe) under the active map's id (`Map::ChangeId`), so the id alone doesn't show it; the inertial merge moves the active map into the earlier map's frame and keeps its own first keyframe. `slam_jni.cpp` returns the fields with every frame. |

The patches are `git diff` output with paths relative to the ORB-SLAM3 root. To change one, extract the
archive, apply the patches before it, copy that tree, edit the copy and diff the two
(`git diff --no-index` or `diff -ruN`, then fix the path prefixes to `a/` and `b/`). Changing any patch
makes the script re-extract and re-patch the sources.

### Licences

`phone-reconstruction` is GPL-3.0 once it links ORB-SLAM3 (the rest of the repository stays MIT): see
`phone-reconstruction/LICENSE` and `phone-reconstruction/NOTICE.md`, which also lists the app's other
libraries and the open question about DBoW2's notification clause.
`tools/third_party/orbslam3-patches/` is GPL-3.0 as well, as changes to ORB-SLAM3: an exception to the
repository's MIT licence (`LICENSE`).

| Component | Licence | Where |
|---|---|---|
| ORB-SLAM3 (including `ORBvoc.txt`, and so `ORBvoc.bin`) | GPL-3.0 | `LICENSE` in the fetched tree |
| `ORBextractor.cc` (from OpenCV's `orb.cpp`), `MLPnPsolver` (from OpenGV) | BSD | listed in the tree's `Dependencies.md` |
| DBoW2 and DLib (modified) | BSD | `Thirdparty/DBoW2` |
| g2o (modified) | BSD | `Thirdparty/g2o/license-bsd.txt` |
| Sophus (modified) | MIT | `Thirdparty/Sophus/LICENSE.txt` |
| Eigen 3.4 | MPL-2.0 | Homebrew `eigen@3` (3.4.1) on the Mac; on Android, CMake fetches the same 3.4.1 archive (pinned SHA-256) |
| OpenCV 4 | Apache-2.0 | Homebrew `opencv@4` on the Mac; the `org.opencv:opencv` package (4.14.0, through its prefab) on Android |
| Our patches | GPL-3.0, as changes to ORB-SLAM3 | `orbslam3-patches/` |
