# SVE-hiding shim for the Apple-silicon emulator

Test tooling only. Nothing here ships in the app.

## The problem

On a Mac with an Apple M4 (or any SME-without-SVE Apple chip) the arm64 Android emulator's kernel
advertises `sve2` in `AT_HWCAP2` although the host has no SVE. OpenCV's bundled oneTBB checks that
bit in a static constructor and runs `rdvl`, an SVE instruction, so the app dies with SIGILL as soon
as `OpenCVLoader.initLocal()` loads `libopencv_java4.so`. Real phones (the Pixel 8a reports both
`sve` and `sve2`) are not affected.

## The fix

`shim.c` wraps `getauxval` and clears the SVE bits of `AT_HWCAP2`. The emulator's `wrap.<package>`
launch property preloads it into the app's process (`LD_PRELOAD`), so OpenCV sees a CPU without SVE.

## Use

The scripts act on `$ANDROID_SERIAL` (default `emulator-5554`) with `adb -s`, and refuse to run
unless that is an emulator.

```sh
export ANDROID_SERIAL=emulator-5554
tools/emulator/svehide/enable.sh     # builds libsvehide.so if needed, then:
                                     #   adb root; push to /data/local/tmp; chmod 755;
                                     #   setenforce 0; setprop wrap.<package> LD_PRELOAD=...
adb -s $ANDROID_SERIAL shell am force-stop com.example.inmoglassstreamer.reconstruction
# ... launch the app and run the replay ...
tools/emulator/svehide/disable.sh    # clears the property, removes the library,
                                     #   setenforce 1; adb unroot
```

Build by hand with the NDK's clang (`enable.sh` does this; it looks in `$ANDROID_NDK_HOME`, else the
NDK version this project uses under `~/Library/Android/sdk/ndk`):

```sh
$NDK/toolchains/llvm/prebuilt/darwin-x86_64/bin/aarch64-linux-android31-clang \
    -shared -fPIC -O2 -o libsvehide.so shim.c -llog -ldl
```

`libsvehide.so` is git-ignored.

## Things to know

- SELinux has to be permissive for the preload to load, hence `setenforce 0`. `disable.sh` puts it
  back. A reboot also does.
- With the wrap launch, a short-lived helper process of the same package dies with SIGSYS (seccomp)
  at app start. The app's own process runs normally; this is an artifact of the wrap mechanism.
- Alignment and everything else run normally under the shim. It changes nothing but the hwcaps the
  process sees.
