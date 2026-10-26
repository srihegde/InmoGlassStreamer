# Depth spike: Metric3D v2 ViT-S on the Pixel 8a (2026-10-23)

Model: `metric3d_fp16.tflite`, 77,968,144 bytes, SHA-256
`5cf30fee327626708bab0f1962c0f1506ff05558ce4e374ca99188d693422db0`.
Test: `phone-reconstruction/src/androidTest/java/com/example/reconstruction/depth/DepthModelSpikeTest.kt`.
Frames: `tools/replay/spike_assets.py` on TUM `fr3/long_office_household`, 5 frames.

**Status: done. The spike passes.**
- **Accuracy:** measured on the arm64 emulator (`StreamCore_Test_API_36`), then confirmed on the
  Pixel 8a (`45221JEKB01860`, build `google/akita/akita:17/CP3A.261005.005`). The Pixel was
  screen-off and locked.
- **Shipped:** the focal-length formula in `DepthPreprocessor.toMetric`, and
  `DEFAULT_FRAMING = Framing.PAD`.
- **Controller decisions** (see *Decisions*): the GPU runs at FP32, the 2% Automatic tolerance is
  kept, and NPU_ENABLED = false.

## LiteRT 2.3.0 API (checked with javap)

The Kotlin API classes are in `litert-api-2.3.0.aar` (the `litert` AAR's `classes.jar` is empty; it
carries `libLiteRt.so`). Package `com.google.ai.edge.litert`. Every method below
`throws LiteRtException`.

**CompiledModel** (`AutoCloseable` through `JniHandle.close()`)
- `CompiledModel.create(AssetManager, String, CompiledModel.Options, Environment)` — static, also on
  `Companion`. Overloads: `(AssetManager, String, Options)`, `(AssetManager, String)`,
  `(String, Options, Environment)`, `(String, Options)`, `(String)` (file path).
- `createInputBuffers(): List<TensorBuffer>` and `createOutputBuffers(): List<TensorBuffer>`
  (signature 0); also `(signatureIndex: Int)` and `(signature: String)` overloads.
- `createInputBuffer(name: String, signature: String?)`, `createOutputBuffer(name, signature?)`.
- `run(inputs: List<TensorBuffer>, outputs: List<TensorBuffer>)` (in place), and
  `run(inputs): List<TensorBuffer>` (allocates outputs); also by signature index or name, and
  `run(Map<String, TensorBuffer>, Map<String, TensorBuffer>, signature: String)`.
- `getInputBufferRequirements(name, signature?)`, `getOutputBufferRequirements(name, signature?)`:
  `TensorBufferRequirements(supportedTypes, bufferSize: Int, strides)`.
- `getInputTensorType(name, signature?)`, `getOutputTensorType(name, signature?)`: `TensorType`
  (element type `INT, FLOAT, INT8, BOOLEAN, INT64`; layout).

**CompiledModel.Options**
- `Options(vararg Accelerator)` and `Options(Set<Accelerator>)`; `Options.CPU` (companion).
- Settable `cpuOptions: CpuOptions(numThreads: Int?, xnnPackFlags: Int?, xnnPackWeightCachePath: String?)`,
  `gpuOptions: GpuOptions(...)` (precision `DEFAULT, FP16, FP32, FP16_WITH_FP32_ACCUM`, backend,
  priority, serialization dir, ...), `qualcommOptions`.

**Accelerator** (enum): `NONE, CPU, GPU, NPU`.

**TensorBuffer** (`AutoCloseable`)
- `writeFloat(FloatArray)`, `readFloat(): FloatArray`; also `writeInt/readInt`,
  `writeInt8/readInt8`, `writeBoolean/readBoolean`, `writeLong/readLong`.

**Environment** (`AutoCloseable`; must outlive the models compiled with it)
- `Environment.create()`, `create(Context)`, `create(Map<Environment.Option, String>)`,
  `create(Context, Map, Boolean)`.
- NPU: `create(Context, NpuAcceleratorProvider)` and variants with options. With
  `BuiltinNpuAcceleratorProvider(context)`, LiteRT sets `DispatchLibraryDir` and
  `CompilerPluginLibraryDir` to `context.applicationInfo.nativeLibraryDir`.
- `getAvailableAccelerators(): Set<Accelerator>`.
- `Environment.Option`: `CompilerPluginLibraryDir, DispatchLibraryDir, SystemRuntimeHandle,
  SystemContextHandle, SystemGpuAcceleratorHandle`.

**NPU runtime:** `com.google.ai.edge.litert:litert-npu-runtime-google-tensor:2.3.0` holds
`libLiteRtCompilerPlugin_google_tensor.so` and `libLiteRtDispatch_GoogleTensor.so`, and declares
`<uses-native-library>` for `libedgetpu_util.so` and `libedgetpu_litert.so`. The spike adds it as an
`androidTestImplementation` dependency only.

**Packaging risk (written before the Pixel run).** An "NPU unavailable" verdict from this spike would
be about how the test is packaged, not necessarily about the Tensor G3.
- The runtime libraries are packaged in the test APK, and with minSdk 31 AGP stores them
  uncompressed and does not extract them (`extractNativeLibs=false`).
- `BuiltinNpuAcceleratorProvider` points LiteRT's `DispatchLibraryDir` and
  `CompilerPluginLibraryDir` at `nativeLibraryDir`, which then need not contain
  `libLiteRtDispatch_GoogleTensor.so` or `libLiteRtCompilerPlugin_google_tensor.so`. The first Pixel
  run logged that folder, and it was empty. The current harness no longer uses it: it extracts the
  libraries and logs the extracted folder instead.
- The vendor `libedgetpu_litert.so` may also be out of reach. Only the test APK's merged manifest
  declares `<uses-native-library>` for it, while the code runs in the app's process and linker
  namespace.
- A fair NPU verdict needs the runtime in the app itself: an `implementation` dependency, the
  `<uses-native-library>` entries in the app manifest, and libraries extracted (or
  `CompilerPluginLibraryDir`/`DispatchLibraryDir` pointed at a folder that holds them).
- The model is FP16, while the Tensor NPU is built for quantised models. So even a working runtime
  may compile little or none of it.

**What the Pixel run showed (logs in `.superpowers/sdd/2026-10-23-phone-reconstruction/task-4-scratch/pixel-run*.litert.logcat`):**
1. **The packaging problem was real.** The test APK's `nativeLibraryDir` was empty (`[]`). With
   `BuiltinNpuAcceleratorProvider`, LiteRT registered the NPU (and the environment listed it), but
   then logged `Failed to apply compiler plugins: No compiler plugin found`. It ran 2426 of 2447
   nodes on XNNPACK (CPU) instead. The output was bit-identical to the CPU's, at about 5 s per frame.
   Task 13 saw the same thing from the app.
2. **The vendor-library worry was wrong.** The process's linker namespace includes the vendor
   libraries: `uses_libraries=libOpenCL.so:libOpenCL-pixel.so:libedgetpu_util.so:libedgetpu_litert.so`.
3. **With the runtime extracted, the platform refuses access.** The spike now copies the two `.so`
   files out of the test APK into the app's code cache and points LiteRT at them. The plugin then
   loads (`Loading Google Tensor Compiler Adapter`) and partitions the whole model for the NPU
   (`selected 2447 ops, from a total of 2447 ops. resulted in 1 partitions`). Compilation is then
   refused by the device:
   > `E vendor.google.edgetpu_app_service@1.0-service: com.example.inmoglassstreamer.reconstruction is not in the EdgeTPU allowed list or signature mismatched. Please add the app to the edgetpu allowlist.`
   > `E litert : [compiler_plugin.cc:1145] Failed to compile model: Compile failed, error code 16, message: Current application should not be allowed to access EdgeTPU.`

   LiteRT then falls back to the CPU without saying so: identical output, 6.5–11 s per frame.
4. **So on this phone and build, the Tensor G3's EdgeTPU is closed to apps that aren't on Google's
   allowlist.** That is a platform verdict, not a packaging one.

The `-Xskip-metadata-version-check` flag (LiteRT's Kotlin 2.4 metadata under AGP's Kotlin 2.2.10)
did not stop any of these calls from compiling.

## The model's tensors (read from the flatbuffer)

One subgraph, signature `serving_default`:
- input `args_0` (tensor `serving_default_args_0`): `[1, 3, 448, 448]` FLOAT32;
- output `output_0` (tensor `serving_default_output_0_output`): `[1, 1, 448, 448]` FLOAT32.


## Results: Pixel 8a (2026-10-23)

Run: `ANDROID_SERIAL=45221JEKB01860 ./gradlew :phone-reconstruction:connectedDebugAndroidTest -Pandroid.testInstrumentationRunnerArguments.class=com.example.reconstruction.depth.DepthModelSpikeTest`,
then `adb logcat -d -s DepthSpike`.
- **Conditions:** screen off and PIN-locked.
- **Runs:** three. Each passed: 1 test, 0 failures.
  - Run 1: GPU/NPU without the GPU-FP32 row; NPU through `BuiltinNpuAcceleratorProvider`.
  - Run 2: NPU runtime extracted.
  - Run 3: the table below, with GPU-FP32 added.
- **Scoring:** as on the emulator, with the shipped `toMetric`.

**Timing columns:**
- "compile ms" is a cold compile.
- "run ms" times `CompiledModel.run()` alone. On the GPU this returns before the work is done.
- "write+run+read ms" includes `writeFloat` and `readFloat`, which wait for the GPU. It is the real
  per-frame cost.

**The vs-CPU columns:**
- median |x − cpu| / cpu;
- the median ratio x / cpu, pooled and per frame;
- the median relative difference left after dividing by that ratio.

All are over all 448×448 pixels of the 5 frames.

Run 3:
```
processor | framing | compile ms | run ms | write+run+read ms | AbsRel | d<1.25 | Kinect/pred median | per-frame Kinect/pred medians | vs CPU: median rel. diff. | vs CPU: median ratio | vs CPU: per-frame median ratios | vs CPU: median rel. diff. after ratio
CPU | CROP | 346 | 6129.8 | 6131.0 | 0.100 | 0.961 | 1.096 | 1.172 1.047 0.980 1.104 1.128 | - | - | - | -
CPU | PAD | 346 | 11166.5 | 11168.2 | 0.090 | 0.957 | 1.080 | 1.167 1.020 0.997 1.106 1.094 | - | - | - | -
GPU | CROP | 8547 | 76.8 | 285.1 | 0.124 | 0.847 | 1.122 | 1.208 1.084 0.994 1.138 1.161 | 0.0389 | 0.9740 | 0.9686 0.9693 0.9809 0.9778 0.9702 | 0.0351
GPU | PAD | 8547 | 74.6 | 290.3 | 0.105 | 0.910 | 1.098 | 1.197 1.047 1.014 1.132 1.105 | 0.0363 | 0.9930 | 0.9978 0.9904 0.9942 0.9894 0.9947 | 0.0339
GPU-FP32 | CROP | 9450 | 76.8 | 535.3 | 0.100 | 0.962 | 1.096 | 1.172 1.047 0.980 1.103 1.130 | 0.0012 | 0.9994 | 0.9993 0.9999 0.9982 0.9997 0.9985 | 0.0009
GPU-FP32 | PAD | 9450 | 85.2 | 530.8 | 0.089 | 0.957 | 1.081 | 1.162 1.021 0.996 1.107 1.095 | 0.0005 | 0.9998 | 1.0000 1.0000 0.9998 0.9995 0.9989 | 0.0004
NPU | CROP | 1465 | 11140.3 | 11142.1 | 0.100 | 0.961 | 1.096 | 1.172 1.047 0.980 1.104 1.128 | 0.0000 | 1.0000 | 1.0000 1.0000 1.0000 1.0000 1.0000 | 0.0000
NPU | PAD | 1465 | 11134.3 | 11135.8 | 0.090 | 0.957 | 1.080 | 1.167 1.020 0.997 1.106 1.094 | 0.0000 | 1.0000 | 1.0000 1.0000 1.0000 1.0000 1.0000 | 0.0000
```

**Timing across runs 1, 2 and 3:**
- **GPU (default precision, fp16):** write+run+read is 292.3 / 286.0 / 285.1 ms for CROP and
  294.7 / 299.0 / 290.3 ms for PAD. Compile takes 4973 / 5853 / 8547 ms. Its accuracy rows were
  identical in every run.
- **CPU:** 4970 / 5503 / 6131 ms for CROP and 5008 / 6201 / 11168 ms for PAD. The screen-off CPU is
  throttled and drifts as the phone warms.
- **NPU (run 1):** 5140 ms for CROP and 5126 ms for PAD.

**Reading the numbers:**
- **CPU accuracy matches the emulator exactly**, every digit in every row. So the shipped formula's
  accuracy holds on the phone.
- **GPU fp16 is about 17–38× faster than the CPU**, at about 290 ms. Note that `run()` alone
  (47–77 ms) is not the cost; it returns before the GPU finishes.
- **Its 3.6–3.9% disagreement with the CPU is mostly per-pixel noise, not a scale offset.**
  - The median GPU/CPU ratio is 0.993 for PAD (0.989–0.998 per frame) and 0.974 for CROP
    (0.969–0.981).
  - Dividing that ratio out leaves 3.4% (PAD) and 3.5% (CROP).
  - So scale alignment would absorb only the small offset, not the noise.
- **The noise costs some accuracy against Kinect, but stays inside the bars.** For PAD: AbsRel 0.105
  against 0.090, and δ<1.25 0.910 against 0.957. Most of the δ loss is frame 0, whose ratio sits
  near 1.2, so small changes push pixels past 1.25.
- **GPU at FP32 matches the CPU** (0.05% PAD, 0.12% CROP) with the CPU's accuracy (AbsRel 0.089,
  δ 0.957). It costs about 531–535 ms per frame, nearly twice the fp16 path.
- **The NPU did no accelerated work.** In both attempts it gave the CPU's output bit for bit, at the
  CPU's speed. See *What the Pixel run showed*.

## Results: CPU accuracy on the emulator (2026-10-23)

Run: `ANDROID_SERIAL=emulator-5554 ./gradlew :phone-reconstruction:connectedDebugAndroidTest -Pandroid.testInstrumentationRunnerArguments.class=com.example.reconstruction.depth.DepthModelSpikeTest`,
then `adb logcat -d -s DepthSpike`. Result: 1 test, 0 failures.

Scoring:
- metric depth from `DepthPreprocessor.toMetric`;
- compared with Kinect depth in [0.3, 4.0] m at the nearest image pixel;
- AbsRel and δ<1.25 are means over the 5 frames;
- the Kinect/pred median is pooled over all frames' pixels.

**With the shipped formula**, output × fx′ × 616/448 / 1000 (see *The de-canonical formula*):

```
processor | framing | compile ms | run ms | write+run+read ms | AbsRel | d<1.25 | Kinect/pred median | per-frame Kinect/pred medians | vs CPU (median rel. diff.)
CPU | CROP | 166 | 1775.8 | 1776.1 | 0.100 | 0.961 | 1.096 | 1.172 1.047 0.980 1.104 1.128 | -
CPU | PAD | 166 | 1786.3 | 1786.6 | 0.090 | 0.957 | 1.080 | 1.167 1.020 0.997 1.106 1.094 | -
GPU | - | unavailable: Failed to compile model
NPU | - | unavailable: not offered by the LiteRT environment, which offers [GPU, CPU]
```

**Before the ruling**, with output × fx′ / 1000. Two runs gave identical CPU rows:

```
CPU | CROP | 187 | 1811.9 | 1812.5 | 0.327 | 0.046 | 1.507 | 1.611 1.440 1.347 1.518 1.551 | -
CPU | PAD | 187 | 1805.9 | 1806.6 | 0.319 | 0.034 | 1.485 | 1.605 1.403 1.371 1.521 1.504 | -
```

- **Times are not meaningful.** These are emulator times (about 1.8 s per frame on the CPU). For
  real latency see the Pixel results.
- **GPU and NPU** are unavailable on the emulator, as expected.
- **LiteRT runs a missing NPU on the CPU without saying so.** In the first emulator run,
  `Options(Accelerator.NPU)` "worked": it gave the CPU's numbers exactly, with vs CPU 0.0000.
  The spike now counts an accelerator as available only if `Environment.getAvailableAccelerators()`
  lists it (the same guard as Task 12's).

**Reading the numbers from before the ruling:**
- **Depth came out about 1.5× too close on every frame.** The per-frame range is 1.35–1.61; frame 2
  is the lowest and frame 0 the highest, under both framings.
- **CROP and PAD agree** (1.507 against 1.485), although their fx′ differs by 4/3 (499.7 against
  374.8). So the model's raw output does follow the pixel scale within the 448 input. What is
  missing is a roughly constant factor on top.
- **This matches Task 12's check-image finding** (frame 0, CROP: 0.749 m against Kinect 1.23 m).

## The de-canonical formula

**The question.** Which focal, in which image space, should the 448×448 export's output be scaled
by?

### What the sources say

**The model card** ([mlboydaisuke/Metric3D-v2-LiteRT](https://huggingface.co/mlboydaisuke/Metric3D-v2-LiteRT)):
> The model outputs depth for a **canonical camera** (focal 1000 at the canonical resolution). For a
> calibrated camera multiply by `fx / 1000` (the de-canonical transform)

It does not say which resolution is "canonical", or in which image space `fx` is.

**The "official sample"** (`google-ai-edge/litert-samples`, `compiled_model_api/metric_depth`):
- **It never landed.** It was
  [PR #167](https://github.com/google-ai-edge/litert-samples/pull/167), closed unmerged on
  2026-10-21; the path does not exist on `main`. I read it at its head commit
  `d4ef07c35857036e07cbe80e9d844febe3341e28` (fork `john-rocky/litert-samples`).
- `MetricDepth.kt` **applies no focal at all.** It returns the raw output ("With no intrinsics we
  show the raw canonical-metric depth (already in meters)"). Its comment repeats the card's
  "multiply by (fx / 1000)".
- `conversion/build_m3d.py` exports `M3DWrap.forward = s.m({"input": img})[0]`. That is upstream's
  `pred_depth`, at a fixed `INPUT = 448` ("448x448 (= 32x32 patches = 1024 tokens, the MoGe-2 token
  count that is device-verified on Pixel 8a GPU)"). It also bakes the position embedding for that
  32×32 grid.
- `conversion/device_gate.py` checks the export against the original model, both run at 448×448,
  by correlation (the card's "depth corr 0.96"). Correlation ignores scale, so nothing in the export
  or the sample checks the metric scale.

**Upstream Metric3D** ([YvanYin/Metric3D](https://github.com/YvanYin/Metric3D), `main`):
- `hubconf.py`, the reference recipe for the ViT models:
  > `input_size = (616, 1064) # for vit model` … `scale = min(input_size[0] / h, input_size[1] / w)` …
  > `# remember to scale intrinsic, hold depth` `intrinsic = [intrinsic[0] * scale, …]` … pad to `input_size` …
  > `canonical_to_real_scale = intrinsic[0] / 1000.0 # 1000.0 is the focal length of canonical camera`
  > `pred_depth = pred_depth * canonical_to_real_scale # now the depth is metric`
- `mono/utils/do_test.py`:
  - it computes `pred_depth = pred_depth * normalize_scale / scale_info`;
  - `normalize_scale = cfg.data_basic.depth_range[1]`, which is 1, since the ViT config has
    `depth_range=(0, 1)`;
  - `scale_info = (1000 / ((fx + fy) / 2)) × (1 / to_scale_ratio)`, from `transform_test_data_scalecano`
    and `resize_for_input`.
  - So metric = pred × f × to_scale_ratio / 1000: the same rule.
- `mono/configs/HourglassDecoder/vit.raft5.small.py`:
  `canonical_space = dict(focal_length=1000.0)`, `crop_size = (616, 1064)`, `vit_size=(616,1064)`.

**Conclusion from the sources.** The original `toMetric` (output × fx′ / 1000, with fx′ the focal
at the network input) is exactly upstream's rule. But upstream always runs the ViT models at 616×1064;
the export runs at 448×448.

### Offline experiments (Mac)

- **Setup:** a scratch Python 3.12 venv in /tmp with torch 2.14, the upstream `torch.hub` model
  through the PR's `load_m3d.py`, and `ai-edge-litert`.
- **Inputs and scoring:** the same 5 frames and the same scoring as the spike test.
- **Scripts and log:** `.superpowers/sdd/2026-10-23-phone-reconstruction/task-4-scratch/` (ignored by git).

| Pipeline | AbsRel | δ<1.25 | Kinect/pred | per frame |
|---|---|---|---|---|
| `.tflite`, 448 CROP, PIL preprocessing, fx′/1000 | 0.331 | 0.037 | 1.505 | 1.613 1.441 1.367 1.498 1.576 |
| original torch model, same 448 CROP input, fx′/1000 | 0.328 | 0.083 | 1.527 | 1.612 1.393 1.406 1.522 1.602 |
| original torch model, upstream recipe (616×1064, pad), fx·scale/1000 | **0.111** | **0.914** | **1.113** | 1.213 0.987 1.010 1.138 1.197 |

What this rules out, and what it shows:
- **Not our Android preprocessing.** Row 1 matches the emulator's CPU row to within about 1%.
  That covers the YUV round trip, R/B order, sampling and framing.
- **Not the export's re-authoring.** The `.tflite` and the original model agree on the same input:
  per-frame median ratio 0.98–1.03, correlation 0.96–0.99.
- **The cause is running the model at 448.** At its native 616×1064 input the original model is
  about 1.37× farther, close to Kinect. 1.527 / 1.113 = 1.372.

**How the scale changes with input size.** I ran the original model on centre square crops of side S,
with f = fx × S / 480:

| S | 336 | 448 | 560 | 616 | 784 |
|---|---|---|---|---|---|
| Kinect/pred | 1.694 | 1.527 | 1.363 | 1.290 | 1.116 |

- The ratio falls roughly as S^−0.5. So the network is about halfway between scale-equivariant in
  pixels (the ratio would stay constant) and resolution-invariant (the ratio would fall as 1/S).
- So no image space makes fx/1000 exact at every input size.
- For the fixed 448×448 export, the right correction is an **empirical constant factor k** on fx′/1000.

### Adopted formula (controller ruling, 2026-10-23)

**metric = output × fx′ × (616 / 448) / 1000.** Equivalently, output × fx × (616 / side) / 1000,
where side is the image side mapped onto the 448 input: 480 for CROP, 640 for PAD. It is shipped in
`DepthPreprocessor.toMetric` as `NETWORK_FOCAL_SCALE = 616f / 448f`.
- **What it means:** the focal is expressed as if the 448 input were the model's native 616 pixels
  tall, which is upstream's `crop_size`/`vit_size` height. That is one reading of the card's
  "focal 1000 at the canonical resolution".
- **For TUM CROP** it gives exactly upstream's focal: 535.4 × 616 / 480 = 687.1.
- **Evidence for k.** The k that matches upstream's native-resolution scale on these frames is:
  - 1.352 for `.tflite` CROP;
  - 1.327 for `.tflite` PAD;
  - 1.372 for torch at 448.

  616/448 = 1.375 is at the top of that range. A k fitted to Kinect instead (about 1.5) would tune
  the scale to this one dataset.
- **Caveats:**
  - The factor is empirical, from 5 frames of one office sequence.
  - Because the network is only partly scale-equivariant, the true factor may drift with scene
    depth or content, for example in classrooms.
  - Task 14's scale alignment exists to correct the remaining per-scene error.

**With the formula:**

| Source | Framing | AbsRel | δ<1.25 | Kinect/pred | per frame |
|---|---|---|---|---|---|
| `.tflite` on Mac, before adoption | CROP | 0.100 | 0.961 | 1.095 | 1.173 1.048 0.994 1.090 1.146 |
| `.tflite` on Mac, before adoption | PAD | 0.088 | 0.962 | 1.074 | 1.168 1.006 0.987 1.103 1.088 |
| emulator, shipped `toMetric` | CROP | 0.100 | 0.961 | 1.096 | 1.172 1.047 0.980 1.104 1.128 |
| emulator, shipped `toMetric` | PAD | 0.090 | 0.957 | 1.080 | 1.167 1.020 0.997 1.106 1.094 |

## Decisions

**Formula: metric = output × fx′ × 616/448 / 1000** (controller ruling, shipped in
`DepthPreprocessor.toMetric`).
- **Why:** upstream's own rule (focal at the network input / 1000) assumes the network runs at its
  native 616×1064. The export runs at 448×448, and the network's output changes far less with input
  size than that rule assumes (roughly S^−0.5, not 1/S).
- **Evidence:** on the 5 TUM frames, the factor that matches the original model at 616×1064 is
  1.33–1.37 (616/448 = 1.375).
- **Results:**
  - the Kinect/pred median falls from about 1.5 to 1.08 (PAD);
  - δ<1.25 rises from 0.03 to 0.96;
  - our Android preprocessing and the export's re-authoring are both ruled out as causes.
- **Caveat:** the factor is empirical, and Task 14's scale alignment corrects the per-scene remainder.

**DEFAULT_FRAMING = PAD**, a top-level `val` in `DepthPreprocessor.kt`.
- **Why:** it has the lower mean AbsRel with the shipped formula: 0.090 against 0.100 for CROP. The
  gap of 0.010 is more than the 0.005 tie band. Before the ruling the comparison was 0.319 against
  0.327.
- **Caveat:** PAD is scored over the whole 640×480 frame and CROP over the central 480×480.

**Accuracy verdict: pass (CPU).** The emulator and the Pixel give identical CPU rows. For the default
framing PAD:
- the Kinect/pred median is 1.080, within [0.8, 1.25];
- per frame, 1.167 1.020 0.997 1.106 1.094, all within that range;
- δ<1.25 is 0.957, above 0.80.

**Latency per processor** (Pixel 8a, screen off; median write+run+read per frame):
- GPU fp16: about 285–299 ms, compile 5.0–8.5 s;
- GPU FP32: about 531–535 ms, compile 9.5 s;
- CPU: 5.0–11.2 s (throttled);
- NPU: falls back to the CPU.

**GPU vs CPU agreement:** for fp16, a median relative difference of 3.6% (PAD) and 3.9% (CROP). It is
mostly per-pixel noise (3.4–3.5% left after removing the 0.993 / 0.974 median ratio). FP32 agrees to
within 0.05–0.12%.

**NPU usable: no.** It is listed by the environment, but the EdgeTPU service rejects the app ("not in
the EdgeTPU allowed list"), and LiteRT falls back to the CPU.

This verdict departs from the brief's literal criterion, "available and within 2% of CPU". Taken
literally, the NPU passes: LiteRT lists it as available, and its output is within 0% of the CPU's.
But it passes only because LiteRT silently runs the whole model on the CPU. So the verdict rests on
LiteRT's and the EdgeTPU service's logs, and on the CPU-speed latency, not on the 2% test.

**Overall: PASS**, for the default framing (PAD) and the best processor (GPU, default fp16):
- **Ratio:** the Kinect/pred median is 1.098 on the GPU and 1.080 on the CPU, within [0.8, 1.25].
- **δ:** δ<1.25 is 0.910 on the GPU and 0.957 on the CPU, at least 0.80.
- **Speed:** the best processor's inference is about 290 ms end to end, at most 500 ms.

### Recommendations from the spike

**(a) Automatic's GPU-vs-CPU tolerance: raise `ProcessorPolicy.matches` from 0.02 to 0.06** (median
relative difference).
- **What 0.06 accepts:** the fp16 GPU, which differs by 3.6–3.9% on the spike frames and 4.7% on the
  check image (Task 13). Its accuracy against Kinect stays comparable to the CPU's and inside every
  bar (PAD AbsRel 0.105 against 0.090, δ 0.910 against 0.957).
- **What it still rejects:** any output more than 6% from the CPU's, well above the fp16 noise
  measured here. The check exists to catch broken GPU paths. The
  [model card](https://huggingface.co/mlboydaisuke/Metric3D-v2-LiteRT) describes one: "the naive
  'nearest-upsample + in-block mask' is exact on desktop but **0.57 on Mali**". 0.57 is the card's
  depth correlation with the original model.
- **The quality-first alternative:** keep 0.02 and run the GPU at `GpuOptions(precision = FP32)`.
  That gives CPU-identical depth at about 530 ms per keyframe, just over the spike's 500 ms bar as
  measured with the screen off. The spec ranks geometry quality above speed, so the controller may
  prefer it.

**(b) NPU_ENABLED = false.** With the runtime present, the Tensor G3's EdgeTPU refuses
non-allowlisted apps. Without it, LiteRT silently runs the model on the CPU. Either way "Accelerator"
would be a slow CPU path. The `getAvailableAccelerators()` guard is not enough on its own, because
the Pixel lists NPU.

### Final decisions (controller)

- **The GPU runs at FP32** (`GpuOptions(precision = FP32)`), because the spec puts quality first.
  - On the Pixel it costs about 530 ms per call, and on the check image it differs from the CPU by
    0.13% (the controller's figure).
  - This trades speed for CPU-identical depth. It is over the spike's 500 ms bar, which the fp16
    GPU (about 290 ms) meets.
- **The Automatic tolerance stays at 2%.** FP32 is well inside it.
- **NPU_ENABLED = false.**

## Pipeline stage timings (Task 13)

Measured from logcat, tag `Pipeline`: one line per fused keyframe. The stages are:
- **depth**: `prepare`, the model, and `toMetric`. "model" is the model call alone, inside depth.
- **align**: the `DepthStage` and the scale multiply. There is no aligner until Task 14, so it is 0.
- **fuse**: `maskOutsideValid`, `filterDepth` and `integrate`.
- **extract**: `takeChangedBlocks` and `extractBlock` for each changed block.

**Run conditions:** `fr3_office_640.stream` replayed in full, Start pressed by hand (latest keyframe
wins, not autostart). Room size Classroom (2 cm voxels, 8 m).

| Device | Replay speed | Keyframes | depth | (model) | align | fuse | extract | Total | Fused | Skipped | Points at the end |
|---|---|---|---|---|---|---|---|---|---|---|---|
| emulator CPU (arm64, API 36) | 0.25× | 123 | 2154 ms | 2134 ms | 0 ms | 11 ms | 8 ms | 2173 ms | 123 | 66 | 180 k |
| Pixel 8a | | | | | | | | | | | pending |

The times are means over every fused keyframe of the run. On the emulator:
- depth ranged from 2017 to 3090 ms, fuse from 6 to 31 ms, and extract from 1 to 25 ms;
- the first keyframe took depth 2090, fuse 19 and extract 2 ms.

**How to read the counts:**
- A keyframe is skipped when a newer candidate replaces it while it waits for the worker.
- So the skipped count depends on how fast the device is and on the replay speed. It is not a
  quality measure.
- The emulator run started about 3 s into the recording and was paused for about 12 s to check
  Pause and Resume.

**Pixel 8a:** pending. The phone was connected but behind its secure lock screen, so the app could
not be driven over adb.

**What Automatic chose on the Pixel 8a** (first launch, screen off and locked, so CPU times are
throttled; logcat tag `DepthEstimator`, 2026-10-23 20:11):

| Trial | Median time | Median difference from the CPU | Counted as |
|---|---|---|---|
| ACCELERATOR | 29,030 ms | 0.0 | available, matches |
| GPU | 285 ms | 0.047 | available, **does not match** (limit 0.02) |
| CPU | 29,063 ms | (reference) | available, matches |

It chose ACCELERATOR, which is the CPU in disguise:
- LiteRT registered the NPU accelerator, so the `Accelerator.NPU in getAvailableAccelerators()`
  guard passed.
- But compiling logged "Failed to apply compiler plugins: No compiler plugin found", and the whole
  model ran on XNNPACK. That explains the difference of exactly 0.0 and the CPU's speed.
- The GPU is about 100 times faster, but its FP16 output differs from the CPU by 4.7%, so it fails the
  2% check.
- The app cached this choice for the model and version code on the phone. To clear it, run
  `adb shell pm clear com.example.inmoglassstreamer.reconstruction`.

## Pipeline stage timings — Pixel 8a, GPU FP32

Measured on 2026-10-23 at 21:07–21:09, from logcat tag `Pipeline` (one line per fused keyframe). The stages are the
same as in the Task 13 section above.

**Run conditions:**
- `fr3_office_640.stream` replayed in full at 1× (87.2 s, 2585 frames). Start was pressed by hand about 0.6 s after
  the input connected. Latest keyframe wins (not autostart).
- Room size Classroom (2 cm voxels, 8 m). Automatic chose the GPU: trial 530 ms, median difference from the CPU
  0.13%. The GPU runs at FP32.
- The phone was charging, and YouTube was playing in picture-in-picture throughout.
- Thermal status went to 2 (moderate) about 43 s into the run. VIRTUAL-SKIN rose from 40.9 to 44.1 °C.

| Device | Replay speed | Keyframes | depth | (model) | align | fuse | extract | Total | Fused | Skipped | Points at the end |
|---|---|---|---|---|---|---|---|---|---|---|---|
| Pixel 8a, GPU FP32 | 1× | 98 | 757 ms | 668 ms | 0 ms | 68 ms | 47 ms | 872 ms | 98 | 1227 | 171 k |
| … before thermal status 2 | 1× | 55 | 662 ms | 586 ms | 0 ms | 59 ms | 28 ms | 749 ms | | | |
| … after thermal status 2 | 1× | 43 | 879 ms | 772 ms | 0 ms | 79 ms | 70 ms | 1028 ms | | | |

The times are means over the fused keyframes:
- **depth** has a median of 712 ms and ranged from 631 to 1055 ms. The model call alone had a median of 638 ms and
  ranged from 556 to 866 ms.
- **fuse** has a median of 62 ms and ranged from 40 to 125 ms.
- **extract** has a median of 40 ms and ranged from 7 to 210 ms.
- **The first keyframe after the model opens is slower.** In an earlier, aborted run it took fuse 206 ms (warm-up).

**How to read the counts:**
- 98 keyframes in 86 s is one every 0.88 s, close to the 872 ms total. So the single worker was busy the whole
  time, and that is why 1227 candidates were skipped.
- A longer capture gives the same picture. A 5-minute looping capture on the same phone (322 keyframes) averaged
  depth 748 ms (model 662), fuse 65 and extract 56.
- In that capture the model time rose by quarter, from 598 to 651, 678 and 722 ms, as the phone warmed.

**Compared with the spike:** the model call is above the spike's 531 ms (screen off). Thermal throttling and the
concurrent video playback are the likely causes.
