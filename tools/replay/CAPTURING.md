# Capturing a room with the glasses

The phone tracks the glasses with ORB-SLAM3 in **camera-only** mode, the default (Settings, Tracking, Camera
only): ORB-SLAM3 runs monocular, and the depth model gives the map its metric scale. Monocular tracking
starts from the video alone, but it needs the camera to **translate**: turning the head on the spot shows no
depth, so it can't start, however slowly you turn.

## How to capture

1. Calibrate the glasses at the resolution you capture at (`tools/calibration/README.md`), connect them, and
   check Settings: Tracking Camera only, Input Glasses (640×480, 15 fps, 1 Mbps worked).
2. **Face a textured surface** (shelves, posters, furniture, a cluttered desk; not a plain wall, a window or
   blinds), press Start, and **walk a few steps slowly**. The banner reads "Walk a few steps slowly to start
   tracking".
3. **Keep moving** until "Measuring scale: keep moving" clears. Since 2026-11-22 the scale only settles on 10
   reliable samples taken once the camera has moved about half the distance to the scene (0.5 map units
   from where tracking started): from about 17 s on EuRoC to 1.5–2 minutes on head-worn replays. If you barely
   move, it may never settle. Fusion opens when it settles, and the model starts to grow.
4. **Move slowly and avoid fast head turns.** Turn smoothly: a fast turn can lose tracking.
5. If the banner reads **"Tracking lost: go back to a place you already scanned"**, walk back to a part of the
   room the model already has. When ORB-SLAM3 recognises it, it merges the new map into the model's map and
   fusion resumes, with no geometry moved. Until then nothing is fused.
6. If it reads **"Tracking lost: press Stop to save"**, fusion can't resume: press Stop. Stop saves the model
   at any time.

## Camera + motion sensors mode

Settings, Tracking, Camera + motion sensors is ORB-SLAM3's monocular-inertial mode, kept for experiments. It
needs brisk translation to initialise (a head moving gently while walking gives 3–7× less acceleration than
EuRoC's drone), and it failed on head-worn captures: the maps were lost within seconds, or the motion was
rejected as too little. Don't use it for capturing a room.

## Why (2026-11-02)

A capture at a desk with mostly head rotation never initialised in monocular-inertial mode: the map was reset
43 times in 114 s. Camera-only tracking followed 70–80 % of the frames of the same captures. The glasses' 1 Mbps
H.264 frames give ORB-SLAM3 about half the corners of EuRoC's camera, so the phone asks for 2000 features at
lower FAST thresholds, and above 20 fps it tracks every other frame to keep up. See
`docs/superpowers/specs/2026-11-02-camera-only-tracking-amendment.md` and
`docs/superpowers/notes/2026-10-30-glasses-capture-results.md`.
