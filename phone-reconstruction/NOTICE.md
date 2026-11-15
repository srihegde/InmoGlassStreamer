# phone-reconstruction: licence and notices

`phone-reconstruction` links [ORB-SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3), so this module is
licensed under the **GNU General Public License, version 3** (`LICENSE` here). The rest of the
repository stays under the MIT licence (`../LICENSE`). `tools/third_party/orbslam3-patches/` is GPL-3.0
as well, as changes to ORB-SLAM3: an exception to the repository's MIT licence
(`tools/third_party/README.md`).

The module's own code, and `stream-core` (MIT, from this repository), are distributed with it under
GPL-3.0. Every other component below has a licence that allows that combination; the one open
question is DBoW2's notification clause (see *Compatibility*).

## What the app contains

**ORB-SLAM3 and what it bundles**, compiled into `liborbslam3_jni.so`, plus the vocabulary in
`assets/ORBvoc.bin`:

| Component | Version | Licence | Copyright |
|---|---|---|---|
| ORB-SLAM3 | commit `4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4` (V1.0), with `tools/third_party/orbslam3-patches/` 0001–0007 | GPL-3.0 | Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez, José M.M. Montiel, Juan D. Tardós, University of Zaragoza (2017–2021); Raúl Mur-Artal, José M.M. Montiel, Juan D. Tardós (2014–2016) |
| ORB vocabulary (`ORBvoc.txt`, converted to `ORBvoc.bin` by patch 0003's tool) | as in ORB-SLAM3 | GPL-3.0 (part of ORB-SLAM3) | as ORB-SLAM3 |
| `ORBextractor.cc` (modified from OpenCV's `orb.cpp`) | as in ORB-SLAM3 | BSD-3-Clause | Willow Garage, Inc. (2009) |
| `MLPnPsolver` (modified MLPnP, from OpenGV) | as in ORB-SLAM3 | BSD-3-Clause | Steffen Urban, ANU (2016) |
| `ORBmatcher::DescriptorDistance` | as in ORB-SLAM3 | public domain (Stanford bit-twiddling hacks) | |
| DBoW2 (modified) and DLib's `Random` and `Timestamp` | as in ORB-SLAM3's `Thirdparty/DBoW2` | modified BSD (2015 version, with a notification clause) | Dorian Gálvez-López (2015) |
| g2o (modified) | as in ORB-SLAM3's `Thirdparty/g2o` | BSD-2-Clause | Rainer Kümmerle, Giorgio Grisetti, Hauke Strasdat, Kurt Konolige, Wolfram Burgard (2011) |
| Sophus (modified) | as in ORB-SLAM3's `Thirdparty/Sophus` | MIT | Hauke Strasdat (2011–2017), Steven Lovegrove (2012–2017) |
| Eigen (header-only) | 3.4.1 | MPL-2.0 (Eigen's `COPYING.README`: some files have other licences; none that ORB-SLAM3 uses) | Eigen's authors |

**Other libraries in the APK:**

| Component | Version | Licence |
|---|---|---|
| OpenCV (`org.opencv:opencv`, `libopencv_java4.so`): used by ORB-SLAM3 and by the app's Java code; it bundles third-party code listed in OpenCV's own notices | 4.14.0 | Apache-2.0 |
| LLVM libc++ (`libc++_shared.so`, from the NDK) | NDK 30.0.16248370 | Apache-2.0 WITH LLVM-exception |
| LiteRT and LiteRT GPU (`com.google.ai.edge.litert`) | 2.3.0 | Apache-2.0 |
| AndroidX (core-ktx, activity-ktx, appcompat, constraintlayout) and Material Components | see `gradle/libs.versions.toml` | Apache-2.0 |
| Metric3D depth model (`assets/metric3d_fp16.tflite`, fetched by `tools/models/fetch_metric3d.sh`) | | BSD-2-Clause (Metric3D); DINOv2 backbone Apache-2.0 |
| `stream-core` (this repository) | | MIT |

## Compatibility with GPL-3.0

- **Apache-2.0, MIT, BSD-2-Clause and BSD-3-Clause** code can be combined into a GPL-3.0 work.
- **MPL-2.0** (Eigen) is compatible with GPL-3.0 (MPL-2.0 section 3.3). g2o's `LinearSolverEigen`
  uses Eigen's `SimplicialLDLT`, whose files (`SimplicialCholesky_impl.h`, `Amd.h`) were LGPL in
  older Eigen releases and are MPL-2.0 in 3.4.1.
- **DBoW2 and DLib: open question.** ORB-SLAM3's copies say "BSD", but the licence they point to
  (DBoW2's and DLib's `LICENSE.txt` since March 2015; not included in ORB-SLAM3's tree) adds clause 3:
  "The original author of the work must be notified of any redistribution of source code or in binary
  form." That is a requirement GPL-3.0 doesn't make, and GPL-3.0 forbids further restrictions, so the
  combination is arguably not compatible; ORB-SLAM3 itself ships it this way. Until that is settled,
  notify the author (Dorian Gálvez-López, http://doriangalvez.com) before distributing the app.
  (DBoW2's first licence, of 2014, was CC-BY-NC-SA; ORB-SLAM3's `Dependencies.md` and
  `Thirdparty/DBoW2/README.txt` call its copy BSD.)

## Source code

GPL-3.0 section 6 applies to anyone who distributes the APK. The corresponding source of
`liborbslam3_jni.so` is this module's `src/main/cpp` (`slam/CMakeLists.txt` and `slam/slam_jni.cpp`),
ORB-SLAM3 at the commit above from https://github.com/UZ-SLAMLab/ORB_SLAM3 with
`tools/third_party/orbslam3-patches/` applied (`tools/third_party/fetch_orbslam3.sh` does both), Eigen
3.4.1 (https://gitlab.com/libeigen/eigen, tag 3.4.1) and OpenCV 4.14.0 (https://github.com/opencv/opencv).

## Licence texts

GPL-3.0: `LICENSE`. Apache-2.0: https://www.apache.org/licenses/LICENSE-2.0. MPL-2.0:
https://mozilla.org/MPL/2.0/. Apache-2.0 WITH LLVM-exception: https://llvm.org/LICENSE.txt. The BSD
and MIT notices of the code compiled into `liborbslam3_jni.so` follow, as their licences ask for
binary distributions.

### g2o

```
g2o - General Graph Optimization
Copyright (C) 2011 Rainer Kuemmerle, Giorgio Grisetti, Hauke Strasdat,
Kurt Konolige, and Wolfram Burgard
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are
met:

* Redistributions of source code must retain the above copyright notice,
  this list of conditions and the following disclaimer.
* Redistributions in binary form must reproduce the above copyright
  notice, this list of conditions and the following disclaimer in the
  documentation and/or other materials provided with the distribution.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS
IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED
TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A
PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED
TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF
LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
```

### DBoW2

```
DBoW2: bag-of-words library for C++ with generic descriptors

Copyright (c) 2015 Dorian Galvez-Lopez. http://doriangalvez.com
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions
are met:
1. Redistributions of source code must retain the above copyright
   notice, this list of conditions and the following disclaimer.
2. Redistributions in binary form must reproduce the above copyright
   notice, this list of conditions and the following disclaimer in the
   documentation and/or other materials provided with the distribution.
3. The original author of the work must be notified of any 
   redistribution of source code or in binary form.
4. Neither the name of copyright holders nor the names of its
   contributors may be used to endorse or promote products derived
   from this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
''AS IS'' AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED
TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL COPYRIGHT HOLDERS OR CONTRIBUTORS
BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
POSSIBILITY OF SUCH DAMAGE.

If you use it in an academic work, please cite:

  @ARTICLE{GalvezTRO12,
    author={G\'alvez-L\'opez, Dorian and Tard\'os, J. D.}, 
    journal={IEEE Transactions on Robotics},
    title={Bags of Binary Words for Fast Place Recognition in Image Sequences},
    year={2012},
    month={October},
    volume={28},
    number={5},
    pages={1188--1197},
    doi={10.1109/TRO.2012.2197158},
    ISSN={1552-3098}
  }
```

### DLib (`Random`, `Timestamp`)

```
DLib. Copyright (c) 2015 Dorian Galvez-Lopez. http://doriangalvez.com
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions
are met:
1. Redistributions of source code must retain the above copyright
   notice, this list of conditions and the following disclaimer.
2. Redistributions in binary form must reproduce the above copyright
   notice, this list of conditions and the following disclaimer in the
   documentation and/or other materials provided with the distribution.
3. The original author of the work must be notified of any 
   redistribution of source code or in binary form.
4. Neither the name of copyright holders nor the names of its
   contributors may be used to endorse or promote products derived
   from this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
''AS IS'' AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED
TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL COPYRIGHT HOLDERS OR CONTRIBUTORS
BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
POSSIBILITY OF SUCH DAMAGE.
```

### Sophus

```
Copyright 2011-2017 Hauke Strasdat
          2012-2017 Steven Lovegrove

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to
deal in the Software without restriction, including without limitation the
rights  to use, copy, modify, merge, publish, distribute, sublicense, and/or
sell copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in
all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS
IN THE SOFTWARE.
```

### `ORBextractor.cc` (from OpenCV's `orb.cpp`)

```
Software License Agreement (BSD License)

 Copyright (c) 2009, Willow Garage, Inc.
 All rights reserved.

 Redistribution and use in source and binary forms, with or without
 modification, are permitted provided that the following conditions
 are met:

  * Redistributions of source code must retain the above copyright
    notice, this list of conditions and the following disclaimer.
  * Redistributions in binary form must reproduce the above
    copyright notice, this list of conditions and the following
    disclaimer in the documentation and/or other materials provided
    with the distribution.
  * Neither the name of the Willow Garage nor the names of its
    contributors may be used to endorse or promote products derived
    from this software without specific prior written permission.

 THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 POSSIBILITY OF SUCH DAMAGE.
```

### `MLPnPsolver` (from OpenGV)

```
Author:   Steffen Urban
Contact:  urbste@gmail.com
License:  Copyright (c) 2016 Steffen Urban, ANU. All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions
are met:
* Redistributions of source code must retain the above copyright
  notice, this list of conditions and the following disclaimer.
* Redistributions in binary form must reproduce the above copyright
  notice, this list of conditions and the following disclaimer in the
  documentation and/or other materials provided with the distribution.
* Neither the name of ANU nor the names of its contributors may be
  used to endorse or promote products derived from this software without
  specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
ARE DISCLAIMED. IN NO EVENT SHALL ANU OR THE CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
SUCH DAMAGE.
```
