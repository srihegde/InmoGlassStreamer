import java.security.MessageDigest

plugins {
    alias(libs.plugins.android.application)
}

android {
    namespace = "com.example.reconstruction"
    compileSdk {
        version = release(37)
    }

    defaultConfig {
        applicationId = "com.example.inmoglassstreamer.reconstruction"
        minSdk = 31
        targetSdk = 37
        versionCode = 2
        versionName = "1.0"

        testInstrumentationRunner = "androidx.test.runner.AndroidJUnitRunner"

        ndk {
            abiFilters += "arm64-v8a"
        }

        externalNativeBuild {
            cmake {
                // The fusion loop is real-time, so the native code is optimised in debug builds too.
                arguments += "-DCMAKE_BUILD_TYPE=RelWithDebInfo"
                // ORB-SLAM3 links OpenCV's shared library, which needs the shared C++ runtime.
                arguments += "-DANDROID_STL=c++_shared"
            }
        }
    }

    buildTypes {
        release {
            optimization {
                enable = false
            }
        }
    }
    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_11
        targetCompatibility = JavaVersion.VERSION_11
    }

    buildFeatures {
        // For BuildConfig.DEBUG, which gates the launch extras that simulate failures.
        buildConfig = true
        // ORB-SLAM3's native build finds OpenCV in the org.opencv:opencv package's prefab.
        prefab = true
    }

    ndkVersion = "30.0.16248370"
    externalNativeBuild {
        cmake {
            path = file("src/main/cpp/CMakeLists.txt")
            version = "4.1.2"
        }
    }

    // The depth model must stay uncompressed so LiteRT can memory-map it from the APK.
    androidResources {
        noCompress += "tflite"
    }

    testOptions {
        unitTests.isReturnDefaultValues = true
    }
}

// LiteRT 2.3.0 is compiled with Kotlin 2.4 metadata but AGP 9.4's built-in Kotlin is 2.2.10,
// which refuses to read it. Skip the check for this module only.
kotlin {
    compilerOptions {
        freeCompilerArgs.add("-Xskip-metadata-version-check")
    }
}

dependencies {
    implementation(project(":stream-core"))
    implementation(libs.androidx.activity.ktx)
    implementation(libs.androidx.appcompat)
    implementation(libs.androidx.constraintlayout)
    implementation(libs.androidx.core.ktx)
    implementation(libs.material)
    implementation(libs.litert)
    implementation(libs.litert.gpu)
    implementation(libs.opencv)
    testImplementation(libs.junit)
    testImplementation(libs.org.json)
    androidTestImplementation(libs.androidx.espresso.core)
    androidTestImplementation(libs.androidx.junit)
    // Only for the depth spike (DepthModelSpikeTest), which tries the Tensor G3 NPU.
    androidTestImplementation(libs.litert.npu.google.tensor)
}

// The model is not in git; fail early with a clear message instead of at runtime.
val depthModel = layout.projectDirectory.file("src/main/assets/metric3d_fp16.tflite")
val checkDepthModel by tasks.registering {
    val model = depthModel
    doLast {
        val file = model.asFile
        if (!file.exists()) {
            throw GradleException("Missing depth model: run tools/models/fetch_metric3d.sh")
        }
        if (file.length() != 77_968_144L) {
            throw GradleException("Depth model is incomplete: run tools/models/fetch_metric3d.sh")
        }
    }
}

// ORB-SLAM3's vocabulary isn't in git either; it must be the one tools/third_party/fetch_orbslam3.sh pins.
val orbVocabulary = layout.projectDirectory.file("src/main/assets/ORBvoc.bin")
val orbVocabularySha256 = "ec1816864a6df4699364f390b458c8d7194cea808e49e3d69a961c039f81faf6"
val checkOrbVocabulary by tasks.registering {
    val vocabulary = orbVocabulary
    val expected = orbVocabularySha256
    // Up to date while the vocabulary and the pin are unchanged, so it isn't hashed on every build.
    // inputs.files (not inputs.file) so a missing vocabulary still gets the message below.
    inputs.files(vocabulary).withPropertyName("vocabulary")
    inputs.property("sha256", expected)
    val verified = layout.buildDirectory.file("orb-vocabulary/verified.sha256")
    outputs.file(verified).withPropertyName("verified")
    doLast {
        val file = vocabulary.asFile
        if (!file.exists()) {
            throw GradleException("Missing ORB-SLAM3 vocabulary: run tools/third_party/fetch_orbslam3.sh")
        }
        val digest = MessageDigest.getInstance("SHA-256")
        file.inputStream().use { input ->
            val buffer = ByteArray(1 shl 20)
            while (true) {
                val n = input.read(buffer)
                if (n < 0) break
                digest.update(buffer, 0, n)
            }
        }
        val sha256 = digest.digest().joinToString("") { "%02x".format(it) }
        if (sha256 != expected) {
            throw GradleException("ORB-SLAM3 vocabulary doesn't match the pinned one: run tools/third_party/fetch_orbslam3.sh")
        }
        verified.get().asFile.apply { parentFile.mkdirs() }.writeText("$sha256\n")
    }
}

tasks.named("preBuild") {
    dependsOn(checkDepthModel, checkOrbVocabulary)
}
