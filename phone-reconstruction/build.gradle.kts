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

tasks.named("preBuild") {
    dependsOn(checkDepthModel)
}
