pluginManagement {
    repositories {
        google {
            content {
                includeGroupByRegex("com\\.android.*")
                includeGroupByRegex("com\\.google.*")
                includeGroupByRegex("androidx.*")
            }
        }
        mavenCentral()
        gradlePluginPortal()
    }
}
plugins {
    id("org.gradle.toolchains.foojay-resolver-convention") version "1.0.0"
}
dependencyResolutionManagement {
    repositoriesMode.set(RepositoriesMode.FAIL_ON_PROJECT_REPOS)
    repositories {
        google()
        mavenCentral()
        // Inmo's AR SDK (head tracking on the glasses) is published only here.
        maven {
            url = uri("https://gitee.com/inmolens/inmo-ar-sdk/raw/master")
            content { includeGroup("com.inmo") }
        }
    }
}

rootProject.name = "InmoGlassStreamer"
include(":phone-receiver")
include(":glass-transmitter")
include(":stream-core")
include(":phone-reconstruction")
