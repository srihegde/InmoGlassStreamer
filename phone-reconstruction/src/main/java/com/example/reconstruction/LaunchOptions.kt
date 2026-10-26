package com.example.reconstruction

import android.content.Intent
import com.example.reconstruction.settings.ReconSettings

/**
 * What the launch extras ask for, read when the screen is created (see [MainActivity]). The first
 * three are developer tools for evaluation runs. The rest exist to exercise the error states and are
 * read only in debug builds; a release build always gets their defaults.
 *
 * - `autostart` (Boolean): capture starts at the first frame with a pose and stops when the input closes.
 * - `align_scale` (Boolean, default true): false turns scale alignment off.
 * - `save_depth` (Boolean): saves every keyframe's depth next to the model.
 * - `memory_budget_mb` (Int): replaces the model's 1 GiB memory budget.
 * - `fail_save` (Boolean): the first attempt to save a model fails.
 * - `fail_depth` (Boolean): the depth model can't open on an explicitly chosen processor.
 */
data class LaunchOptions(
    val autostart: Boolean = false,
    val alignScale: Boolean = true,
    val saveDepth: Boolean = false,
    val memoryBudgetBytes: Long = ReconSettings.MEMORY_BUDGET_BYTES,
    val failSave: Boolean = false,
    val failDepth: Boolean = false,
) {
    companion object {
        const val EXTRA_AUTOSTART = "autostart"
        const val EXTRA_ALIGN_SCALE = "align_scale"
        const val EXTRA_SAVE_DEPTH = "save_depth"
        const val EXTRA_MEMORY_BUDGET_MB = "memory_budget_mb"
        const val EXTRA_FAIL_SAVE = "fail_save"
        const val EXTRA_FAIL_DEPTH = "fail_depth"

        fun from(intent: Intent): LaunchOptions {
            val debug = BuildConfig.DEBUG
            val budgetMb = intent.getIntExtra(EXTRA_MEMORY_BUDGET_MB, 0)
            return LaunchOptions(
                autostart = intent.getBooleanExtra(EXTRA_AUTOSTART, false),
                alignScale = intent.getBooleanExtra(EXTRA_ALIGN_SCALE, true),
                saveDepth = intent.getBooleanExtra(EXTRA_SAVE_DEPTH, false),
                memoryBudgetBytes = if (debug && budgetMb > 0) budgetMb.toLong() shl 20 else ReconSettings.MEMORY_BUDGET_BYTES,
                failSave = debug && intent.getBooleanExtra(EXTRA_FAIL_SAVE, false),
                failDepth = debug && intent.getBooleanExtra(EXTRA_FAIL_DEPTH, false),
            )
        }
    }
}
