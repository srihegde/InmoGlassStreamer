package com.example.reconstruction.settings

import android.app.Dialog
import android.content.Context
import android.os.Bundle
import android.view.LayoutInflater
import android.view.View
import android.view.ViewGroup
import android.widget.ArrayAdapter
import android.widget.RadioGroup
import android.widget.TextView
import androidx.annotation.StringRes
import androidx.core.os.bundleOf
import com.example.reconstruction.R
import com.example.reconstruction.calibration.CalibrationStore
import com.example.reconstruction.depth.DepthEstimator
import com.example.reconstruction.input.InputKind
import com.example.reconstruction.tracking.TrackingMode
import com.google.android.material.bottomsheet.BottomSheetBehavior
import com.google.android.material.bottomsheet.BottomSheetDialog
import com.google.android.material.bottomsheet.BottomSheetDialogFragment
import com.google.android.material.button.MaterialButtonToggleGroup
import com.google.android.material.dialog.MaterialAlertDialogBuilder
import com.google.android.material.materialswitch.MaterialSwitch

/**
 * The settings, opened from the gear. Every change is saved at once in the [SettingsStore] and passed
 * to the hosting activity, which must implement [Listener]. The settings apply from the next Start
 * (the input and the processor at once); the sheet is only offered while no capture runs. Tracking is
 * what the phone's tracker tracks with: the camera only (the default), or the camera and the motion sensors.
 *
 * Detail and Depth range show what the room size sets until one is chosen by hand, and picking a new
 * room size goes back to its values. Accelerator is listed but can't be chosen while
 * [DepthEstimator.NPU_ENABLED] is false.
 *
 * Resolution, Frame rate, Bitrate and Keyframe interval are how the glasses capture and encode, and
 * Logging turns the run's log files on. Points sent to glasses is how far Done thins a model before
 * sending it to the glasses. Calibration only lists the resolutions the connected glasses are
 * calibrated at, from the calibrations on the phone; make the sheet with [newInstance] to say which
 * glasses are connected, otherwise it shows that none are.
 */
class SettingsSheet : BottomSheetDialogFragment() {

    interface Listener {
        /** The person changed a setting; [settings] is the full new set, already saved. */
        fun onSettingsChanged(settings: ReconSettings)
    }

    private lateinit var store: SettingsStore
    private lateinit var settings: ReconSettings

    private lateinit var detailValue: TextView
    private lateinit var detailNote: TextView
    private lateinit var rangeValue: TextView
    private lateinit var rangeNote: TextView
    private lateinit var processorValue: TextView
    private lateinit var resolutionValue: TextView
    private lateinit var frameRateValue: TextView
    private lateinit var bitrateValue: TextView
    private lateinit var keyframeValue: TextView
    private lateinit var pointsToGlassesValue: TextView

    /** The list of choices that is open, if any, so it goes when the sheet does. */
    private var choiceDialog: Dialog? = null

    override fun getTheme(): Int = R.style.Theme_RoomReconstruction_SettingsSheet

    override fun onCreateView(inflater: LayoutInflater, container: ViewGroup?, savedInstanceState: Bundle?): View {
        val prefs = requireContext().getSharedPreferences(SettingsStore.PREFS_FILE, Context.MODE_PRIVATE)
        store = SettingsStore(SharedPreferencesStore(prefs))
        settings = store.load()
        return inflater.inflate(R.layout.sheet_settings, container, false)
    }

    override fun onViewCreated(view: View, savedInstanceState: Bundle?) {
        val inputGroup = view.findViewById<RadioGroup>(R.id.input_group)
        val trackingGroup = view.findViewById<RadioGroup>(R.id.tracking_group)
        val roomToggle = view.findViewById<MaterialButtonToggleGroup>(R.id.room_toggle)
        detailValue = view.findViewById(R.id.detail_value)
        detailNote = view.findViewById(R.id.detail_note)
        rangeValue = view.findViewById(R.id.range_value)
        rangeNote = view.findViewById(R.id.range_note)
        processorValue = view.findViewById(R.id.processor_value)
        resolutionValue = view.findViewById(R.id.resolution_value)
        frameRateValue = view.findViewById(R.id.frame_rate_value)
        bitrateValue = view.findViewById(R.id.bitrate_value)
        keyframeValue = view.findViewById(R.id.keyframe_value)
        pointsToGlassesValue = view.findViewById(R.id.points_to_glasses_value)
        val logging = view.findViewById<MaterialSwitch>(R.id.logging_switch)
        val saveEach = view.findViewById<MaterialSwitch>(R.id.save_each_switch)

        // Set what is shown before the listeners go on, so showing it doesn't count as a change.
        inputGroup.check(inputButton(settings.input))
        trackingGroup.check(trackingButton(settings.trackingMode))
        roomToggle.check(roomButton(settings.roomSize))
        logging.isChecked = settings.logging
        saveEach.isChecked = settings.saveEachModel
        showValues()
        view.findViewById<TextView>(R.id.calibration_value).text = calibrationText()

        inputGroup.setOnCheckedChangeListener { _, id -> inputOf(id)?.let { change(settings.copy(input = it)) } }
        trackingGroup.setOnCheckedChangeListener { _, id -> trackingOf(id)?.let { change(settings.copy(trackingMode = it)) } }
        roomToggle.addOnButtonCheckedListener { _, id, checked ->
            if (checked) change(settings.withRoomSize(roomOf(id)))
        }
        logging.setOnCheckedChangeListener { _, checked -> change(settings.copy(logging = checked)) }
        saveEach.setOnCheckedChangeListener { _, checked -> change(settings.copy(saveEachModel = checked)) }
        view.findViewById<View>(R.id.detail_row).setOnClickListener { chooseDetail() }
        view.findViewById<View>(R.id.range_row).setOnClickListener { chooseDepthRange() }
        view.findViewById<View>(R.id.processor_row).setOnClickListener { chooseProcessor() }
        view.findViewById<View>(R.id.resolution_row).setOnClickListener { chooseResolution() }
        view.findViewById<View>(R.id.frame_rate_row).setOnClickListener { chooseFrameRate() }
        view.findViewById<View>(R.id.bitrate_row).setOnClickListener { chooseBitrate() }
        view.findViewById<View>(R.id.keyframe_row).setOnClickListener { chooseKeyframeInterval() }
        view.findViewById<View>(R.id.points_to_glasses_row).setOnClickListener { choosePointsToGlasses() }
    }

    override fun onDestroyView() {
        choiceDialog?.dismiss()
        choiceDialog = null
        super.onDestroyView()
    }

    override fun onStart() {
        super.onStart()
        // Show every row without a first, half-open step.
        (dialog as? BottomSheetDialog)?.behavior?.apply {
            skipCollapsed = true
            state = BottomSheetBehavior.STATE_EXPANDED
        }
    }

    /** Saves [new], shows it, and tells the activity. */
    private fun change(new: ReconSettings) {
        if (new == settings) return
        settings = new
        store.save(new)
        showValues()
        (activity as? Listener)?.onSettingsChanged(new)
    }

    private fun showValues() {
        detailValue.text = SettingsText.detail(settings)
        detailNote.text = SettingsText.overrideNote(settings.voxelOverrideM != null)
        rangeValue.text = SettingsText.depthRange(settings)
        rangeNote.text = SettingsText.overrideNote(settings.depthRangeOverrideM != null)
        processorValue.text = processorName(requireContext(), settings.processor)
        resolutionValue.text = getString(R.string.choice_resolution, settings.stream.width, settings.stream.height)
        frameRateValue.text = getString(R.string.choice_fps, settings.stream.fps)
        bitrateValue.text = getString(R.string.choice_mbps, SettingsText.megabitsPerSecond(settings.stream.bitrateBps))
        keyframeValue.text = getString(R.string.choice_seconds, SettingsText.seconds(settings.stream.keyframeIntervalMs))
        pointsToGlassesValue.text = getString(R.string.choice_points, SettingsText.thousands(settings.pointsToGlasses))
    }

    /** The sizes the connected glasses are calibrated at, or why there are none to list. */
    private fun calibrationText(): String {
        val deviceId = arguments?.getString(ARG_DEVICE_ID) ?: return getString(R.string.calibration_no_glasses)
        val dir = requireContext().getExternalFilesDir(CalibrationStore.DIR_NAME)
        val sizes = dir?.let { SettingsText.calibratedResolutions(CalibrationStore(it).all(), deviceId) }.orEmpty()
        if (sizes.isEmpty()) return getString(R.string.calibration_none)
        return sizes.joinToString(", ") { (w, h) -> getString(R.string.choice_resolution, w, h) }
    }

    private fun chooseDetail() {
        val items = SettingsText.DETAIL_CHOICES_CM.map { getString(R.string.choice_cm, it) }
        val current = SettingsText.DETAIL_CHOICES_CM.indexOfFirst { it / 100f == settings.voxelSizeM }
        choiceDialog = MaterialAlertDialogBuilder(requireView().context)
            .setTitle(R.string.setting_detail)
            .setSingleChoiceItems(items.toTypedArray(), current) { dialog, which ->
                change(settings.withVoxelSize(SettingsText.DETAIL_CHOICES_CM[which] / 100f))
                dialog.dismiss()
            }
            .show()
    }

    private fun chooseDepthRange() {
        val items = SettingsText.DEPTH_RANGE_CHOICES_M.map { getString(R.string.choice_m, it) }
        val current = SettingsText.DEPTH_RANGE_CHOICES_M.indexOfFirst { it.toFloat() == settings.maxDepthM }
        choiceDialog = MaterialAlertDialogBuilder(requireView().context)
            .setTitle(R.string.setting_depth_range)
            .setSingleChoiceItems(items.toTypedArray(), current) { dialog, which ->
                change(settings.withMaxDepth(SettingsText.DEPTH_RANGE_CHOICES_M[which].toFloat()))
                dialog.dismiss()
            }
            .show()
    }

    private fun chooseResolution() {
        val choices = SettingsText.RESOLUTION_CHOICES
        val items = choices.map { (w, h) -> getString(R.string.choice_resolution, w, h) }
        val current = choices.indexOf(settings.stream.width to settings.stream.height)
        choose(R.string.setting_resolution, items, current) { which ->
            val (w, h) = choices[which]
            change(settings.copy(stream = settings.stream.copy(width = w, height = h)))
        }
    }

    private fun chooseFrameRate() {
        val choices = SettingsText.FPS_CHOICES
        choose(R.string.setting_frame_rate, choices.map { getString(R.string.choice_fps, it) }, choices.indexOf(settings.stream.fps)) { which ->
            change(settings.copy(stream = settings.stream.copy(fps = choices[which])))
        }
    }

    private fun chooseBitrate() {
        val choices = SettingsText.BITRATE_CHOICES_BPS
        val items = choices.map { getString(R.string.choice_mbps, SettingsText.megabitsPerSecond(it)) }
        choose(R.string.setting_bitrate, items, choices.indexOf(settings.stream.bitrateBps)) { which ->
            change(settings.copy(stream = settings.stream.copy(bitrateBps = choices[which])))
        }
    }

    private fun chooseKeyframeInterval() {
        val choices = SettingsText.KEYFRAME_CHOICES_MS
        val items = choices.map { getString(R.string.choice_seconds, SettingsText.seconds(it)) }
        choose(R.string.setting_keyframe_interval, items, choices.indexOf(settings.stream.keyframeIntervalMs)) { which ->
            change(settings.copy(stream = settings.stream.copy(keyframeIntervalMs = choices[which])))
        }
    }

    private fun choosePointsToGlasses() {
        val choices = ReconSettings.POINTS_TO_GLASSES_CHOICES
        val items = choices.map { getString(R.string.choice_points, SettingsText.thousands(it)) }
        choose(R.string.setting_points_to_glasses, items, choices.indexOf(settings.pointsToGlasses)) { which ->
            change(settings.copy(pointsToGlasses = choices[which]))
        }
    }

    /** Lists [items] with the one at [current] selected; picking one passes its position to [onPick] and closes the list. */
    private fun choose(@StringRes title: Int, items: List<String>, current: Int, onPick: (Int) -> Unit) {
        choiceDialog = MaterialAlertDialogBuilder(requireView().context)
            .setTitle(title)
            .setSingleChoiceItems(items.toTypedArray(), current) { dialog, which ->
                onPick(which)
                dialog.dismiss()
            }
            .show()
    }

    private fun chooseProcessor() {
        val context = requireView().context
        val processors = Processor.entries
        val unavailable = if (DepthEstimator.NPU_ENABLED) emptySet() else setOf(processors.indexOf(Processor.ACCELERATOR))
        val items = processors.map {
            if (it == Processor.ACCELERATOR && !DepthEstimator.NPU_ENABLED) {
                getString(R.string.processor_accelerator_unavailable)
            } else {
                processorName(context, it)
            }
        }
        choiceDialog = MaterialAlertDialogBuilder(context)
            .setTitle(R.string.setting_processor)
            .setSingleChoiceItems(ChoiceAdapter(context, items, unavailable), processors.indexOf(settings.processor)) { dialog, which ->
                change(settings.copy(processor = processors[which]))
                dialog.dismiss()
            }
            .show()
    }

    /** A list of choices in which some can't be picked. */
    private class ChoiceAdapter(context: Context, items: List<String>, private val disabled: Set<Int>) :
        ArrayAdapter<String>(context, android.R.layout.simple_list_item_single_choice, items) {
        override fun areAllItemsEnabled() = disabled.isEmpty()

        override fun isEnabled(position: Int) = position !in disabled

        override fun getView(position: Int, convertView: View?, parent: ViewGroup): View =
            super.getView(position, convertView, parent).also { it.alpha = if (isEnabled(position)) 1f else DISABLED_ALPHA }
    }

    companion object {
        private const val DISABLED_ALPHA = 0.4f
        private const val ARG_DEVICE_ID = "device_id"

        /** A sheet whose Calibration row lists what the glasses with [connectedDeviceId] have, or says no glasses are connected if it is null. */
        fun newInstance(connectedDeviceId: String?): SettingsSheet =
            SettingsSheet().apply { arguments = bundleOf(ARG_DEVICE_ID to connectedDeviceId) }

        /** The name of [p] as the settings show it. */
        fun processorName(context: Context, p: Processor): String = context.getString(processorNameRes(p))

        @StringRes
        private fun processorNameRes(p: Processor): Int = when (p) {
            Processor.AUTOMATIC -> R.string.processor_automatic
            Processor.GPU -> R.string.processor_gpu
            Processor.ACCELERATOR -> R.string.processor_accelerator
            Processor.CPU -> R.string.processor_cpu
        }

        private fun inputButton(kind: InputKind): Int = when (kind) {
            InputKind.MAC -> R.id.input_mac
            InputKind.GLASSES -> R.id.input_glasses
        }

        /** The input of a radio button; null when the group is cleared. */
        private fun inputOf(buttonId: Int): InputKind? = InputKind.entries.firstOrNull { inputButton(it) == buttonId }

        private fun trackingButton(mode: TrackingMode): Int = when (mode) {
            TrackingMode.CAMERA -> R.id.tracking_camera
            TrackingMode.CAMERA_IMU -> R.id.tracking_camera_imu
        }

        /** The tracking mode of a radio button; null when the group is cleared. */
        private fun trackingOf(buttonId: Int): TrackingMode? = TrackingMode.entries.firstOrNull { trackingButton(it) == buttonId }

        private fun roomButton(p: RoomPreset): Int = when (p) {
            RoomPreset.OFFICE -> R.id.room_office
            RoomPreset.CLASSROOM -> R.id.room_classroom
            RoomPreset.AUDITORIUM -> R.id.room_auditorium
        }

        private fun roomOf(buttonId: Int): RoomPreset = RoomPreset.entries.first { roomButton(it) == buttonId }
    }
}
