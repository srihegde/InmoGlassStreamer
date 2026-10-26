package com.example.reconstruction.settings

import android.app.Dialog
import android.content.Context
import android.os.Bundle
import android.view.LayoutInflater
import android.view.View
import android.view.ViewGroup
import android.widget.ArrayAdapter
import android.widget.TextView
import androidx.annotation.StringRes
import com.example.reconstruction.R
import com.example.reconstruction.depth.DepthEstimator
import com.google.android.material.bottomsheet.BottomSheetBehavior
import com.google.android.material.bottomsheet.BottomSheetDialog
import com.google.android.material.bottomsheet.BottomSheetDialogFragment
import com.google.android.material.button.MaterialButtonToggleGroup
import com.google.android.material.dialog.MaterialAlertDialogBuilder
import com.google.android.material.materialswitch.MaterialSwitch

/**
 * The settings, opened from the gear. Every change is saved at once in the [SettingsStore] and passed
 * to the hosting activity, which must implement [Listener]. The settings apply from the next Start; the
 * sheet is only offered while no capture runs.
 *
 * Detail and Depth range show what the room size sets until one is chosen by hand, and picking a new
 * room size goes back to its values. Accelerator is listed but can't be chosen while
 * [DepthEstimator.NPU_ENABLED] is false.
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
        val roomToggle = view.findViewById<MaterialButtonToggleGroup>(R.id.room_toggle)
        detailValue = view.findViewById(R.id.detail_value)
        detailNote = view.findViewById(R.id.detail_note)
        rangeValue = view.findViewById(R.id.range_value)
        rangeNote = view.findViewById(R.id.range_note)
        processorValue = view.findViewById(R.id.processor_value)
        val saveEach = view.findViewById<MaterialSwitch>(R.id.save_each_switch)

        // Set what is shown before the listeners go on, so showing it doesn't count as a change.
        roomToggle.check(roomButton(settings.roomSize))
        saveEach.isChecked = settings.saveEachModel
        showValues()

        roomToggle.addOnButtonCheckedListener { _, id, checked ->
            if (checked) change(settings.withRoomSize(roomOf(id)))
        }
        saveEach.setOnCheckedChangeListener { _, checked -> change(settings.copy(saveEachModel = checked)) }
        view.findViewById<View>(R.id.detail_row).setOnClickListener { chooseDetail() }
        view.findViewById<View>(R.id.range_row).setOnClickListener { chooseDepthRange() }
        view.findViewById<View>(R.id.processor_row).setOnClickListener { chooseProcessor() }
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

        /** The name of [p] as the settings show it. */
        fun processorName(context: Context, p: Processor): String = context.getString(processorNameRes(p))

        @StringRes
        private fun processorNameRes(p: Processor): Int = when (p) {
            Processor.AUTOMATIC -> R.string.processor_automatic
            Processor.GPU -> R.string.processor_gpu
            Processor.ACCELERATOR -> R.string.processor_accelerator
            Processor.CPU -> R.string.processor_cpu
        }

        private fun roomButton(p: RoomPreset): Int = when (p) {
            RoomPreset.OFFICE -> R.id.room_office
            RoomPreset.CLASSROOM -> R.id.room_classroom
            RoomPreset.AUDITORIUM -> R.id.room_auditorium
        }

        private fun roomOf(buttonId: Int): RoomPreset = RoomPreset.entries.first { roomButton(it) == buttonId }
    }
}
