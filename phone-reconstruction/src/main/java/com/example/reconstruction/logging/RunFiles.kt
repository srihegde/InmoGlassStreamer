package com.example.reconstruction.logging

import java.io.File

/** One of a run's CSV logs: its file in the run folder, and its first line. */
enum class LogKind(val file: String, val header: String) {
    PHONE_TIMING("phone-timing.csv", "ptsUs,stage,phoneNs"),
    LINK("link.csv", "phoneNs,periodNs,upBytes,downBytes,frames,maxGapMs,gapsMs,upMsgs,downMsgs"),
    CLOCK("clock.csv", "pingId,phoneSendNs,glassesRecvNs,glassesSendNs,phoneRecvNs,rttNs,offsetNs"),
    POSES("poses.csv", "ptsUs,state,mapId,tx,ty,tz,qx,qy,qz,qw,trackMs,scale"),
    MODEL("model-updates.csv", "phoneNs,ptsUs,pointsAdded,pointsTotal"),
    UTILIZATION("utilization.csv", "phoneNs,cpuApp,memAppBytes,thermalStatus,thermalHeadroom,gpu"),
    EVENTS("events.csv", "phoneNs,event,detail"),
    SCALE_SAMPLES("scale-samples.csv", "phoneNs,ptsUs,mapId,points,sample,spread,travel,outcome,scale"),
}

/** The phone's timing stages for a frame, in the order a frame passes them, by their names in phone-timing.csv. */
enum class Stage(val csv: String) {
    /** Its message arrived. */
    RECEIVED("received"),

    /** The decoder gave it out. */
    DECODED("decoded"),

    /** The tracker started on it. */
    TRACKER_IN("tracker_in"),

    /** The tracker finished with it. */
    POSE_OUT("pose_out"),

    /** It was chosen as a keyframe. */
    KEYFRAME("keyframe"),

    /** Its metric depth was ready. */
    DEPTH_DONE("depth_done"),

    /** Scale alignment had rescaled its depth. */
    ALIGNED("aligned"),

    /** It was fused into the volume. */
    FUSED("fused"),

    /** The model's points with it went to the 3D view. */
    SHOWN("shown"),
}

/**
 * Where a run's files go, and what they are called: a folder per capture under the app's external files
 * (`runs/<runId>/`, which `adb pull` can reach and an uninstall removes) holding [RUN_JSON], [STREAM_BIN],
 * [STREAM_INDEX] and a CSV file for each [LogKind]. tools/replay/validate_run.py checks a folder against
 * these names and headers.
 */
object RunFiles {
    const val RUNS_DIR = "runs"

    /** What the run was: its ID, settings, devices, times and, once it finished, its summary. */
    const val RUN_JSON = "run.json"

    /** Every message received from the glasses during the run, in the wire format (a .stream file replay.py plays). */
    const val STREAM_BIN = "stream.bin"

    /** A row for each message in [STREAM_BIN], in file order: its wire type, arrival time and size with its header. */
    const val STREAM_INDEX = "stream-index.csv"
    const val STREAM_INDEX_HEADER = "seq,type,phoneRecvNs,bytes"

    /**
     * What a send to the glasses leaves, in a folder of its own, `views/<transferId>/`, next to `runs/`:
     * [VIEW_JSON], `events.csv` (the run folder's name and header, see [LogKind.EVENTS]) and [RENDER_FPS_CSV].
     * tools/replay/validate_run.py recognises such a folder by its view.json.
     */
    const val VIEWS_DIR = "views"

    /** What the send was and how it went: the transfer, the render-fps summary, the settings, the clock samples, the outcome. */
    const val VIEW_JSON = "view.json"

    /** One row for each ViewerStats message the glasses sent while the model was shown. */
    const val RENDER_FPS_CSV = "render_fps.csv"
    const val RENDER_FPS_HEADER = "phoneNs,glassesNs,renderFps,pointsDrawn"

    /** The folder of run [runId] in [root], the app's external files. Throws for an ID that isn't a plain name. */
    fun runDir(root: File, runId: String): File = File(File(root, RUNS_DIR), plainName(runId, "A run ID"))

    /** The folder of the send [transferId] in [root], the app's external files. Throws for an ID that isn't a plain name. */
    fun viewDir(root: File, transferId: String): File = File(File(root, VIEWS_DIR), plainName(transferId, "A transfer ID"))

    private fun plainName(id: String, what: String): String {
        require(id.isNotEmpty() && id != "." && id != ".." && id.none { it == '/' || it == '\\' || it == '\u0000' }) {
            "$what must be a plain name, not \"$id\""
        }
        return id
    }

    /** [text] as a CSV cell: as it is, or in quotes (doubling those inside) when it holds a comma, a quote or a line break. */
    fun csvCell(text: String): String =
        if (text.none { it == ',' || it == '"' || it == '\n' || it == '\r' }) text else "\"${text.replace("\"", "\"\"")}\""
}
