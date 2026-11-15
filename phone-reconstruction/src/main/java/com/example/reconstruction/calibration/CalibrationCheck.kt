package com.example.reconstruction.calibration

/**
 * Whether the phone has a calibration for some glasses at the resolution they will be tracked at
 * ([resolution], width and height, given the stream's own Config size if one has come: the chosen
 * stream resolution, or a replay's own size), as [find] answers it from the calibration store. The stream session asks at every
 * status check, several times a second on the main thread, so the answer for the same glasses and
 * resolution is kept for [recheckMs] of [clock] (milliseconds): a calibration pushed while the glasses
 * are connected is noticed within that time, and a new resolution or other glasses are looked up at once.
 * Thread-safe.
 */
class CalibrationCheck(
    private val find: (deviceId: String, width: Int, height: Int) -> Calibration?,
    private val resolution: (streamSize: Pair<Int, Int>?) -> Pair<Int, Int>,
    private val clock: () -> Long,
    val recheckMs: Long = 1_000L,
) {
    private var key: Triple<String, Int, Int>? = null
    private var answer = false
    private var checkedAtMs = 0L

    /** [streamSize] is the stream's own Config size, if one has come. */
    @Synchronized
    fun has(deviceId: String, streamSize: Pair<Int, Int>? = null): Boolean {
        val (width, height) = resolution(streamSize)
        val k = Triple(deviceId, width, height)
        val now = clock()
        if (k != key || now - checkedAtMs >= recheckMs) {
            answer = find(deviceId, width, height) != null
            key = k
            checkedAtMs = now
        }
        return answer
    }
}
