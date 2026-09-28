package com.example.inmoglassstreamer

import android.content.Context
import android.util.AttributeSet
import android.view.SurfaceView
import kotlin.math.roundToInt

/**
 * A SurfaceView that sizes itself to the video's aspect ratio within the space it is given, so the
 * picture keeps its proportions and the black background shows around it.
 */
class VideoSurfaceView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null,
) : SurfaceView(context, attrs) {

    private var videoWidth = 0
    private var videoHeight = 0

    /** Sets the displayed video size. Main thread. */
    fun setVideoSize(width: Int, height: Int) {
        if (width == videoWidth && height == videoHeight) return
        videoWidth = width
        videoHeight = height
        requestLayout()
    }

    override fun onMeasure(widthMeasureSpec: Int, heightMeasureSpec: Int) {
        val maxWidth = MeasureSpec.getSize(widthMeasureSpec)
        val maxHeight = MeasureSpec.getSize(heightMeasureSpec)
        if (videoWidth <= 0 || videoHeight <= 0) {
            setMeasuredDimension(maxWidth, maxHeight)
            return
        }
        val scale = minOf(maxWidth / videoWidth.toFloat(), maxHeight / videoHeight.toFloat())
        setMeasuredDimension((videoWidth * scale).roundToInt(), (videoHeight * scale).roundToInt())
    }
}
