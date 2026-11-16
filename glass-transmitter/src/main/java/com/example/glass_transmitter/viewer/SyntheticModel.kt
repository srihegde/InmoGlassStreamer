package com.example.glass_transmitter.viewer

import com.example.streamcore.model.DecodedModel
import java.util.Random

/**
 * Debug builds only: a model to show without the phone. [points] points spread over the faces of a
 * 2 m × 1 m × 2 m box (x, y up, z), each coloured by where it is (red along x, green up, blue along z).
 * Up is +y and the front +z, so it starts 40 cm wide like any other model.
 */
fun syntheticBoxModel(points: Int, transferId: String): ReceivedModel {
    val size = floatArrayOf(2f, 1f, 2f)
    val random = Random(SEED)
    val positions = FloatArray(points * 3)
    val colors = ByteArray(points * 3)
    // The faces by area: two 2×1 faces facing x, two 2×2 facing y, two 2×1 facing z.
    val faceAreas = floatArrayOf(2f, 4f, 2f)
    val totalArea = faceAreas.sum()
    for (i in 0 until points) {
        var pick = random.nextFloat() * totalArea
        var axis = 0
        while (axis < 2 && pick >= faceAreas[axis]) pick -= faceAreas[axis++]
        for (a in 0..2) {
            val v = if (a == axis) (if (random.nextBoolean()) size[a] else 0f) else random.nextFloat() * size[a]
            positions[i * 3 + a] = v
            colors[i * 3 + a] = (MIN_CHANNEL + (255 - MIN_CHANNEL) * v / size[a]).toInt().toByte()
        }
    }
    return ReceivedModel(
        transferId = transferId,
        model = DecodedModel(points, positions, colors),
        boxMin = floatArrayOf(0f, 0f, 0f),
        boxMax = size,
        up = floatArrayOf(0f, 1f, 0f),
        front = floatArrayOf(0f, 0f, 1f),
        sourceName = "debug box",
    )
}

private const val SEED = 8L

// Keeps the darkest corner visible: black is transparent on the glasses.
private const val MIN_CHANNEL = 48
