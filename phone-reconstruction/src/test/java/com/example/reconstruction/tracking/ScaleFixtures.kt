package com.example.reconstruction.tracking

/**
 * A depth scale that settles on 5 samples taken anywhere, for tests of what happens around the scale (holding,
 * merges, carry-overs, logging) rather than of how it settles, which DepthScaleTest covers.
 */
fun quickDepthScale() = DepthScale(minSamples = 5, minTravel = 0.0)

/** A camera distance from its map's origin, in map units, that counts toward settling. */
const val FAR_ENOUGH = 1.0
