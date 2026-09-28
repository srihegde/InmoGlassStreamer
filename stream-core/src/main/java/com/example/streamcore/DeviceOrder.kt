package com.example.streamcore

/** Decides the order in which the glasses try paired devices. */
object DeviceOrder {

    /**
     * Returns [devices] with the one whose [address] equals [lastGoodAddress] moved to the front,
     * so the phone that worked last time is tried first. A failed attempt against another paired
     * device, such as headphones, can take several seconds. Otherwise the order is unchanged.
     */
    fun <T> order(devices: List<T>, lastGoodAddress: String?, address: (T) -> String): List<T> {
        if (lastGoodAddress == null) return devices
        val lastGood = devices.firstOrNull { address(it) == lastGoodAddress } ?: return devices
        return listOf(lastGood) + devices.filter { address(it) != lastGoodAddress }
    }
}
