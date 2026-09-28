package com.example.streamcore

import org.junit.Assert.assertEquals
import org.junit.Test

class DeviceOrderTest {

    private data class Device(val address: String)

    private val headphones = Device("AA:AA")
    private val phone = Device("BB:BB")
    private val laptop = Device("CC:CC")
    private val paired = listOf(headphones, phone, laptop)

    @Test
    fun putsLastGoodDeviceFirst() {
        assertEquals(listOf(phone, headphones, laptop), DeviceOrder.order(paired, "BB:BB") { it.address })
    }

    @Test
    fun keepsPairedOrderWithoutLastGoodDevice() {
        assertEquals(paired, DeviceOrder.order(paired, null) { it.address })
    }

    @Test
    fun keepsPairedOrderWhenLastGoodDeviceIsNoLongerPaired() {
        assertEquals(paired, DeviceOrder.order(paired, "ZZ:ZZ") { it.address })
    }
}
