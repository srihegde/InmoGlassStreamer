package com.example.glass_transmitter

import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class GlassesStatsSamplerTest {

    @Test
    fun jsonHasTheAgreedKeysAndValues() {
        val json = JSONObject(
            GlassesStatsSampler.json(
                cpuAppFraction = 0.42,
                cpuTotalFraction = 0.61,
                memAppBytes = 52_428_800L,
                tempC = 38.5,
                batteryPct = 87,
                charging = true,
                queueDepth = 2,
                queueDrops = 5L,
                bytesSent = 123_456L,
                targetBitrate = 1_500_000,
                achievedBitrate = 1_380_000,
            )
        )

        assertEquals(
            setOf(
                "cpuApp", "cpuTotal", "memApp", "tempC", "battery", "charging",
                "queueDepth", "queueDrops", "bytesSent", "targetBitrate", "achievedBitrate",
            ),
            json.keys().asSequence().toSet(),
        )
        assertEquals(0.42, json.getDouble("cpuApp"), 1e-9)
        assertEquals(0.61, json.getDouble("cpuTotal"), 1e-9)
        assertEquals(52_428_800L, json.getLong("memApp"))
        assertEquals(38.5, json.getDouble("tempC"), 1e-9)
        assertEquals(87, json.getInt("battery"))
        assertEquals(true, json.getBoolean("charging"))
        assertEquals(2, json.getInt("queueDepth"))
        assertEquals(5L, json.getLong("queueDrops"))
        assertEquals(123_456L, json.getLong("bytesSent"))
        assertEquals(1_500_000, json.getInt("targetBitrate"))
        assertEquals(1_380_000, json.getInt("achievedBitrate"))
    }

    @Test
    fun unknownTemperatureAndTotalCpuAreNullNotMissing() {
        val json = JSONObject(GlassesStatsSampler.json(0.0, null, 0L, null, 50, false, 0, 0L, 0L, 0, 0))

        assertTrue(json.has("tempC"))
        assertTrue(json.isNull("tempC"))
        assertTrue(json.has("cpuTotal"))
        assertTrue(json.isNull("cpuTotal"))
    }

    @Test
    fun totalCpuIsTheBusyShareOfAllCoresBetweenTwoReadings() {
        // /proc/stat's first line: user nice system idle iowait irq softirq steal (in clock ticks).
        val before = GlassesStatsSampler.cpuTimes("cpu  100 0 50 800 50 0 0 0 0 0")!!
        val after = GlassesStatsSampler.cpuTimes("cpu  160 0 70 880 90 0 0 0 0 0")!!
        // 80 busy ticks (user + system) of 200, idle and iowait counting as not busy.
        assertEquals(0.4, GlassesStatsSampler.busyFraction(before, after)!!, 1e-9)
        assertEquals("no time passed", null, GlassesStatsSampler.busyFraction(after, after))
        assertEquals("not the cpu line", null, GlassesStatsSampler.cpuTimes("intr 12345"))
    }
}
