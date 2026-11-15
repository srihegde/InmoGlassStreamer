package com.example.reconstruction.logging

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder
import java.io.File

class UtilizationSamplerTest {
    @get:Rule val folder = TemporaryFolder()

    private var nowNs = 10_000_000_000L
    private var cpuNs = 3_000_000_000L
    private var mem = 812_345_678L
    private var thermal: Pair<Int, Float?> = 1 to 0.25f
    private var gpu: String? = null

    private val sampler = UtilizationSampler({ nowNs }, { cpuNs }, { mem }, { thermal }, { gpu })

    @Test
    fun aSampleIsOneCsvLineInTheHeadersOrder() {
        // phoneNs,cpuApp,memAppBytes,thermalStatus,thermalHeadroom,gpu; the first has no CPU figure yet.
        assertEquals("10000000000,,812345678,1,0.250,unavailable", sampler.sample())

        nowNs += 1_000_000_000L
        cpuNs += 1_500_000_000L // one and a half cores busy over the second
        mem = 900_000_000L
        thermal = 2 to 0.5f
        assertEquals("11000000000,1.500,900000000,2,0.500,unavailable", sampler.sample())
        assertEquals(LogKind.UTILIZATION.header.split(",").size, sampler.sample().split(",").size)
    }

    @Test
    fun gpuIsUnavailableUnlessReadable() {
        assertEquals("unavailable", sampler.sample().split(",").last())
        gpu = "37"
        assertEquals("37", sampler.sample().split(",").last())

        assertNull(UtilizationSampler.readGpuBusy(listOf(File(folder.root, "missing"))))
        val busy = folder.newFile("gpu_busy").apply { writeText("37 %\n") }
        assertEquals("37", UtilizationSampler.readGpuBusy(listOf(File(folder.root, "missing"), busy)))
        val junk = folder.newFile("junk").apply { writeText("n/a") }
        assertNull(UtilizationSampler.readGpuBusy(listOf(junk)))

        // The production sampler looks for the readable file once, and reads only that one after.
        assertEquals(busy, UtilizationSampler.findGpuBusyFile(listOf(File(folder.root, "missing"), junk, busy)))
        assertNull(UtilizationSampler.findGpuBusyFile(listOf(File(folder.root, "missing"), junk)))

        // Looked for at the first call, not when made: a file that appears in between is found.
        val later = File(folder.root, "later")
        val gpuLater = UtilizationSampler.lazyGpu(listOf(later))
        later.writeText("12")
        assertEquals("12", gpuLater())
        later.writeText("13")
        assertEquals("then read each time", "13", gpuLater())
    }

    @Test
    fun whatCantBeReadIsLeftEmpty() {
        cpuNs = -1
        mem = -1
        thermal = -1 to Float.NaN
        sampler.sample()
        nowNs += 1_000_000_000L
        assertEquals("11000000000,,,,,unavailable", sampler.sample())
        thermal = 0 to null
        assertEquals("11000000000,,,0,,unavailable", sampler.sample())
    }

    @Test
    fun theAppsCpuTimeIsReadFromProcSelfStat() {
        // The command name may hold spaces and parentheses; utime and stime are fields 14 and 15, in ticks.
        val stat = "12345 (com.example (x) y) S 1 2 3 0 -1 4194560 100 0 5 0 250 125 0 0 20 0 40 0 1000 0 0"
        assertEquals(3_750_000_000L, UtilizationSampler.cpuNsFromStat(stat, ticksPerSecond = 100))
    }
}
