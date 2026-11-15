package com.example.reconstruction.logging

import org.junit.Assert.assertEquals
import org.junit.Assert.assertThrows
import org.junit.Test
import java.io.File

class RunFilesTest {
    @Test
    fun aRunsFolderIsUnderRunsInTheRoot() {
        val root = File("/storage/emulated/0/Android/data/app/files")
        assertEquals(File(root, "runs/20261030-191500-a3f9"), RunFiles.runDir(root, "20261030-191500-a3f9"))
    }

    @Test
    fun aRunIdMustBeAPlainName() {
        val root = File("/files")
        for (bad in listOf("", ".", "..", "a/b", "a\\b", "../x", "a\u0000b")) {
            assertThrows("\"$bad\" is refused", IllegalArgumentException::class.java) { RunFiles.runDir(root, bad) }
        }
    }

    @Test
    fun theFilesAndHeadersAreTheOnesTheValidatorExpects() {
        // tools/replay/validate_run.py's CSV_HEADERS.
        assertEquals("stream-index.csv", RunFiles.STREAM_INDEX)
        assertEquals("seq,type,phoneRecvNs,bytes", RunFiles.STREAM_INDEX_HEADER)
        assertEquals(
            mapOf(
                "phone-timing.csv" to "ptsUs,stage,phoneNs",
                "link.csv" to "phoneNs,periodNs,upBytes,downBytes,frames,maxGapMs,gapsMs,upMsgs,downMsgs",
                "clock.csv" to "pingId,phoneSendNs,glassesRecvNs,glassesSendNs,phoneRecvNs,rttNs,offsetNs",
                "poses.csv" to "ptsUs,state,mapId,tx,ty,tz,qx,qy,qz,qw,trackMs,scale",
                "model-updates.csv" to "phoneNs,ptsUs,pointsAdded,pointsTotal",
                "utilization.csv" to "phoneNs,cpuApp,memAppBytes,thermalStatus,thermalHeadroom,gpu",
                "events.csv" to "phoneNs,event,detail",
            ),
            LogKind.values().associate { it.file to it.header },
        )
        assertEquals("run.json", RunFiles.RUN_JSON)
        assertEquals("stream.bin", RunFiles.STREAM_BIN)
    }

    @Test
    fun theStagesAreNamedAndOrderedAsAFramePassesThem() {
        assertEquals(
            listOf("received", "decoded", "tracker_in", "pose_out", "keyframe", "depth_done", "aligned", "fused", "shown"),
            Stage.values().map { it.csv },
        )
    }

    @Test
    fun aCsvCellIsQuotedOnlyWhenItMustBe() {
        assertEquals("plain text", RunFiles.csvCell("plain text"))
        assertEquals("", RunFiles.csvCell(""))
        assertEquals("\"a,b\"", RunFiles.csvCell("a,b"))
        assertEquals("\"say \"\"hi\"\"\"", RunFiles.csvCell("say \"hi\""))
        assertEquals("\"two\nlines\"", RunFiles.csvCell("two\nlines"))
    }
}
