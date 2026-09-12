package com.example.inmoglassstreamer

import android.util.Log
import org.json.JSONException
import org.json.JSONObject
import org.webrtc.IceCandidate
import org.webrtc.SessionDescription

/** One signal exchanged with the other side of the call. */
sealed interface Signal {
    data class Description(val description: SessionDescription) : Signal
    data class Candidate(val candidate: IceCandidate) : Signal
}

/**
 * The wire format for signalling: one JSON object per line, which keeps a plain socket
 *  * sufficient. Both apps carry a copy of this file, so changes have to be made in both.
 */
object SignalingMessages {

    fun encode(description: SessionDescription): String =
        JSONObject()
            .put(KEY_TYPE, description.type.canonicalForm())
            .put(KEY_SDP, description.description)
            .toString()

    fun encode(candidate: IceCandidate): String =
        JSONObject()
            .put(KEY_TYPE, TYPE_CANDIDATE)
            .put(KEY_SDP_MID, candidate.sdpMid)
            .put(KEY_SDP_M_LINE_INDEX, candidate.sdpMLineIndex)
            .put(KEY_CANDIDATE, candidate.sdp)
            .toString()

    /** Returns null for anything unreadable, so one bad line cannot kill the socket. */
    fun parse(line: String): Signal? = try {
        val json = JSONObject(line)
        val type = json.getString(KEY_TYPE)
        if (type == TYPE_CANDIDATE) {
            Signal.Candidate(
                IceCandidate(
                    json.getString(KEY_SDP_MID),
                    json.getInt(KEY_SDP_M_LINE_INDEX),
                    json.getString(KEY_CANDIDATE),
                )
            )
        } else {
            Signal.Description(
                SessionDescription(
                    SessionDescription.Type.fromCanonicalForm(type),
                    json.getString(KEY_SDP),
                )
            )
        }
    } catch (e: JSONException) {
        Log.w(TAG, "Ignoring malformed signal", e)
        null
    } catch (e: IllegalArgumentException) {
        Log.w(TAG, "Ignoring signal of unknown type", e)
        null
    }

    private const val TAG = "SignalingMessages"
    private const val TYPE_CANDIDATE = "candidate"
    private const val KEY_TYPE = "type"
    private const val KEY_SDP = "sdp"
    private const val KEY_SDP_MID = "sdpMid"
    private const val KEY_SDP_M_LINE_INDEX = "sdpMLineIndex"
    private const val KEY_CANDIDATE = "candidate"
}
