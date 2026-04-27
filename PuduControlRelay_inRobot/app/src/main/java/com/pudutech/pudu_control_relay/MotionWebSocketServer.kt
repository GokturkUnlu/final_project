package com.pudutech.pudu_control_relay

import android.util.Log
import com.google.gson.Gson
import com.google.gson.JsonSyntaxException
import com.pudutech.open_sdk_core.api.peripheral.IMotionManager
import org.java_websocket.WebSocket
import org.java_websocket.handshake.ClientHandshake
import org.java_websocket.server.WebSocketServer
import java.net.InetSocketAddress

/**
 * WebSocket server that runs on the PuduBot tablet.
 * Receives JSON motion commands from the PC controller and
 * translates them into IMotionManager.goMotion() calls.
 *
 * Protocol:
 *   Incoming:  {"action": "move", "linear": 0.15, "angular": 0.0}
 *              {"action": "stop"}
 *   Outgoing:  {"type": "status", "connected": true, "clients": N}
 *              {"type": "ack", "action": "move", "linear": 0.15, "angular": 0.0}
 */
class MotionWebSocketServer(
    port: Int,
    private val motionManager: IMotionManager?,
    private val onClientCountChanged: (Int) -> Unit
) : WebSocketServer(InetSocketAddress(port)) {

    init {
        isReuseAddr = true  // Allow port reuse immediately after restart
    }

    companion object {
        private const val TAG = "MotionWSServer"
    }

    private val gson = Gson()

    // ── Cache: sent immediately to new clients so they don't miss the first emit ──
    @Volatile private var lastMapJson:  String? = null
    @Volatile private var lastPoseJson: String? = null

    data class MotionCommand(
        val action: String = "",     // "move" or "stop"
        val linear: Double = 0.0,    // linear velocity (m/s)
        val angular: Double = 0.0    // angular velocity (deg/s)
    )

    data class AckResponse(
        val type: String = "ack",
        val action: String = "",
        val linear: Double = 0.0,
        val angular: Double = 0.0
    )

    data class StatusResponse(
        val type: String = "status",
        val connected: Boolean = true,
        val clients: Int = 0
    )

    override fun onOpen(conn: WebSocket?, handshake: ClientHandshake?) {
        val address = conn?.remoteSocketAddress?.toString() ?: "unknown"
        Log.i(TAG, "Client connected: $address")

        // Send welcome status
        conn?.send(gson.toJson(StatusResponse(clients = connections.size)))

        // Immediately replay cached map & pose so late-joining clients
        // don't have to wait for the next SDK flow emission
        lastMapJson?.let  { conn?.send(it) }
        lastPoseJson?.let { conn?.send(it) }

        onClientCountChanged(connections.size)
    }

    override fun onClose(conn: WebSocket?, code: Int, reason: String?, remote: Boolean) {
        val address = conn?.remoteSocketAddress?.toString() ?: "unknown"
        Log.i(TAG, "Client disconnected: $address (code=$code, reason=$reason)")

        // Stop motion when client disconnects (safety)
        motionManager?.goMotion(0.0, 0.0)

        onClientCountChanged(connections.size)
    }

    override fun onMessage(conn: WebSocket?, message: String?) {
        if (message == null) return
        Log.d(TAG, "onMessage RAW: $message")

        try {
            val cmd = gson.fromJson(message, MotionCommand::class.java)
            Log.d(TAG, "Parsed cmd: action=${cmd.action} linear=${cmd.linear} angular=${cmd.angular}")

            when (cmd.action) {
                "move" -> {
                    if (motionManager == null) {
                        Log.e(TAG, "motionManager is NULL! Cannot call goMotion.")
                        conn?.send("{\"type\":\"error\",\"msg\":\"motionManager is null\"}")
                    } else {
                        try {
                            Log.d(TAG, "Calling goMotion(${cmd.linear}, ${cmd.angular})")
                            motionManager.goMotion(cmd.linear, cmd.angular)
                            Log.d(TAG, "goMotion returned OK")
                        } catch (ex: Exception) {
                            Log.e(TAG, "goMotion EXCEPTION: ${ex.message}", ex)
                            conn?.send("{\"type\":\"error\",\"msg\":\"goMotion: ${ex.message}\"}")
                        }
                    }
                    val ack = AckResponse(action = "move", linear = cmd.linear, angular = cmd.angular)
                    conn?.send(gson.toJson(ack))
                }
                "stop" -> {
                    Log.d(TAG, "Calling goMotion(0.0, 0.0) for STOP")
                    motionManager?.goMotion(0.0, 0.0)
                    val ack = AckResponse(action = "stop")
                    conn?.send(gson.toJson(ack))
                }
                "ping" -> {
                    conn?.send("{\"type\":\"pong\"}")
                }
                else -> {
                    Log.w(TAG, "Unknown action: ${cmd.action}")
                    conn?.send("{\"type\":\"error\",\"msg\":\"Unknown action: ${cmd.action}\"}")
                }
            }
        } catch (e: JsonSyntaxException) {
            Log.e(TAG, "Invalid JSON: $message", e)
            conn?.send("{\"type\":\"error\",\"msg\":\"Invalid JSON\"}")
        }
    }

    override fun onError(conn: WebSocket?, ex: Exception?) {
        Log.e(TAG, "WebSocket error: ${ex?.message}", ex)
    }

    override fun onStart() {
        Log.i(TAG, "WebSocket server started on port ${this.port}")
        connectionLostTimeout = 30
    }

    fun broadcastStatus() {
        val status = StatusResponse(clients = connections.size)
        broadcast(gson.toJson(status))
    }

    fun broadcastPose(pose: Any) {
        val msg = """{"type":"pose","data":${gson.toJson(pose)}}"""
        lastPoseJson = msg
        broadcast(msg)
    }

    fun broadcastMap(mapInfo: Any) {
        val msg = """{"type":"map","data":${gson.toJson(mapInfo)}}"""
        lastMapJson = msg
        broadcast(msg)
    }
}
