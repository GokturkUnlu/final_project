package com.pudutech.pudu_control_relay

import android.net.wifi.WifiManager
import android.os.Bundle
import android.util.Log
import android.widget.Button
import android.widget.TextView
import androidx.appcompat.app.AlertDialog
import androidx.appcompat.app.AppCompatActivity
import com.pudutech.open_sdk_core.PdRobotSdk
import com.pudutech.open_sdk_core.api.InitError
import com.pudutech.open_sdk_core.api.RobotInitStatus
import com.pudutech.open_sdk_core.api.peripheral.IMotionManager
import com.pudutech.open_sdk_core.motionManager
import com.pudutech.open_sdk_core.mapManager
import com.pudutech.open_sdk_core.navigationManager
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.launch
import kotlinx.coroutines.flow.collect
import java.net.Inet4Address
import java.net.NetworkInterface

/**
 * MainActivity for PuduBot Control Relay.
 *
 * This app runs on the PuduBot's built-in Android tablet.
 * It initializes the PuduOS SDK, starts a WebSocket server on port 8765,
 * and displays connection info so the PC controller can connect.
 */
class MainActivity : AppCompatActivity() {

    companion object {
        private const val TAG = "PuduControlRelay"
        private const val WS_PORT = 8765
    }

    private val scope = CoroutineScope(Dispatchers.Main)
    private var wsServer: MotionWebSocketServer? = null
    private var motionManager: IMotionManager? = null

    // UI elements
    private lateinit var tvStatus: TextView
    private lateinit var tvIpAddress: TextView
    private lateinit var tvSdkStatus: TextView
    private lateinit var tvClients: TextView
    private lateinit var tvLastCommand: TextView
    private lateinit var btnStartStop: Button

    private var isServerRunning = false

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_main)
        initViews()
        initSdk()
    }

    private fun initViews() {
        tvStatus = findViewById(R.id.tv_status)
        tvIpAddress = findViewById(R.id.tv_ip_address)
        tvSdkStatus = findViewById(R.id.tv_sdk_status)
        tvClients = findViewById(R.id.tv_clients)
        tvLastCommand = findViewById(R.id.tv_last_command)
        btnStartStop = findViewById(R.id.btn_start_stop)

        tvIpAddress.text = "IP: ${getDeviceIpAddress()}"
        tvStatus.text = "Server: Stopped"
        tvSdkStatus.text = "SDK: Initializing..."
        tvClients.text = "Connected Clients: 0"
        tvLastCommand.text = "Last Command: ---"

        btnStartStop.setOnClickListener {
            if (isServerRunning) {
                stopServer()
            } else {
                startServer()
            }
        }
        btnStartStop.isEnabled = false  // Enabled after SDK init
    }

    private fun initSdk() {
        scope.launch {
            PdRobotSdk.connectStatusFl.collect {
                when (it.first) {
                RobotInitStatus.Success -> {
                    Log.i(TAG, "PuduOS SDK initialized successfully")
                    runOnUiThread {
                        tvSdkStatus.text = "SDK: Connected ✅"
                        btnStartStop.isEnabled = true
                    }
                    motionManager = PdRobotSdk.motionManager()
                    // Auto-start the server once SDK is ready
                    startServer()

                    scope.launch {
                        var lastPoseTime = 0L
                        Log.d(TAG, "Starting poseFl collector")
                        PdRobotSdk.navigationManager()?.poseFl?.collect { pose ->
                            Log.d(TAG, "poseFl emitted: x=${pose.x} y=${pose.y}")
                            val now = System.currentTimeMillis()
                            if (now - lastPoseTime > 100) {
                                wsServer?.broadcastPose(pose)
                                lastPoseTime = now
                            }
                        } ?: Log.e(TAG, "navigationManager is NULL — poseFl not started")
                    }
                    scope.launch {
                        var lastMapTime = 0L
                        Log.d(TAG, "Starting currentMapInfoFl collector")
                        PdRobotSdk.mapManager()?.currentMapInfoFl?.collect { mapInfo ->
                            Log.d(TAG, "currentMapInfoFl emitted: $mapInfo")
                            val now = System.currentTimeMillis()
                            if (now - lastMapTime > 2000) {
                                wsServer?.broadcastMap(mapInfo)
                                lastMapTime = now
                            }
                        } ?: Log.e(TAG, "mapManager is NULL — currentMapInfoFl not started")
                    }
                }
                RobotInitStatus.Error -> {
                    val code = it.second?.code ?: 0
                    val msg = it.second?.msg ?: "unknown error"
                    Log.e(TAG, "SDK Init Error: code=$code msg=$msg")
                    runOnUiThread {
                        tvSdkStatus.text = "SDK: Error ❌ ($msg)"
                        when (code) {
                            InitError.ERROR_CODE_CLIENT_VERSION_LOW -> {
                                showErrorDialog("SDK client version too low. Please update the app.")
                            }
                            InitError.ERROR_CODE_SERVER_VERSION_LOW -> {
                                showErrorDialog("PuduOS server version too low. Please update the robot.")
                            }
                            InitError.ERROR_CODE_PUDU_OS_NOT_INIT -> {
                                showErrorDialog("PuduOS not started. Please start PuduOS launcher first.")
                            }
                            else -> {
                                showErrorDialog("SDK Error: $msg")
                            }
                        }
                    }
                }
                else -> {
                    runOnUiThread {
                        tvSdkStatus.text = "SDK: Connecting..."
                    }
                }
            }
            }
        }
        PdRobotSdk.init(applicationContext)
    }

    private fun startServer() {
        if (isServerRunning) return

        try {
            wsServer = MotionWebSocketServer(WS_PORT, motionManager) { clientCount ->
                runOnUiThread {
                    tvClients.text = "Connected Clients: $clientCount"
                }
            }
            wsServer?.start()
            isServerRunning = true

            runOnUiThread {
                val ip = getDeviceIpAddress()
                tvStatus.text = "Server: Running on port $WS_PORT ✅"
                tvIpAddress.text = "Connect to: ws://$ip:$WS_PORT"
                btnStartStop.text = "Stop Server"
            }
            Log.i(TAG, "WebSocket server started on port $WS_PORT")
        } catch (e: Exception) {
            Log.e(TAG, "Failed to start server", e)
            runOnUiThread {
                tvStatus.text = "Server: Failed to start ❌"
                showErrorDialog("Failed to start WebSocket server: ${e.message}")
            }
        }
    }

    private fun stopServer() {
        if (!isServerRunning) return

        try {
            // Stop any motion before shutting down
            motionManager?.goMotion(0.0, 0.0)
            wsServer?.stop(1000)
            wsServer = null
            isServerRunning = false

            runOnUiThread {
                tvStatus.text = "Server: Stopped"
                tvClients.text = "Connected Clients: 0"
                btnStartStop.text = "Start Server"
            }
            Log.i(TAG, "WebSocket server stopped")
        } catch (e: Exception) {
            Log.e(TAG, "Error stopping server", e)
        }
    }

    private fun getDeviceIpAddress(): String {
        try {
            // Try WifiManager first
            val wifiManager = applicationContext.getSystemService(WIFI_SERVICE) as? WifiManager
            val wifiInfo = wifiManager?.connectionInfo
            val ipInt = wifiInfo?.ipAddress ?: 0
            if (ipInt != 0) {
                return "${ipInt and 0xFF}.${ipInt shr 8 and 0xFF}.${ipInt shr 16 and 0xFF}.${ipInt shr 24 and 0xFF}"
            }

            // Fallback: enumerate network interfaces
            val interfaces = NetworkInterface.getNetworkInterfaces()
            while (interfaces.hasMoreElements()) {
                val networkInterface = interfaces.nextElement()
                val addresses = networkInterface.inetAddresses
                while (addresses.hasMoreElements()) {
                    val address = addresses.nextElement()
                    if (!address.isLoopbackAddress && address is Inet4Address) {
                        return address.hostAddress ?: "0.0.0.0"
                    }
                }
            }
        } catch (e: Exception) {
            Log.e(TAG, "Error getting IP address", e)
        }
        return "0.0.0.0"
    }

    private fun showErrorDialog(msg: String) {
        AlertDialog.Builder(this)
            .setTitle("Error")
            .setMessage(msg)
            .setCancelable(true)
            .setPositiveButton("OK", null)
            .show()
    }

    override fun onDestroy() {
        super.onDestroy()
        // Ensure we stop motion and server on exit
        motionManager?.goMotion(0.0, 0.0)
        try {
            wsServer?.stop(500)
        } catch (e: Exception) {
            Log.e(TAG, "Error during cleanup", e)
        }
    }
}
