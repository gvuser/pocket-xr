package com.hayeco.flipspaces.spatial

import android.content.Context
import android.hardware.usb.UsbConstants
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbDeviceConnection
import android.hardware.usb.UsbEndpoint
import android.hardware.usb.UsbInterface
import android.hardware.usb.UsbManager
import android.os.SystemClock
import com.hayeco.flipspaces.core.spatial.AirImuFramer
import com.hayeco.flipspaces.core.spatial.AirImuProtocol
import com.hayeco.flipspaces.core.spatial.AirMcuHeartbeat
import com.hayeco.flipspaces.core.spatial.FramerCounts
import com.hayeco.flipspaces.core.spatial.HeadTrackingStatus
import com.hayeco.flipspaces.core.spatial.ImuReport
import com.hayeco.flipspaces.core.spatial.ImuReportSource
import java.io.Closeable
import java.io.IOException

/**
 * 1.1.12: the XREAL Air family's motion sensor over Android's USB host API ([AirImuProtocol]): the IMU's HID interface
 * claimed from the kernel, the start command written to it, and its 64 byte reports read from its interrupt endpoint.
 * Needs the user's USB permission for the glasses (Android's prompt, or the plug-in prompt's OK).
 *
 * Unreleased (XBX A01+ on a Beam Pro): on the XBX A01 and A01+ the MCU's handshake and heartbeat ([AirMcuHeartbeat])
 * come first, on HID interface 0, and the heartbeat keeps going while the link is open; without them those glasses
 * answer the start command and never stream.
 */
class AirImuLink private constructor(
    private val manager: UsbManager,
    private val device: UsbDevice,
    private val connection: UsbDeviceConnection,
    private val intf: UsbInterface,
    private val input: UsbEndpoint,
    readTimeoutMs: Int,
) : ImuReportSource, Closeable {
    /** The MCU heartbeat on the XBX A01 and A01+, null on the other Air family glasses. Set by [open]. */
    private var mcu: McuHeartbeat? = null

    /** For the log: the MCU handshake and heartbeat on glasses that need them, else null. */
    val mcuLine: String? get() = mcu?.line()

    private val framer = AirImuFramer()
    private val buf = ByteArray(maxOf(AirImuProtocol.PACKET_BYTES, input.maxPacketSize))
    private val timeoutMs = readTimeoutMs

    /** For the log: the glasses and the interface the reports come from. */
    val label: String = "USB HID interface ${intf.id} of the ${glassesName(device)}"

    override val counts: FramerCounts get() = framer.counts
    override val noReportsHint: String = HeadTrackingStatus.AIR_FAMILY_HINT

    val timestampLine: String get() = framer.timestampLine

    override fun read(out: ArrayList<ImuReport>): Int {
        out.clear()
        val n = connection.bulkTransfer(input, buf, buf.size, timeoutMs)
        if (n < 0) {
            // A timeout and an unplug both read -1: only a device Android no longer lists is the end.
            return if (attached()) 0 else -1
        }
        if (n > 0) framer.append(buf, n, out)
        return n
    }

    private fun attached(): Boolean = runCatching { manager.deviceList.values.any { it.deviceName == device.deviceName } }.getOrDefault(false)

    override fun close() {
        runCatching { send(AirImuProtocol.streamCommand(on = false)) }
        mcu?.let { m -> runCatching { m.stop() }; runCatching { connection.releaseInterface(m.intf) } }
        runCatching { connection.releaseInterface(intf) }
        runCatching { connection.close() }
    }

    private fun send(packet: ByteArray) = send(connection, intf, packet, timeoutMs)

    companion object {
        /** The first Air family glasses Android lists, or null. */
        fun find(context: Context): UsbDevice? =
            runCatching { manager(context).deviceList.values.firstOrNull { AirImuProtocol.isAir(it.vendorId, it.productId) } }.getOrNull()

        fun glassesName(device: UsbDevice): String =
            "%s (USB %04X:%04X)".format(java.util.Locale.ROOT, AirImuProtocol.modelName(device.productId) ?: "XREAL glasses", device.vendorId, device.productId)

        fun manager(context: Context): UsbManager = context.getSystemService(UsbManager::class.java)

        /**
         * Opens the IMU interface of [device] and starts its stream. Throws [IOException] with what went wrong, and the
         * interfaces Android lists, so the status and the log show it word for word.
         */
        fun open(context: Context, device: UsbDevice, readTimeoutMs: Int): AirImuLink {
            val manager = manager(context)
            if (!manager.hasPermission(device)) throw IOException("no USB permission for ${glassesName(device)}")
            val wanted = AirImuProtocol.imuInterface(device.productId)
            val intf = (0 until device.interfaceCount).map { device.getInterface(it) }.let { all ->
                all.firstOrNull { it.id == wanted && it.interfaceClass == UsbConstants.USB_CLASS_HID && inEndpoint(it) != null }
                    ?: throw IOException("no HID interface $wanted with an interrupt IN endpoint; Android lists: " + com.hayeco.flipspaces.hands.GlassesUsbAccess.interfaces(device).replace('\n', ';'))
            }
            val input = inEndpoint(intf)!!
            val connection = manager.openDevice(device) ?: throw IOException("Android would not open ${glassesName(device)}")
            if (!connection.claimInterface(intf, true)) {
                connection.close()
                throw IOException("could not claim HID interface ${intf.id} (another app may hold it)")
            }
            val link = AirImuLink(manager, device, connection, intf, input, readTimeoutMs)
            if (AirMcuHeartbeat.required(device.productId)) {
                try {
                    link.mcu = McuHeartbeat.open(device, connection)
                } catch (e: IOException) {
                    link.close()
                    throw e
                }
            }
            val sent = send(connection, intf, AirImuProtocol.streamCommand(on = true), readTimeoutMs)
            if (!sent) {
                link.close()
                throw IOException("the start command to HID interface ${intf.id} was not accepted")
            }
            return link
        }

        internal fun inEndpoint(intf: UsbInterface): UsbEndpoint? = (0 until intf.endpointCount).map { intf.getEndpoint(it) }
            .firstOrNull { it.direction == UsbConstants.USB_DIR_IN && it.type == UsbConstants.USB_ENDPOINT_XFER_INT }

        internal fun outEndpoint(intf: UsbInterface): UsbEndpoint? = (0 until intf.endpointCount).map { intf.getEndpoint(it) }
            .firstOrNull { it.direction == UsbConstants.USB_DIR_OUT && it.type == UsbConstants.USB_ENDPOINT_XFER_INT }

        /** Writes [packet] to the interface's interrupt OUT endpoint, or without one as a HID SET_REPORT (output report). */
        private fun send(connection: UsbDeviceConnection, intf: UsbInterface, packet: ByteArray, timeoutMs: Int): Boolean {
            val out = outEndpoint(intf)
            val n = if (out != null) {
                connection.bulkTransfer(out, packet, packet.size, timeoutMs)
            } else {
                connection.controlTransfer(0x21, 0x09, 0x0200, intf.id, packet, packet.size, timeoutMs)
            }
            return n == packet.size
        }
    }
}

/**
 * Unreleased (XBX A01+ on a Beam Pro): the XBX A01's MCU on HID interface 0: the handshake that opens the IMU stream,
 * then a heartbeat every 100 ms on its own thread ([AirMcuHeartbeat]). Between heartbeats the thread reads the MCU's
 * answers and events, so they never pile up in the glasses (XRLinuxDriver leaves that to the Linux kernel, which reads
 * every HID interface by itself; Android's USB host API reads nothing unless asked).
 */
internal class McuHeartbeat private constructor(
    private val connection: UsbDeviceConnection,
    val intf: UsbInterface,
    private val out: UsbEndpoint,
    private val input: UsbEndpoint,
) {
    @Volatile private var running = false
    private var thread: Thread? = null
    private val buf = ByteArray(maxOf(AirMcuHeartbeat.PACKET_BYTES, input.maxPacketSize))

    /** The MCU firmware from the handshake's first answer, or null. */
    var firmware: String? = null
        private set

    @Volatile private var sent = 0
    @Volatile private var failed = 0

    fun line(): String = "MCU handshake on HID interface ${intf.id} (firmware ${firmware ?: "not read"}), " +
        "heartbeat every ${AirMcuHeartbeat.INTERVAL_MS} ms: $sent sent, $failed not taken"

    private fun write(packet: ByteArray): Boolean = connection.bulkTransfer(out, packet, packet.size, AirMcuHeartbeat.ANSWER_TIMEOUT_MS) == packet.size

    /**
     * The answer to command [id] within the driver's attempts, or null. The glasses also send events of their own (0x6C02,
     * 0x6C12), so a packet for another command is kept and reading goes on briefly; failing the right one, any MCU packet
     * counts, as the driver takes it.
     */
    private fun answer(id: Int): ByteArray? {
        var other: ByteArray? = null
        var extra = 0
        repeat(AirMcuHeartbeat.ANSWER_ATTEMPTS) {
            val n = connection.bulkTransfer(input, buf, buf.size, if (other == null) AirMcuHeartbeat.ANSWER_TIMEOUT_MS else OTHER_WAIT_MS)
            if (n > 0 && AirMcuHeartbeat.isMcuPacket(buf, n)) {
                note(buf, n)
                if (AirMcuHeartbeat.commandOf(buf, n) == id) return buf.copyOf(n)
                if (other == null) other = buf.copyOf(n)
            }
            if (other != null && ++extra > OTHER_READS) return other
        }
        return other
    }

    /** Keeps the firmware version from any MCU packet that carries it, whenever it comes. */
    private fun note(packet: ByteArray, size: Int) {
        if (firmware == null) firmware = AirMcuHeartbeat.firmwareOf(packet, size)
    }

    private fun handshake() {
        // Old answers and events first, so each step's answer is its own: a link closed a moment ago leaves its heartbeats'
        // answers queued (a 0 timeout would wait for ever on Android).
        for (i in 0 until DRAIN_MAX) {
            val n = connection.bulkTransfer(input, buf, buf.size, 1)
            if (n <= 0) break
            note(buf, n)
        }
        for (packet in AirMcuHeartbeat.handshake() + List(AirMcuHeartbeat.ANSWERED_HEARTBEATS) { AirMcuHeartbeat.heartbeat(System.nanoTime()) }) {
            val id = (packet[15].toInt() and 0xFF) or ((packet[16].toInt() and 0xFF) shl 8)
            if (!write(packet)) throw IOException("the glasses' MCU (HID interface ${intf.id}) did not take command 0x%02X".format(java.util.Locale.ROOT, id))
            answer(id) ?: throw IOException("no answer from the glasses' MCU (HID interface ${intf.id}) to command 0x%02X".format(java.util.Locale.ROOT, id))
        }
    }

    private fun start() {
        running = true
        thread = Thread({ loop() }, "PocketXR-MCU-heartbeat").apply {
            isDaemon = true
            start()
        }
    }

    private fun loop() {
        var next = SystemClock.uptimeMillis()
        while (running) {
            if (write(AirMcuHeartbeat.heartbeat(System.nanoTime()))) sent++ else failed++
            next += AirMcuHeartbeat.INTERVAL_MS
            val now = SystemClock.uptimeMillis()
            // Fell behind (a stall): keep the 100 ms from here rather than sending a burst.
            if (now - next > AirMcuHeartbeat.INTERVAL_MS) next = now + AirMcuHeartbeat.INTERVAL_MS
            while (running) {
                val left = next - SystemClock.uptimeMillis()
                if (left <= 0) break
                connection.bulkTransfer(input, buf, buf.size, left.toInt())
            }
        }
    }

    /**
     * Ends the heartbeat and waits for its thread. The caller's interrupt is set aside for the wait and put back: the
     * tracker is stopped by interrupting its thread, and a join that took the interrupt left that thread reading on
     * beside the next one (seen on the A01+: two head-tracker threads on one pair of glasses).
     */
    fun stop() {
        running = false
        var interrupted = Thread.interrupted()
        try {
            thread?.join(2 * AirMcuHeartbeat.INTERVAL_MS)
        } catch (_: InterruptedException) {
            interrupted = true
        }
        if (interrupted) Thread.currentThread().interrupt()
    }

    companion object {
        /** After another command's packet: how many more reads, and how long each, wait for the right answer. */
        private const val OTHER_READS = 3
        private const val OTHER_WAIT_MS = 50

        /** At most this many queued packets are read away before the handshake. */
        private const val DRAIN_MAX = 64

        /** Claims the MCU's interface of [device] on [connection], runs the handshake and starts the heartbeat. */
        fun open(device: UsbDevice, connection: UsbDeviceConnection): McuHeartbeat {
            val wanted = AirMcuHeartbeat.MCU_INTERFACE
            val intf = (0 until device.interfaceCount).map { device.getInterface(it) }
                .firstOrNull { it.id == wanted && it.interfaceClass == UsbConstants.USB_CLASS_HID }
                ?: throw IOException("no HID interface $wanted (the MCU) on ${AirImuLink.glassesName(device)}")
            val input = AirImuLink.inEndpoint(intf) ?: throw IOException("the MCU's HID interface $wanted has no interrupt IN endpoint")
            val out = AirImuLink.outEndpoint(intf) ?: throw IOException("the MCU's HID interface $wanted has no interrupt OUT endpoint")
            if (!connection.claimInterface(intf, true)) throw IOException("could not claim the MCU's HID interface $wanted (another app may hold it)")
            val mcu = McuHeartbeat(connection, intf, out, input)
            try {
                mcu.handshake()
            } catch (e: IOException) {
                runCatching { connection.releaseInterface(intf) }
                throw e
            }
            mcu.start()
            return mcu
        }
    }
}
