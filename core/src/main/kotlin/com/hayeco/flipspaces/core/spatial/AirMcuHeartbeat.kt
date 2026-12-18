package com.hayeco.flipspaces.core.spatial

import java.util.zip.CRC32

/**
 * Unreleased (XBX A01+ on an XREAL Beam Pro, 18 Dec 2026): the XBX A01 and A01+ keep their IMU stream shut until their
 * MCU hears an SDK handshake, and keep it open only while it hears a heartbeat every 100 ms. The Air's start command
 * alone ([AirImuProtocol.streamCommand]) is answered ("19 00") but no sensor report ever follows; that is what 1.6.97
 * did on these glasses. With the handshake below on HID interface 0 the IMU interface (1) streams the Air's 0x01 0x02
 * reports within 0.2 s, before the start command is even sent (seen with a probe app on the glasses).
 *
 * The sequence is the heartbeat mode of wheaney's nrealAirLinuxDriver, the library XRLinuxDriver uses
 * (interface_lib/src/mcu_hid.c, MIT), which credits taowen/ar-glass-lib for finding it; written here in our own words
 * (docs/LICENSES.md).
 *
 * An MCU packet (64 bytes, both ways), as [AirDisplayMode] frames it but with the request id and time left 0:
 *
 * | Offset | Field |
 * |---|---|
 * | 0 | 0xFD |
 * | 1 | CRC-32 (little endian) of the bytes from the length to the payload's end |
 * | 5 | length, u16 little endian: the payload's plus 17 |
 * | 7 | 8 bytes, 0 when sent (an answer carries the request id back and the glasses' own time) |
 * | 15 | command id, u16 little endian |
 * | 17 | 5 reserved bytes (0) |
 * | 22 | the payload (an answer: a status byte, 0 for done, then its data) |
 */
object AirMcuHeartbeat {
    const val PACKET_BYTES = 64
    const val HEAD = 0xFD

    /** The MCU's HID interface on the XBX A01 and A01+ (the Air's is 4). */
    const val MCU_INTERFACE = 0

    const val CMD_FIRMWARE = 0x26
    const val CMD_SDK_VERSION = 0x31
    const val CMD_HEARTBEAT = 0x1A
    const val SDK_VERSION = "3.1.1"

    /** How often the heartbeat must go out for the IMU to keep streaming. */
    const val INTERVAL_MS = 100L

    /** Each handshake step waits for any MCU answer: up to [ANSWER_ATTEMPTS] reads of [ANSWER_TIMEOUT_MS]. */
    const val ANSWER_TIMEOUT_MS = 250
    const val ANSWER_ATTEMPTS = 8

    /** Two heartbeats are sent and answered before the steady heartbeat starts. */
    const val ANSWERED_HEARTBEATS = 2

    /** This many heartbeats in a row not taken end the heartbeat: the glasses' MCU hung, or they were replugged. */
    const val FAILED_MAX = 5

    private const val LENGTH_OVER_PAYLOAD = 17
    private const val PAYLOAD_AT = 22

    /** Whether glasses with USB [productId] need the handshake and heartbeat: the XBX A01 and A01+. */
    fun required(productId: Int): Boolean =
        productId == AirImuProtocol.PID_XBX_A01 || productId == AirImuProtocol.PID_XBX_A01_PLUS

    /**
     * After a heartbeat the glasses did not take, the [failedInARow]th: why the heartbeat ends, or null to go on. One that
     * failed alone does not end it, as stopping it with the glasses plugged in is what made a tester's A01+ reset its link.
     */
    fun endAfterFailure(attached: Boolean, failedInARow: Int): String? = when {
        !attached -> "the glasses were unplugged"
        failedInARow >= FAILED_MAX -> "the glasses did not take $failedInARow heartbeats in a row"
        else -> null
    }

    /** The handshake, in order: six setup commands, then the SDK version, the gate for the IMU stream. */
    fun handshake(): List<ByteArray> {
        val one = byteArrayOf(1, 0, 0, 0)
        return listOf(
            command(CMD_FIRMWARE),
            command(0x57),
            command(0x12, one),
            command(0x02, one),
            command(0x34),
            command(0x35),
            command(CMD_SDK_VERSION, SDK_VERSION.toByteArray(Charsets.US_ASCII)),
        )
    }

    /** A heartbeat carrying [nowNs], the phone's monotonic clock (the glasses send it back with their own time). */
    fun heartbeat(nowNs: Long): ByteArray = command(CMD_HEARTBEAT, ByteArray(8) { i -> (nowNs ushr (8 * i)).toByte() })

    fun command(id: Int, payload: ByteArray = ByteArray(0)): ByteArray {
        require(payload.size <= PACKET_BYTES - PAYLOAD_AT) { "payload too long: ${payload.size}" }
        val p = ByteArray(PACKET_BYTES)
        p[0] = HEAD.toByte()
        val length = payload.size + LENGTH_OVER_PAYLOAD
        p[5] = length.toByte()
        p[6] = (length ushr 8).toByte()
        p[15] = id.toByte()
        p[16] = (id ushr 8).toByte()
        System.arraycopy(payload, 0, p, PAYLOAD_AT, payload.size)
        val crc = CRC32().apply { update(p, 5, length) }.value
        for (i in 0..3) p[1 + i] = (crc ushr (8 * i)).toByte()
        return p
    }

    /** Whether [packet] is an MCU packet at all: during the handshake any one counts as the answer, as the driver takes it. */
    fun isMcuPacket(packet: ByteArray, size: Int): Boolean = size > 0 && (packet[0].toInt() and 0xFF) == HEAD

    /** The command id of an MCU [packet], or null when it is not one. */
    fun commandOf(packet: ByteArray, size: Int): Int? =
        if (size >= PAYLOAD_AT && isMcuPacket(packet, size)) (packet[15].toInt() and 0xFF) or ((packet[16].toInt() and 0xFF) shl 8) else null

    /** The firmware version in the answer to [CMD_FIRMWARE] (ASCII after the status byte), or null. */
    fun firmwareOf(packet: ByteArray, size: Int): String? {
        if (commandOf(packet, size) != CMD_FIRMWARE) return null
        val end = minOf(size, PACKET_BYTES, PAYLOAD_AT + ((packet[5].toInt() and 0xFF) or ((packet[6].toInt() and 0xFF) shl 8)) - LENGTH_OVER_PAYLOAD)
        if (end <= PAYLOAD_AT + 1) return null
        return String(packet, PAYLOAD_AT + 1, end - PAYLOAD_AT - 1, Charsets.US_ASCII).trimEnd('\u0000').ifEmpty { null }
    }
}
