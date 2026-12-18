package com.hayeco.flipspaces.core.spatial

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.zip.CRC32

/**
 * Unreleased (XBX A01+ on a Beam Pro, 18 Dec 2026): the MCU handshake and heartbeat that open the A01's IMU stream
 * ([AirMcuHeartbeat]). The expected bytes are the ones a probe app sent to the glasses, which answered every one and
 * then streamed.
 */
class AirMcuHeartbeatTest {
    private fun hex(s: String): ByteArray = s.split(' ').filter { it.isNotEmpty() }.map { it.toInt(16).toByte() }.toByteArray()
    private fun u16(p: ByteArray, at: Int) = (p[at].toInt() and 0xFF) or ((p[at + 1].toInt() and 0xFF) shl 8)
    private fun u32(p: ByteArray, at: Int) = u16(p, at).toLong() or (u16(p, at + 2).toLong() shl 16)

    /** [prefix] then zeros to 64 bytes, as the probe logged its packets (trailing zeros left out). */
    private fun packet(prefix: String) = hex(prefix).copyOf(64)

    @Test
    fun onlyTheXbxA01AndA01PlusNeedIt() {
        assertTrue(AirMcuHeartbeat.required(0x0440))
        assertTrue(AirMcuHeartbeat.required(0x0442))
        assertFalse(AirMcuHeartbeat.required(AirImuProtocol.PID_AIR_2))
        assertFalse(AirMcuHeartbeat.required(AirImuProtocol.PID_AIR_2_ULTRA))
        assertEquals(0, AirMcuHeartbeat.MCU_INTERFACE)
    }

    @Test
    fun theHandshakeIsTheBytesTheGlassesAnswered() {
        val sent = AirMcuHeartbeat.handshake()
        assertEquals(7, sent.size)
        assertArrayEquals(packet("fd 25 af 75 f5 11 00 00 00 00 00 00 00 00 00 26"), sent[0])
        assertArrayEquals(packet("fd ba 74 6a bf 11 00 00 00 00 00 00 00 00 00 57"), sent[1])
        assertArrayEquals(packet("fd 2d 4a e5 c9 15 00 00 00 00 00 00 00 00 00 12 00 00 00 00 00 00 01"), sent[2])
        assertArrayEquals(packet("fd e6 8e 13 67 15 00 00 00 00 00 00 00 00 00 02 00 00 00 00 00 00 01"), sent[3])
        assertArrayEquals(packet("fd c2 22 34 05 11 00 00 00 00 00 00 00 00 00 34"), sent[4])
        assertArrayEquals(packet("fd 76 29 43 a3 11 00 00 00 00 00 00 00 00 00 35"), sent[5])
        // The SDK version "3.1.1", the gate the driver names.
        assertArrayEquals(packet("fd a0 47 bf 25 16 00 00 00 00 00 00 00 00 00 31 00 00 00 00 00 00 33 2e 31 2e 31"), sent[6])
    }

    @Test
    fun aHeartbeatCarriesThePhonesClockLittleEndian() {
        // The first heartbeat the probe sent: 0x01fe5a0a9050 ns of the phone's monotonic clock.
        assertArrayEquals(
            packet("fd 54 b2 98 15 19 00 00 00 00 00 00 00 00 00 1a 00 00 00 00 00 00 50 90 0a 5a fe 01"),
            AirMcuHeartbeat.heartbeat(0x01fe5a0a9050L),
        )
        val p = AirMcuHeartbeat.heartbeat(123_456_789L)
        assertEquals(8 + 17, u16(p, 5))
        assertEquals(AirMcuHeartbeat.CMD_HEARTBEAT, u16(p, 15))
        assertEquals(CRC32().apply { update(p, 5, 25) }.value, u32(p, 1))
    }

    @Test
    fun theHeartbeatOutlivesAFailedWriteButNotTheGlasses() {
        assertNull(AirMcuHeartbeat.endAfterFailure(attached = true, failedInARow = 1))
        assertNull(AirMcuHeartbeat.endAfterFailure(attached = true, failedInARow = AirMcuHeartbeat.FAILED_MAX - 1))
        assertEquals("the glasses did not take 5 heartbeats in a row", AirMcuHeartbeat.endAfterFailure(attached = true, failedInARow = 5))
        assertEquals("the glasses were unplugged", AirMcuHeartbeat.endAfterFailure(attached = false, failedInARow = 1))
    }

    @Test
    fun theFirmwareAnswerIsReadAndAnyMcuPacketCountsAsAnAnswer() {
        val answer = hex(
            "fd af c3 b2 e8 26 00 00 00 00 00 d4 fe b8 0a 26 00 00 00 00 00 00 00 31 39 2e 31 2e 30 31 2e 31 " +
                "32 35 5f 32 30 32 36 30 36 32 34 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00",
        )
        assertTrue(AirMcuHeartbeat.isMcuPacket(answer, answer.size))
        assertEquals(0x26, AirMcuHeartbeat.commandOf(answer, answer.size))
        assertEquals("19.1.01.125_20260624", AirMcuHeartbeat.firmwareOf(answer, answer.size))

        // An IMU report is not an MCU answer.
        val report = hex("01 02 78 07 10 bf 92 19 2a 00 00 00 40 1f 00 00").copyOf(64)
        assertFalse(AirMcuHeartbeat.isMcuPacket(report, report.size))
        assertNull(AirMcuHeartbeat.commandOf(report, report.size))
        assertNull(AirMcuHeartbeat.firmwareOf(AirMcuHeartbeat.heartbeat(1L), 64))
    }

    @Test
    fun anA01PlusReportParsesAsAnAirReport() {
        // A report the A01+ sent once the handshake had opened its stream.
        val p = hex(
            "01 02 78 07 10 bf 92 19 2a 00 00 00 40 1f 00 00 00 01 70 02 00 20 fd ff b0 00 00 40 00 00 00 00 " +
                "01 a0 0c 00 40 f2 03 60 89 00 00 80 00 04 00 00 e1 7e 8d 80 de 7f 70 20 3d 00 00 00 00 00 00 00",
        )
        val r = AirImuProtocol.parse(p)!!
        assertEquals(0x2a1992bf10L, r.timestampNs)
        // Sensor accel 0.012, 0.986, 0.134 g; head axes (x right, y up, z back) take sensor -x, z, y.
        assertEquals(-0.012f * AirImuProtocol.G, r.accel.x, 0.01f)
        assertEquals(0.134f * AirImuProtocol.G, r.accel.y, 0.01f)
        assertEquals(0.986f * AirImuProtocol.G, r.accel.z, 0.01f)
    }
}
