package com.hayeco.flipspaces.core.hands

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class HeadUsbAskTest {
    private val glasses = "/dev/bus/usb/002/002"

    @Test fun waitsForThePlugInToSettle() {
        val ask = HeadUsbAsk()
        assertFalse(ask.due(glasses, true, 1_000))
        assertFalse(ask.due(glasses, true, 3_900))
        assertTrue(ask.due(glasses, false, 4_000))
    }

    @Test fun asksAgainOnceThePromptIsGone() {
        val ask = HeadUsbAsk()
        ask.due(glasses, true, 0)
        assertTrue(ask.due(glasses, true, 3_000))
        assertFalse("just asked", ask.due(glasses, true, 4_000))
        assertFalse("the prompt is up over the trackpad", ask.due(glasses, false, 60_000))
        assertTrue(ask.due(glasses, true, 61_000))
    }

    @Test fun stopsAfterThreeAsks() {
        val ask = HeadUsbAsk()
        val asked = (0L..120_000L step 1_000).count { ask.due(glasses, true, it) }
        assertEquals(HeadUsbAsk.MAX_ASKS, asked)
    }

    @Test fun aReplugUnderTheSameNameStartsOver() {
        val ask = HeadUsbAsk()
        (0L..60_000L step 1_000).forEach { ask.due(glasses, true, it) }
        ask.unplugged()
        assertFalse(ask.due(glasses, true, 70_000))
        assertTrue(ask.due(glasses, true, 73_000))
    }
}
