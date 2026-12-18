package com.hayeco.flipspaces.core.hands

/**
 * Unreleased (XBX A01+ on a Beam Pro): when head tracking asks Android for USB access to XREAL Air family glasses. It
 * asked once, the moment they were plugged in. On a Beam Pro the trackpad came in front 30 to 40 ms later and covered
 * that prompt, or XREAL's own app, opened by the same plug-in, sent the phone home and closed it; either way nobody saw
 * it, and the head was not followed until the next plug-in. Now it waits for the plug-in to settle, and asks again when
 * the trackpad is in front without access given: the prompt comes up over the trackpad, so it is then closed or under it.
 * At most [MAX_ASKS] times a plug-in, so a "no" is taken in the end.
 *
 * Times are on one clock (uptime), milliseconds. One thread.
 */
class HeadUsbAsk {
    private var device: String? = null
    private var seenAtMs = 0L
    private var askedAtMs = 0L

    /** How often it has asked since the plug-in. */
    var asks = 0
        private set

    /** Whether to ask now for [deviceName], which is plugged in without access. Counts the ask when it says yes. */
    fun due(deviceName: String, trackpadInFront: Boolean, nowMs: Long): Boolean {
        if (deviceName != device) {
            device = deviceName
            seenAtMs = nowMs
            asks = 0
        }
        val due = when {
            asks >= MAX_ASKS -> false
            asks == 0 -> nowMs - seenAtMs >= SETTLE_MS
            else -> trackpadInFront && nowMs - askedAtMs >= AGAIN_MS
        }
        if (due) {
            asks++
            askedAtMs = nowMs
        }
        return due
    }

    /** The glasses left USB: the next plug-in starts over, even under the same device name. */
    fun unplugged() {
        device = null
    }

    companion object {
        /** XREAL's app was done opening and closing 1.2 s after the plug-in. */
        const val SETTLE_MS = 3_000L

        /** Long enough for a prompt just asked for to come up over the trackpad. */
        const val AGAIN_MS = 4_000L

        const val MAX_ASKS = 3
    }
}
