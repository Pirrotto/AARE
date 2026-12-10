package net.prototux.aare.service

import android.content.pm.ServiceInfo.FOREGROUND_SERVICE_TYPE_CONNECTED_DEVICE as DEVICE
import android.content.pm.ServiceInfo.FOREGROUND_SERVICE_TYPE_LOCATION as LOCATION
import android.content.pm.ServiceInfo.FOREGROUND_SERVICE_TYPE_MICROPHONE as MICROPHONE
import org.junit.Assert.assertEquals
import org.junit.Test

/** The foreground types the location bridge asks for, best first. */
class BridgeTypesTest {
    @Test fun addsTheMicrophoneWithAFallback() {
        assertEquals(listOf(LOCATION or MICROPHONE, LOCATION, DEVICE), bridgeTypes(34, location = true, microphone = true))
    }

    @Test fun unchangedWithoutTheMicrophone() {
        assertEquals(listOf(LOCATION, DEVICE), bridgeTypes(34, location = true, microphone = false))
        assertEquals(listOf(LOCATION, DEVICE), bridgeTypes(29, location = true, microphone = true))
    }

    @Test fun neverTheMicrophoneWithoutADrive() {
        assertEquals(listOf(DEVICE), bridgeTypes(34, location = false, microphone = true))
    }
}
