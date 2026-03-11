#include "main.h"

#include <receiver_atom_joystick.h>
#include <receiver_crsf.h>
#include <receiver_virtual.h>
#if defined(LIBRARY_RECEIVER_USE_ESPNOW)
#include <WiFi.h>
#endif


ReceiverBase& Main::create_receiver()
{
#if defined(LIBRARY_RECEIVER_USE_ESPNOW)
    // Set WiFi to station mode
    WiFi.mode(WIFI_STA);
    // Disconnect from Access Point if it was previously connected
    WiFi.disconnect();
    // get my MAC address
    std::array<uint8_t, ESP_NOW_ETH_ALEN> myMacAddress {};
#if defined(FRAMEWORK_ARDUINO_ESP32_V2)
    WiFi.macAddress(&myMacAddress[0]);
#else
    Network.macAddress(&myMacAddress[0]);
#endif

    // Statically allocate and setup the receiver.
#if !defined(RECEIVER_CHANNEL)
    static constexpr uint8_t RECEIVER_CHANNEL {3};
#endif
    static ReceiverAtomJoystick receiver(&myMacAddress[0], RECEIVER_CHANNEL);
    const esp_err_t espErr = receiver.init();
    //delay(400); // delay to allow serial port to initialize before first print
    Serial.print("\r\n\r\n**** ESP-NOW Ready:");
    Serial.println(espErr);
    Serial.println();
    assert(espErr == ESP_OK && "Unable to setup receiver.");
#else
#if defined(USE_RECEIVER_CRSF)
    static SerialPort serialPort(SerialPort::RECEIVER_PINS, RECEIVER_UART_INDEX, ReceiverCrsf::BAUD_RATE, ReceiverCrsf::DATA_BITS, ReceiverCrsf::STOP_BITS, ReceiverCrsf::PARITY);
    static ReceiverCrsf receiver(serialPort);
#else
    static ReceiverVirtual receiver;
#endif
#endif // LIBRARY_RECEIVER_USE_ESPNOW

    return receiver;
}
