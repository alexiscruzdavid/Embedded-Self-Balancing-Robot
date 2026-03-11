#include "main.h"

#include <backchannel_sbr.h>
#if defined(LIBRARY_RECEIVER_USE_ESPNOW)
#include <backchannel_transceiver_espnow.h>
#endif
#include <receiver_atom_joystick.h>


#if defined(BACKCHANNEL_MAC_ADDRESS) && defined(LIBRARY_RECEIVER_USE_ESPNOW)
BackchannelBase& Main::create_backchannel(ReceiverBase& receiver)
{
    // statically allocate an MSP object
    // static MSP_ProtoFlight mspProtoFlightBackchannel(features, ahrs, flightController, cockpit, receiver);
    // Statically allocate the backchannel.
    static constexpr uint8_t backchannelMacAddress[ESP_NOW_ETH_ALEN] BACKCHANNEL_MAC_ADDRESS;
    auto& receiverAtomJoy_stick = static_cast<ReceiverAtomJoystick&>(receiver); // NOLINT(cppcoreguidelines-pro-type-static-cast-downcast)
    static BackchannelTransceiverEspnow backchannelTransceiverEspnow(receiverAtomJoy_stick.get_espnow_transceiver(), &backchannelMacAddress[0]);

    const ReceiverBase::EUI_48_t myEUI = receiver.get_my_eui();
    const std::array<uint8_t, 6> myMacAddress = {
        myEUI.octets[0], myEUI.octets[1], myEUI.octets[2], myEUI.octets[3], myEUI.octets[4], myEUI.octets[5]
    };
    // Statically allocate the backchannel.
    static BackchannelSBR backchannel(backchannelTransceiverEspnow, &backchannelMacAddress[0], &myMacAddress[0]);

    return backchannel;
}
#endif
