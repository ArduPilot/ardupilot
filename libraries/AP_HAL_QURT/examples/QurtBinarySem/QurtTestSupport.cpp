/*
  Dependencies normally supplied by a vehicle when starting the QuRT HAL.
 */
#include <AP_HAL/AP_HAL.h>
#include <RC_Channel/RC_Channel.h>
#include <string>

#if AP_RC_CHANNEL_ENABLED
// QuRT starts the RC protocol decoder before setup(). Supply its singleton
// and the matching parameter table, as in the RCProtocolTest example.
class RC_Channels_QurtTest : public RC_Channels {
public:
    RC_Channel obj_channels[NUM_RC_CHANNELS];

    RC_Channel *channel(uint8_t chan) override
    {
        return chan < NUM_RC_CHANNELS ? &obj_channels[chan] : nullptr;
    }

    const RC_Channel *channel(uint8_t chan) const override
    {
        return chan < NUM_RC_CHANNELS ? &obj_channels[chan] : nullptr;
    }

    int8_t flight_mode_channel_number() const override { return 0; }
};

#define RC_CHANNELS_SUBCLASS RC_Channels_QurtTest
#define RC_CHANNEL_SUBCLASS RC_Channel
#include <RC_Channel/RC_Channels_VarInfo.h>

static RC_Channels_QurtTest rc_channels;
#endif

#if defined(_LIBCPP_VERSION) && _LIBCPP_VERSION == 10000
// RCOutput::board_id_to_name uses std::string. The Hexagon SDK declares
// this helper as an extern template, but the SLPI image doesn't export it.
// Instantiate the SDK's implementation here so the test needs no extra .so.
template void std::__basic_string_common<true>::__throw_length_error() const;
#endif
