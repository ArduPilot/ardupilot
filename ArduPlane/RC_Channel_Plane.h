#pragma once

#include <RC_Channel/RC_Channel.h>

class RC_Channel_Plane : public RC_Channel
{

public:

protected:

    // called when the mode switch changes position:
    void mode_switch_changed(modeswitch_pos_t new_pos) override;

};

class RC_Channels_Plane : public RC_Channels
{
public:

    RC_Channel_Plane obj_channels[NUM_RC_CHANNELS];
    RC_Channel_Plane *channel(const uint8_t chan) override {
        if (chan >= ARRAY_SIZE(obj_channels)) {
            return nullptr;
        }
        return &obj_channels[chan];
    }
    const RC_Channel_Plane *channel(const uint8_t chan) const override{
        if (chan >= ARRAY_SIZE(obj_channels)) {
            return nullptr;
        }
        return &obj_channels[chan];
    }

    bool in_rc_failsafe() const override;
    bool has_valid_input() const override;

    RC_Channel *get_arming_channel(void) const override;

    void read_mode_switch() override;

protected:

    // note that these callbacks are not presently used on Plane:
    int8_t flight_mode_channel_number() const override;

};
