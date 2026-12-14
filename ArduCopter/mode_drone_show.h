#pragma once

class ModeDroneShow : public ModeGuided {
public:
    ModeDroneShow();
    static const AP_Param::GroupInfo var_info[];
    Number mode_number() const override { return Number::DRONE_SHOW; }
    bool init(bool ignore_checks) override;
    void run() override;
    void exit() override;
    bool in_guided_mode() const override { return false; }
    bool do_user_takeoff_start_m(float takeoff_alt_m) override;
    bool pause() override { return false; }
    bool resume() override { return false; }

protected:
    const char *name() const override { return "Show"; }
    const char *name4() const override { return "SHOW"; }

private:
    struct Playback;
    Playback *playback;
    AP_Int32 origin_lat;
    AP_Int32 origin_lng;
    AP_Float orientation;
    AP_Int32 start_time;
    AP_Int16 start_msec;
    AP_Int8 start_auth;
    void check_scheduled_start();
    void start_landing(ModeReason reason);
    bool update_target(uint32_t elapsed_ms);
};
