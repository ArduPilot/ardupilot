#pragma once

#include "MissionItemProtocol.h"
#include <AP_Mission/AP_Mission_config.h>

class MissionItemProtocol_Waypoints : public MissionItemProtocol {
public:
    MissionItemProtocol_Waypoints(class AP_Mission &_mission) :
        mission(_mission) {}

    // mission_type returns the MAV_MISSION mavlink enumeration value
    // which this module is responsible for handling
    MAV_MISSION_TYPE mission_type() const override {
        return MAV_MISSION_TYPE_MISSION;
    }

    // complete() is called by the base class after all waypoints have
    // been received.  _link is the link which the last item was
    // transfered on.
    MAV_MISSION_RESULT complete(const GCS_MAVLINK &_link) override;
#if AP_MISSION_ATOMIC_UPLOAD
    bool complete_pending() const override;
    MAV_MISSION_RESULT complete_poll() override;
#endif // AP_MISSION_ATOMIC_UPLOAD
    // timeout() is called by the base class in the case that the GCS
    // does not transfer all waypoints to the vehicle.
    void timeout() override;
    // truncate() is called to set the absolute number of items.  It
    // must be less than or equal to the current number of items (you
    // can't truncate-to a longer list)
    void truncate(const mavlink_mission_count_t &packet) override;

protected:

    // clear_all_items() is called to clear all items on the vehicle
    bool clear_all_items() override WARN_IF_UNUSED;

    // next_item_ap_message_id returns an item from the ap_message
    // enumeration which (when acted upon by the GCS class) will send
    // a mavlink message to the GCS requesting it upload the next
    // required waypoint.
    ap_message next_item_ap_message_id() const override {
        return MSG_NEXT_MISSION_REQUEST_WAYPOINTS;
    }

private:
    AP_Mission &mission;
#if AP_MISSION_ATOMIC_UPLOAD
    MAV_MISSION_RESULT allocate_receive_resources(uint16_t count) override;
    MAV_MISSION_RESULT allocate_update_resources() override;
    void free_upload_resources() override;
#endif

    // append_item() is called by the base class to add the supplied
    // item to the end of the list of stored items.
    MAV_MISSION_RESULT append_item(const mavlink_mission_item_int_t &) override WARN_IF_UNUSED;

    // support for GCS getting waypoints etc from us:
    MAV_MISSION_RESULT get_item(uint16_t seq, mavlink_mission_item_int_t &ret_packet) override WARN_IF_UNUSED;

    // item_count() returns the number of stored items
    uint16_t item_count() const override;

    // item_count() returns the maximum number of items which could be
    // stored on-board
    uint16_t max_items() const override;

    // replace_item() replaces an item in the stored list
    MAV_MISSION_RESULT replace_item(const mavlink_mission_item_int_t &) override WARN_IF_UNUSED;

};

