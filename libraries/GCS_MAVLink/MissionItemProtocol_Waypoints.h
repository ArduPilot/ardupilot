#pragma once

#include "MissionItemProtocol.h"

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

    // true from a MISSION_COUNT until the first item of that upload,
    // other than home, arrives; the old mission is kept until then
    bool truncate_pending;

    // the number of stored items a DO_JUMP being uploaded can target,
    // besides the items of this upload
    uint16_t jump_target_count() const;

    // called with the sequence number of each uploaded item before
    // writing it, to make way for a new mission
    void truncate_for_item(uint16_t seq);

    // a partial upload doesn't remove any items
    MAV_MISSION_RESULT allocate_update_resources() override WARN_IF_UNUSED {
        truncate_pending = false;
        return MAV_MISSION_ACCEPTED;
    }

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

