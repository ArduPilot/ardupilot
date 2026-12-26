#pragma once

#include "AP_Mission_config.h"

#if AP_MISSION_ENABLED

#include <AP_Common/Location.h>
#include <GCS_MAVLink/GCS_MAVLink.h>

/*
  What a mission contains, so that callers do not scan every command.

  The index is built a few commands at a time by update() and kept
  current by replace() when a single command is written. Anything that
  cannot be answered yet is PENDING, and an unreadable command is
  retried and then reported as FAILED. A partial answer is never
  returned as a complete one.
 */
class AP_Mission_Index {
public:
    // one command as the index sees it
    struct Item {
        uint16_t id;
        bool takeoff;           // a takeoff type command
        bool has_location;
        Location loc;
    };

    class Reader {
    public:
        // false if the command could not be read
        virtual bool read(uint16_t index, Item &item) const = 0;
    };

    enum class Result : uint8_t {
        NOT_FOUND,
        FOUND,
        PENDING,    // still being indexed
        FAILED,     // cannot be answered, see failure()
    };

    enum class Failure : uint8_t {
        NONE,
        UNREADABLE_ITEM,
        TOO_MANY_LAND_STARTS,
        TOO_MANY_RETURN_PATHS,
    };

    // positions of the commands of one kind, in ascending order
    struct List {
        uint16_t item[AP_MISSION_INDEX_LIST_MAX];
        uint8_t count;
        bool overflow;      // more than fit, so the list is incomplete
    };

    // forget everything and start again
    void reset() { *this = AP_Mission_Index{}; }

    // index up to max_items more commands. Returns the number indexed
    uint16_t update(const Reader &reader, uint16_t total, uint32_t now_ms, uint16_t max_items);

    // command `index` was replaced. Items not yet indexed are ignored
    void replace(const Reader &reader, uint16_t index, const Item &old_item, const Item &new_item);

    // true if every command below total has been indexed
    bool complete(uint16_t total) const { return total <= 1 || _done >= total - 1U; }

    // number of the first command that is not indexed yet
    uint16_t next() const { return _done + 1U; }

    Failure failure(uint16_t &item) const;

    Result find(MAV_CMD command, uint16_t total) const;
    Result zero_alt_takeoff(uint16_t total) const { return found_or_absent(_zero_alt_takeoff, total); }
    Result terrain_alt(uint16_t total) const { return found_or_absent(_terrain_alt, total); }

    // length of the shortest waypoint to landing leg
    Result shortest_land_leg(uint16_t total, float &leg_m) const;

    const List &land_starts() const { return _land_starts; }
    const List &return_paths() const { return _return_paths; }

private:
    // number of tracked commands, see the table in the source
    static constexpr uint8_t NUM_TRACKED = 7;

    uint16_t _done;     // commands 1 to _done are indexed
    uint16_t _id_count[NUM_TRACKED];
    uint16_t _zero_alt_takeoff;
    uint16_t _terrain_alt;
    List _land_starts;
    List _return_paths;
    uint16_t _leg_item;     // landing command that ends the shortest leg
    float _leg_m;
    bool _leg_valid;

    // read failures of command next()
    uint8_t _retries;
    uint32_t _retry_ms;

    Result found_or_absent(uint16_t count, uint16_t total) const;
    Result absent(uint16_t total) const;

    bool add(const Reader &reader, uint16_t index, const Item &item);
    bool remove(uint16_t index, const Item &item);
    bool leg_length(const Reader &reader, uint16_t index, const Item &item, float &leg_m, bool &have_leg) const;
    void note_leg(uint16_t index, float leg_m);
    static bool is_land_leg(uint16_t id);
    static void list_add(List &list, uint16_t index);
    static bool list_remove(List &list, uint16_t index);
};

#endif  // AP_MISSION_ENABLED
