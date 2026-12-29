#include "AP_Mission_Index.h"

#if AP_MISSION_ENABLED && AP_MISSION_INDEX_ENABLED

// commands counted by find(); the order matches _id_count
static const MAV_CMD tracked_ids[] = {
    MAV_CMD_NAV_LAND,
    MAV_CMD_NAV_VTOL_LAND,
    MAV_CMD_DO_LAND_START,
    MAV_CMD_NAV_TAKEOFF,
    MAV_CMD_NAV_VTOL_TAKEOFF,
    MAV_CMD_NAV_RETURN_TO_LAUNCH,
    MAV_CMD_DO_RETURN_PATH_START,
};

// failed reads of one command before the failure is reported, and the
// delay between attempts before and after that
static const uint8_t RETRIES_BEFORE_FAILURE = 3;
static const uint32_t RETRY_MS = 1000;
static const uint32_t FAILED_RETRY_MS = 5000;

bool AP_Mission_Index::is_land_leg(uint16_t id)
{
    return id == MAV_CMD_NAV_LAND || id == MAV_CMD_NAV_VTOL_LAND || id == MAV_CMD_NAV_PAYLOAD_PLACE;
}

void AP_Mission_Index::list_add(List &list, uint16_t index)
{
    if (list.count == ARRAY_SIZE(list.item)) {
        list.overflow = true;
        return;
    }
    // keep mission order, so equally distant markers are chosen in the same way
    uint8_t pos = list.count;
    while (pos > 0 && list.item[pos - 1] > index) {
        list.item[pos] = list.item[pos - 1];
        pos--;
    }
    list.item[pos] = index;
    list.count++;
}

// false if the removal cannot be followed and the index must be rebuilt
bool AP_Mission_Index::list_remove(List &list, uint16_t index)
{
    for (uint8_t pos = 0; pos < list.count; pos++) {
        if (list.item[pos] == index) {
            memmove(&list.item[pos], &list.item[pos + 1], (list.count - pos - 1) * sizeof(list.item[0]));
            list.count--;
            return !list.overflow;
        }
    }
    // not listed: fine unless it was left out for lack of room
    return !list.overflow;
}

// length of the leg ending at a landing command. have_leg is false if
// it has no waypoint before it. False if the waypoint could not be read
bool AP_Mission_Index::leg_length(const Reader &reader, uint16_t index, const Item &item, float &leg_m, bool &have_leg) const
{
    have_leg = false;
    if (index < 2) {
        return true;
    }
    Item prev {};
    if (!reader.read(index - 1, prev)) {
        return false;
    }
    if (prev.id == MAV_CMD_NAV_WAYPOINT && prev.has_location && item.has_location) {
        leg_m = item.loc.get_distance(prev.loc);
        have_leg = true;
    }
    return true;
}

void AP_Mission_Index::note_leg(uint16_t index, float leg_m)
{
    if (!_leg_valid || leg_m < _leg_m) {
        _leg_m = leg_m;
        _leg_item = index;
        _leg_valid = true;
    }
}

// false if the command could not be added
bool AP_Mission_Index::add(const Reader &reader, uint16_t index, const Item &item)
{
    float leg_m = 0;
    bool have_leg = false;
    if (is_land_leg(item.id) && !leg_length(reader, index, item, leg_m, have_leg)) {
        return false;
    }
    for (uint8_t i = 0; i < ARRAY_SIZE(tracked_ids); i++) {
        if (item.id == tracked_ids[i]) {
            _id_count[i]++;
        }
    }
    if (item.takeoff && item.has_location && item.loc.alt == 0) {
        _zero_alt_takeoff++;
    }
    if (item.has_location && item.loc.terrain_alt) {
        _terrain_alt++;
    }
    if (item.id == MAV_CMD_DO_LAND_START) {
        list_add(_land_starts, index);
    } else if (item.id == MAV_CMD_DO_RETURN_PATH_START) {
        list_add(_return_paths, index);
    }
    if (have_leg) {
        note_leg(index, leg_m);
    }
    return true;
}

// false if the index must be rebuilt
bool AP_Mission_Index::remove(uint16_t index, const Item &item)
{
    bool ok = true;
    for (uint8_t i = 0; i < ARRAY_SIZE(tracked_ids); i++) {
        if (item.id == tracked_ids[i]) {
            if (_id_count[i] == 0) {
                ok = false;
            } else {
                _id_count[i]--;
            }
        }
    }
    if (item.takeoff && item.has_location && item.loc.alt == 0) {
        if (_zero_alt_takeoff == 0) {
            ok = false;
        } else {
            _zero_alt_takeoff--;
        }
    }
    if (item.has_location && item.loc.terrain_alt) {
        if (_terrain_alt == 0) {
            ok = false;
        } else {
            _terrain_alt--;
        }
    }
    if (item.id == MAV_CMD_DO_LAND_START) {
        ok = list_remove(_land_starts, index) && ok;
    } else if (item.id == MAV_CMD_DO_RETURN_PATH_START) {
        ok = list_remove(_return_paths, index) && ok;
    }
    // the minimum may have been this leg, and the next one is not known
    if (_leg_valid && _leg_item == index) {
        ok = false;
    }
    return ok;
}

uint16_t AP_Mission_Index::update(const Reader &reader, uint16_t total, uint32_t now_ms, uint16_t max_items)
{
    if (_retries > 0 && int32_t(now_ms - _retry_ms) < 0) {
        return 0;
    }
    uint16_t n = 0;
    while (n < max_items && !complete(total)) {
        const uint16_t index = next();
        Item item {};
        if (!reader.read(index, item) || !add(reader, index, item)) {
            // try this command again later rather than count it as absent
            if (_retries < UINT8_MAX) {
                _retries++;
            }
            _retry_ms = now_ms + (_retries >= RETRIES_BEFORE_FAILURE ? FAILED_RETRY_MS : RETRY_MS);
            return n;
        }
        _retries = 0;
        _done++;
        n++;
    }
    return n;
}

void AP_Mission_Index::replace(const Reader &reader, uint16_t index, const Item &old_item, const Item &new_item)
{
    if (index < 1 || index > _done) {
        // not indexed yet, update() will read the new command
        return;
    }
    if (!remove(index, old_item) || !add(reader, index, new_item)) {
        reset();
        return;
    }
    // a landing command after this one has its leg changed
    if (index + 1U > _done) {
        return;
    }
    Item next_item {};
    if (!reader.read(index + 1, next_item)) {
        reset();
        return;
    }
    if (!is_land_leg(next_item.id)) {
        return;
    }
    float leg_m = 0;
    bool have_leg = false;
    if ((_leg_valid && _leg_item == index + 1U) ||
        !leg_length(reader, index + 1, next_item, leg_m, have_leg)) {
        // the minimum may have grown
        reset();
        return;
    }
    if (have_leg) {
        note_leg(index + 1, leg_m);
    }
}

AP_Mission_Index::Failure AP_Mission_Index::failure(uint16_t &item) const
{
    if (_retries >= RETRIES_BEFORE_FAILURE) {
        item = next();
        return Failure::UNREADABLE_ITEM;
    }
    return Failure::NONE;
}

// the answer for a command that has not been found
AP_Mission_Index::Result AP_Mission_Index::absent(uint16_t total) const
{
    if (complete(total)) {
        return Result::NOT_FOUND;
    }
    return _retries >= RETRIES_BEFORE_FAILURE ? Result::FAILED : Result::PENDING;
}

AP_Mission_Index::Result AP_Mission_Index::found_or_absent(uint16_t count, uint16_t total) const
{
    return count > 0 ? Result::FOUND : absent(total);
}

AP_Mission_Index::Result AP_Mission_Index::find(MAV_CMD command, uint16_t total) const
{
    for (uint8_t i = 0; i < ARRAY_SIZE(tracked_ids); i++) {
        if (command == tracked_ids[i]) {
            return found_or_absent(_id_count[i], total);
        }
    }
    // not a command the index follows
    return Result::FAILED;
}

AP_Mission_Index::Result AP_Mission_Index::shortest_land_leg(uint16_t total, float &leg_m) const
{
    // a shorter leg may be among the commands not indexed yet
    if (!complete(total)) {
        return absent(total);
    }
    if (_leg_valid) {
        leg_m = _leg_m;
        return Result::FOUND;
    }
    return Result::NOT_FOUND;
}

#endif  // AP_MISSION_ENABLED && AP_MISSION_INDEX_ENABLED
