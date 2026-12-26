#include "AP_Mission_config.h"

#if AP_MISSION_ENABLED && AP_MISSION_EXTENSIONS_ENABLED
#include "AP_Mission.h"
#include <AP_Math/crc.h>
#include <GCS_MAVLink/GCS.h>

uint32_t AP_Mission_Storage::size_bytes() const
{
    return be->size();
}

// Distances are measured backwards from the end of the selected storage area.
bool AP_Mission_Storage::tail_write(uint32_t distance, const void *data, uint32_t len)
{
    if (distance < len || distance > size_bytes()) {
        return false;
    }
    return be->write(size_bytes() - distance, data, len);
}

bool AP_Mission_Storage::read_extension(uint16_t index, const Record &record, Extension &extension, bool &found) const
{
    found = false;
    uint8_t data[sizeof(Extension)] {};
    uint8_t blocks;
    if (!table.ready()) {
        return false;
    }
    switch (table.find(index, record.bytes, data, blocks)) {
    case AP_Mission_Table::Result::IO_ERROR:
        return false;
    case AP_Mission_Table::Result::ABSENT:
        return true;
    case AP_Mission_Table::Result::FOUND:
        break;
    }
    // The command in the base record selects the layout. Anything else is
    // left alone and ignored.
    extension = {};
    memcpy(&extension, data, sizeof(data));
    found = blocks == extension.required_blocks(record.id()) && extension.valid(record.id());
    return true;
}

void AP_Mission_Storage::load_extensions(uint16_t count)
{
    // a failed load is remembered by the table and retried before it changes
    table.load(4U + count * sizeof(Record));
}

// The last entries go first: that only shortens the table, so nothing is
// moved, and an upload in item order keeps the values it stored first.
bool AP_Mission_Storage::make_room(uint16_t index, uint8_t blocks, uint32_t records_end, uint16_t keep, bool &dropped)
{
    while (!table.fits(index, blocks, records_end)) {
        uint16_t last;
        Record record;
        if (!table.last_item(last) || last <= keep || !read(last, record) ||
            record.needs_extension() || !table.truncate(last)) {
            return false;
        }
        dropped = true;
    }
    return true;
}

bool AP_Mission_Storage::store(uint16_t index, const Record &record, uint16_t count, const Extension *extension, bool &inexact, bool wide, bool replacing_rest)
{
    if (index >= capacity() || (extension != nullptr && !extension->valid(record.id()))) {
        return false;
    }
    // the marker is written once the record is certain to fit
    const auto write_record = [&]() { return (!wide || mark_wide()) && write(index, record); };
    if (index == 0) {
        return write_record();
    }
    const uint16_t new_count = count + unsigned(index == count);
    const uint32_t end = 4U + new_count * sizeof(Record);
    if (table.unreadable() && !table.load(4U + count * sizeof(Record))) {
        // the entries of other items may be there: change nothing
        return false;
    }
    uint8_t blocks = extension ? extension->required_blocks(record.id()) : 0;
    bool room = blocks == 0;
    if (!room) {
        // The later items lose nothing here, they are replaced next. A
        // single item does not take the space of the others.
        bool replaced = false;
        room = make_room(index, blocks, end, replacing_rest ? index : UINT16_MAX, replaced);
    }
    if (!room) {
        if (record.needs_extension()) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Mission: no space for extension");
            return false;
        }
        inexact = true;
        extension = nullptr;
        blocks = 0;
    }
    if (blocks == 0 && !make_room(index, 0, end, 0, inexact)) {
        return false;
    }
    // An entry belongs to the record it was written for, so the record
    // goes first and a failure leaves the item at its base value.
    if (!write_record()) {
        return false;
    }
    if (extension == nullptr) {
        // an unchanged record must not find the entry of its old version
        return table.remove(index);
    }
    return table.set(index, record.bytes, reinterpret_cast<const uint8_t *>(extension), blocks, end);
}

void AP_Mission_Storage::truncate(uint16_t count)
{
    // Entries left behind are ignored: no record matches them.
    table.truncate(count);
}
#endif // AP_MISSION_ENABLED && AP_MISSION_EXTENSIONS_ENABLED
