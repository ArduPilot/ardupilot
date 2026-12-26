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

bool AP_Mission_Storage::read_extension(uint16_t index, const Record &record, Extension &extension, bool &found, uint32_t &altitude_bits) const
{
    found = false;
    if (blocked()) {
        return false;
    }
    uint8_t data[sizeof(Extension)] {};
    uint8_t blocks;
    switch (table.find(index, record.bytes, data, blocks, &altitude_bits)) {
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
    found = blocks == extension.required_blocks(record.id()) && extension.valid(record.id(), EXTENSION_VERSION);
    return true;
}

void AP_Mission_Storage::load_extensions(uint16_t count)
{
    if (blocked()) {
        return;
    }
    // a failed load is remembered by the table and retried before it changes
    table.load(4U + count * sizeof(Record));
}

bool AP_Mission_Storage::store(uint16_t index, const Record &record, uint16_t count, const Extension *extension, uint32_t altitude_bits)
{
    if (extension != nullptr && !extension->valid(record.id(), EXTENSION_VERSION)) {
        return false;
    }
    if (blocked()) {
        return false;
    }
    if (index == 0) {
        return write(index, record);
    }
    const uint16_t new_count = count + unsigned(index == count);
    const uint32_t end = 4U + new_count * sizeof(Record);
    if (table.unreadable() && !table.load(4U + count * sizeof(Record))) {
        // the entries of other items may be there: change nothing
        return false;
    }
    if (table.entries() == 0 && extension == nullptr && !altitude_bits) {
        return write(index, record);
    }
    const uint8_t blocks = extension ? extension->required_blocks(record.id()) : 0;
    if (!table.fits(index, blocks + unsigned(altitude_bits != 0), end)) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Mission: no space for extension");
        return false;
    }
    // An entry belongs to the record it was written for, so the record
    // goes first and a failure leaves the item at its base value.
    if (!write(index, record)) {
        return false;
    }
    if (extension == nullptr && !altitude_bits) {
        return table.remove(index);
    }
    return table.set(index, record.bytes, reinterpret_cast<const uint8_t *>(extension), blocks, end, altitude_bits);
}

void AP_Mission_Storage::truncate(uint16_t count)
{
    // Entries left behind are ignored: no record matches them.
    if (!blocked()) {
        table.truncate(count);
    }
}
#endif // AP_MISSION_ENABLED && AP_MISSION_EXTENSIONS_ENABLED
