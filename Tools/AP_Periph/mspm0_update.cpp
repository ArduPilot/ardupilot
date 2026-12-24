// SPDX-License-Identifier: GPL-3.0-or-later

#include "AP_Periph.h"

#if CONFIG_HAL_BOARD == HAL_BOARD_MSPM0

#include <AP_HAL_ChibiOS/MSPM0/ImageUpdate.h>
#include <dronecan_msgs.h>

extern const AP_HAL::HAL &hal;

namespace {

struct FirmwareUpdate {
    uavcan_protocol_file_Path path;
    MSPM0_ImageHeader header;
    uint32_t file_offset;
    uint32_t next_request_ms;
    uint8_t server;
    uint8_t expected_tid;
    uint8_t attempts;
    bool pending;
    bool clear_manifest;
    bool ready_to_reset;
};

FirmwareUpdate fw_update;
uint8_t transfer_ids[128];

void fail_update()
{
    fw_update.server = 0;
    fw_update.pending = false;
    can_printf("MSPM0 firmware update failed");
}

}

bool AP_Periph_FW::mspm0_update_in_progress() const
{
    return fw_update.server != 0 && !hal.util->get_soft_armed();
}

bool AP_Periph_FW::mspm0_accept_update_response(uint8_t source) const
{
    return fw_update.server != 0 && fw_update.server == source && fw_update.pending;
}

void AP_Periph_FW::mspm0_begin_firmware_update(CanardInstance *instance, CanardRxTransfer *transfer)
{
    uavcan_protocol_file_BeginFirmwareUpdateRequest request {};
    if (uavcan_protocol_file_BeginFirmwareUpdateRequest_decode(transfer, &request)) {
        return;
    }

    uavcan_protocol_file_BeginFirmwareUpdateResponse response {};
    const uint8_t server = request.source_node_id == 0 ? transfer->source_node_id : request.source_node_id;
    if (fw_update.server != 0) {
        response.error = UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_IN_PROGRESS;
    } else if (hal.util->get_soft_armed() || server == 0 || server >= sizeof(transfer_ids) ||
               server == canardGetLocalNodeID(instance) || request.image_file_remote_path.path.len == 0) {
        response.error = UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_INVALID_MODE;
    } else {
        response.error = UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_OK;
    }

    uint8_t buffer[UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_MAX_SIZE];
    const uint16_t size = uavcan_protocol_file_BeginFirmwareUpdateResponse_encode(&response, buffer, true);
    if (!canard_respond(instance, transfer, UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_SIGNATURE,
                        UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_ID, buffer, size) ||
        response.error != UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_OK) {
        return;
    }

    fw_update = {};
    fw_update.path = request.image_file_remote_path;
    fw_update.server = server;
    fw_update.clear_manifest = true;
    fw_update.next_request_ms = AP_HAL::millis() + 100U;
}

void AP_Periph_FW::mspm0_handle_file_read(CanardRxTransfer *transfer)
{
    if (!mspm0_accept_update_response(transfer->source_node_id) ||
        transfer->transfer_id != fw_update.expected_tid) {
        return;
    }
    if (hal.util->get_soft_armed()) {
        fail_update();
        return;
    }

    uavcan_protocol_file_ReadResponse response {};
    if (uavcan_protocol_file_ReadResponse_decode(transfer, &response) || response.error.value != 0) {
        fail_update();
        return;
    }
    uint32_t length = response.data.len;
    const uint8_t *data = response.data.data;
    if (fw_update.file_offset == 0) {
        if (length < sizeof(fw_update.header)) {
            fail_update();
            return;
        }
        memcpy(&fw_update.header, data, sizeof(fw_update.header));
        if (!mspm0_image_header_valid(&fw_update.header)) {
            fail_update();
            return;
        }
        data += sizeof(fw_update.header);
        length -= sizeof(fw_update.header);
        fw_update.file_offset = sizeof(fw_update.header);
    }

    const uint32_t offset = fw_update.file_offset - sizeof(fw_update.header);
    const bool end_of_file = response.data.len < sizeof(response.data.data);
    if (offset > fw_update.header.size || length > fw_update.header.size - offset ||
        (end_of_file && offset + length != fw_update.header.size) ||
        !mspm0_stage_write(offset, data, length)) {
        fail_update();
        return;
    }
    fw_update.file_offset += length;
    fw_update.pending = false;
    fw_update.attempts = 0;
    fw_update.next_request_ms = AP_HAL::millis();

    if (end_of_file) {
        if (!mspm0_stage_commit(&fw_update.header)) {
            fail_update();
            return;
        }
        fw_update.ready_to_reset = true;
        fw_update.next_request_ms += 250U;
        can_printf("MSPM0 firmware staged. Rebooting");
    }
}

void AP_Periph_FW::mspm0_update_tick()
{
    const uint32_t now = AP_HAL::millis();
    if (fw_update.server == 0 || int32_t(now - fw_update.next_request_ms) < 0) {
        return;
    }
    if (fw_update.ready_to_reset) {
        if (hal.util->get_soft_armed()) {
            return;
        }
        prepare_reboot();
        hal.scheduler->reboot(false);
        return;
    }
    if (hal.util->get_soft_armed() || fw_update.attempts >= 5U) {
        fail_update();
        return;
    }
    if (fw_update.clear_manifest && !mspm0_stage_clear()) {
        fail_update();
        return;
    }
    fw_update.clear_manifest = false;

    uavcan_protocol_file_ReadRequest request {};
    request.offset = fw_update.file_offset;
    request.path = fw_update.path;
    uint8_t buffer[UAVCAN_PROTOCOL_FILE_READ_REQUEST_MAX_SIZE];
    const uint16_t size = uavcan_protocol_file_ReadRequest_encode(&request, buffer, true);
    auto &tid = transfer_ids[fw_update.server];

    CanardTxTransfer tx {};
    tx.transfer_type = CanardTransferTypeRequest;
    tx.data_type_signature = UAVCAN_PROTOCOL_FILE_READ_SIGNATURE;
    tx.data_type_id = UAVCAN_PROTOCOL_FILE_READ_ID;
    tx.inout_transfer_id = &tid;
    tx.priority = CANARD_TRANSFER_PRIORITY_LOW;
    tx.payload = buffer;
    tx.payload_len = size;
    tx.deadline_usec = AP_HAL::micros64() + 1000000U;

    const uint8_t requested_tid = tid & 31U;
    if (canardRequestOrRespondObj(&dronecan.canard, fw_update.server, &tx) > 0) {
        fw_update.pending = true;
        fw_update.expected_tid = requested_tid;
    }
    ++fw_update.attempts;
    fw_update.next_request_ms = now + 1000U;
}

#endif
