// SPDX-License-Identifier: GPL-3.0-or-later

#include "node.h"
#include "ImageUpdate.h"

#include <string.h>
#include <uavcan.protocol.GetNodeInfo.h>
#include <uavcan.protocol.NodeStatus.h>
#include <uavcan.protocol.RestartNode.h>
#include <uavcan.protocol.dynamic_node_id.Allocation.h>
#include <uavcan.protocol.file.BeginFirmwareUpdate.h>
#include <uavcan.protocol.file.Read.h>

#ifndef CAN_APP_NODE_NAME
#error CAN_APP_NODE_NAME must be defined
#endif
#ifndef APJ_BOARD_ID
#error APJ_BOARD_ID must be defined
#endif

#define READ_RETRY_MS     1000U
#define READ_ATTEMPTS     5U
#define RESTART_DELAY_MS  250U
// Restart even if frames cannot drain, for example with no other node left to ACK them.
#define RESTART_MAX_WAIT_MS 1000U

static CanardInstance canard;
static uint32_t canard_pool[1024];

static struct {
    uint16_t reason;
    uint32_t start_ms;
    uint32_t next_status_ms;
    uint32_t next_cleanup_ms;
    uint32_t rng;
    uint8_t status_tid;
    uint8_t allocation_tid;

    // Dynamic node ID allocation (DroneCAN specification, as AP_Periph does it).
    uint32_t next_allocation_ms;
    uint8_t uid_offset;

    // Firmware update client.
    struct uavcan_protocol_file_Path path;
    MSPM0_ImageHeader header;
    uint32_t file_offset;
    uint32_t next_read_ms;
    uint8_t server;
    uint8_t read_tid;
    uint8_t expected_tid;
    uint8_t attempts;
    bool pending;
    bool clear_stage;

    bool restart;
    uint32_t restart_ms;
} st;

// Large message structures are kept off the small bootloader stack.
static union {
    struct uavcan_protocol_GetNodeInfoResponse info;
    struct uavcan_protocol_file_ReadResponse read;
    struct uavcan_protocol_file_BeginFirmwareUpdateRequest begin;
} msg;
static uint8_t tx_buffer[UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_MAX_SIZE];

static uint32_t random_below(uint32_t range)
{
    st.rng = st.rng * 1664525U + 1013904223U;
    return range == 0 ? 0 : (st.rng >> 8) % range;
}

static void flush_tx(void)
{
    for (const CanardCANFrame *frame; (frame = canardPeekTxQueue(&canard)) != NULL;) {
        if (!bl_can_send(frame)) {
            return;
        }
        canardPopTxQueue(&canard);
    }
}

static void respond(CanardRxTransfer *transfer, uint64_t signature, uint8_t id, const uint8_t *data, uint16_t len)
{
    uint8_t tid = transfer->transfer_id;
    canardRequestOrRespond(&canard, transfer->source_node_id, signature, id, &tid, transfer->priority,
                           CanardResponse, data, len);
}

static void fail_update(void)
{
    st.server = 0;
    st.pending = false;
}

static void handle_allocation(CanardRxTransfer *transfer)
{
    st.next_allocation_ms = bl_millis() + UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MIN_REQUEST_PERIOD_MS +
                            random_below(UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_FOLLOWUP_DELAY_MS);
    if (transfer->source_node_id == CANARD_BROADCAST_NODE_ID) {
        // Another allocatee's request: start over.
        st.uid_offset = 0;
        return;
    }
    struct uavcan_protocol_dynamic_node_id_Allocation allocation;
    if (uavcan_protocol_dynamic_node_id_Allocation_decode(transfer, &allocation)) {
        return;
    }
    uint8_t uid[16];
    bl_unique_id(uid);
    if (allocation.unique_id.len > sizeof(uid) || memcmp(allocation.unique_id.data, uid, allocation.unique_id.len) != 0) {
        st.uid_offset = 0;
        return;
    }
    if (allocation.unique_id.len < sizeof(uid)) {
        st.uid_offset = allocation.unique_id.len;
        st.next_allocation_ms -= UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MIN_REQUEST_PERIOD_MS;
    } else if (allocation.node_id != CANARD_BROADCAST_NODE_ID) {
        canardSetLocalNodeID(&canard, allocation.node_id);
    }
}

static void send_allocation_request(uint32_t now)
{
    if ((int32_t)(now - st.next_allocation_ms) < 0) {
        return;
    }
    st.next_allocation_ms = now + UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MIN_REQUEST_PERIOD_MS +
                            random_below(UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_FOLLOWUP_DELAY_MS);

    // Byte 0: preferred node ID (0 = any) in the upper 7 bits, first-part flag in bit 0.
    uint8_t request[CANARD_CAN_FRAME_MAX_DATA_LEN - 1];
    request[0] = st.uid_offset == 0 ? 1U : 0U;
    uint8_t uid[16];
    bl_unique_id(uid);
    uint8_t len = (uint8_t)(sizeof(uid) - st.uid_offset);
    if (len > 6U) {
        len = 6U;
    }
    memcpy(&request[1], &uid[st.uid_offset], len);
    canardBroadcast(&canard, UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_SIGNATURE,
                    UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID, &st.allocation_tid,
                    CANARD_TRANSFER_PRIORITY_LOW, request, (uint16_t)(len + 1U));
    // A matching response moves this forward; a timeout starts over.
    st.uid_offset = 0;
}

static void fill_status(struct uavcan_protocol_NodeStatus *status)
{
    status->uptime_sec = (bl_millis() - st.start_ms) / 1000U;
    status->health = UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK;
    status->mode = st.server != 0 ? UAVCAN_PROTOCOL_NODESTATUS_MODE_SOFTWARE_UPDATE :
                   UAVCAN_PROTOCOL_NODESTATUS_MODE_MAINTENANCE;
    status->sub_mode = 0;
    status->vendor_specific_status_code = st.reason;
}

static void send_node_status(void)
{
    struct uavcan_protocol_NodeStatus status;
    fill_status(&status);
    const uint32_t len = uavcan_protocol_NodeStatus_encode(&status, tx_buffer, true);
    canardBroadcast(&canard, UAVCAN_PROTOCOL_NODESTATUS_SIGNATURE, UAVCAN_PROTOCOL_NODESTATUS_ID,
                    &st.status_tid, CANARD_TRANSFER_PRIORITY_LOW, tx_buffer, (uint16_t)len);
}

static void handle_get_node_info(CanardRxTransfer *transfer)
{
    struct uavcan_protocol_GetNodeInfoResponse *info = &msg.info;
    memset(info, 0, sizeof(*info));
    fill_status(&info->status);
    bl_unique_id(info->hardware_version.unique_id);
    // Board ID in the hardware version, as AP_Periph reports it.
    info->hardware_version.major = (uint8_t)(APJ_BOARD_ID >> 8);
    info->hardware_version.minor = (uint8_t)(APJ_BOARD_ID & 0xFF);
    const char name[] = CAN_APP_NODE_NAME;
    info->name.len = (uint8_t)(sizeof(name) - 1U);
    memcpy(info->name.data, name, info->name.len);
    const uint32_t len = uavcan_protocol_GetNodeInfoResponse_encode(info, tx_buffer, true);
    respond(transfer, UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_SIGNATURE, UAVCAN_PROTOCOL_GETNODEINFO_ID,
            tx_buffer, (uint16_t)len);
}

static void handle_restart(CanardRxTransfer *transfer)
{
    struct uavcan_protocol_RestartNodeRequest request;
    if (uavcan_protocol_RestartNodeRequest_decode(transfer, &request)) {
        return;
    }
    struct uavcan_protocol_RestartNodeResponse response;
    response.ok = request.magic_number == UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_MAGIC_NUMBER && st.server == 0;
    const uint32_t len = uavcan_protocol_RestartNodeResponse_encode(&response, tx_buffer, true);
    respond(transfer, UAVCAN_PROTOCOL_RESTARTNODE_RESPONSE_SIGNATURE, UAVCAN_PROTOCOL_RESTARTNODE_ID,
            tx_buffer, (uint16_t)len);
    if (response.ok) {
        st.restart = true;
        st.restart_ms = bl_millis() + RESTART_DELAY_MS;
    }
}

static void handle_begin_update(CanardRxTransfer *transfer)
{
    struct uavcan_protocol_file_BeginFirmwareUpdateRequest *request = &msg.begin;
    if (uavcan_protocol_file_BeginFirmwareUpdateRequest_decode(transfer, request)) {
        return;
    }
    struct uavcan_protocol_file_BeginFirmwareUpdateResponse response;
    memset(&response, 0, sizeof(response));
    const uint8_t server = request->source_node_id == 0 ? transfer->source_node_id : request->source_node_id;
    if (st.server != 0) {
        response.error = UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_IN_PROGRESS;
    } else if (server == 0 || server > 127U || server == canardGetLocalNodeID(&canard) ||
               request->image_file_remote_path.path.len == 0) {
        response.error = UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_INVALID_MODE;
    } else {
        response.error = UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_OK;
    }
    const uint32_t len = uavcan_protocol_file_BeginFirmwareUpdateResponse_encode(&response, tx_buffer, true);
    respond(transfer, UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_SIGNATURE,
            UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_ID, tx_buffer, (uint16_t)len);
    if (response.error != UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_OK) {
        return;
    }
    st.path = request->image_file_remote_path;
    st.server = server;
    st.file_offset = 0;
    st.attempts = 0;
    st.pending = false;
    st.clear_stage = true;
    st.next_read_ms = bl_millis();
}

static void handle_read_response(CanardRxTransfer *transfer)
{
    if (st.server == 0 || !st.pending || transfer->source_node_id != st.server ||
        transfer->transfer_id != st.expected_tid) {
        return;
    }
    struct uavcan_protocol_file_ReadResponse *response = &msg.read;
    if (uavcan_protocol_file_ReadResponse_decode(transfer, response) || response->error.value != 0) {
        fail_update();
        return;
    }
    uint32_t length = response->data.len;
    const uint8_t *data = response->data.data;
    if (st.file_offset == 0) {
        if (length < sizeof(st.header)) {
            fail_update();
            return;
        }
        memcpy(&st.header, data, sizeof(st.header));
        if (!mspm0_image_header_valid(&st.header)) {
            fail_update();
            return;
        }
        data += sizeof(st.header);
        length -= sizeof(st.header);
        st.file_offset = sizeof(st.header);
    }

    const uint32_t offset = st.file_offset - sizeof(st.header);
    const bool end_of_file = response->data.len < sizeof(response->data.data);
    if (offset > st.header.size || length > st.header.size - offset ||
        (end_of_file && offset + length != st.header.size) ||
        !mspm0_stage_write(offset, data, length)) {
        fail_update();
        return;
    }
    st.file_offset += length;
    st.pending = false;
    st.attempts = 0;
    st.next_read_ms = bl_millis();

    if (end_of_file) {
        if (!mspm0_stage_commit(&st.header)) {
            fail_update();
            return;
        }
        // The normal boot path installs the committed stage after the restart.
        st.restart = true;
        st.restart_ms = bl_millis() + RESTART_DELAY_MS;
    }
}

static void send_read_request(uint32_t now)
{
    if (st.server == 0 || st.restart || (int32_t)(now - st.next_read_ms) < 0) {
        return;
    }
    if (st.attempts >= READ_ATTEMPTS) {
        fail_update();
        return;
    }
    if (st.clear_stage) {
        if (!mspm0_stage_clear()) {
            fail_update();
            return;
        }
        st.clear_stage = false;
    }
    struct uavcan_protocol_file_ReadRequest request;
    memset(&request, 0, sizeof(request));
    request.offset = st.file_offset;
    request.path = st.path;
    const uint32_t len = uavcan_protocol_file_ReadRequest_encode(&request, tx_buffer, true);
    const uint8_t tid = st.read_tid & 31U;
    if (canardRequestOrRespond(&canard, st.server, UAVCAN_PROTOCOL_FILE_READ_REQUEST_SIGNATURE,
                               UAVCAN_PROTOCOL_FILE_READ_ID, &st.read_tid, CANARD_TRANSFER_PRIORITY_LOW,
                               CanardRequest, tx_buffer, (uint16_t)len) > 0) {
        st.pending = true;
        st.expected_tid = tid;
    }
    st.attempts++;
    st.next_read_ms = now + READ_RETRY_MS;
}

static bool should_accept(const CanardInstance *ins, uint64_t *signature, uint16_t data_type_id,
                          CanardTransferType type, uint8_t source_node_id)
{
    if (canardGetLocalNodeID(ins) == CANARD_BROADCAST_NODE_ID) {
        if (type == CanardTransferTypeBroadcast && data_type_id == UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID) {
            *signature = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_SIGNATURE;
            return true;
        }
        return false;
    }
    if (type == CanardTransferTypeRequest) {
        switch (data_type_id) {
        case UAVCAN_PROTOCOL_GETNODEINFO_ID:
            *signature = UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_SIGNATURE;
            return true;
        case UAVCAN_PROTOCOL_RESTARTNODE_ID:
            *signature = UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_SIGNATURE;
            return true;
        case UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_ID:
            *signature = UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_SIGNATURE;
            return true;
        default:
            return false;
        }
    }
    if (type == CanardTransferTypeResponse && data_type_id == UAVCAN_PROTOCOL_FILE_READ_ID &&
        st.pending && source_node_id == st.server) {
        *signature = UAVCAN_PROTOCOL_FILE_READ_RESPONSE_SIGNATURE;
        return true;
    }
    return false;
}

static void on_reception(CanardInstance *ins, CanardRxTransfer *transfer)
{
    (void)ins;
    if (transfer->transfer_type == CanardTransferTypeBroadcast) {
        if (transfer->data_type_id == UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID) {
            handle_allocation(transfer);
        }
        return;
    }
    if (transfer->transfer_type == CanardTransferTypeResponse) {
        handle_read_response(transfer);
        return;
    }
    switch (transfer->data_type_id) {
    case UAVCAN_PROTOCOL_GETNODEINFO_ID:
        handle_get_node_info(transfer);
        break;
    case UAVCAN_PROTOCOL_RESTARTNODE_ID:
        handle_restart(transfer);
        break;
    case UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_ID:
        handle_begin_update(transfer);
        break;
    default:
        break;
    }
}

void bl_node_init(uint8_t node_id, uint16_t reason)
{
    memset(&st, 0, sizeof(st));
    st.reason = reason;
    st.start_ms = bl_millis();
    st.next_status_ms = st.start_ms;
    st.next_cleanup_ms = st.start_ms + 1000U;
    uint8_t uid[16];
    bl_unique_id(uid);
    for (unsigned i = 0; i < sizeof(uid); ++i) {
        st.rng = st.rng * 31U + uid[i];
    }
    st.next_allocation_ms = st.start_ms + random_below(1000U);
    canardInit(&canard, canard_pool, sizeof(canard_pool), on_reception, should_accept, NULL);
    if (node_id != 0 && node_id <= 125U) {
        canardSetLocalNodeID(&canard, node_id);
    }
}

void bl_node_poll(void)
{
    CanardCANFrame frame;
    while (bl_can_receive(&frame)) {
        canardHandleRxFrame(&canard, &frame, (uint64_t)bl_millis() * 1000U);
    }

    const uint32_t now = bl_millis();
    if (canardGetLocalNodeID(&canard) == CANARD_BROADCAST_NODE_ID) {
        send_allocation_request(now);
    } else {
        if ((int32_t)(now - st.next_status_ms) >= 0) {
            st.next_status_ms = now + 1000U;
            send_node_status();
        }
        send_read_request(now);
    }
    if ((int32_t)(now - st.next_cleanup_ms) >= 0) {
        st.next_cleanup_ms = now + 1000U;
        canardCleanupStaleTransfers(&canard, (uint64_t)now * 1000U);
    }
    flush_tx();

    if (st.restart && (int32_t)(now - st.restart_ms) >= 0 &&
        (canardPeekTxQueue(&canard) == NULL || (int32_t)(now - st.restart_ms) >= (int32_t)RESTART_MAX_WAIT_MS)) {
        bl_restart();
    }
}

uint8_t bl_node_id(void)
{
    return canardGetLocalNodeID(&canard);
}

bool bl_node_updating(void)
{
    return st.server != 0;
}
