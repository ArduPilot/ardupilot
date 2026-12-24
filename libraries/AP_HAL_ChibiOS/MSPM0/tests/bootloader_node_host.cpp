// SPDX-License-Identifier: GPL-3.0-or-later

// Host test for the bootloader DroneCAN node. The real node, image update and
// libcanard code run against a simulated peer that is a dynamic node ID allocator
// and a file server, over an in-memory CAN bus and flash.

#include "bootloader/node.h"
#include "ImageCRC.h"
#include "ImageUpdate.h"

#include <cassert>
#include <cstdio>
#include <cstring>
#include <deque>
#include <vector>

#include <uavcan.protocol.GetNodeInfo.h>
#include <uavcan.protocol.NodeStatus.h>
#include <uavcan.protocol.RestartNode.h>
#include <uavcan.protocol.dynamic_node_id.Allocation.h>
#include <uavcan.protocol.file.BeginFirmwareUpdate.h>
#include <uavcan.protocol.file.Read.h>

namespace {

constexpr uint8_t server_id = 10;
constexpr uint8_t allocated_id = 42;
const uint8_t node_uid[16] = {0x47, 0x54, 0x30, 0x4d, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};

uint8_t flash[MSPM0_FLASH_END];
uint32_t now_ms;
bool restarted;
// No other node acknowledges frames: transmission stalls.
bool bus_blocked;
unsigned blocked_sends;
std::deque<CanardCANFrame> to_node;
std::deque<CanardCANFrame> to_server;

// Peer state.
CanardInstance server;
uint32_t server_pool[1024];
std::vector<uint8_t> file;
std::vector<uint8_t> allocation_uid;
uint8_t server_tid;
uint8_t last_status_mode = 0xFF;
uint16_t last_status_code;
unsigned status_count;
bool node_info_ok;
bool begin_ok;
bool restart_ok;
unsigned reads_served;

void pump_server()
{
    for (const CanardCANFrame *frame; (frame = canardPeekTxQueue(&server)) != nullptr;) {
        to_node.push_back(*frame);
        canardPopTxQueue(&server);
    }
}

bool server_accept(const CanardInstance *, uint64_t *signature, uint16_t id, CanardTransferType type, uint8_t)
{
    if (type == CanardTransferTypeBroadcast && id == UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID) {
        *signature = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_SIGNATURE;
        return true;
    }
    if (type == CanardTransferTypeBroadcast && id == UAVCAN_PROTOCOL_NODESTATUS_ID) {
        *signature = UAVCAN_PROTOCOL_NODESTATUS_SIGNATURE;
        return true;
    }
    if (type == CanardTransferTypeRequest && id == UAVCAN_PROTOCOL_FILE_READ_ID) {
        *signature = UAVCAN_PROTOCOL_FILE_READ_REQUEST_SIGNATURE;
        return true;
    }
    if (type == CanardTransferTypeResponse) {
        switch (id) {
        case UAVCAN_PROTOCOL_GETNODEINFO_ID:
            *signature = UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_SIGNATURE;
            return true;
        case UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_ID:
            *signature = UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_SIGNATURE;
            return true;
        case UAVCAN_PROTOCOL_RESTARTNODE_ID:
            *signature = UAVCAN_PROTOCOL_RESTARTNODE_RESPONSE_SIGNATURE;
            return true;
        default:
            return false;
        }
    }
    return false;
}

// Allocator side of the DroneCAN dynamic node ID procedure: echo the unique ID
// collected so far, and assign a node ID once all 16 bytes are known.
void handle_allocation(CanardRxTransfer *transfer)
{
    uavcan_protocol_dynamic_node_id_Allocation request;
    assert(!uavcan_protocol_dynamic_node_id_Allocation_decode(transfer, &request));
    assert(transfer->source_node_id == 0);
    if (request.first_part_of_unique_id) {
        allocation_uid.clear();
    }
    allocation_uid.insert(allocation_uid.end(), request.unique_id.data, request.unique_id.data + request.unique_id.len);
    uavcan_protocol_dynamic_node_id_Allocation response {};
    response.unique_id.len = uint8_t(allocation_uid.size());
    memcpy(response.unique_id.data, allocation_uid.data(), allocation_uid.size());
    response.node_id = allocation_uid.size() == 16 ? allocated_id : 0;
    uint8_t buffer[UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE];
    const uint32_t len = uavcan_protocol_dynamic_node_id_Allocation_encode(&response, buffer, true);
    canardBroadcast(&server, UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_SIGNATURE,
                    UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID, &server_tid, CANARD_TRANSFER_PRIORITY_LOW,
                    buffer, uint16_t(len));
}

void handle_read(CanardRxTransfer *transfer)
{
    uavcan_protocol_file_ReadRequest request;
    assert(!uavcan_protocol_file_ReadRequest_decode(transfer, &request));
    assert(request.path.path.len == 7 && memcmp(request.path.path.data, "fw.m0fw", 7) == 0);
    uavcan_protocol_file_ReadResponse response {};
    const size_t offset = size_t(request.offset);
    const size_t len = offset >= file.size() ? 0 : std::min(sizeof(response.data.data), file.size() - offset);
    response.data.len = uint16_t(len);
    memcpy(response.data.data, file.data() + offset, len);
    static uint8_t buffer[UAVCAN_PROTOCOL_FILE_READ_RESPONSE_MAX_SIZE];
    const uint32_t size = uavcan_protocol_file_ReadResponse_encode(&response, buffer, true);
    uint8_t tid = transfer->transfer_id;
    canardRequestOrRespond(&server, transfer->source_node_id, UAVCAN_PROTOCOL_FILE_READ_RESPONSE_SIGNATURE,
                           UAVCAN_PROTOCOL_FILE_READ_ID, &tid, transfer->priority, CanardResponse, buffer,
                           uint16_t(size));
    reads_served++;
}

void server_receive(CanardInstance *, CanardRxTransfer *transfer)
{
    if (transfer->transfer_type == CanardTransferTypeBroadcast) {
        if (transfer->data_type_id == UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID) {
            handle_allocation(transfer);
        } else {
            uavcan_protocol_NodeStatus status;
            assert(!uavcan_protocol_NodeStatus_decode(transfer, &status));
            assert(transfer->source_node_id == allocated_id);
            last_status_mode = status.mode;
            last_status_code = status.vendor_specific_status_code;
            status_count++;
        }
        return;
    }
    if (transfer->transfer_type == CanardTransferTypeRequest) {
        handle_read(transfer);
        return;
    }
    switch (transfer->data_type_id) {
    case UAVCAN_PROTOCOL_GETNODEINFO_ID: {
        static uavcan_protocol_GetNodeInfoResponse info;
        assert(!uavcan_protocol_GetNodeInfoResponse_decode(transfer, &info));
        const char name[] = "org.ardupilot.LP-MSPM0G3519-periph";
        node_info_ok = info.name.len == sizeof(name) - 1 && memcmp(info.name.data, name, info.name.len) == 0 &&
                       info.hardware_version.major == (49000 >> 8) && info.hardware_version.minor == (49000 & 0xFF) &&
                       memcmp(info.hardware_version.unique_id, node_uid, 16) == 0;
        break;
    }
    case UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_ID: {
        uavcan_protocol_file_BeginFirmwareUpdateResponse response;
        assert(!uavcan_protocol_file_BeginFirmwareUpdateResponse_decode(transfer, &response));
        begin_ok = response.error == UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_OK;
        break;
    }
    case UAVCAN_PROTOCOL_RESTARTNODE_ID: {
        uavcan_protocol_RestartNodeResponse response;
        assert(!uavcan_protocol_RestartNodeResponse_decode(transfer, &response));
        restart_ok = response.ok;
        break;
    }
    default:
        break;
    }
}

void server_request(uint16_t id, uint64_t signature, const uint8_t *data, uint32_t len)
{
    canardRequestOrRespond(&server, allocated_id, signature, uint8_t(id), &server_tid, CANARD_TRANSFER_PRIORITY_LOW,
                           CanardRequest, data, uint16_t(len));
}

// Advance the simulation one millisecond: node, bus, peer.
void step()
{
    now_ms++;
    bl_node_poll();
    while (!to_server.empty()) {
        const CanardCANFrame frame = to_server.front();
        to_server.pop_front();
        canardHandleRxFrame(&server, &frame, uint64_t(now_ms) * 1000U);
    }
    pump_server();
}

template <typename Done> bool run_until(Done done, uint32_t limit_ms)
{
    for (uint32_t i = 0; i < limit_ms; ++i) {
        if (done()) {
            return true;
        }
        step();
    }
    return done();
}

std::vector<uint8_t> make_file(size_t app_size, bool corrupt)
{
    std::vector<uint8_t> app(app_size);
    for (size_t i = 0; i < app.size(); ++i) {
        app[i] = uint8_t(i * 7 + 3);
    }
    const uint32_t vectors[2] = {MSPM0_APP_STACK_TOP, (MSPM0_APP_START + 0x201U) | 1U};
    memcpy(app.data(), vectors, sizeof(vectors));
    const MSPM0_ImageHeader header {uint32_t(app.size()), ~mspm0_crc32(UINT32_MAX, app.data(), app.size()),
                                    MSPM0_APP_START, MSPM0_IMAGE_MAGIC};
    std::vector<uint8_t> out(sizeof(header));
    memcpy(out.data(), &header, sizeof(header));
    out.insert(out.end(), app.begin(), app.end());
    if (corrupt) {
        out[out.size() / 2] ^= 0x40;
    }
    return out;
}

void begin_update()
{
    uavcan_protocol_file_BeginFirmwareUpdateRequest request {};
    request.source_node_id = server_id;
    request.image_file_remote_path.path.len = 7;
    memcpy(request.image_file_remote_path.path.data, "fw.m0fw", 7);
    uint8_t buffer[UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_MAX_SIZE];
    const uint32_t len = uavcan_protocol_file_BeginFirmwareUpdateRequest_encode(&request, buffer, true);
    begin_ok = false;
    server_request(UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_ID,
                   UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_SIGNATURE, buffer, len);
}

void restart_request(uint64_t magic)
{
    uavcan_protocol_RestartNodeRequest request {magic};
    uint8_t buffer[UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_MAX_SIZE];
    const uint32_t len = uavcan_protocol_RestartNodeRequest_encode(&request, buffer, true);
    restart_ok = false;
    server_request(UAVCAN_PROTOCOL_RESTARTNODE_ID, UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_SIGNATURE, buffer, len);
}

}

// Port functions.
extern "C" uint32_t bl_millis(void) { return now_ms; }
extern "C" bool bl_can_send(const CanardCANFrame *frame)
{
    if (bus_blocked) {
        blocked_sends++;
        return false;
    }
    to_server.push_back(*frame);
    return true;
}
extern "C" bool bl_can_receive(CanardCANFrame *frame)
{
    if (to_node.empty()) {
        return false;
    }
    *frame = to_node.front();
    to_node.pop_front();
    return true;
}
extern "C" void bl_unique_id(uint8_t id[16]) { memcpy(id, node_uid, 16); }
extern "C" void bl_restart(void) { restarted = true; }

// Flash.
bool mspm0_flash_read(uint32_t address, void *data, size_t length)
{
    assert(address <= sizeof(flash) && length <= sizeof(flash) - address);
    memcpy(data, flash + address, length);
    return true;
}

bool mspm0_flash_erase_sector(uint32_t address)
{
    assert(address >= MSPM0_APP_START && address % MSPM0_FLASH_SECTOR == 0 && address < MSPM0_FLASH_END);
    assert(address < MSPM0_PARAMS_START || address >= MSPM0_ACTIVE_MANIFEST);
    memset(flash + address, 0xFF, MSPM0_FLASH_SECTOR);
    return true;
}

bool mspm0_flash_program_word(uint32_t address, const uint32_t data[2])
{
    assert(address % 8U == 0 && address + 8U <= sizeof(flash));
    for (unsigned i = 0; i < 8; ++i) {
        assert(flash[address + i] == 0xFF);
    }
    memcpy(flash + address, data, 8);
    return true;
}

int main()
{
    memset(flash, 0xFF, sizeof(flash));
    canardInit(&server, server_pool, sizeof(server_pool), server_receive, server_accept, nullptr);
    canardSetLocalNodeID(&server, server_id);

    // Dynamic node ID allocation, then NodeStatus in maintenance mode.
    bl_node_init(0, BL_REASON_BAD_FIRMWARE);
    assert(run_until([] { return bl_node_id() == allocated_id; }, 10000));
    assert(run_until([] { return status_count >= 2; }, 3000));
    assert(last_status_mode == UAVCAN_PROTOCOL_NODESTATUS_MODE_MAINTENANCE);
    assert(last_status_code == BL_REASON_BAD_FIRMWARE);

    // GetNodeInfo reports the AP_Periph name, board ID and unique ID.
    server_request(UAVCAN_PROTOCOL_GETNODEINFO_ID, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_SIGNATURE, nullptr, 0);
    assert(run_until([] { return node_info_ok; }, 1000));

    // A corrupted image is rejected: no restart and the stage is not committed.
    file = make_file(20000, true);
    begin_update();
    assert(run_until([] { return begin_ok; }, 1000));
    assert(run_until([] { return !bl_node_updating(); }, 20000));
    assert(!restarted);
    uint32_t vectors[2];
    assert(!mspm0_select_application(vectors));

    // A valid image is staged, committed and installed by the normal boot path.
    const size_t app_size = 70001;
    file = make_file(app_size, false);
    reads_served = 0;
    begin_update();
    assert(run_until([] { return begin_ok; }, 1000));
    assert(run_until([] { return last_status_mode == UAVCAN_PROTOCOL_NODESTATUS_MODE_SOFTWARE_UPDATE; }, 2000));
    assert(run_until([] { return restarted; }, 60000));
    assert(reads_served == file.size() / 256 + 1);
    assert(mspm0_select_application(vectors));
    assert(vectors[0] == MSPM0_APP_STACK_TOP && vectors[1] == ((MSPM0_APP_START + 0x201U) | 1U));
    assert(memcmp(flash + MSPM0_APP_START, file.data() + sizeof(MSPM0_ImageHeader), app_size) == 0);

    // The restart after a completed update must not wait forever for frames that
    // cannot drain once nothing is left on the bus to acknowledge them.
    const unsigned update_reads = reads_served;
    restarted = false;
    reads_served = 0;
    bl_node_init(allocated_id, BL_REASON_BAD_FIRMWARE);
    file = make_file(4000, false);
    begin_update();
    assert(run_until([] { return begin_ok; }, 1000));
    const unsigned needed = unsigned(file.size() / 256 + 1);
    assert(run_until([&] { return reads_served >= needed; }, 10000));
    // The last chunk is on its way to the node. Block the bus and make the node
    // queue a reply that can never be sent.
    bus_blocked = true;
    server_request(UAVCAN_PROTOCOL_GETNODEINFO_ID, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_SIGNATURE, nullptr, 0);
    pump_server();
    const uint32_t blocked_at = now_ms;
    assert(run_until([] { return restarted; }, 3000));
    assert(blocked_sends > 0);
    assert(now_ms - blocked_at <= 1500);
    bus_blocked = false;
    to_server.clear();
    to_node.clear();

    // RestartNode: wrong magic is refused, the right one restarts. Rejoin with the
    // known node ID, as after an application hold.
    restarted = false;
    bl_node_init(allocated_id, BL_REASON_HOLD);
    restart_request(1234);
    assert(run_until([] { return restart_ok || restarted; }, 1000) || true);
    assert(!restart_ok && !restarted);
    restart_request(UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_MAGIC_NUMBER);
    assert(run_until([] { return restart_ok && restarted; }, 1000));

    printf("PASS: allocation, NodeStatus, GetNodeInfo, corrupt image rejected, %zu-byte update "
           "staged in %u reads and installed, restart with a stalled bus, RestartNode\n", app_size, update_reads);
    return 0;
}
