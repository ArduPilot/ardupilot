#include <AP_gtest.h>
#include <AP_HAL/AP_HAL.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

#if HAL_ENABLE_DRONECAN_DRIVERS
#include <AP_DroneCAN/AP_DroneCAN.h>
#include <AP_Logger/AP_Logger.h>

#if HAL_LOGGING_ENABLED
// the server logs node status, give it a logger to write to
static AP_Logger logger;
#endif

namespace
{

class MemoryStorage : public AP_HAL::Storage
{
public:
    void init() override {}
    void read_block(void *dst, uint16_t src, size_t size) override
    {
        ASSERT_LE(size_t(src) + size, sizeof(bytes));
        memcpy(dst, &bytes[src], size);
    }
    void write_block(uint16_t dst, const void *src, size_t size) override
    {
        ASSERT_LE(size_t(dst) + size, sizeof(bytes));
        memcpy(&bytes[dst], src, size);
    }

private:
    uint8_t bytes[HAL_STORAGE_SIZE];
};

// Keep the allocation database in memory, not in a local storage file.
static MemoryStorage storage;

class TestInterface : public CanardInterface
{
public:
    TestInterface(uint8_t driver_index) : CanardInterface(driver_index) {}

    bool broadcast(const Canard::Transfer &transfer) override
    {
        CanardRxTransfer rx{};
        rx.payload_head = static_cast<const uint8_t *>(transfer.payload);
        rx.payload_len = transfer.payload_len;
#if CANARD_ENABLE_TAO_OPTION
        rx.tao = true;
#endif
        replies++;
        return !uavcan_protocol_dynamic_node_id_Allocation_decode(&rx, &reply);
    }

    // record which node the last GetNodeInfo request was sent to
    bool request(uint8_t destination_node_id, const Canard::Transfer &transfer) override
    {
        requests++;
        request_node_id = destination_node_id;
        return true;
    }

    bool respond(uint8_t destination_node_id, const Canard::Transfer &transfer) override
    {
        return true;
    }

    unsigned replies = 0;
    uavcan_protocol_dynamic_node_id_Allocation reply{};
    unsigned requests = 0;
    uint8_t request_node_id = 0;
};

static void check_shared_prefix(bool overlapping_followup)
{
    AP_HAL::get_HAL_mutable().storage = &storage;
    static AP_DroneCAN dronecan(0);
    static TestInterface iface(1);
    static AP_DroneCAN_DNA_Server server(dronecan, iface, 1);
    uint8_t server_uid[16] = {1};
    ASSERT_TRUE(server.init(server_uid, sizeof(server_uid), 10));

    // Use separate UID pairs for the two tests sharing the allocation database.
    const uint8_t prefix = overlapping_followup ? 1 : 0;
    const uint8_t uid_a[16] = {prefix, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
    const uint8_t uid_b[16] = {prefix, 1, 2, 3, 4, 5, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25};
    const auto request = [&](const uint8_t *uid, uint8_t offset, uint8_t len) {
        CanardRxTransfer transfer{};
        uavcan_protocol_dynamic_node_id_Allocation msg{};
        msg.first_part_of_unique_id = offset == 0;
        msg.unique_id.len = len;
        memcpy(msg.unique_id.data, &uid[offset], len);
        server.handle_allocation(transfer, msg);
    };

    request(uid_a, 0, 6);
    request(uid_b, 0, 6);
    request(uid_a, 6, 6);
    ASSERT_EQ(iface.reply.unique_id.len, 12);
    ASSERT_EQ(memcmp(iface.reply.unique_id.data, uid_a, 12), 0);
    const unsigned replies = iface.replies;

    if (overlapping_followup) {
        // Both nodes matched the six-byte acknowledgement and sent a continuation.
        request(uid_b, 6, 6);
        ASSERT_EQ(iface.replies, replies);
    }
    request(uid_a, 12, 4);
    ASSERT_EQ(iface.replies, replies + 1);
    ASSERT_EQ(iface.reply.unique_id.len, sizeof(uid_a));
    ASSERT_EQ(memcmp(iface.reply.unique_id.data, uid_a, sizeof(uid_a)), 0);
    ASSERT_NE(iface.reply.node_id, 0);
    const uint8_t node_a = iface.reply.node_id;

    // The second node can now retry and obtain a different node ID.
    request(uid_b, 0, 6);
    request(uid_b, 6, 6);
    request(uid_b, 12, 4);
    ASSERT_EQ(iface.reply.unique_id.len, sizeof(uid_b));
    ASSERT_EQ(memcmp(iface.reply.unique_id.data, uid_b, sizeof(uid_b)), 0);
    ASSERT_NE(iface.reply.node_id, 0);
    ASSERT_NE(iface.reply.node_id, node_a);
}

TEST(DroneCAN_DNA, SharedPrefix)
{
    check_shared_prefix(false);
}

TEST(DroneCAN_DNA, SharedPrefixOverlappingFollowup)
{
    check_shared_prefix(true);
}

// the verification cycle runs off AP_HAL::millis(), so drive the stopped
// SITL clock forward through it
static uint64_t clock_us;

static void advance_clock_ms(uint32_t ms)
{
    clock_us += ms * 1000ULL;
    hal.scheduler->stop_clock(clock_us);
}

// run one verification cycle, more than the 5 seconds apart that they are limited to
static void verify_nodes(AP_DroneCAN_DNA_Server &server)
{
    advance_clock_ms(5100);
    server.verify_nodes();
}

// a node reports healthy and operational, or unhealthy while initialising
static void handle_node_status(AP_DroneCAN_DNA_Server &server, uint8_t node_id, bool healthy)
{
    CanardRxTransfer transfer{};
    transfer.source_node_id = node_id;
    uavcan_protocol_NodeStatus msg{};
    msg.health = UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK;
    msg.mode = healthy ? UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL : UAVCAN_PROTOCOL_NODESTATUS_MODE_INITIALIZATION;
    server.handleNodeStatus(transfer, msg);
}

// a node answers GetNodeInfo with the given unique ID
static void handle_node_info(AP_DroneCAN_DNA_Server &server, uint8_t node_id, const uint8_t uid[16])
{
    CanardRxTransfer transfer{};
    transfer.source_node_id = node_id;
    uavcan_protocol_GetNodeInfoResponse rsp{};
    memcpy(rsp.hardware_version.unique_id, uid, sizeof(rsp.hardware_version.unique_id));
    server.handleNodeInfo(transfer, rsp);
}

// check the server is HEALTHY, reporting the failure message if not
static void assert_prearm_ok(AP_DroneCAN_DNA_Server &server)
{
    char fail_msg[50] {};
    ASSERT_TRUE(server.prearm_check(fail_msg, sizeof(fail_msg))) << fail_msg;
}

static void check_node_id_change(bool via_other_server)
{
    AP_HAL::get_HAL_mutable().storage = &storage;
    // ArduPilot objects rely on zeroed allocation, so create them with new
    AP_DroneCAN &dronecan = *new AP_DroneCAN(0);
    TestInterface &iface1 = *new TestInterface(1);
    TestInterface &iface2 = *new TestInterface(2);
    AP_DroneCAN_DNA_Server &server1 = *new AP_DroneCAN_DNA_Server(dronecan, iface1, 1);
    AP_DroneCAN_DNA_Server &server2 = *new AP_DroneCAN_DNA_Server(dronecan, iface2, 2);

    // the clock may have been moved by an earlier test, so only move it forward
    clock_us = AP_HAL::micros64() + 20000000;
    hal.scheduler->stop_clock(clock_us);

    uint8_t server1_uid[16] = {1};
    ASSERT_TRUE(server1.init(server1_uid, sizeof(server1_uid), 10));
    if (via_other_server) {
        uint8_t server2_uid[16] = {2};
        ASSERT_TRUE(server2.init(server2_uid, sizeof(server2_uid), 11));
    }

    // two nodes on the first bus are registered and verified
    const uint8_t uid_a[16] = {0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7, 0xA8, 0xA9, 0xAA, 0xAB, 0xAC, 0xAD, 0xAE, 0xAF, 0xB0};
    const uint8_t uid_b[16] = {0xB1, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6, 0xB7, 0xB8, 0xB9, 0xBA, 0xBB, 0xBC, 0xBD, 0xBE, 0xBF, 0xC0};
    handle_node_status(server1, 42, true);
    ASSERT_EQ(iface1.request_node_id, 42);
    handle_node_info(server1, 42, uid_a);
    handle_node_status(server1, 50, true);
    ASSERT_EQ(iface1.request_node_id, 50);
    handle_node_info(server1, 50, uid_b);
    assert_prearm_ok(server1);

    // node 42 goes silent while being reconfigured, so its verification times out
    verify_nodes(server1);
    ASSERT_EQ(iface1.request_node_id, 42);
    verify_nodes(server1);
    // node 50 is verified next, and answers
    ASSERT_EQ(iface1.request_node_id, 50);
    handle_node_info(server1, 50, uid_b);

    // the device that was node 42 comes back with a new node ID, initially
    // unhealthy, on the same or the other bus
    AP_DroneCAN_DNA_Server &server = via_other_server ? server2 : server1;
    TestInterface &iface = via_other_server ? iface2 : iface1;
    handle_node_status(server, 43, false);
    ASSERT_EQ(iface.request_node_id, 43);
    handle_node_info(server, 43, uid_a);
    handle_node_status(server, 43, true);
    if (via_other_server) {
        // only the first server is left with stale state for node 42
        assert_prearm_ok(server2);
        handle_node_status(server1, 50, false);
        handle_node_status(server1, 50, true);
    }

    // the next verification cycle forgets the node ID that lost its
    // registration, so the first server can be HEALTHY again
    const unsigned requests = iface1.requests;
    verify_nodes(server1);
    handle_node_status(server1, via_other_server ? 50 : 43, true);
    assert_prearm_ok(server1);

    // the old node ID must not use up verification cycles any more
    EXPECT_EQ(iface1.requests, requests + 1);
    EXPECT_EQ(iface1.request_node_id, via_other_server ? 50 : 43);

    if (!via_other_server) {
        // answer the request, so the next cycle moves on to the other registered node
        handle_node_info(server1, 43, uid_a);
        const unsigned requests_before = iface1.requests;
        verify_nodes(server1);
        EXPECT_EQ(iface1.requests, requests_before + 1);
        EXPECT_EQ(iface1.request_node_id, 50);
    }
}

TEST(DroneCAN_DNA, NodeIdChange)
{
    check_node_id_change(false);
}

TEST(DroneCAN_DNA, NodeIdChangeViaOtherServer)
{
    check_node_id_change(true);
}

} // namespace
#endif // HAL_ENABLE_DRONECAN_DRIVERS

AP_GTEST_MAIN()
