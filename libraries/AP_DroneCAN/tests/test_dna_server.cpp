#include <AP_gtest.h>
#include <AP_HAL/AP_HAL.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

#if HAL_ENABLE_DRONECAN_DRIVERS
#include <AP_DroneCAN/AP_DroneCAN.h>
#include <AP_Logger/AP_Logger.h>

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

class AllocationInterface : public CanardInterface
{
public:
    AllocationInterface() : CanardInterface(1) {}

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

    unsigned replies = 0;
    uavcan_protocol_dynamic_node_id_Allocation reply{};
};

static void check_shared_prefix(bool overlapping_followup)
{
    // Keep the allocation database in memory, not in a local storage file.
    static MemoryStorage storage;
    AP_HAL::get_HAL_mutable().storage = &storage;
    static AP_DroneCAN dronecan(0);
    static AllocationInterface iface;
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

TEST(DroneCAN_DNA, DuplicateNodeStaysFailed)
{
    static MemoryStorage storage;
    AP_HAL::get_HAL_mutable().storage = &storage;
#if HAL_LOGGING_ENABLED
    static AP_Logger logger;
#endif
    static AP_DroneCAN dronecan(1);
    static AllocationInterface iface;
    static AP_DroneCAN_DNA_Server server(dronecan, iface, 2);

    uint8_t server_uid[16] = {2};
    ASSERT_TRUE(server.init(server_uid, sizeof(server_uid), 10));

    const uint8_t uid_1[16] = {2, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
    const uint8_t uid_2[16] = {2, 1, 2, 3, 4, 5, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25};
    const uint8_t uid_3[16] = {2, 1, 2, 3, 4, 5, 26, 27, 28, 29, 30, 31, 32, 33, 34, 35};

    const auto send_status = [&](uint8_t node_id, uint8_t health, uint8_t mode) {
        CanardRxTransfer transfer{};
        transfer.source_node_id = node_id;
        uavcan_protocol_NodeStatus msg{};
        msg.health = health;
        msg.mode = mode;
        server.handleNodeStatus(transfer, msg);
    };
    const auto send_node_info = [&](uint8_t node_id, const uint8_t *uid, const char *name) {
        CanardRxTransfer transfer{};
        transfer.source_node_id = node_id;
        uavcan_protocol_GetNodeInfoResponse rsp{};
        memcpy(rsp.hardware_version.unique_id, uid, sizeof(rsp.hardware_version.unique_id));
        const size_t len = strlen(name);
        ASSERT_LE(len, sizeof(rsp.name.data));
        rsp.name.len = len;
        memcpy(rsp.name.data, name, len);
        server.handleNodeInfo(transfer, rsp);
    };

    char fail_msg[100] {};

    // Register and verify node 11 as healthy.
    send_node_info(11, uid_1, "legit.node");
    send_status(11, UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK, UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL);
    EXPECT_TRUE(server.prearm_check(fail_msg, sizeof(fail_msg)));

    // A duplicate node with a >14-byte name must fail pre-arm and truncate cleanly.
    send_node_info(11, uid_2, "0123456789abcdefghij");
    EXPECT_FALSE(server.prearm_check(fail_msg, sizeof(fail_msg)));
    EXPECT_STREQ(fail_msg, "Duplicate Node 0123456789abcd../11!");

    // Healthy NodeStatus from the colliding ID must not clear DUPLICATE_NODES.
    send_status(11, UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK, UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL);
    EXPECT_FALSE(server.prearm_check(fail_msg, sizeof(fail_msg)));
    EXPECT_STREQ(fail_msg, "Duplicate Node 0123456789abcd../11!");

    // A subsequent non-duplicate response and healthy status must not clear it either.
    send_node_info(11, uid_1, "legit.node");
    send_status(11, UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK, UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL);
    EXPECT_FALSE(server.prearm_check(fail_msg, sizeof(fail_msg)));
    EXPECT_STREQ(fail_msg, "Duplicate Node 0123456789abcd../11!");

    // Another node going unhealthy and recovering must not overwrite DUPLICATE_NODES.
    send_status(12, UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK, UAVCAN_PROTOCOL_NODESTATUS_MODE_MAINTENANCE);
    send_node_info(12, uid_3, "other.node");
    send_status(12, UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK, UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL);
    EXPECT_FALSE(server.prearm_check(fail_msg, sizeof(fail_msg)));
    EXPECT_STREQ(fail_msg, "Duplicate Node 0123456789abcd../11!");

    // A shorter duplicate node name must NUL-terminate without leaving stale bytes.
    send_node_info(11, uid_2, "abc");
    EXPECT_FALSE(server.prearm_check(fail_msg, sizeof(fail_msg)));
    EXPECT_STREQ(fail_msg, "Duplicate Node abc../11!");
}

} // namespace
#endif // HAL_ENABLE_DRONECAN_DRIVERS

AP_GTEST_MAIN()
