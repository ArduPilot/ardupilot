#pragma once

#include "AP_Networking_Config.h"

#ifdef AP_NETWORKING_BACKEND_PPP
#include "AP_Networking_Backend.h"
#include <atomic>

#ifndef AP_NETWORKING_PPP_NUM_INTERFACES
#define AP_NETWORKING_PPP_NUM_INTERFACES 3
#endif

class AP_Networking_PPP : public AP_Networking_Backend
{
public:
    using AP_Networking_Backend::AP_Networking_Backend;

    /* Do not allow copies */
    CLASS_NO_COPY(AP_Networking_PPP);

    bool init() override;

    // hook for custom routes
    struct netif *routing_hook(uint32_t dest) override;

#if AP_NETWORKING_CAPTURE_ENABLED
    // hook for PPP capture
    static void capture_hook(const struct ppp_pcb_s *pcb, const struct pbuf *pb);
#endif

private:
    void ppp_loop(void);

    struct SoftFlowState;

    struct PPP_Instance {
        uint8_t idx;
        AP_Networking_PPP *backend;
        AP_HAL::UARTDriver *uart;
        struct netif *pppif;
        struct ppp_pcb_s *ppp;
        std::atomic<bool> need_restart;
        uint32_t last_read_ms;
        uint32_t baud;

        // outgoing frames are staged here so only complete frames
        // reach the uart. A frame that does not fit waits for space
        // instead of being lost
        struct {
            HAL_Semaphore sem;
            uint8_t *buf;
            uint32_t len;
            uint32_t uart_capacity;
            bool pending;
        } tx;
        bool write_frame(void);
#if AP_NETWORKING_CAPTURE_ENABLED
        struct {
            HAL_Semaphore sem;
            int fd = -1;
        } capture;
        void capture_data(const uint8_t *ptr, uint32_t len);
        void capture_hook(const struct pbuf *pb);
#endif
    } iface[AP_NETWORKING_PPP_NUM_INTERFACES];

    static SoftFlowState *get_soft_flow_state(const PPP_Instance &inst);
    void restart_instance(const uint8_t idx, SoftFlowState *soft_flow_state = nullptr);
    bool update_instance(const uint8_t idx);
    bool update_instance_soft_flow(const uint8_t idx);
    void update_soft_flow_tx(PPP_Instance &inst);
#if AP_NETWORKING_CAPTURE_ENABLED
    void start_capture(void);
    void stop_capture(void);
#endif

    static void ppp_status_callback(struct ppp_pcb_s *pcb, int code, void *ctx);
    static void ppp_status_soft_flow_callback(struct ppp_pcb_s *pcb, int code, void *ctx);
    static uint32_t ppp_output_cb(struct ppp_pcb_s *pcb, const void *data, uint32_t len, void *ctx);
    static uint32_t ppp_output_soft_flow_cb(struct ppp_pcb_s *pcb, const void *data, uint32_t len, void *ctx);
};

#endif // AP_NETWORKING_BACKEND_PPP
