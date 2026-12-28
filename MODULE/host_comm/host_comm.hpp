#pragma once

#include "host_comm_protocol.hpp"

#include <atomic>
#include <cstdint>
#include <optional>

struct udp_pcb;
struct pbuf;
struct ip4_addr;

namespace host_comm {

/// @brief 基于 LwIP Raw UDP API 的上下位机通信模块。
class HostComm {
public:
    HostComm() = default;

    HostComm(const HostComm&) = delete;
    HostComm& operator=(const HostComm&) = delete;
    HostComm(HostComm&&) = delete;
    HostComm& operator=(HostComm&&) = delete;

    /// @brief 绑定 UDP 接收端口，须在 LwIP 初始化完成后于任务上下文调用。
    bool init();

    /// @brief 读取最新上位机指令。未连接或超时时返回空。
    [[nodiscard]] std::optional<Received> latest_command() const;

    /// @brief 获取累计收到的合法指令包数量。
    [[nodiscard]] std::uint32_t rx_count() const noexcept;

    /// @brief 发送遥测包到固定上位机地址。
    void send_telemetry(DownToUpPacket pkt);

private:
    static void udp_recv_callback(void* arg, udp_pcb* pcb, pbuf* buf, const ip4_addr* addr,
                                  std::uint16_t port);
    void on_packet_received(const pbuf* buf);

    udp_pcb* m_pcb{nullptr};
    Inbox m_inbox;
    std::uint32_t m_tx_seq{0};
    std::atomic<std::uint32_t> m_rx_count{0};
};

} // namespace host_comm
