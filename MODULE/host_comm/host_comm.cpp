#include "host_comm.hpp"

#include "FreeRTOS.h"
#include "lwip/ip_addr.h"
#include "lwip/netif.h"
#include "lwip/pbuf.h"
#include "lwip/tcpip.h"
#include "lwip/udp.h"
#include "rtos_utility.hpp"
#include "task.h"

#include <cstring>

namespace host_comm {

bool HostComm::init() {
    if (netif_default == nullptr) {
        return false;
    }

    LOCK_TCPIP_CORE();
    udp_pcb* pcb = udp_new();
    if (pcb == nullptr) {
        UNLOCK_TCPIP_CORE();
        return false;
    }

    if (udp_bind(pcb, IP_ADDR_ANY, kRxPort) != ERR_OK) {
        udp_remove(pcb);
        UNLOCK_TCPIP_CORE();
        return false;
    }

    udp_recv(pcb, &HostComm::udp_recv_callback, this);
    m_pcb = pcb;
    UNLOCK_TCPIP_CORE();
    return true;
}

std::optional<Received> HostComm::latest_command() const {
    const rtos::CriticalSection guard;
    return m_inbox.latest(rtos::now_ms());
}

std::uint32_t HostComm::rx_count() const noexcept {
    return m_rx_count.load(std::memory_order_relaxed);
}

void HostComm::send_telemetry(DownToUpPacket pkt) {
    pkt.tx_seq = ++m_tx_seq;

    ip_addr_t remote_ip{};
    IP4_ADDR(&remote_ip, kRemoteIp[0], kRemoteIp[1], kRemoteIp[2], kRemoteIp[3]);

    LOCK_TCPIP_CORE();
    pbuf* buf = pbuf_alloc(PBUF_TRANSPORT, sizeof(DownToUpPacket), PBUF_RAM);
    if (buf != nullptr) {
        std::memcpy(buf->payload, &pkt, sizeof(DownToUpPacket));
        (void)udp_sendto(m_pcb, buf, &remote_ip, kTxPort);
        pbuf_free(buf);
    }
    UNLOCK_TCPIP_CORE();
}

void HostComm::udp_recv_callback(void* arg, udp_pcb*, pbuf* buf, const ip4_addr* addr,
                                 std::uint16_t port) {
    ip4_addr_t host{};
    IP4_ADDR(&host, kRemoteIp[0], kRemoteIp[1], kRemoteIp[2], kRemoteIp[3]);
    if (addr && ip4_addr_cmp(addr, &host) && port == kTxPort) {
        static_cast<HostComm*>(arg)->on_packet_received(buf);
    }
    pbuf_free(buf);
}

void HostComm::on_packet_received(const pbuf* buf) {
    if (buf->tot_len != sizeof(UpToDownPacket)) {
        return;
    }

    UpToDownPacket pkt{};
    if (pbuf_copy_partial(buf, &pkt, sizeof(pkt), 0U) != sizeof(pkt)) return;
    const rtos::CriticalSection guard;
    if (m_inbox.accept(pkt, rtos::now_ms())) {
        m_rx_count.fetch_add(1U, std::memory_order_relaxed);
    }
}

} // namespace host_comm
