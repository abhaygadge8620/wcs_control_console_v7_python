#include "multicast.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#include <iphlpapi.h>
#pragma comment(lib, "iphlpapi.lib")
#else
#include <arpa/inet.h>
#include <ifaddrs.h>
#include <netinet/in.h>
#include <sys/socket.h>
#endif

typedef struct interface_ip {
    uint32_t addr_be;
} interface_ip_t;

#ifdef _WIN32
/* Static buffer for adapter addresses (32KB should handle most systems) */
#define MAX_ADAPTER_BUFFER_SIZE 32768
static unsigned char g_adapter_buffer[MAX_ADAPTER_BUFFER_SIZE];
#endif

static size_t collect_interface_ips(interface_ip_t *items, size_t capacity) {
    size_t count = 0;

#ifdef _WIN32
    ULONG flags = GAA_FLAG_SKIP_ANYCAST | GAA_FLAG_SKIP_MULTICAST | GAA_FLAG_SKIP_DNS_SERVER;
    ULONG buffer_len = MAX_ADAPTER_BUFFER_SIZE;
    IP_ADAPTER_ADDRESSES *addresses = (IP_ADAPTER_ADDRESSES *)g_adapter_buffer;
    IP_ADAPTER_ADDRESSES *adapter;

    if (GetAdaptersAddresses(AF_INET, flags, 0, addresses, &buffer_len) != NO_ERROR) {
        return 0;
    }

    for (adapter = addresses; (adapter != NULL) && (count < capacity); adapter = adapter->Next) {
        IP_ADAPTER_UNICAST_ADDRESS *ua;

        if ((adapter->OperStatus != IfOperStatusUp) || (adapter->IfType == IF_TYPE_SOFTWARE_LOOPBACK)) {
            continue;
        }

        for (ua = adapter->FirstUnicastAddress; (ua != NULL) && (count < capacity); ua = ua->Next) {
            SOCKADDR_IN *addr_in;
            if ((ua->Address.lpSockaddr == NULL) || (ua->Address.lpSockaddr->sa_family != AF_INET)) {
                continue;
            }
            addr_in = (SOCKADDR_IN *)ua->Address.lpSockaddr;
            items[count].addr_be = addr_in->sin_addr.s_addr;
            ++count;
        }
    }
#else
    struct ifaddrs *ifaddr = NULL;
    struct ifaddrs *ifa;

    if (getifaddrs(&ifaddr) != 0) {
        return 0;
    }

    for (ifa = ifaddr; (ifa != NULL) && (count < capacity); ifa = ifa->ifa_next) {
        struct sockaddr_in *addr_in;
        if ((ifa->ifa_addr == NULL) || (ifa->ifa_addr->sa_family != AF_INET)) {
            continue;
        }
        if (strncmp(ifa->ifa_name, "can", 3) == 0) {
            continue;
        }
        if (strncmp(ifa->ifa_name, "lo", 2) == 0) {
            continue;
        }
        addr_in = (struct sockaddr_in *)ifa->ifa_addr;
        items[count].addr_be = addr_in->sin_addr.s_addr;
        ++count;
    }

    freeifaddrs(ifaddr);
#endif

    return count;
}

static int build_payload(char *buffer, size_t buffer_len, const joystick_state_t *state, double heartbeat) {
    return snprintf(
        buffer,
        buffer_len,
        "{"
        "\"axes\":{\"x\":%.6f,\"y\":%.6f},"
        "\"thumbwheels\":{\"thumb_a\":%.6f,\"thumb_b\":%.6f,\"thumb_c\":%.6f},"
        "\"buttons\":{"
        "\"button_1\":%d,\"button_2\":%d,\"button_3\":%d,\"button_4\":%d,\"button_5\":%d,"
        "\"trigger_up\":%d,\"trigger_down\":%d,\"button_6\":%d,\"reserved_2\":%d,\"reserved_3\":%d,\"reserved_4\":%d"
        "},"
        "\"hats\":{\"hat_0\":{\"x\":%d,\"y\":%d}},"
        "\"connected\":%s,"
        "\"heartbeat\":%.6f"
        "}",
        state->axes[AXIS_X].normalized,
        state->axes[AXIS_Y].normalized,
        state->axes[AXIS_A].normalized,
        state->axes[AXIS_B].normalized,
        state->axes[AXIS_C].normalized,
        state->buttons[0],
        state->buttons[1],
        state->buttons[2],
        state->buttons[3],
        state->buttons[4],
        state->buttons[5],
        state->buttons[6],
        state->buttons[7],
        state->buttons[8],
        state->buttons[9],
        state->buttons[10],
        state->hats[0].x,
        state->hats[0].y,
        state->connected ? "true" : "false",
        heartbeat
    );
}

int multicast_sender_init(multicast_sender_t *sender, const char *multicast_addr, int port) {
    unsigned char ttl = 2;

    memset(sender, 0, sizeof(*sender));
    sender->socket_fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sender->socket_fd == INVALID_SOCKET) {
        return -1;
    }

    strncpy(sender->multicast_addr, multicast_addr, sizeof(sender->multicast_addr) - 1);
    sender->port = port;

    if (setsockopt(sender->socket_fd, IPPROTO_IP, IP_MULTICAST_TTL, (const char *)&ttl, sizeof(ttl)) == SOCKET_ERROR) {
        multicast_sender_close(sender);
        return -1;
    }

    return 0;
}

void multicast_sender_close(multicast_sender_t *sender) {
    if (sender->socket_fd != INVALID_SOCKET) {
        CLOSE_SOCKET(sender->socket_fd);
        sender->socket_fd = INVALID_SOCKET;
    }
}

int multicast_sender_send_state(multicast_sender_t *sender, const joystick_state_t *state, double heartbeat) {
    struct sockaddr_in dest_addr;
    char payload[1024];
    interface_ip_t interface_ips[64];
    size_t interface_count;
    int payload_len;
    size_t i;

    memset(&dest_addr, 0, sizeof(dest_addr));
    dest_addr.sin_family = AF_INET;
    dest_addr.sin_port = htons((uint16_t)sender->port);
    if (inet_pton(AF_INET, sender->multicast_addr, &dest_addr.sin_addr) != 1) {
        return -1;
    }

    payload_len = build_payload(payload, sizeof(payload), state, heartbeat);
    if ((payload_len <= 0) || ((size_t)payload_len >= sizeof(payload))) {
        return -1;
    }

    interface_count = collect_interface_ips(interface_ips, (sizeof(interface_ips) / sizeof(interface_ips[0])));
    if (interface_count == 0) {
        return (sendto(sender->socket_fd, payload, (size_t)payload_len, 0, (struct sockaddr *)&dest_addr, sizeof(dest_addr)) == SOCKET_ERROR) ? -1 : 0;
    }

    for (i = 0; i < interface_count; ++i) {
        if (setsockopt(sender->socket_fd, IPPROTO_IP, IP_MULTICAST_IF, (const char *)&interface_ips[i].addr_be, sizeof(interface_ips[i].addr_be)) == SOCKET_ERROR) {
            continue;
        }

        if (sendto(sender->socket_fd, payload, (size_t)payload_len, 0, (struct sockaddr *)&dest_addr, sizeof(dest_addr)) == SOCKET_ERROR) {
            return -1;
        }
    }

    return 0;
}
