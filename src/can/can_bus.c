/* can_bus.c - see can_bus.h */
#define _GNU_SOURCE
#include "can_bus.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <net/if.h>
#include <netinet/in.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#if defined(TMS_HAVE_SOCKETCAN)
#if defined(__QNX__)
#include <hw/socketcan.h>
#define IFR_INDEX(ifr) ((ifr).ifr_ifru.ifru_index) /* QNX struct ifreq has no ifr_ifindex */
#else
#include <linux/can.h>
#include <linux/can/raw.h>
#define IFR_INDEX(ifr) ((ifr).ifr_ifindex)
#endif
#endif

#define UDP_NODES 4
#define UDP_WIRE 16

typedef enum { BUS_UDP, BUS_SOCKETCAN } bus_kind_t;

struct can_bus {
    bus_kind_t kind;
    int fd;
    int node;
    unsigned port_base;
};

static int set_nonblock(int fd)
{
    const int fl = fcntl(fd, F_GETFL);
    return (fl < 0) ? -1 : fcntl(fd, F_SETFL, fl | O_NONBLOCK);
}

static can_bus_t *open_udp(const char *args)
{
    char *end = NULL;
    const unsigned long base_ul = strtoul(args, &end, 10);
    long node_l = -1;
    if (end != args && *end == ':') {
        const char *n = end + 1;
        node_l = strtol(n, &end, 10);
        if (end == n || *end != '\0') {
            node_l = -1;
        }
    }
    const unsigned base = (unsigned)base_ul;
    const int node = (int)node_l;
    if (node_l < 0 || node_l >= UDP_NODES || base_ul == 0ul || base_ul > 65000ul) {
        fprintf(stderr, "can_bus: udp spec is udp:<port-base>:<node 0..3>\n");
        return NULL;
    }
    const int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        return NULL;
    }
    struct sockaddr_in a;
    memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    a.sin_port = htons((uint16_t)(base + (unsigned)node));
    if (bind(fd, (struct sockaddr *)&a, sizeof a) < 0 || set_nonblock(fd) < 0) {
        fprintf(stderr, "can_bus: bind udp port %u: %s\n", base + (unsigned)node, strerror(errno));
        close(fd);
        return NULL;
    }
    can_bus_t *b = calloc(1, sizeof *b);
    if (b == NULL) {
        close(fd);
        return NULL;
    }
    b->kind = BUS_UDP;
    b->fd = fd;
    b->node = node;
    b->port_base = base;
    return b;
}

#if defined(TMS_HAVE_SOCKETCAN)
static can_bus_t *open_socketcan(const char *ifname)
{
    const int fd = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd < 0) {
        fprintf(stderr, "can_bus: socket(PF_CAN): %s\n", strerror(errno));
        return NULL;
    }
    struct ifreq ifr;
    memset(&ifr, 0, sizeof ifr);
    snprintf(ifr.ifr_name, sizeof ifr.ifr_name, "%s", ifname);
    if (ioctl(fd, SIOCGIFINDEX, &ifr) < 0) {
        fprintf(stderr, "can_bus: interface %s: %s\n", ifname, strerror(errno));
        close(fd);
        return NULL;
    }
    struct sockaddr_can addr;
    memset(&addr, 0, sizeof addr);
    addr.can_family = AF_CAN;
    addr.can_ifindex = IFR_INDEX(ifr);
    if (bind(fd, (struct sockaddr *)&addr, sizeof addr) < 0 || set_nonblock(fd) < 0) {
        fprintf(stderr, "can_bus: bind %s: %s\n", ifname, strerror(errno));
        close(fd);
        return NULL;
    }
    can_bus_t *b = calloc(1, sizeof *b);
    if (b == NULL) {
        close(fd);
        return NULL;
    }
    b->kind = BUS_SOCKETCAN;
    b->fd = fd;
    return b;
}
#endif

can_bus_t *can_bus_open(const char *spec)
{
    if (strncmp(spec, "udp:", 4) == 0) {
        return open_udp(spec + 4);
    }
    if (strncmp(spec, "socketcan:", 10) == 0) {
#if defined(TMS_HAVE_SOCKETCAN)
        return open_socketcan(spec + 10);
#else
        fprintf(stderr, "can_bus: built without SocketCAN support\n");
        return NULL;
#endif
    }
    fprintf(stderr, "can_bus: unknown bus '%s' (use udp:<base>:<node> or socketcan:<if>)\n", spec);
    return NULL;
}

int can_bus_send(can_bus_t *b, const can_frame_t *f)
{
    if (b->kind == BUS_UDP) {
        uint8_t w[UDP_WIRE];
        memset(w, 0, sizeof w);
        w[0] = (uint8_t)(f->id & 0xFFu);
        w[1] = (uint8_t)((f->id >> 8) & 0xFFu);
        w[2] = (uint8_t)((f->id >> 16) & 0xFFu);
        w[3] = (uint8_t)((f->id >> 24) & 0xFFu);
        w[4] = f->dlc;
        memcpy(&w[8], f->data, 8);
        for (int n = 0; n < UDP_NODES; n++) {
            if (n == b->node) {
                continue;
            }
            struct sockaddr_in a;
            memset(&a, 0, sizeof a);
            a.sin_family = AF_INET;
            a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
            a.sin_port = htons((uint16_t)(b->port_base + (unsigned)n));
            /* nobody listening on a port is normal on a simulated bus */
            (void)sendto(b->fd, w, sizeof w, 0, (struct sockaddr *)&a, sizeof a);
        }
        return 0;
    }
#if defined(TMS_HAVE_SOCKETCAN)
    struct can_frame cf;
    memset(&cf, 0, sizeof cf);
    cf.can_id = f->id & CAN_SFF_MASK;
    cf.can_dlc = f->dlc;
    memcpy(cf.data, f->data, 8);
    const ssize_t n = write(b->fd, &cf, sizeof cf);
    return (n == (ssize_t)sizeof cf) ? 0 : -errno;
#else
    return -ENOSYS;
#endif
}

int can_bus_recv(can_bus_t *b, can_frame_t *f)
{
    /* Poll first: QNX's CAN module can block in read() on a non-blocking
     * socket (found on the Pi 4 cluster, docs/qnx.md there). */
    struct pollfd p = {.fd = b->fd, .events = POLLIN, .revents = 0};
    const int pr = poll(&p, 1, 0);
    if (pr < 0) {
        return (errno == EINTR) ? 0 : -errno;
    }
    if (pr == 0 || (p.revents & POLLIN) == 0) {
        return 0;
    }
    if (b->kind == BUS_UDP) {
        uint8_t w[UDP_WIRE];
        const ssize_t n = recv(b->fd, w, sizeof w, 0);
        if (n < 0) {
            return (errno == EAGAIN || errno == EWOULDBLOCK || errno == ECONNREFUSED) ? 0 : -errno;
        }
        if (n != UDP_WIRE) {
            return 0; /* not ours */
        }
        f->id = (uint32_t)w[0] | ((uint32_t)w[1] << 8) | ((uint32_t)w[2] << 16) | ((uint32_t)w[3] << 24);
        f->dlc = w[4];
        memcpy(f->data, &w[8], 8);
        return 1;
    }
#if defined(TMS_HAVE_SOCKETCAN)
    struct can_frame cf;
    const ssize_t n = read(b->fd, &cf, sizeof cf);
    if (n < 0) {
        return (errno == EAGAIN || errno == EWOULDBLOCK) ? 0 : -errno;
    }
    if (n != (ssize_t)sizeof cf) {
        return 0;
    }
    f->id = cf.can_id & CAN_SFF_MASK;
    f->dlc = cf.can_dlc;
    memcpy(f->data, cf.data, 8);
    return 1;
#else
    return -ENOSYS;
#endif
}

void can_bus_close(can_bus_t *b)
{
    if (b != NULL) {
        close(b->fd);
        free(b);
    }
}
