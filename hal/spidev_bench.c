/* A Raspberry Pi's /dev/spidev0.0 with the bench at its other end, for hal/mesa_7c81_sim.py.
 *
 * Original code (proprietary, see LICENSE). Preloaded into LinuxCNC's realtime program (LD_PRELOAD) on a computer without an SPI
 * port, so that LinuxCNC's own hm2_spix runs unchanged. Every SPI message goes to the bench as one UDP packet and its answer is
 * what the driver reads. Source of the interface: the kernel's documentation of spidev (Documentation/spi/spidev.rst).
 */
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/spi/spidev.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#define DEVICE "/dev/spidev0.0"
#define BOARD "/proc/device-tree/" /* files "compatible" and "model": neither a Pi 3, 4 nor 5, so hm2_spix takes spidev */
#define PORT 27181
static int port_fd = -1;

static int connect_bench(void)
{
    struct sockaddr_in a = {.sin_family = AF_INET, .sin_port = htons(PORT), .sin_addr.s_addr = htonl(INADDR_LOOPBACK)};
    struct timeval wait = {.tv_usec = 200000};
    int fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (fd < 0 || connect(fd, (struct sockaddr *)&a, sizeof a) || setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &wait, sizeof wait))
        return -1;
    return port_fd = fd;
}

static int name_of_board(void)
{
    int fd = memfd_create("compatible", MFD_CLOEXEC);
    if (fd >= 0 && write(fd, "intui,bench", 12) == 12)
        lseek(fd, 0, SEEK_SET);
    return fd;
}

#define OPENER(name)                                                      \
    int name(const char *path, int flags, ...)                            \
    {                                                                     \
        static int (*real)(const char *, int, ...);                       \
        mode_t mode = 0;                                                  \
        if (!strcmp(path, DEVICE))                                        \
            return connect_bench();                                       \
        if (!strncmp(path, BOARD, sizeof BOARD - 1))                                         \
            return name_of_board();                                       \
        if (flags & (O_CREAT | O_TMPFILE)) {                              \
            va_list v;                                                    \
            va_start(v, flags), mode = va_arg(v, mode_t), va_end(v);      \
        }                                                                 \
        if (!real)                                                        \
            *(void **)&real = dlsym(RTLD_NEXT, #name);                    \
        return real(path, flags, mode);                                   \
    }
OPENER(open)
OPENER(open64)

int __open_2(const char *path, int flags) /* what open() becomes in programs built with _FORTIFY_SOURCE */
{
    return open(path, flags);
}

int close(int fd)
{
    static int (*real)(int);
    if (!real)
        *(void **)&real = dlsym(RTLD_NEXT, "close");
    if (fd == port_fd)
        port_fd = -1;
    return real(fd);
}

/* One message is a list of transfers under one chip select. Packet: for each transfer its length and bytes; the answer has the same
 * lengths without the headers. */
static int message(int fd, struct spi_ioc_transfer *t, int n)
{
    static uint8_t out[65000], in[65000];
    size_t used = 0, total = 0;
    for (int i = 0; i < n; i++) {
        uint32_t len = t[i].len;
        if (used + 4 + len > sizeof out)
            return errno = EMSGSIZE, -1;
        memcpy(out + used, &len, 4);
        if (t[i].tx_buf)
            memcpy(out + used + 4, (void *)(uintptr_t)t[i].tx_buf, len);
        else
            memset(out + used + 4, 0, len);
        used += 4 + len, total += len;
    }
    while (recv(fd, in, sizeof in, MSG_DONTWAIT) >= 0) /* a late answer to an earlier message */
        ;
    ssize_t got = send(fd, out, used, 0);
    while (got >= 0 && (got = recv(fd, in, sizeof in, 0)) < 0 && errno == EINTR) /* a stopped process goes on: no error of the board */
        got = 0;
    if (got != (ssize_t)total)
        return errno = EIO, -1;
    for (int i = 0, at = 0; i < n; at += t[i].len, i++)
        if (t[i].rx_buf)
            memcpy((void *)(uintptr_t)t[i].rx_buf, in + at, t[i].len);
    return (int)total;
}

int ioctl(int fd, unsigned long request, ...)
{
    static int (*real)(int, unsigned long, ...);
    va_list v;
    void *arg;
    va_start(v, request), arg = va_arg(v, void *), va_end(v);
    if (fd >= 0 && fd == port_fd && _IOC_TYPE(request) == SPI_IOC_MAGIC) {
        if (_IOC_NR(request) == 0)
            return message(fd, arg, _IOC_SIZE(request) / sizeof(struct spi_ioc_transfer));
        if (_IOC_DIR(request) == _IOC_READ)
            memset(arg, 0, _IOC_SIZE(request));
        return 0;
    }
    if (!real)
        *(void **)&real = dlsym(RTLD_NEXT, "ioctl");
    return real(fd, request, arg);
}
