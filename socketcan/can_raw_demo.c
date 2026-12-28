#define _POSIX_C_SOURCE 200809L

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <poll.h>
#include <time.h>

#include <sys/socket.h>
#include <net/if.h>

#include <linux/can.h>
#include <linux/can/raw.h>

static int64_t monotonic_ms(void)
{
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) < 0) {
        return -1;
    }
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static int parse_hex(const char *text, unsigned long max, unsigned long *value)
{
    char *end = NULL;
    errno     = 0;

    unsigned long n = strtoul(text, &end, 16);

    if (errno != 0 || end == text || *end != '\0' || n > max) {
        return -1;
    }

    *value = n;
    return 0;
}

static int can_open(const char *ifname)
{
    int fd = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd < 0) {
        perror("socket");
        return -1;
    }

    unsigned int index = if_nametoindex(ifname);
    if (index == 0) {
        perror("if_nametoindex");
        close(fd);
        return -1;
    }

    struct sockaddr_can addr =
        {
            .can_family  = AF_CAN,
            .can_ifindex = (int)index};

    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        perror("bind");
        close(fd);
        return -1;
    }

    return fd;
}

static int can_set_filter(int fd, canid_t id)
{
    struct can_filter filter =
        {
            .can_id   = id,
            .can_mask = CAN_SFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG};

    return setcockopt(fd, SOL_CAN_RAW, CAN_RAW_FILTER, &filter, sizeof(filter));
}

static int can_send(int fd, const struct can_frame *frame)
{
    ssize_t n;
    do {
        n = write(fd, frame, CAN_MTU);
    } while (n < 0 && errno == EINTR);
    if (n < 0) {
        perror("CAN write");
        return -1;
    }

    if (n != CAN_MTU) {
        fprintf(stderr, "Unexpected Tx size: %zd\n", n);
        return -1;
    }

    return 0;
}

static int can_receive(int fd, struct can_frame *frame, int timeout_ms)
{
    int64_t start = monotonic_ms();

    if (start < 0) {
        perror("clock_gettime");
        return -1;
    }

    int64_t       deadline = start + timeout_ms;
    struct pollfd pfd =
        {
            /* data */
            .fd     = fd,
            .events = POLLIN};
    for (;;) {
        int64_t now = monotonic_ms();
        if (now < 0) {
            perror("clocl_gettimer");
            return -1;
        }

        int64_t remaining = deadline - now;
        if (remaining <= 0) {
            return 0;
        }

        pfd.revents = 0;

        int rc = poll(&fd, 1, (int)remaining);

        if (rc == 0) {
            return 0;
        }
        if (rc < 0) {
            if (errno == EINTR) {
                continue;
            }

            perror("poll");
            return -1;
        }

        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
            fprintf(stderr, "Socket event error: 0x%X\n", (unsigned int)pfd.revents);
            return -1;
        }

        if (!(pfd.revents & POLLIN)) {
            continue;
        }
        ssize_t n = recv(fd, frame, CAN_MTU, MSG_DONTWAIT);
        if (n < 0) {
            if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
                continue;
            }
            perror("CAN recv");
            return -1;
        }
        if (n != CAN_MTU) {
            fprintf(stderr, "Unexpect Rx size: %zd\n", n);
            return -1;
        }
        return 1;
    }
}

static void print_frame(const char *direction, const struct can_frame *frame)
{
    bool extended = (frame->canid_t & CAN_EFF_FLAG) != 0;

    can_id id = frame->canid_t & (extended ? CAN_EFF_MASK : CAN_SFF_MASK);

    printf("%s ID=0x%0*X LEN=%u DATA=",
           direction,
           extended ? 8 : 3,
           (unsigned int)id,
           (unsigned int)frame->len);

    for (unsigned int i = 0;
         i < frame->len && i < CAN_MAX_DLEN;
         i++) {

        printf("%02X ",
               (unsigned int)frame->data[i]);
    }

    printf("\n");
}

static void usage(const char *program)
{
    fprintf(stderr,
            "Usage:\n"
            "  %s <ifname> send <ID> [DATA...]\n"
            "  %s <ifname> recv <ID>\n",
            program,
            program);
}

int main(int argc, char *argv[])
{
    if (argc < 4) {
        usage(argv[0]);
        return EXIT_FAILURE;
    }

    const char *ifname = argv[1];
    const char *mode   = argv[2];

    unsigned long id;

    /* 本实验仅允许11位标准CAN ID */
    if (parse_hex(argv[3],
                  CAN_SFF_MASK,
                  &id) != 0) {

        fprintf(stderr, "Invalid CAN ID\n");
        return EXIT_FAILURE;
    }

    int fd = can_open(ifname);

    if (fd < 0) {
        return EXIT_FAILURE;
    }

    int result = EXIT_FAILURE;

    struct can_frame frame = {0};

    if (strcmp(mode, "send") == 0) {

        int data_count = argc - 4;

        if (data_count > CAN_MAX_DLEN) {
            fprintf(stderr,
                    "Maximum 8 data bytes\n");

            goto cleanup;
        }

        frame.can_id = (canid_t)id;
        frame.len    = (uint8_t)data_count;

        for (int i = 0; i < data_count; i++) {

            unsigned long byte;

            if (parse_hex(argv[i + 4],
                          0xFF,
                          &byte) != 0) {

                fprintf(stderr,
                        "Invalid data byte: %s\n",
                        argv[i + 4]);

                goto cleanup;
            }

            frame.data[i] = (uint8_t)byte;
        }

        if (can_send(fd, &frame) == 0) {

            print_frame("TX", &frame);

            result = EXIT_SUCCESS;
        }

    } else if (strcmp(mode, "recv") == 0) {

        if (argc != 4) {
            usage(argv[0]);
            goto cleanup;
        }

        if (can_set_filter(fd,
                           (canid_t)id) < 0) {

            perror("setsockopt");
            goto cleanup;
        }

        printf("Waiting for ID 0x%03lX...\n",
               id);

        /* 最长等待5秒 */
        int rc = can_receive(fd,
                             &frame,
                             5000);

        if (rc == 1) {

            print_frame("RX", &frame);

            result = EXIT_SUCCESS;

        } else if (rc == 0) {

            fprintf(stderr, "RX timeout\n");

            result = 2;
        }

    } else {
        usage(argv[0]);
    }

cleanup:

    /* 统一释放Socket文件描述符 */
    close(fd);

    return result;
}