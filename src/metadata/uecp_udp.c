#include "uecp_udp.h"
#include <arpa/inet.h>
#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

int uecp_socket(const char *endpoint, int listen) {
    struct sockaddr_in addr = {.sin_family=AF_INET};
    char ip[INET_ADDRSTRLEN], *end;
    const char *colon = strchr(endpoint, ':');
    if (!colon || (size_t)(colon-endpoint) >= sizeof(ip)) goto invalid;
    size_t length = colon-endpoint;
    memcpy(ip, endpoint, length);
    ip[length] = 0;
    long port = strtol(colon+1, &end, 10);
    if (*end || port < 1 || port > 65535 || inet_pton(AF_INET, ip, &addr.sin_addr) != 1) goto invalid;
    addr.sin_port = htons(port);
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) return -1;
    int rc = listen ? bind(fd, (struct sockaddr *)&addr, sizeof(addr)) :
                      connect(fd, (struct sockaddr *)&addr, sizeof(addr));
    if (rc < 0) { int err = errno; close(fd); errno = err; return -1; }
    return fd;
invalid:
    errno = EINVAL;
    return -1;
}
