#ifndef NICAM_UECP_UDP_H
#define NICAM_UECP_UDP_H
/* Numeric IPv4:port. listen=1 binds, otherwise connect for UDP output. */
int uecp_socket(const char *endpoint, int listen);
#endif
