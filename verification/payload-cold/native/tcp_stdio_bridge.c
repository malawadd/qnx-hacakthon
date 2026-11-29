/* Present one local TCP connection as the frozen controller's unchanged byte stream. */

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <stdio.h>
#include <sys/socket.h>
#include <unistd.h>

int main(int argc, char **argv)
{
    if (argc != 2)
        return 2;
    const int listener = socket(AF_INET, SOCK_STREAM, 0);
    struct sockaddr_in address = {0};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_ANY);
    if (listener < 0 || bind(listener, (struct sockaddr *)&address, sizeof(address)) < 0
            || listen(listener, 1) < 0)
        return 3;
    socklen_t length = sizeof(address);
    if (getsockname(listener, (struct sockaddr *)&address, &length) < 0)
        return 4;
    printf("SOCKET-READY %u\n", (unsigned)ntohs(address.sin_port));
    if (fflush(stdout) != 0)
        return 5;
    const int peer = accept(listener, NULL, NULL);
    close(listener);
    const int enabled = 1;
    if (peer < 0 || setsockopt(peer, IPPROTO_TCP, TCP_NODELAY, &enabled, sizeof(enabled)) < 0
            || dup2(peer, STDIN_FILENO) < 0 || dup2(peer, STDOUT_FILENO) < 0)
        return 6;
    if (peer > STDERR_FILENO)
        close(peer);
    execl(argv[1], argv[1], (char *)NULL);
    perror("controller exec");
    return 7;
}
