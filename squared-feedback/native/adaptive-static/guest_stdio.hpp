#pragma once
#include <cstdio>
#if defined(__QNXNTO__) && defined(ROUTE_SOCKET)
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>
#elif defined(_WIN32)
#include <fcntl.h>
#include <io.h>
#endif

// A single peer owns the guest process and its native message channel for the entire mission.
inline int start_guest_stream() {
#if defined(__QNXNTO__) && defined(ROUTE_SOCKET)
    int listener=socket(AF_INET,SOCK_STREAM,0);
    if(listener<0) return 20;
    sockaddr_in address{};
    address.sin_family=AF_INET;
    address.sin_addr.s_addr=htonl(INADDR_ANY);
    socklen_t length=sizeof(address);
    if(bind(listener,reinterpret_cast<sockaddr*>(&address),length)<0 || listen(listener,1)<0 ||
       getsockname(listener,reinterpret_cast<sockaddr*>(&address),&length)<0) return 21;
    std::printf("SOCKET-READY %u\n",ntohs(address.sin_port));
    std::fflush(stdout);
    int stream=accept(listener,nullptr,nullptr);
    close(listener);
    int one=1;
    if(stream<0 || setsockopt(stream,IPPROTO_TCP,TCP_NODELAY,&one,sizeof(one))<0 ||
       dup2(stream,STDIN_FILENO)<0 || dup2(stream,STDOUT_FILENO)<0) return 22;
    close(stream);
#elif defined(_WIN32)
    _setmode(_fileno(stdin),_O_BINARY);
    _setmode(_fileno(stdout),_O_BINARY);
#endif
    return 0;
}
