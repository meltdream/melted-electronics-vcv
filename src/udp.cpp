#include "udp.hpp"
#include <cstring>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#ifndef SIO_UDP_CONNRESET
#define SIO_UDP_CONNRESET _WSAIOW(IOC_VENDOR, 12)
#endif
typedef SOCKET sock_t;
static const sock_t NO_SOCKET = INVALID_SOCKET;
static void closeSock(sock_t s) { closesocket(s); }
static int lastError() { return WSAGetLastError(); }
static bool wouldBlock(int e) { return e == WSAEWOULDBLOCK; }
#else
#include <arpa/inet.h>
#include <cerrno>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
typedef int sock_t;
static const sock_t NO_SOCKET = -1;
static void closeSock(sock_t s) { close(s); }
static int lastError() { return errno; }
static bool wouldBlock(int e) { return e == EAGAIN || e == EWOULDBLOCK; }
#endif

struct UdpSender::Impl {
	sock_t s = NO_SOCKET;
	sockaddr_in to{};
	bool wsa = false;
};

UdpSender::UdpSender() : impl(new Impl) {
#if defined(_WIN32)
	WSADATA d;
	impl->wsa = WSAStartup(MAKEWORD(2, 2), &d) == 0;
#endif
	impl->s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
	if (impl->s == NO_SOCKET) return;
	int yes = 1;
	setsockopt(impl->s, SOL_SOCKET, SO_BROADCAST, (const char*) &yes, sizeof(yes));   // allows x.x.x.255
#if defined(_WIN32)
	u_long nb = 1;
	ioctlsocket(impl->s, FIONBIO, &nb);
	// otherwise a datagram to a port nobody listens on makes the next receive fail with WSAECONNRESET
	BOOL no = FALSE;
	DWORD got = 0;
	WSAIoctl(impl->s, SIO_UDP_CONNRESET, &no, sizeof(no), nullptr, 0, &got, nullptr, nullptr);
#else
	fcntl(impl->s, F_SETFL, fcntl(impl->s, F_GETFL, 0) | O_NONBLOCK);
#if defined(SO_NOSIGPIPE)
	setsockopt(impl->s, SOL_SOCKET, SO_NOSIGPIPE, &yes, sizeof(yes));
#endif
#endif
	// a fixed port of our own from the start, so answers can be read before the first send
	sockaddr_in any{};
	any.sin_family = AF_INET;
	any.sin_addr.s_addr = htonl(INADDR_ANY);
	any.sin_port = 0;
	bind(impl->s, (const sockaddr*) &any, sizeof(any));
}

UdpSender::~UdpSender() {
	if (impl->s != NO_SOCKET) closeSock(impl->s);
#if defined(_WIN32)
	if (impl->wsa) WSACleanup();
#endif
	delete impl;
}

bool UdpSender::setTarget(const std::string& host, int port, std::string& error) {
	hasTarget = false;
	if (impl->s == NO_SOCKET) { error = "No network socket"; return false; }
	if (port < 1 || port > 65535) { error = "Port must be 1-65535"; return false; }
	sockaddr_in a{};
	a.sin_family = AF_INET;
	a.sin_port = htons(uint16_t(port));
	if (inet_pton(AF_INET, host.c_str(), &a.sin_addr) != 1) {
		addrinfo hints{}, *res = nullptr;
		hints.ai_family = AF_INET;
		hints.ai_socktype = SOCK_DGRAM;
		if (host.empty() || getaddrinfo(host.c_str(), nullptr, &hints, &res) != 0 || !res) {
			error = "Can't find host " + host;
			return false;
		}
		a.sin_addr = ((sockaddr_in*) res->ai_addr)->sin_addr;
		freeaddrinfo(res);
	}
	impl->to = a;
	hasTarget = true;
	return true;
}

bool UdpSender::send(const uint8_t* data, size_t size, std::string& error) {
	if (!hasTarget) return false;
	int n = (int) sendto(impl->s, (const char*) data, (int) size, 0, (const sockaddr*) &impl->to, sizeof(impl->to));
	if (n >= 0) return true;
	int e = lastError();
	if (wouldBlock(e)) return true;   // send buffer full: this packet is dropped, the next tick catches up
	error = "Send failed (error " + std::to_string(e) + ")";
	return false;
}

void UdpSender::broadcast(int port, const uint8_t* data, size_t size) {
	if (impl->s == NO_SOCKET || port < 1 || port > 65535) return;
	sockaddr_in a{};
	a.sin_family = AF_INET;
	a.sin_port = htons(uint16_t(port));
	a.sin_addr.s_addr = htonl(INADDR_BROADCAST);
	sendto(impl->s, (const char*) data, (int) size, 0, (const sockaddr*) &a, sizeof(a));
}

void UdpSender::sendTo(const char* ip, int port, const uint8_t* data, size_t size) {
	if (impl->s == NO_SOCKET || port < 1 || port > 65535) return;
	sockaddr_in a{};
	a.sin_family = AF_INET;
	a.sin_port = htons(uint16_t(port));
	if (inet_pton(AF_INET, ip, &a.sin_addr) != 1) return;
	sendto(impl->s, (const char*) data, (int) size, 0, (const sockaddr*) &a, sizeof(a));
}

int UdpSender::receive(uint8_t* buf, size_t cap, std::string& fromIp) {
	if (impl->s == NO_SOCKET) return -1;
	sockaddr_in from{};
	socklen_t len = sizeof(from);
	int n = (int) recvfrom(impl->s, (char*) buf, (int) cap, 0, (sockaddr*) &from, &len);
	if (n < 0) return -1;   // nothing waiting (or an error: treated the same)
	char ip[INET_ADDRSTRLEN] = {};
	inet_ntop(AF_INET, &from.sin_addr, ip, sizeof(ip));
	fromIp = ip;
	return n;
}

std::string UdpSender::targetIp() const {
	if (!hasTarget) return "";
	char ip[INET_ADDRSTRLEN] = {};
	inet_ntop(AF_INET, &impl->to.sin_addr, ip, sizeof(ip));
	return ip;
}
