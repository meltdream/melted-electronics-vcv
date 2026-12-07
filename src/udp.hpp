// A small non-blocking UDP socket (IPv4): sends to one target, broadcasts, and reads the answers that come
// back to its own port. Kept apart from Rack's headers because winsock2.h must not meet
// windows.h first. Used only by the sender thread, never by the audio thread.
#pragma once
#include <cstddef>
#include <cstdint>
#include <string>

struct UdpSender {
	UdpSender();
	~UdpSender();
	// Resolves host (a name or a dotted address) and sets where packets go. False with a reason on failure.
	bool setTarget(const std::string& host, int port, std::string& error);
	// Sends one datagram. False with a reason on failure (a full send buffer drops the packet).
	bool send(const uint8_t* data, size_t size, std::string& error);
	// Sends one datagram to every computer on the local network (255.255.255.255) on a port.
	void broadcast(int port, const uint8_t* data, size_t size);
	// Sends one datagram to a dotted address and port other than the target.
	void sendTo(const char* ip, int port, const uint8_t* data, size_t size);
	// Reads one waiting datagram: its size, or -1 when there is none. fromIp: the sender's dotted address.
	int receive(uint8_t* buf, size_t cap, std::string& fromIp);
	bool ready() const { return hasTarget; }
	std::string targetIp() const;   // the resolved target, dotted ("" before setTarget succeeds)

private:
	struct Impl;
	Impl* impl;
	bool hasTarget = false;
};
