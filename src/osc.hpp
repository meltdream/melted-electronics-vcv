// OSC 1.0 encoding and decoding: messages and bundles. No dependency on Rack, so it can be tested on its own.
#pragma once
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace osc {

struct Value {
	char type = 'f';   // 'f', 'i' or 's'
	float f = 0.f;
	int32_t i = 0;
	std::string s;
	static Value flt(float v) { Value x; x.type = 'f'; x.f = v; return x; }
	static Value integer(int32_t v) { Value x; x.type = 'i'; x.i = v; return x; }
	static Value str(const std::string& v) { Value x; x.type = 's'; x.s = v; return x; }
	// a number as float whatever its type (0 for a string)
	float number() const { return type == 'f' ? f : type == 'i' ? float(i) : 0.f; }
};

struct Message {
	std::string address;
	std::vector<Value> args;

	static Message bang(const std::string& a) { Message m; m.address = a; return m; }
	static Message flt(const std::string& a, float v) { Message m; m.address = a; m.args.push_back(Value::flt(v)); return m; }
	static Message integer(const std::string& a, int32_t v) { Message m; m.address = a; m.args.push_back(Value::integer(v)); return m; }
	Message& add(const Value& v) { args.push_back(v); return *this; }
	// the i-th argument as text / number, or the fallback when it is missing
	std::string text(size_t i, const std::string& fallback = "") const { return i < args.size() && args[i].type == 's' ? args[i].s : fallback; }
	float number(size_t i, float fallback = 0.f) const { return i < args.size() && args[i].type != 's' ? args[i].number() : fallback; }
};

// An address Raster Weaver (and any OSC receiver) accepts: starts with '/', printable ASCII, none of the
// characters OSC reserves for patterns, no spaces.
inline bool validAddress(const std::string& s) {
	if (s.size() < 2 || s.size() > 200 || s[0] != '/') return false;
	for (char c : s) {
		if (c < 0x21 || c > 0x7e) return false;
		if (strchr("#*,?[]{}", c)) return false;
	}
	return true;
}

// Removes surrounding whitespace and quotes (a pasted address often comes with a newline or quotes).
inline std::string cleanAddress(std::string s) {
	auto junk = [](char c) { return c == ' ' || c == '\t' || c == '\r' || c == '\n' || c == '"' || c == '\''; };
	while (!s.empty() && junk(s.back())) s.pop_back();
	size_t a = 0;
	while (a < s.size() && junk(s[a])) a++;
	return s.substr(a);
}

inline size_t padded(size_t n) { return (n + 4) & ~size_t(3); }   // string + NUL, rounded up to 4

inline size_t encodedSize(const Message& m) {
	size_t n = padded(m.address.size()) + padded(1 + m.args.size());
	for (const Value& v : m.args) n += v.type == 's' ? padded(v.s.size()) : 4;
	return n;
}

inline void putString(std::vector<uint8_t>& b, const char* s, size_t n) {
	b.insert(b.end(), s, s + n);
	b.push_back(0);
	while (b.size() % 4) b.push_back(0);
}

inline void putU32(std::vector<uint8_t>& b, uint32_t u) {
	b.push_back(uint8_t(u >> 24));
	b.push_back(uint8_t(u >> 16));
	b.push_back(uint8_t(u >> 8));
	b.push_back(uint8_t(u));
}

inline void encode(std::vector<uint8_t>& b, const Message& m) {
	putString(b, m.address.data(), m.address.size());
	std::string tags = ",";   // only "," : no arguments, a "bang"
	for (const Value& v : m.args) tags += v.type;
	putString(b, tags.data(), tags.size());
	for (const Value& v : m.args) {
		if (v.type == 's') putString(b, v.s.data(), v.s.size());
		else if (v.type == 'i') putU32(b, uint32_t(v.i));
		else {
			uint32_t u;
			memcpy(&u, &v.f, 4);
			putU32(b, u);
		}
	}
}

// Packs messages into packets of at most maxBytes, in order. A packet with one message is that message;
// a packet with several is a bundle with the "immediately" time tag.
inline void pack(const std::vector<Message>& msgs, size_t maxBytes, std::vector<std::vector<uint8_t>>& out) {
	size_t i = 0;
	while (i < msgs.size()) {
		size_t size = 16, j = i;
		while (j < msgs.size()) {
			size_t add = 4 + encodedSize(msgs[j]);
			if (j > i && size + add > maxBytes) break;
			size += add;
			j++;
		}
		std::vector<uint8_t> p;
		if (j - i == 1) {
			encode(p, msgs[i]);
		}
		else {
			p.reserve(size);
			putString(p, "#bundle", 7);
			putU32(p, 0);
			putU32(p, 1);
			for (size_t k = i; k < j; k++) {
				size_t at = p.size();
				putU32(p, 0);
				encode(p, msgs[k]);
				uint32_t n = uint32_t(p.size() - at - 4);
				p[at] = uint8_t(n >> 24); p[at + 1] = uint8_t(n >> 16); p[at + 2] = uint8_t(n >> 8); p[at + 3] = uint8_t(n);
			}
		}
		out.push_back(std::move(p));
		i = j;
	}
}

// ---- decoding ----
inline uint32_t getU32(const uint8_t* b) { return (uint32_t(b[0]) << 24) | (uint32_t(b[1]) << 16) | (uint32_t(b[2]) << 8) | uint32_t(b[3]); }

inline bool getString(const uint8_t* b, size_t n, size_t& at, std::string& out) {
	size_t end = at;
	while (end < n && b[end]) end++;
	if (end >= n) return false;
	out.assign((const char*) b + at, end - at);
	at = (end + 4) & ~size_t(3);
	return at <= n;
}

// Decodes a packet (a message, or a bundle of them) into out. Types other than f, i, s, T, F, N, I and h
// make the message unreadable. False when the packet is not OSC.
inline bool parse(const uint8_t* b, size_t n, std::vector<Message>& out, int depth = 0) {
	if (depth > 4 || n < 4) return false;
	if (n >= 16 && memcmp(b, "#bundle", 8) == 0) {
		size_t at = 16;
		while (at + 4 <= n) {
			size_t len = getU32(b + at);
			at += 4;
			if (len == 0 || len > n - at || !parse(b + at, len, out, depth + 1)) return false;
			at += len;
		}
		return true;
	}
	Message m;
	size_t at = 0;
	if (!getString(b, n, at, m.address) || m.address.empty() || m.address[0] != '/') return false;
	std::string tags;
	if (at < n && (!getString(b, n, at, tags) || tags.empty() || tags[0] != ',')) return false;
	for (size_t k = 1; k < tags.size(); k++) {
		char t = tags[k];
		if (t == 'f' || t == 'i') {
			if (at + 4 > n) return false;
			uint32_t u = getU32(b + at);
			at += 4;
			if (t == 'i') m.args.push_back(Value::integer(int32_t(u)));
			else {
				float f;
				memcpy(&f, &u, 4);
				m.args.push_back(Value::flt(f));
			}
		}
		else if (t == 'h') {
			if (at + 8 > n) return false;
			m.args.push_back(Value::integer(int32_t(getU32(b + at + 4))));
			at += 8;
		}
		else if (t == 's') {
			std::string s;
			if (!getString(b, n, at, s)) return false;
			m.args.push_back(Value::str(s));
		}
		else if (t == 'T' || t == 'F' || t == 'I') m.args.push_back(Value::integer(t == 'F' ? 0 : 1));
		else if (t != 'N') return false;
	}
	out.push_back(std::move(m));
	return true;
}

}  // namespace osc
