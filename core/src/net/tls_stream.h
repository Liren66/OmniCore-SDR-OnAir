// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A TLS client byte stream through the system's TLS: OpenSSL where the build links it (DECT2_TLS), Secure Transport on macOS and iOS,
// Schannel on Windows. The server certificate is checked against the system's trust store and the host name. One thread reads and writes
// a stream; only shutdown() may come from another thread (it ends a read that waits). A plain TCP stream to the loopback address is
// allowed for tests and development servers.
#pragma once
#include <cstddef>
#include <memory>
#include <string>

namespace dect2 {

class TlsStream {
public:
    virtual ~TlsStream() = default;
    virtual long read(void* d, size_t n) = 0;              // bytes (> 0), or <= 0: closed, failed or nothing within the receive timeout
    virtual bool writeAll(const void* d, size_t n) = 0;
    virtual void setReceiveTimeout(int ms) = 0;
    // true when read() would return without waiting (decrypted bytes buffered, or the socket has bytes, EOF or an error); false after ms with
    // nothing. For a caller that must wake up regularly without a receive timeout: on Secure Transport a timeout inside SSLRead aborts the
    // context, so such a read must only be started when this said true. The base answers true (read() decides), as before.
    virtual bool waitReadable(int ms) { (void)ms; return true; }
    virtual void shutdown() = 0;                           // any thread: a waiting read returns
    bool readAll(void* d, size_t n);                       // exactly n bytes or false
};

bool tlsStreamAvailable();   // false: this build has no TLS (the browser build)
// host:port within timeoutMs. plain: no TLS, allowed only for a loopback host (127.x, localhost, ::1). nullptr with err on failure.
std::unique_ptr<TlsStream> tlsStreamOpen(const std::string& host, int port, int timeoutMs, bool plain, std::string& err);

} // namespace dect2
