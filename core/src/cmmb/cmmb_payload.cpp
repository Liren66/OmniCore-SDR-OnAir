// CMMB: the payload of the physical layer cut into multiplex frames or transport stream packets (see cmmb_payload.h).
#include "dect2/cmmb/cmmb_payload.h"

#include "dect2/cmmb/cmmb_mfs.h"

#include <cstring>

namespace dect2::cmmb {

namespace {
constexpr size_t kTsPacket = 188;
constexpr uint8_t kTsSync = 0x47;
} // namespace

size_t findMfsStart(const uint8_t* d, size_t n, size_t from) {
    // the 1 at the end of the start code is far rarer in a payload than the zeros in front of it
    for (size_t p = from; n >= 4 && p < n - 3; p++) {
        const void* one = std::memchr(d + p + 3, 1, n - p - 3);
        if (!one) break;
        p = (size_t)((const uint8_t*)one - d) - 3;
        if (!d[p] && !d[p + 1] && !d[p + 2]) return p;
    }
    return n;
}

void PayloadSplitter::feed(const uint8_t* data, size_t bytes, const Sink& frame, const Sink& packet) {
    buf_.insert(buf_.end(), data, data + bytes);
    const uint8_t* const d = buf_.data();
    const size_t n = buf_.size();
    size_t pos = 0;                  // everything in front of it is done with
    bool noHeader = tsOnly_;         // no multiplex frame starts at or after pos; more bytes may change that, reading on cannot
    while (pos < n) {
        if (!noHeader) {
            int head = 0, payload = 0;
            size_t at = findMfsStart(d, n, pos);
            while (at < n && !mfsHeaderOk(d + at, n - at, nullptr, &head, &payload)) at = findMfsStart(d, n, at + 1);
            if (at < n) {
                pos = at;
                const size_t len = (size_t)head + (size_t)payload;
                if (len > n - pos) break;        // the rest of the frame is still to come
                frame(d + pos, len);
                pos += len;
                continue;
            }
            noHeader = true;
        }
        const size_t left = n - pos;
        size_t ts = n;
        if (left >= 2 * kTsPacket) {
            // two sync bytes a packet apart
            for (size_t p = pos; p < n - kTsPacket; p++)
                if (d[p] == kTsSync && d[p + kTsPacket] == kTsSync) { ts = p; break; }
        } else if (left >= kTsPacket && d[pos] == kTsSync) {
            ts = pos;
        }
        if (ts < n) {
            packet(d + ts, kTsPacket);
            pos = ts + kTsPacket;
            continue;
        }
        if (left > 512) pos = n - 256;           // nothing in here: keep what a header or a packet may start in
        break;
    }
    buf_.erase(buf_.begin(), buf_.begin() + (std::ptrdiff_t)pos);
}

} // namespace dect2::cmmb
