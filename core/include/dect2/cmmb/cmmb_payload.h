#pragma once
// CMMB: the payload of the physical layer cut into multiplex frames (GY/T 220.2) or, for a signal that carries a bare transport stream, into
// packets of 188 bytes.
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace dect2::cmmb {

// The first start code 00 00 00 01 of a multiplex frame at or after `from`; n when there is none.
size_t findMfsStart(const uint8_t* d, size_t n, size_t from);

// The payload comes in pieces of any size (one byte interleaver block at a time) and a frame or a packet may span several of them.
//
// A multiplex frame with a good header CRC comes first: what is in front of it is dropped. Only when no such header is in the bytes held is the
// 188 byte grid of a transport stream looked for. The bytes held are searched for a header once per feed(), not once per packet.
class PayloadSplitter {
public:
    // One whole multiplex frame, or one transport stream packet. The bytes are valid during the call.
    using Sink = std::function<void(const uint8_t* data, size_t bytes)>;
    void setTsOnly(bool on) { tsOnly_ = on; }   // never look for multiplex frames
    void feed(const uint8_t* data, size_t bytes, const Sink& frame, const Sink& packet);
    void clear() { buf_.clear(); }
    size_t held() const { return buf_.size(); }

private:
    std::vector<uint8_t> buf_;
    bool tsOnly_ = false;
};

} // namespace dect2::cmmb
