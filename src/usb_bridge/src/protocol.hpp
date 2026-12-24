#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>
#include <nav_interfaces/msg/chassis_status.hpp>

namespace usb {
using Status = nav_interfaces::msg::ChassisStatus;
using Frame = std::array<uint8_t,16>;

inline uint16_t crc(const uint8_t* bytes) {
  uint16_t value = 0xffff;
  for (int i = 0; i < 14; ++i) {
    value ^= uint16_t(bytes[i]) << 8;
    for (int bit = 0; bit < 8; ++bit)
      value = (value << 1) ^ ((value & 0x8000) ? 0x1021 : 0);
  }
  return value;
}
inline bool newer(uint16_t next, uint16_t prev) {
  const uint16_t diff = next - prev;
  return diff != 0 && diff < 0x8000;
}
inline Frame command(uint16_t seq, uint16_t grant, bool enable,
                     double vx = 0., double vy = 0., double wz = 0.) {
  Frame frame{0xa5,0x5a,1,static_cast<uint8_t>(enable)};
  auto put = [&](int i, uint16_t n) {
    frame[i] = n & 0xff;
    frame[i+1] = n >> 8;
  };
  put(4, seq);
  put(6, grant);
  if (enable) {
    put(8, std::lround(vx * 1000));
    put(10, std::lround(vy * 1000));
    put(12, std::lround(wz * 1000));
  }
  put(14, crc(frame.data()));
  return frame;
}

class Decoder {
 public:
  template<class Handler>
  void feed(const uint8_t* p, size_t n, Handler handler) {
    bytes_.insert(bytes_.end(), p, p+n);
    size_t start = 0;
    while (start + 16 <= bytes_.size()) {
      const auto* b = bytes_.data()+start;
      auto get = [b](int i) -> uint16_t { return b[i] | (uint16_t(b[i+1]) << 8); };
      if (b[0]!=0xa5 || b[1]!=0x5a || b[2]!=0x81 || b[3]>2 || crc(b)!=get(14)) {
        ++start;
        continue;
      }
      Status s;
      s.mode=b[3]; s.seq=get(4); s.grant=get(6); s.flags=b[8];
      s.motors=b[9]; s.fault=get(10); s.ack=get(12);
      start += 16;
      handler(s);
    }
    bytes_.erase(bytes_.begin(), bytes_.begin()+start);
  }
 private:
  std::vector<uint8_t> bytes_;
};
}  // namespace usb
