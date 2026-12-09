#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

namespace qem {

constexpr uint32_t kNone = 0xffffffffu;

struct Vec3 {
  double x, y, z;
};

inline Vec3 operator+(const Vec3& a, const Vec3& b) {
  return {a.x + b.x, a.y + b.y, a.z + b.z};
}
inline Vec3 operator-(const Vec3& a, const Vec3& b) {
  return {a.x - b.x, a.y - b.y, a.z - b.z};
}
inline Vec3 operator*(const Vec3& a, double s) {
  return {a.x * s, a.y * s, a.z * s};
}
inline Vec3 cross(const Vec3& a, const Vec3& b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z,
          a.x * b.y - a.y * b.x};
}
inline double dot(const Vec3& a, const Vec3& b) {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}
inline double length(const Vec3& a) { return std::sqrt(dot(a, a)); }

// 包围盒归一化到最长边为 1，误差阈值才与模型单位无关。
struct Bounds {
  Vec3 lo;
  double extent;

  Vec3 normalize(const float* p) const {
    return {(p[0] - lo.x) / extent, (p[1] - lo.y) / extent,
            (p[2] - lo.z) / extent};
  }
};

inline Bounds computeBounds(const float* positions, size_t vertexCount) {
  const double inf = std::numeric_limits<double>::max();
  Vec3 lo{inf, inf, inf};
  Vec3 hi{-inf, -inf, -inf};
  for (size_t i = 0; i < vertexCount; ++i) {
    const float* p = positions + i * 3;
    lo = {std::min(lo.x, double(p[0])), std::min(lo.y, double(p[1])),
          std::min(lo.z, double(p[2]))};
    hi = {std::max(hi.x, double(p[0])), std::max(hi.y, double(p[1])),
          std::max(hi.z, double(p[2]))};
  }
  double extent = std::max({hi.x - lo.x, hi.y - lo.y, hi.z - lo.z});
  if (!(extent > 0)) extent = 1;
  if (vertexCount == 0) lo = {0, 0, 0};
  return {lo, extent};
}

// 坐标逐位相同的顶点（UV / 法线接缝两侧）合成一个拓扑顶点。
// remap[原索引] = 焊接后 id；representative[焊接后 id] = 第一个原索引。
inline void weldPositions(const float* positions, size_t vertexCount,
                          std::vector<uint32_t>& remap,
                          std::vector<uint32_t>& representative) {
  size_t capacity = 16;
  while (capacity < vertexCount * 2) capacity <<= 1;
  const size_t mask = capacity - 1;
  std::vector<uint32_t> table(capacity, kNone);
  remap.resize(vertexCount);
  representative.clear();
  representative.reserve(vertexCount);

  for (size_t i = 0; i < vertexCount; ++i) {
    uint32_t key[3];
    std::memcpy(key, positions + i * 3, sizeof(key));
    // -0.0 与 0.0 坐标相同，按位却不同，统一成 0。
    for (uint32_t& k : key) {
      if (k == 0x80000000u) k = 0;
    }
    uint32_t h = key[0] * 73856093u ^ key[1] * 19349663u ^ key[2] * 83492791u;
    h ^= h >> 16;
    size_t slot = h & mask;
    while (true) {
      const uint32_t existing = table[slot];
      if (existing == kNone) {
        table[slot] = uint32_t(i);
        remap[i] = uint32_t(representative.size());
        representative.push_back(uint32_t(i));
        break;
      }
      uint32_t other[3];
      std::memcpy(other, positions + size_t(existing) * 3, sizeof(other));
      for (uint32_t& k : other) {
        if (k == 0x80000000u) k = 0;
      }
      if (other[0] == key[0] && other[1] == key[1] && other[2] == key[2]) {
        remap[i] = remap[existing];
        break;
      }
      slot = (slot + 1) & mask;
    }
  }
}

}  // namespace qem
