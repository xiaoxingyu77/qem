#include <algorithm>
#include <cmath>
#include <vector>

#include "mesh_util.h"
#include "qem.h"

namespace qem {
namespace {

// Ericson《Real-Time Collision Detection》5.1.5：点到三角形的最近点。
Vec3 closestOnTriangle(const Vec3& p, const Vec3& a, const Vec3& b,
                       const Vec3& c) {
  const Vec3 ab = b - a, ac = c - a, ap = p - a;
  const double d1 = dot(ab, ap), d2 = dot(ac, ap);
  if (d1 <= 0 && d2 <= 0) return a;
  const Vec3 bp = p - b;
  const double d3 = dot(ab, bp), d4 = dot(ac, bp);
  if (d3 >= 0 && d4 <= d3) return b;
  const double vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) return a + ab * (d1 / (d1 - d3));
  const Vec3 cp = p - c;
  const double d5 = dot(ab, cp), d6 = dot(ac, cp);
  if (d6 >= 0 && d5 <= d6) return c;
  const double vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) return a + ac * (d2 / (d2 - d6));
  const double va = d3 * d6 - d5 * d4;
  if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) {
    return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
  }
  const double denom = 1 / (va + vb + vc);
  return a + ab * (vb * denom) + ac * (vc * denom);
}

// 均匀网格加速「点到三角形集合的最近距离」。
class TriangleGrid {
 public:
  TriangleGrid(const std::vector<Vec3>& pos, const uint32_t* indices,
               size_t triangleCount, const Vec3& lo, const Vec3& hi)
      : pos_(pos), indices_(indices), lo_(lo) {
    const double extent = std::max({hi.x - lo.x, hi.y - lo.y, hi.z - lo.z});
    const double cells = std::cbrt(double(std::max<size_t>(triangleCount, 1)));
    res_ = std::clamp(int(cells * 1.5), 1, 128);
    cell_ = extent > 0 ? extent / res_ : 1;
    for (int axis = 0; axis < 3; ++axis) {
      const double span = axis == 0 ? hi.x - lo.x : axis == 1 ? hi.y - lo.y
                                                               : hi.z - lo.z;
      dims_[axis] = std::max(1, int(std::ceil(span / cell_)) + 1);
    }
    std::vector<std::vector<uint32_t>> buckets(size_t(dims_[0]) * dims_[1] *
                                               dims_[2]);
    for (uint32_t t = 0; t < triangleCount; ++t) {
      const Vec3& a = pos_[indices_[t * 3]];
      const Vec3& b = pos_[indices_[t * 3 + 1]];
      const Vec3& c = pos_[indices_[t * 3 + 2]];
      int mn[3], mx[3];
      cellOf({std::min({a.x, b.x, c.x}), std::min({a.y, b.y, c.y}),
              std::min({a.z, b.z, c.z})}, mn);
      cellOf({std::max({a.x, b.x, c.x}), std::max({a.y, b.y, c.y}),
              std::max({a.z, b.z, c.z})}, mx);
      for (int z = mn[2]; z <= mx[2]; ++z)
        for (int y = mn[1]; y <= mx[1]; ++y)
          for (int x = mn[0]; x <= mx[0]; ++x)
            buckets[cellIndex(x, y, z)].push_back(t);
    }
    // 拍平成 CSR，查询时少一次指针跳转。
    start_.resize(buckets.size() + 1, 0);
    for (size_t i = 0; i < buckets.size(); ++i) {
      start_[i + 1] = start_[i] + uint32_t(buckets[i].size());
    }
    items_.reserve(start_.back());
    for (const auto& b : buckets) items_.insert(items_.end(), b.begin(), b.end());
    visited_.assign(triangleCount, 0);
  }

  double distance(const Vec3& p) {
    int c[3];
    cellOf(p, c);
    const uint32_t stamp = ++stamp_;
    double best = std::numeric_limits<double>::max();
    const int maxRing = std::max({dims_[0], dims_[1], dims_[2]});
    for (int r = 0; r <= maxRing; ++r) {
      for (int z = c[2] - r; z <= c[2] + r; ++z)
        for (int y = c[1] - r; y <= c[1] + r; ++y)
          for (int x = c[0] - r; x <= c[0] + r; ++x) {
            const bool onShell = std::abs(x - c[0]) == r ||
                                 std::abs(y - c[1]) == r ||
                                 std::abs(z - c[2]) == r;
            if (!onShell || !inside(x, y, z)) continue;
            const size_t cell = cellIndex(x, y, z);
            for (uint32_t i = start_[cell]; i < start_[cell + 1]; ++i) {
              const uint32_t t = items_[i];
              if (visited_[t] == stamp) continue;
              visited_[t] = stamp;
              const Vec3 q = closestOnTriangle(p, pos_[indices_[t * 3]],
                                               pos_[indices_[t * 3 + 1]],
                                               pos_[indices_[t * 3 + 2]]);
              best = std::min(best, length(p - q));
            }
          }
      // 第 r 圈之外的格子离 p 至少 r 个格宽。
      if (best <= r * cell_) break;
    }
    return best;
  }

 private:
  void cellOf(const Vec3& p, int out[3]) const {
    const double v[3] = {p.x - lo_.x, p.y - lo_.y, p.z - lo_.z};
    for (int axis = 0; axis < 3; ++axis) {
      out[axis] = std::clamp(int(v[axis] / cell_), 0, dims_[axis] - 1);
    }
  }
  bool inside(int x, int y, int z) const {
    return x >= 0 && y >= 0 && z >= 0 && x < dims_[0] && y < dims_[1] &&
           z < dims_[2];
  }
  size_t cellIndex(int x, int y, int z) const {
    return (size_t(z) * dims_[1] + y) * dims_[0] + x;
  }

  const std::vector<Vec3>& pos_;
  const uint32_t* indices_;
  Vec3 lo_;
  int res_ = 1;
  double cell_ = 1;
  int dims_[3] = {1, 1, 1};
  std::vector<uint32_t> start_;
  std::vector<uint32_t> items_;
  std::vector<uint32_t> visited_;
  uint32_t stamp_ = 0;
};

// xorshift32：结果可复现，便于对比不同参数。
struct Random {
  uint32_t state = 2463534242u;
  double next() {
    state ^= state << 13;
    state ^= state >> 17;
    state ^= state << 5;
    return (state >> 8) * (1.0 / 16777216.0);
  }
};

}  // namespace

DistanceResult measureDistance(const float* positions, size_t vertexCount,
                               const uint32_t* indicesA, size_t indexCountA,
                               const uint32_t* indicesB, size_t indexCountB,
                               uint32_t sampleCount) {
  const size_t triA = indexCountA / 3;
  const size_t triB = indexCountB / 3;
  if (!positions || triA == 0 || triB == 0 || sampleCount == 0) {
    return {0, 0};
  }
  const Bounds bounds = computeBounds(positions, vertexCount);
  std::vector<Vec3> pos(vertexCount);
  for (size_t i = 0; i < vertexCount; ++i) {
    pos[i] = bounds.normalize(positions + i * 3);
  }

  std::vector<double> cumulative(triA);
  double total = 0;
  for (size_t t = 0; t < triA; ++t) {
    const Vec3& a = pos[indicesA[t * 3]];
    const Vec3& b = pos[indicesA[t * 3 + 1]];
    const Vec3& c = pos[indicesA[t * 3 + 2]];
    total += length(cross(b - a, c - a)) * 0.5;
    cumulative[t] = total;
  }
  if (!(total > 0)) return {0, 0};

  // 所有坐标已归一化进 [0,1]^3，网格直接覆盖整个单位盒。
  TriangleGrid grid(pos, indicesB, triB, {0, 0, 0}, {1, 1, 1});
  Random random;
  double maxDistance = 0;
  double sum = 0;
  for (uint32_t s = 0; s < sampleCount; ++s) {
    const double pick = random.next() * total;
    const size_t t = std::min<size_t>(
        std::lower_bound(cumulative.begin(), cumulative.end(), pick) -
            cumulative.begin(),
        triA - 1);
    // 均匀采样三角形内部：sqrt 抵消靠近顶点处的聚集。
    const double r1 = std::sqrt(random.next());
    const double r2 = random.next();
    const Vec3& a = pos[indicesA[t * 3]];
    const Vec3& b = pos[indicesA[t * 3 + 1]];
    const Vec3& c = pos[indicesA[t * 3 + 2]];
    const Vec3 p = a * (1 - r1) + b * (r1 * (1 - r2)) + c * (r1 * r2);
    const double d = grid.distance(p);
    maxDistance = std::max(maxDistance, d);
    sum += d;
  }
  return {float(maxDistance), float(sum / sampleCount)};
}

}  // namespace qem
