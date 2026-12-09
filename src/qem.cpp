#include "qem.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <utility>
#include <vector>

#include "mesh_util.h"

namespace qem {
namespace {

struct Quadric {
  double a2 = 0, ab = 0, ac = 0, ad = 0;
  double b2 = 0, bc = 0, bd = 0;
  double c2 = 0, cd = 0;
  double d2 = 0;
  double w = 0;

  void addPlane(const Vec3& n, double d, double weight) {
    a2 += weight * n.x * n.x;
    ab += weight * n.x * n.y;
    ac += weight * n.x * n.z;
    ad += weight * n.x * d;
    b2 += weight * n.y * n.y;
    bc += weight * n.y * n.z;
    bd += weight * n.y * d;
    c2 += weight * n.z * n.z;
    cd += weight * n.z * d;
    d2 += weight * d * d;
    w += weight;
  }

  void add(const Quadric& q) {
    a2 += q.a2; ab += q.ab; ac += q.ac; ad += q.ad;
    b2 += q.b2; bc += q.bc; bd += q.bd;
    c2 += q.c2; cd += q.cd;
    d2 += q.d2;
    w += q.w;
  }
};

// (Qa + Qb) 在 v 处的误差，除以累计权重得到平均平方距离。
double pairError(const Quadric& a, const Quadric& b, const Vec3& v) {
  const double a2 = a.a2 + b.a2, ab = a.ab + b.ab, ac = a.ac + b.ac;
  const double ad = a.ad + b.ad, b2 = a.b2 + b.b2, bc = a.bc + b.bc;
  const double bd = a.bd + b.bd, c2 = a.c2 + b.c2, cd = a.cd + b.cd;
  const double d2 = a.d2 + b.d2, w = a.w + b.w;
  const double e = a2 * v.x * v.x + 2 * ab * v.x * v.y + 2 * ac * v.x * v.z +
                   2 * ad * v.x + b2 * v.y * v.y + 2 * bc * v.y * v.z +
                   2 * bd * v.y + c2 * v.z * v.z + 2 * cd * v.z + d2;
  return w > 0 ? std::fabs(e) / w : std::fabs(e);
}

constexpr double kInfinity = std::numeric_limits<double>::infinity();

// 边界边用垂直于三角形的平面约束，权重放大，防止开放轮廓被吃掉。
constexpr double kBorderWeight = 10.0;
// 折叠后三角形法线与原法线夹角余弦低于该值视为翻面。
constexpr double kFlipThreshold = 0.2;

struct NullRecorder {
  void kill(uint32_t) {}
  void rewrite(uint32_t, uint32_t, uint32_t) {}
  void finishStep(float) {}
};

// 边折叠引擎。顶点按位置焊接；每个顶点的三角形用「角点链表」串起来：
// 角点 c = 三角形 * 3 + 第几个角，next_[c] 指向同一顶点的下一个角点。
// 折叠时把 from 的角点整段挪到 to 的链表上，不需要任何内存分配。
class Engine {
 public:
  Engine(const float* positions, size_t vertexCount, const uint32_t* indices,
         size_t indexCount, uint32_t flags)
      : flags_(flags) {
    std::vector<uint32_t> remap;
    weld(positions, vertexCount, remap);
    buildTriangles(indices, indexCount, remap);
    buildQuadrics();
  }

  size_t triangleCount() const { return deadT_.size(); }
  size_t liveTriangles() const { return liveTriangles_; }
  bool deadTriangle(uint32_t t) const { return deadT_[t] != 0; }
  bool initiallyDead(uint32_t t) const { return degenerate_[t] != 0; }
  uint32_t corner(uint32_t t, int k) const { return orig_[t * 3 + k]; }

  // 返回最大折叠代价（平方距离）。
  template <class Recorder>
  double run(size_t targetTriangles, double maxCost, Recorder& rec) {
    double worst = 0;
    // 被拒绝的边可能在更远处折叠后重新合法（二环外的变化不会触发重算），
    // 所以堆空后整体重建，直到一轮里一次折叠都没发生。
    while (liveTriangles_ > targetTriangles) {
      fillHeap();
      size_t collapsed = 0;
      bool hitErrorLimit = false;

      while (!heap_.empty() && liveTriangles_ > targetTriangles) {
        const uint32_t from = heap_[0];
        const double cost = cost_[from];
        if (cost > maxCost) {
          hitErrorLimit = true;
          break;
        }
        const uint32_t to = target_[from];
        if (!collapse(from, to, rec)) {
          rejected_[from].push_back(to);
          updateBest(from);
          continue;
        }
        heapRemove(from);
        rec.finishStep(float(std::sqrt(cost)));
        worst = std::max(worst, cost);
        collapsed++;
        refreshAround(from, to);
      }
      if (collapsed == 0 || hitErrorLimit) break;
    }
    return worst;
  }

 private:
  void weld(const float* positions, size_t vertexCount,
            std::vector<uint32_t>& remap) {
    std::vector<uint32_t> representative;
    weldPositions(positions, vertexCount, remap, representative);
    const Bounds bounds = computeBounds(positions, vertexCount);

    const size_t n = representative.size();
    pos_.resize(n);
    for (size_t i = 0; i < n; ++i) {
      pos_[i] = bounds.normalize(positions + size_t(representative[i]) * 3);
    }
    quadric_.resize(n);
    head_.assign(n, kNone);
    border_.assign(n, 0);
    deadV_.assign(n, 0);
    cost_.assign(n, 0);
    target_.assign(n, kNone);
    heapPos_.assign(n, kNone);
    rejected_.resize(n);
    markA_.assign(n, 0);
    markB_.assign(n, 0);
  }

  void buildTriangles(const uint32_t* indices, size_t indexCount,
                      const std::vector<uint32_t>& remap) {
    const size_t triangles = indexCount / 3;
    tv_.resize(triangles * 3);
    orig_.assign(indices, indices + triangles * 3);
    next_.assign(triangles * 3, kNone);
    deadT_.assign(triangles, 0);
    degenerate_.assign(triangles, 0);
    for (size_t t = 0; t < triangles; ++t) {
      for (int k = 0; k < 3; ++k) tv_[t * 3 + k] = remap[orig_[t * 3 + k]];
      const uint32_t* v = &tv_[t * 3];
      if (v[0] == v[1] || v[1] == v[2] || v[0] == v[2]) {
        deadT_[t] = degenerate_[t] = 1;
        continue;
      }
      liveTriangles_++;
      for (int k = 0; k < 3; ++k) {
        const uint32_t c = uint32_t(t * 3 + k);
        next_[c] = head_[tv_[c]];
        head_[tv_[c]] = c;
      }
    }
  }

  void buildQuadrics() {
    // 边 a→b 只出现在一个三角形里即开放边界：在 a 的一环里数 b 出现的次数。
    std::vector<uint8_t> borderEdge(tv_.size(), 0);
    std::vector<uint32_t>& count = markB_;
    for (uint32_t a = 0; a < pos_.size(); ++a) {
      for (uint32_t c = head_[a]; c != kNone; c = next_[c]) {
        count[tv_[nextInTriangle(c)]] = 0;
        count[tv_[nextInTriangle(nextInTriangle(c))]] = 0;
      }
      for (uint32_t c = head_[a]; c != kNone; c = next_[c]) {
        count[tv_[nextInTriangle(c)]]++;
        count[tv_[nextInTriangle(nextInTriangle(c))]]++;
      }
      for (uint32_t c = head_[a]; c != kNone; c = next_[c]) {
        if (count[tv_[nextInTriangle(c)]] == 1) borderEdge[c] = 1;
      }
    }
    std::fill(count.begin(), count.end(), 0);

    for (uint32_t t = 0; t < deadT_.size(); ++t) {
      if (deadT_[t]) continue;
      const Vec3& p0 = pos_[tv_[t * 3]];
      const Vec3& p1 = pos_[tv_[t * 3 + 1]];
      const Vec3& p2 = pos_[tv_[t * 3 + 2]];
      Vec3 n = cross(p1 - p0, p2 - p0);
      const double len = length(n);
      if (len <= 0) continue;
      n = n * (1 / len);
      const double area = len * 0.5;
      const double d = -dot(n, p0);
      for (int k = 0; k < 3; ++k) quadric_[tv_[t * 3 + k]].addPlane(n, d, area);

      for (int k = 0; k < 3; ++k) {
        const uint32_t c = t * 3 + k;
        if (!borderEdge[c]) continue;
        const uint32_t a = tv_[c];
        const uint32_t b = tv_[nextInTriangle(c)];
        border_[a] = border_[b] = 1;
        const Vec3 e = pos_[b] - pos_[a];
        Vec3 bn = cross(e, n);
        const double bl = length(bn);
        if (bl <= 0) continue;
        bn = bn * (1 / bl);
        const double bd = -dot(bn, pos_[a]);
        const double weight = dot(e, e) * kBorderWeight;
        quadric_[a].addPlane(bn, bd, weight);
        quadric_[b].addPlane(bn, bd, weight);
      }
    }
  }

  static uint32_t nextInTriangle(uint32_t c) {
    return c % 3 == 2 ? c - 2 : c + 1;
  }

  static uint64_t edgeKey(uint32_t a, uint32_t b) {
    if (a > b) std::swap(a, b);
    return (uint64_t(a) << 32) | b;
  }

  bool triangleHas(uint32_t t, uint32_t v) const {
    return tv_[t * 3] == v || tv_[t * 3 + 1] == v || tv_[t * 3 + 2] == v;
  }

  // 遍历顶点的存活角点，顺手把已死三角形的角点从链表里摘掉。
  template <class Fn>
  void forEachCorner(uint32_t v, Fn&& fn) {
    uint32_t* link = &head_[v];
    while (*link != kNone) {
      const uint32_t c = *link;
      if (deadT_[c / 3]) {
        *link = next_[c];
        continue;
      }
      fn(c);
      link = &next_[c];
    }
  }

  // 收集一环邻居，mark[n] 记为当前戳，用来去重和求交集。
  void collectNeighbors(uint32_t v, std::vector<uint32_t>& mark,
                        uint32_t stamp, std::vector<uint32_t>* out) {
    mark[v] = stamp;
    forEachCorner(v, [&](uint32_t c) {
      const uint32_t t = c / 3;
      for (int k = 0; k < 3; ++k) {
        const uint32_t n = tv_[t * 3 + k];
        if (mark[n] == stamp) continue;
        mark[n] = stamp;
        if (out) out->push_back(n);
      }
    });
  }

  bool locked(uint32_t v) const { return (flags_ & kLockBorder) && border_[v]; }

  // 只做与当前拓扑无关的方向性过滤：边界点不能被拉进内部。
  bool canMove(uint32_t from, uint32_t to) const {
    if (locked(from)) return false;
    if (border_[from] && !border_[to]) return false;
    return true;
  }

  bool isRejected(uint32_t from, uint32_t to) const {
    for (uint32_t r : rejected_[from]) {
      if (r == to) return true;
    }
    return false;
  }

  // 每个顶点只在堆里占一个位置：它代价最小的一次折叠。
  // 这样没有过期条目，堆大小恒为顶点数。
  void computeBest(uint32_t v) {
    double best = kInfinity;
    uint32_t bestTo = kNone;
    const uint32_t stamp = ++stamp_;
    markB_[v] = stamp;
    if (!locked(v)) {
      forEachCorner(v, [&](uint32_t c) {
        const uint32_t t = c / 3;
        for (int k = 0; k < 3; ++k) {
          const uint32_t n = tv_[t * 3 + k];
          if (markB_[n] == stamp) continue;
          markB_[n] = stamp;
          if (!canMove(v, n) || isRejected(v, n)) continue;
          const double e = pairError(quadric_[v], quadric_[n], pos_[n]);
          if (e < best) {
            best = e;
            bestTo = n;
          }
        }
      });
    }
    cost_[v] = best;
    target_[v] = bestTo;
  }

  void updateBest(uint32_t v) {
    computeBest(v);
    if (target_[v] == kNone) {
      heapRemove(v);
    } else if (heapPos_[v] == kNone) {
      heapPos_[v] = uint32_t(heap_.size());
      heap_.push_back(v);
      siftUp(heapPos_[v]);
    } else {
      siftUp(heapPos_[v]);
      siftDown(heapPos_[v]);
    }
  }

  // to 的二次误差变了、一环拓扑变了，只需重算 to 与它的邻居。
  // 邻居 n 的其他边代价不变：若原最佳目标不是 from/to，只需与 n→to 比较。
  void refreshAround(uint32_t from, uint32_t to) {
    neighbors_.clear();
    collectNeighbors(to, markA_, ++stamp_, &neighbors_);
    rejected_[to].clear();
    updateBest(to);
    for (uint32_t n : neighbors_) {
      if (target_[n] == from || target_[n] == to || !rejected_[n].empty()) {
        rejected_[n].clear();
        updateBest(n);
        continue;
      }
      if (!canMove(n, to)) continue;
      const double e = pairError(quadric_[n], quadric_[to], pos_[to]);
      if (target_[n] != kNone && e >= cost_[n]) continue;
      cost_[n] = e;
      target_[n] = to;
      if (heapPos_[n] == kNone) {
        heapPos_[n] = uint32_t(heap_.size());
        heap_.push_back(n);
      }
      siftUp(heapPos_[n]);
    }
  }

  void fillHeap() {
    heap_.clear();
    heapPos_.assign(pos_.size(), kNone);
    for (uint32_t v = 0; v < pos_.size(); ++v) {
      rejected_[v].clear();
      if (deadV_[v]) continue;
      computeBest(v);
      if (target_[v] == kNone) continue;
      heapPos_[v] = uint32_t(heap_.size());
      heap_.push_back(v);
    }
    for (size_t i = heap_.size() / 2; i-- > 0;) siftDown(uint32_t(i));
  }

  void heapSwap(uint32_t i, uint32_t j) {
    std::swap(heap_[i], heap_[j]);
    heapPos_[heap_[i]] = i;
    heapPos_[heap_[j]] = j;
  }

  void siftUp(uint32_t i) {
    while (i > 0) {
      const uint32_t parent = (i - 1) / 2;
      if (cost_[heap_[parent]] <= cost_[heap_[i]]) break;
      heapSwap(i, parent);
      i = parent;
    }
  }

  void siftDown(uint32_t i) {
    const uint32_t n = uint32_t(heap_.size());
    for (;;) {
      const uint32_t l = i * 2 + 1;
      if (l >= n) break;
      uint32_t m = l;
      if (l + 1 < n && cost_[heap_[l + 1]] < cost_[heap_[l]]) m = l + 1;
      if (cost_[heap_[i]] <= cost_[heap_[m]]) break;
      heapSwap(i, m);
      i = m;
    }
  }

  void heapRemove(uint32_t v) {
    const uint32_t i = heapPos_[v];
    if (i == kNone) return;
    const uint32_t last = uint32_t(heap_.size() - 1);
    if (i != last) heapSwap(i, last);
    heap_.pop_back();
    heapPos_[v] = kNone;
    if (i < heap_.size()) {
      siftUp(i);
      siftDown(i);
    }
  }

  uint32_t mappedAttribute(uint32_t original) const {
    for (const auto& p : attributeMap_) {
      if (p.first == original) return p.second;
    }
    return kNone;
  }

  // from 折叠到 to。检查不通过时什么都不改，返回 false。
  template <class Recorder>
  bool collapse(uint32_t from, uint32_t to, Recorder& rec) {
    int shared = 0;
    bool conflict = false;
    attributeMap_.clear();

    // 共边三角形给出 from 每个原始顶点应换成 to 的哪个原始顶点。
    // 接缝两侧各有一组映射；某侧找不到映射说明会把属性拉错，拒绝。
    forEachCorner(from, [&](uint32_t c) {
      const uint32_t t = c / 3;
      for (int k = 0; k < 3; ++k) {
        if (tv_[t * 3 + k] != to) continue;
        shared++;
        const uint32_t oFrom = orig_[c];
        const uint32_t oTo = orig_[t * 3 + k];
        const uint32_t existing = mappedAttribute(oFrom);
        if (existing == kNone) {
          attributeMap_.push_back({oFrom, oTo});
        } else if (existing != oTo) {
          conflict = true;
        }
      }
    });
    if (conflict || shared == 0) return false;

    // 两个边界点之间若不是边界边，折叠会把洞的两侧缝起来。
    if (border_[from] && border_[to] && shared != 1) return false;

    // link condition：公共邻居数必须等于共边三角形数，否则产生非流形。
    const uint32_t stampFrom = ++stamp_;
    collectNeighbors(from, markA_, stampFrom, nullptr);
    int common = 0;
    {
      const uint32_t stampTo = ++stamp_;
      markB_[to] = stampTo;
      forEachCorner(to, [&](uint32_t c) {
        const uint32_t t = c / 3;
        for (int k = 0; k < 3; ++k) {
          const uint32_t n = tv_[t * 3 + k];
          if (markB_[n] == stampTo) continue;
          markB_[n] = stampTo;
          if (n != from && n != to && markA_[n] == stampFrom) common++;
        }
      });
    }
    if (common != shared) return false;

    bool valid = true;
    const Vec3& target = pos_[to];
    forEachCorner(from, [&](uint32_t c) {
      if (!valid) return;
      const uint32_t t = c / 3;
      if (triangleHas(t, to)) return;
      if (mappedAttribute(orig_[c]) == kNone) {
        valid = false;
        return;
      }
      const Vec3 p[3] = {pos_[tv_[t * 3]], pos_[tv_[t * 3 + 1]],
                         pos_[tv_[t * 3 + 2]]};
      const Vec3 before = cross(p[1] - p[0], p[2] - p[0]);
      Vec3 q[3] = {p[0], p[1], p[2]};
      q[c % 3] = target;
      const Vec3 after = cross(q[1] - q[0], q[2] - q[0]);
      const double lb = length(before);
      const double la = length(after);
      if (la <= lb * 1e-6 || dot(before, after) < kFlipThreshold * lb * la) {
        valid = false;
      }
    });
    if (!valid) return false;

    uint32_t c = head_[from];
    head_[from] = kNone;
    while (c != kNone) {
      const uint32_t following = next_[c];
      const uint32_t t = c / 3;
      if (!deadT_[t]) {
        if (triangleHas(t, to)) {
          deadT_[t] = 1;
          liveTriangles_--;
          rec.kill(t);
        } else {
          const uint32_t oldOrig = orig_[c];
          const uint32_t newOrig = mappedAttribute(oldOrig);
          orig_[c] = newOrig;
          tv_[c] = to;
          rec.rewrite(c, oldOrig, newOrig);
          next_[c] = head_[to];
          head_[to] = c;
        }
      }
      c = following;
    }

    quadric_[to].add(quadric_[from]);
    deadV_[from] = 1;
    return true;
  }

  uint32_t flags_;
  std::vector<Vec3> pos_;
  std::vector<Quadric> quadric_;
  std::vector<uint32_t> head_;
  std::vector<uint8_t> border_;
  std::vector<uint8_t> deadV_;
  std::vector<double> cost_;
  std::vector<uint32_t> target_;
  std::vector<uint32_t> heapPos_;
  std::vector<std::vector<uint32_t>> rejected_;

  std::vector<uint32_t> tv_;    // 每个角点焊接后的顶点
  std::vector<uint32_t> orig_;  // 每个角点的原始顶点索引
  std::vector<uint32_t> next_;  // 同一顶点角点链表的下一个
  std::vector<uint8_t> deadT_;
  std::vector<uint8_t> degenerate_;
  size_t liveTriangles_ = 0;

  std::vector<uint32_t> markA_;
  std::vector<uint32_t> markB_;
  uint32_t stamp_ = 0;
  std::vector<uint32_t> neighbors_;
  std::vector<std::pair<uint32_t, uint32_t>> attributeMap_;
  std::vector<uint32_t> heap_;  // 按 cost_ 排序的顶点小顶堆
};

struct ProgressiveRecorder {
  std::vector<uint32_t> death;
  std::vector<uint32_t> stepOffsets{0};
  std::vector<uint32_t> slots, olds, news;
  std::vector<float> errors;
  uint32_t step = 0;

  explicit ProgressiveRecorder(size_t triangles) : death(triangles, kNone) {}

  void kill(uint32_t t) { death[t] = step; }
  void rewrite(uint32_t slot, uint32_t oldValue, uint32_t newValue) {
    slots.push_back(slot);
    olds.push_back(oldValue);
    news.push_back(newValue);
  }
  void finishStep(float error) {
    errors.push_back(error);
    step++;
    stepOffsets.push_back(uint32_t(slots.size()));
  }
};

bool validInput(const float* positions, size_t vertexCount,
                const uint32_t* indices, size_t indexCount) {
  if (!positions || !indices || indexCount < 3) return false;
  for (size_t i = 0; i < indexCount; ++i) {
    if (indices[i] >= vertexCount) return false;
  }
  return true;
}

}  // namespace

SimplifyResult simplify(const float* positions, size_t vertexCount,
                        const uint32_t* indices, size_t indexCount,
                        uint32_t* outIndices, size_t targetIndexCount,
                        float targetError, uint32_t flags) {
  if (!outIndices || !validInput(positions, vertexCount, indices, indexCount)) {
    return {0, 0.0f};
  }
  Engine engine(positions, vertexCount, indices, indexCount, flags);
  NullRecorder rec;
  const double maxCost = double(targetError) * double(targetError);
  const double worst = engine.run(targetIndexCount / 3, maxCost, rec);

  size_t out = 0;
  for (uint32_t t = 0; t < engine.triangleCount(); ++t) {
    if (engine.deadTriangle(t)) continue;
    for (int k = 0; k < 3; ++k) outIndices[out++] = engine.corner(t, k);
  }
  return {out, float(std::sqrt(worst))};
}

bool buildProgressive(const float* positions, size_t vertexCount,
                      const uint32_t* indices, size_t indexCount,
                      uint32_t flags, ProgressiveMesh& out) {
  if (!validInput(positions, vertexCount, indices, indexCount)) return false;
  Engine engine(positions, vertexCount, indices, indexCount, flags);
  ProgressiveRecorder rec(engine.triangleCount());
  engine.run(0, std::numeric_limits<double>::infinity(), rec);

  const uint32_t steps = rec.step;
  const uint32_t triangles = uint32_t(engine.triangleCount());
  for (uint32_t t = 0; t < triangles; ++t) {
    if (!engine.deadTriangle(t)) rec.death[t] = steps;
  }

  // 按删除步数倒序做计数排序：第 L 级存活的三角形（death >= L）正好是前缀。
  std::vector<uint32_t> count(size_t(steps) + 2, 0);
  for (uint32_t t = 0; t < triangles; ++t) {
    if (!engine.initiallyDead(t)) count[rec.death[t]]++;
  }
  out.aliveTriangles.assign(size_t(steps) + 1, 0);
  uint32_t alive = 0;
  for (int64_t level = steps; level >= 0; --level) {
    alive += count[size_t(level)];
    out.aliveTriangles[size_t(level)] = alive;
  }
  // 每个 death 值在新数组里的起始位置。
  std::vector<uint32_t> start(size_t(steps) + 1, 0);
  for (uint32_t d = 0; d < steps; ++d) start[d] = out.aliveTriangles[d + 1];
  start[steps] = 0;

  std::vector<uint32_t> position(triangles, kNone);
  out.indices.resize(size_t(alive) * 3);
  for (uint32_t t = 0; t < triangles; ++t) {
    if (engine.initiallyDead(t)) continue;
    const uint32_t p = start[rec.death[t]]++;
    position[t] = p;
    for (int k = 0; k < 3; ++k) out.indices[p * 3 + k] = indices[t * 3 + k];
  }

  out.editSlot.resize(rec.slots.size());
  for (size_t i = 0; i < rec.slots.size(); ++i) {
    const uint32_t slot = rec.slots[i];
    out.editSlot[i] = position[slot / 3] * 3 + slot % 3;
  }
  out.editOld = std::move(rec.olds);
  out.editNew = std::move(rec.news);
  out.stepOffsets = std::move(rec.stepOffsets);
  out.stepError = std::move(rec.errors);
  return true;
}

}  // namespace qem
