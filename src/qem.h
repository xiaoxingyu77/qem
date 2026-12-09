#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace qem {

enum SimplifyFlags : uint32_t {
  // 开放边界上的顶点不参与折叠，保证网格轮廓不动。
  kLockBorder = 1u << 0,
};

struct SimplifyResult {
  // 写入 outIndices 的索引个数（三角形数 * 3）。
  size_t indexCount;
  // 实际达到的误差，单位是包围盒最长边的比例。
  float error;
};

// 基于二次误差度量（Garland-Heckbert QEM）的边折叠减面。
//
// positions:    xyz 交错的顶点坐标，长度 vertexCount * 3。
// indices:      三角形索引，长度 indexCount，必须是 3 的倍数。
// outIndices:   输出缓冲，调用方分配，长度不少于 indexCount。
//               输出索引仍指向原顶点数组，法线、UV 等属性可原样复用。
// targetIndexCount: 期望保留的索引个数，达到后停止。
// targetError:  允许的最大误差（包围盒最长边的比例，如 0.01 表示 1%）。
//               超过该误差的折叠不会执行，即使还没到目标面数。
SimplifyResult simplify(const float* positions, size_t vertexCount,
                        const uint32_t* indices, size_t indexCount,
                        uint32_t* outIndices, size_t targetIndexCount,
                        float targetError, uint32_t flags);

// 渐进网格：一次跑完全部折叠，之后任意精度都只是对 level 0 做前缀编辑。
//
// 第 L 级（已执行 L 次折叠）的网格 = indices 在应用
// [stepOffsets[0], stepOffsets[L]) 区间编辑后的前 aliveTriangles[L] * 3 个索引。
// 三角形按被删除的步数倒序排列，所以存活的三角形总是数组前缀。
struct ProgressiveMesh {
  // level 0 的索引缓冲（已去掉焊接后退化的三角形，并按删除步数重排）。
  std::vector<uint32_t> indices;
  // aliveTriangles[L]：第 L 级存活的三角形数，长度 steps + 1。
  std::vector<uint32_t> aliveTriangles;
  // 第 s 步的编辑区间是 [stepOffsets[s], stepOffsets[s + 1])，长度 steps + 1。
  std::vector<uint32_t> stepOffsets;
  // 编辑：indices[editSlot[i]] 从 editOld[i] 改为 editNew[i]。
  std::vector<uint32_t> editSlot;
  std::vector<uint32_t> editOld;
  std::vector<uint32_t> editNew;
  // 第 s 步折叠的误差，单位同 simplify 的 targetError，长度 steps。
  std::vector<float> stepError;
};

bool buildProgressive(const float* positions, size_t vertexCount,
                      const uint32_t* indices, size_t indexCount,
                      uint32_t flags, ProgressiveMesh& out);

struct DistanceResult {
  // 采样点到另一网格的最大距离（单向 Hausdorff）。
  float max;
  // 采样点到另一网格的平均距离。
  float mean;
};

// 在网格 A 表面按面积均匀采样 sampleCount 个点，求到网格 B 的距离。
// 两个网格共用同一个顶点数组（减面结果的索引就是指向原顶点的）。
// 结果单位是包围盒最长边的比例，与 simplify 的误差一致。
DistanceResult measureDistance(const float* positions, size_t vertexCount,
                               const uint32_t* indicesA, size_t indexCountA,
                               const uint32_t* indicesB, size_t indexCountB,
                               uint32_t sampleCount);

}  // namespace qem
