#include <cstdlib>
#include <new>

#include "qem.h"

#define QEM_EXPORT(name) __attribute__((export_name(#name)))

namespace {

enum ProgressiveField : uint32_t {
  kIndices = 0,
  kAliveTriangles = 1,
  kStepOffsets = 2,
  kEditSlot = 3,
  kEditOld = 4,
  kEditNew = 5,
  kStepError = 6,
};

template <class T>
const T* dataOf(const std::vector<T>& v) {
  return v.empty() ? nullptr : v.data();
}

}  // namespace

extern "C" {

QEM_EXPORT(qem_alloc)
void* qem_alloc(uint32_t size) { return std::malloc(size); }

QEM_EXPORT(qem_free)
void qem_free(void* ptr) { std::free(ptr); }

// 返回写入 outIndices 的索引个数；实际误差写到 outError[0]。
QEM_EXPORT(qem_simplify)
uint32_t qem_simplify(const float* positions, uint32_t vertexCount,
                      const uint32_t* indices, uint32_t indexCount,
                      uint32_t* outIndices, uint32_t targetIndexCount,
                      float targetError, uint32_t flags, float* outError) {
  const qem::SimplifyResult result =
      qem::simplify(positions, vertexCount, indices, indexCount, outIndices,
                    targetIndexCount, targetError, flags);
  if (outError) *outError = result.error;
  return uint32_t(result.indexCount);
}

// 返回句柄；失败返回 0。用完必须 qem_progressive_destroy。
QEM_EXPORT(qem_progressive_build)
qem::ProgressiveMesh* qem_progressive_build(const float* positions,
                                            uint32_t vertexCount,
                                            const uint32_t* indices,
                                            uint32_t indexCount,
                                            uint32_t flags) {
  auto* mesh = new (std::nothrow) qem::ProgressiveMesh();
  if (!mesh) return nullptr;
  if (!qem::buildProgressive(positions, vertexCount, indices, indexCount,
                             flags, *mesh)) {
    delete mesh;
    return nullptr;
  }
  return mesh;
}

QEM_EXPORT(qem_progressive_data)
const void* qem_progressive_data(const qem::ProgressiveMesh* mesh,
                                 uint32_t field) {
  switch (field) {
    case kIndices: return dataOf(mesh->indices);
    case kAliveTriangles: return dataOf(mesh->aliveTriangles);
    case kStepOffsets: return dataOf(mesh->stepOffsets);
    case kEditSlot: return dataOf(mesh->editSlot);
    case kEditOld: return dataOf(mesh->editOld);
    case kEditNew: return dataOf(mesh->editNew);
    case kStepError: return dataOf(mesh->stepError);
    default: return nullptr;
  }
}

QEM_EXPORT(qem_progressive_length)
uint32_t qem_progressive_length(const qem::ProgressiveMesh* mesh,
                                uint32_t field) {
  switch (field) {
    case kIndices: return uint32_t(mesh->indices.size());
    case kAliveTriangles: return uint32_t(mesh->aliveTriangles.size());
    case kStepOffsets: return uint32_t(mesh->stepOffsets.size());
    case kEditSlot: return uint32_t(mesh->editSlot.size());
    case kEditOld: return uint32_t(mesh->editOld.size());
    case kEditNew: return uint32_t(mesh->editNew.size());
    case kStepError: return uint32_t(mesh->stepError.size());
    default: return 0;
  }
}

QEM_EXPORT(qem_progressive_destroy)
void qem_progressive_destroy(qem::ProgressiveMesh* mesh) { delete mesh; }

// out[0] = 最大距离，out[1] = 平均距离。
QEM_EXPORT(qem_measure_distance)
void qem_measure_distance(const float* positions, uint32_t vertexCount,
                          const uint32_t* indicesA, uint32_t indexCountA,
                          const uint32_t* indicesB, uint32_t indexCountB,
                          uint32_t sampleCount, float* out) {
  const qem::DistanceResult r =
      qem::measureDistance(positions, vertexCount, indicesA, indexCountA,
                           indicesB, indexCountB, sampleCount);
  out[0] = r.max;
  out[1] = r.mean;
}

}
