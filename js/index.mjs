import wasmBase64 from "../dist/qem-wasm.mjs";
import { compactVertices, ProgressiveMesh } from "./mesh.mjs";

export { compactVertices, ProgressiveMesh };

const LOCK_BORDER = 1;
const WASI_ENOSYS = 52;
const PROGRESSIVE_FIELDS = [
  ["indices", Uint32Array],
  ["aliveTriangles", Uint32Array],
  ["stepOffsets", Uint32Array],
  ["editSlot", Uint32Array],
  ["editOld", Uint32Array],
  ["editNew", Uint32Array],
  ["stepError", Float32Array],
];

let qemPromise;

export function loadQem() {
  qemPromise ??= instantiate().then((exports) => ({
    simplify: (positions, indices, options) =>
      simplify(exports, positions, indices, options),
    buildProgressive: (positions, indices, options) =>
      buildProgressive(exports, positions, indices, options),
    measureDistance: (positions, indicesA, indicesB, options) =>
      measureDistance(exports, positions, indicesA, indicesB, options),
  }));
  return qemPromise;
}

async function instantiate() {
  const module = await WebAssembly.compile(decodeBase64(wasmBase64));
  // 只有 libc 打印错误时才会用到 WASI 的文件接口，这里全部给空实现。
  const imports = {};
  for (const { module: name, name: field } of WebAssembly.Module.imports(module)) {
    imports[name] ??= {};
    imports[name][field] = () => WASI_ENOSYS;
  }
  const instance = await WebAssembly.instantiate(module, imports);
  instance.exports._initialize();
  return instance.exports;
}

function decodeBase64(text) {
  const binary = atob(text);
  const bytes = new Uint8Array(binary.length);
  for (let i = 0; i < binary.length; i++) bytes[i] = binary.charCodeAt(i);
  return bytes;
}

function checkPositions(positions) {
  if (!(positions instanceof Float32Array)) {
    throw new TypeError("positions 必须是 Float32Array（xyz 交错）");
  }
  if (positions.length % 3 !== 0) {
    throw new RangeError("positions 的长度必须是 3 的倍数");
  }
  return positions.length / 3;
}

function checkIndices(indices, vertexCount) {
  if (!(indices instanceof Uint32Array)) {
    throw new TypeError("indices 必须是 Uint32Array");
  }
  if (indices.length % 3 !== 0) {
    throw new RangeError("indices 的长度必须是 3 的倍数");
  }
  for (let i = 0; i < indices.length; i++) {
    if (indices[i] >= vertexCount) {
      throw new RangeError(`indices[${i}] = ${indices[i]} 超出顶点数 ${vertexCount}`);
    }
  }
}

// 把输入数组拷进 WASM 堆，执行 fn(指针...)，最后统一释放。
// 分配可能触发 memory.grow 使旧视图失效，所以每次都从 memory.buffer 重新取视图。
function withBuffers(wasm, arrays, extraBytes, fn) {
  const ptrs = [...arrays.map((a) => a.byteLength), ...extraBytes].map((size) =>
    wasm.qem_alloc(Math.max(size, 4)),
  );
  try {
    if (ptrs.some((p) => !p)) throw new RangeError("WASM 内存不足");
    arrays.forEach((a, i) => {
      new a.constructor(wasm.memory.buffer, ptrs[i], a.length).set(a);
    });
    return fn(...ptrs);
  } finally {
    for (const p of ptrs) wasm.qem_free(p);
  }
}

function simplify(wasm, positions, indices, options = {}) {
  const vertexCount = checkPositions(positions);
  checkIndices(indices, vertexCount);
  const ratio = options.ratio ?? 0.5;
  const targetIndexCount =
    options.targetIndexCount ?? Math.floor((indices.length * ratio) / 3) * 3;
  const targetError = options.targetError ?? 1;
  const flags = options.lockBorder ? LOCK_BORDER : 0;

  return withBuffers(
    wasm, [positions, indices], [indices.byteLength, 4],
    (posPtr, idxPtr, outPtr, errPtr) => {
      const count = wasm.qem_simplify(
        posPtr, vertexCount, idxPtr, indices.length, outPtr,
        targetIndexCount, targetError, flags, errPtr,
      );
      return {
        indices: new Uint32Array(wasm.memory.buffer, outPtr, count).slice(),
        error: new Float32Array(wasm.memory.buffer, errPtr, 1)[0],
      };
    },
  );
}

function buildProgressive(wasm, positions, indices, options = {}) {
  const vertexCount = checkPositions(positions);
  checkIndices(indices, vertexCount);
  const flags = options.lockBorder ? LOCK_BORDER : 0;

  const handle = withBuffers(wasm, [positions, indices], [], (posPtr, idxPtr) =>
    wasm.qem_progressive_build(posPtr, vertexCount, idxPtr, indices.length, flags),
  );
  if (!handle) throw new RangeError("WASM 内存不足");
  try {
    const data = {};
    PROGRESSIVE_FIELDS.forEach(([name, Type], field) => {
      const length = wasm.qem_progressive_length(handle, field);
      const ptr = wasm.qem_progressive_data(handle, field);
      data[name] = length ? new Type(wasm.memory.buffer, ptr, length).slice() : new Type(0);
    });
    return new ProgressiveMesh(data);
  } finally {
    wasm.qem_progressive_destroy(handle);
  }
}

function measureDistance(wasm, positions, indicesA, indicesB, options = {}) {
  const vertexCount = checkPositions(positions);
  checkIndices(indicesA, vertexCount);
  checkIndices(indicesB, vertexCount);
  const samples = options.samples ?? 100000;
  return withBuffers(
    wasm, [positions, indicesA, indicesB], [8],
    (posPtr, aPtr, bPtr, outPtr) => {
      wasm.qem_measure_distance(
        posPtr, vertexCount, aPtr, indicesA.length, bPtr, indicesB.length,
        samples, outPtr,
      );
      const out = new Float32Array(wasm.memory.buffer, outPtr, 2);
      return { max: out[0], mean: out[1] };
    },
  );
}
