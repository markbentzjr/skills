import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const encoder = new TextEncoder();
const decoder = new TextDecoder("utf-8");

export async function createBoneDryWasm(wasmPath) {
  const resolved = wasmPath ?? path.resolve(__dirname, "../wasm/bonedry.wasm");
  const wasmBytes = fs.readFileSync(resolved);
  const { instance } = await WebAssembly.instantiate(wasmBytes, {});
  const ex = instance.exports;
  const sid = ex.bonedry_session_new();

  function writeBytes(bytes) {
    const ptr = ex.bonedry_alloc(bytes.length);
    new Uint8Array(ex.memory.buffer, ptr, bytes.length).set(bytes);
    return { ptr, len: bytes.length };
  }

  function freeBytes(handle) {
    ex.bonedry_dealloc(handle.ptr, handle.len);
  }

  function readUtf8(ptr, len) {
    return decoder.decode(new Uint8Array(ex.memory.buffer, ptr, len));
  }

  function readCopy(ptr, len) {
    return new Uint8Array(ex.memory.buffer.slice(ptr, ptr + len));
  }

  function mountFile(virtualPath, data) {
    const pBuf = writeBytes(encoder.encode(virtualPath));
    const dBuf = writeBytes(data instanceof Uint8Array ? data : new Uint8Array(data));
    const rc = ex.bonedry_mount_file(sid, pBuf.ptr, pBuf.len, dBuf.ptr, dBuf.len);
    freeBytes(pBuf);
    freeBytes(dBuf);
    if (rc !== 0) {
      throw new Error(`bonedry_mount_file failed with code ${rc}`);
    }
  }

  /** Automatically mount any local files referenced by `load`/`load_svg`/`load_anim`/`load_bvh`/`policy_*` in BoneDry-Pipe code. */
  function autoMountFromCode(code, baseDir = process.cwd()) {
    const re =
      /\b(?:(?:load|load_svg|load_anim|load_bvh|policy_rollout|policy_blend)\s*\(\s*"([^"]+)"|(?:path|policy)\s*=\s*"([^"]+)")/g;
    let m;
    while ((m = re.exec(code)) !== null) {
      const refPath = m[1] || m[2];
      if (!refPath || refPath === "-") continue;
      const candidates = path.isAbsolute(refPath)
        ? [refPath]
        : [path.resolve(baseDir, refPath), path.resolve(process.cwd(), refPath)];
      const diskPath = candidates.find((p) => fs.existsSync(p));
      if (diskPath) {
        mountFile(refPath, fs.readFileSync(diskPath));
      }
    }
  }

  function callJson(reqObj) {
    const payload = encoder.encode(JSON.stringify(reqObj));
    const reqBuf = writeBytes(payload);
    const respLen = ex.bonedry_call_json(sid, reqBuf.ptr, reqBuf.len);
    freeBytes(reqBuf);

    const respPtr = ex.bonedry_response_ptr(sid);
    const resp = JSON.parse(readUtf8(respPtr, respLen));

    const artCount = ex.bonedry_artifact_count(sid);
    const artifacts = [];
    for (let i = 0; i < artCount; i++) {
      const pPtr = ex.bonedry_artifact_path_ptr(sid, i);
      const pLen = ex.bonedry_artifact_path_len(sid, i);
      const dPtr = ex.bonedry_artifact_data_ptr(sid, i);
      const dLen = ex.bonedry_artifact_data_len(sid, i);
      artifacts.push({
        path: readUtf8(pPtr, pLen),
        bytes: readCopy(dPtr, dLen),
      });
    }
    return { resp, artifacts };
  }

  function writeArtifactsToDisk(artifacts, baseDir = process.cwd()) {
    for (const art of artifacts) {
      const full = path.isAbsolute(art.path) ? art.path : path.resolve(baseDir, art.path);
      fs.mkdirSync(path.dirname(full), { recursive: true });
      fs.writeFileSync(full, art.bytes);
    }
  }

  return {
    mountFile,
    autoMountFromCode,
    callJson,
    writeArtifactsToDisk,
  };
}

/** One-shot helper for evaluating a BoneDry-Pipe script in Node.js / ESM. */
export async function evalPipe(code, options = {}) {
  const { strict = false, denyWarnings = false, out = [], files = {}, wasmPath } = options;
  const rt = await createBoneDryWasm(wasmPath);
  for (const [k, v] of Object.entries(files)) {
    rt.mountFile(k, v);
  }
  rt.autoMountFromCode(code);
  const { resp, artifacts } = rt.callJson({
    cmd: "eval",
    code,
    strict,
    deny_warnings: denyWarnings,
    out,
  });
  if (!resp.ok) {
    throw new Error(resp.error || "BoneDry eval failed");
  }
  return { result: resp.result, artifacts };
}
