/* cosim.2amlogic.com Web Worker: runs cosim_bridge_wasm.wasm (wasm32-wasip1)
 * in memory with a minimal, dependency-free WASI preview1 host harness.
 *
 * Protocol:
 *   main -> worker: { id, type: "init", wasmUrl } | { id, type: "simulate", payload }
 *   worker -> main: { id, type: "ready", wasmBytes } | { id, type: "result", response, wallMs, wasmBytes } | { id, type: "error", error }
 */
"use strict";

let compiledModule = null;
let compiledBytesLen = 0;
let compilingPromise = null;

class WasiExit extends Error {
  constructor(code) {
    super(`WASI exit ${code}`);
    this.code = code;
  }
}

async function ensureModule(wasmUrl) {
  if (compiledModule) return compiledModule;
  if (!compilingPromise) {
    compilingPromise = (async () => {
      const resp = await fetch(wasmUrl);
      if (!resp.ok) {
        throw new Error(`failed to fetch WASM (${resp.status}): ${wasmUrl}`);
      }
      const bytes = await resp.arrayBuffer();
      compiledBytesLen = bytes.byteLength;
      compiledModule = await WebAssembly.compile(bytes);
      return compiledModule;
    })();
  }
  return compilingPromise;
}

function concatChunks(chunks) {
  let total = 0;
  for (const c of chunks) total += c.byteLength;
  const out = new Uint8Array(total);
  let offset = 0;
  for (const c of chunks) {
    out.set(c, offset);
    offset += c.byteLength;
  }
  return out;
}

async function runSimulation(wasmUrl, payloadObj) {
  const mod = await ensureModule(wasmUrl);
  const encoder = new TextEncoder();
  const decoder = new TextDecoder();
  const payloadStr =
    typeof payloadObj === "string" ? payloadObj : JSON.stringify(payloadObj);
  const stdinBytes = encoder.encode(payloadStr);
  let stdinOffset = 0;
  const stdoutChunks = [];
  const stderrChunks = [];
  let memory = null;

  const view = () => new DataView(memory.buffer);
  const u8 = () => new Uint8Array(memory.buffer);

  const wasiBase = {
    args_sizes_get(argcPtr, argvBufSizePtr) {
      const dv = view();
      dv.setUint32(argcPtr, 0, true);
      dv.setUint32(argvBufSizePtr, 0, true);
      return 0;
    },
    args_get() {
      return 0;
    },
    environ_sizes_get(countPtr, bufSizePtr) {
      const dv = view();
      dv.setUint32(countPtr, 0, true);
      dv.setUint32(bufSizePtr, 0, true);
      return 0;
    },
    environ_get() {
      return 0;
    },
    clock_time_get(_clockId, _precision, timePtr) {
      const ns = BigInt(Math.round(performance.now() * 1e6));
      view().setBigUint64(timePtr, ns, true);
      return 0;
    },
    fd_read(fd, iovsPtr, iovsLen, nreadPtr) {
      if (fd !== 0) return 8; // EBADF
      const dv = view();
      const mem = u8();
      let total = 0;
      for (let i = 0; i < iovsLen; i++) {
        const ptr = dv.getUint32(iovsPtr + i * 8, true);
        const len = dv.getUint32(iovsPtr + i * 8 + 4, true);
        const avail = Math.min(len, stdinBytes.byteLength - stdinOffset);
        if (avail > 0) {
          mem.set(stdinBytes.subarray(stdinOffset, stdinOffset + avail), ptr);
          stdinOffset += avail;
          total += avail;
        }
        if (avail < len) break;
      }
      dv.setUint32(nreadPtr, total, true);
      return 0;
    },
    fd_write(fd, iovsPtr, iovsLen, nwrittenPtr) {
      if (fd !== 1 && fd !== 2) return 8; // EBADF
      const dv = view();
      const mem = u8();
      const target = fd === 1 ? stdoutChunks : stderrChunks;
      let total = 0;
      for (let i = 0; i < iovsLen; i++) {
        const ptr = dv.getUint32(iovsPtr + i * 8, true);
        const len = dv.getUint32(iovsPtr + i * 8 + 4, true);
        if (len > 0) {
          target.push(mem.slice(ptr, ptr + len));
          total += len;
        }
      }
      dv.setUint32(nwrittenPtr, total, true);
      return 0;
    },
    fd_fdstat_get(fd, statPtr) {
      if (fd > 2) return 8;
      const mem = u8();
      mem.fill(0, statPtr, statPtr + 24);
      mem[statPtr] = 2; // CHARACTER_DEVICE
      return 0;
    },
    fd_fdstat_set_flags() {
      return 0;
    },
    fd_prestat_get() {
      return 8; // EBADF
    },
    fd_prestat_dir_name() {
      return 8;
    },
    fd_close() {
      return 0;
    },
    fd_seek() {
      return 70; // ESPIPE
    },
    fd_sync() {
      return 0;
    },
    fd_datasync() {
      return 0;
    },
    random_get(bufPtr, bufLen) {
      const slice = u8().subarray(bufPtr, bufPtr + bufLen);
      for (let off = 0; off < bufLen; off += 65536) {
        crypto.getRandomValues(
          slice.subarray(off, Math.min(off + 65536, bufLen))
        );
      }
      return 0;
    },
    sched_yield() {
      return 0;
    },
    proc_exit(code) {
      throw new WasiExit(code);
    }
  };

  const wasi = new Proxy(wasiBase, {
    get(target, prop) {
      if (prop in target) return target[prop];
      return () => 52; // ENOSYS
    }
  });

  const t0 = performance.now();
  const instance = await WebAssembly.instantiate(mod, {
    wasi_snapshot_preview1: wasi
  });
  memory = instance.exports.memory;
  try {
    instance.exports._start();
  } catch (err) {
    if (!(err instanceof WasiExit) || err.code !== 0) {
      const stderrText = decoder.decode(concatChunks(stderrChunks)).trim();
      throw new Error(stderrText || err.message || String(err));
    }
  }
  const wallMs = performance.now() - t0;
  const stdoutText = decoder.decode(concatChunks(stdoutChunks)).trim();
  if (!stdoutText) {
    const stderrText = decoder.decode(concatChunks(stderrChunks)).trim();
    throw new Error(
      stderrText || "cosim-bridge WASM engine produced empty output"
    );
  }
  return {
    response: JSON.parse(stdoutText),
    wallMs,
    wasmBytes: compiledBytesLen
  };
}

let defaultWasmUrl = new URL("./wasm/cosim_bridge_wasm.wasm", self.location.href).href;

self.onmessage = async (ev) => {
  const msg = ev.data || {};
  const id = msg.id;
  try {
    if (msg.wasmUrl) defaultWasmUrl = msg.wasmUrl;
    if (msg.type === "init") {
      await ensureModule(defaultWasmUrl);
      self.postMessage({ id, type: "ready", wasmBytes: compiledBytesLen });
      return;
    }
    if (msg.type === "simulate") {
      const { response, wallMs, wasmBytes } = await runSimulation(
        defaultWasmUrl,
        msg.payload
      );
      self.postMessage({ id, type: "result", response, wallMs, wasmBytes });
      return;
    }
  } catch (err) {
    self.postMessage({
      id,
      type: "error",
      error: err && err.message ? err.message : String(err)
    });
  }
};
