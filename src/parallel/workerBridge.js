let _osModPromise = null;

export function isNodeEnv() {
  return typeof process !== 'undefined' && Boolean(process.versions && process.versions.node);
}

export function canUseSharedArrayBuffer() {
  if (typeof SharedArrayBuffer === 'undefined') return false;
  return isNodeEnv() || globalThis.crossOriginIsolated === true;
}

export async function getHardwareConcurrency() {
  if (isNodeEnv()) {
    if (!_osModPromise) _osModPromise = import('os');
    const os = await _osModPromise;
    if (typeof os.availableParallelism === 'function') {
      return Math.max(1, os.availableParallelism());
    }
    const cpus = os.cpus();
    return cpus && cpus.length > 0 ? cpus.length : 4;
  }
  return Math.max(1, (typeof navigator !== 'undefined' && navigator.hardwareConcurrency) || 4);
}

export async function getDefaultWorkerCount(useShared = canUseSharedArrayBuffer()) {
  const cores = await getHardwareConcurrency();
  const opt = cores <= 2 ? 1 : cores <= 5 ? cores - 1 : Math.min(cores - 2, 8);
  return useShared ? opt : Math.min(opt, 4);
}

export async function createUniversalWorker(workerUrl) {
  if (isNodeEnv()) {
    const { Worker } = await import('worker_threads');
    const w = new Worker(workerUrl, { execArgv: [] });
    return {
      postMessage(msg, transferList) {
        if (transferList && transferList.length > 0) w.postMessage(msg, transferList);
        else w.postMessage(msg);
      },
      onMessage(handler) {
        w.on('message', handler);
      },
      onError(handler) {
        w.on('error', handler);
        w.on('messageerror', handler);
        w.on('exit', (code) => handler(new Error(`Simulation worker exited (${code})`)));
      },
      terminate() {
        return w.terminate();
      },
    };
  }

  const w = new Worker(workerUrl, { type: 'module' });
  return {
    postMessage(msg, transferList) {
      if (transferList && transferList.length > 0) w.postMessage(msg, transferList);
      else w.postMessage(msg);
    },
    onMessage(handler) {
      w.onmessage = (e) => handler(e.data);
    },
    onError(handler) {
      w.onerror = handler;
      w.onmessageerror = handler;
    },
    terminate() {
      w.terminate();
      return Promise.resolve();
    },
  };
}

export async function attachWorkerSelf(onMessage) {
  if (isNodeEnv()) {
    const { parentPort } = await import('worker_threads');
    parentPort.on('message', (msg) => {
      onMessage(msg, (reply, transferList) => {
        if (transferList && transferList.length > 0) parentPort.postMessage(reply, transferList);
        else parentPort.postMessage(reply);
      });
    });
    return;
  }

  self.onmessage = (e) => {
    onMessage(e.data, (reply, transferList) => {
      if (transferList && transferList.length > 0) self.postMessage(reply, transferList);
      else self.postMessage(reply);
    });
  };
}
