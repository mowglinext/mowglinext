export interface NetworkInformationLike {
  saveData?: boolean;
  effectiveType?: string;
  /** "cellular", "wifi", "ethernet", ... (Chromium only). */
  type?: string;
}

export interface IdleDeadlineLike {
  didTimeout: boolean;
  timeRemaining: () => number;
}

export interface IdlePrefetchEnv {
  connection?: NetworkInformationLike | null;
  document?: Pick<Document, "readyState" | "visibilityState"> | null;
  window?: {
    addEventListener?: (type: "load", listener: () => void, options?: AddEventListenerOptions) => void;
    removeEventListener?: (type: "load", listener: () => void) => void;
    requestAnimationFrame?: (cb: () => void) => number;
    cancelAnimationFrame?: (id: number) => void;
    requestIdleCallback?: (cb: (deadline: IdleDeadlineLike) => void, options?: {timeout?: number}) => number;
    cancelIdleCallback?: (id: number) => void;
    setTimeout?: (cb: () => void, ms: number) => ReturnType<typeof setTimeout>;
    clearTimeout?: (id: ReturnType<typeof setTimeout>) => void;
  } | null;
  idleTimeoutMs?: number;
  fallbackDelayMs?: number;
}

type NavigatorWithConnection = Navigator & {
  connection?: NetworkInformationLike;
};

export function getNetworkConnection(): NetworkInformationLike | null {
  if (typeof navigator === "undefined") return null;
  return (navigator as NavigatorWithConnection).connection ?? null;
}

/**
 * Returns false when the user explicitly requested reduced data usage
 * (`navigator.connection.saveData`), is on a cellular link, or is on a very
 * constrained 2G link.
 */
export function shouldPrefetchChunks(connection?: NetworkInformationLike | null): boolean {
  if (!connection) return true;
  if (connection.saveData === true) return false;
  if (connection.type === "cellular") return false;
  if (connection.effectiveType === "slow-2g" || connection.effectiveType === "2g") return false;
  return true;
}

/**
 * Schedules a best-effort background prefetch after the page finishes loading,
 * paints, and reaches browser idle. Skips when data-saver is enabled or the
 * document is hidden. Returns a cancel callback.
 */
export function scheduleIdlePrefetch(
  prefetch: () => Promise<unknown>,
  env: IdlePrefetchEnv = {},
): () => void {
  const getConnection = () => ("connection" in env ? env.connection : getNetworkConnection());
  if (!shouldPrefetchChunks(getConnection())) {
    return () => {};
  }

  const doc = "document" in env ? env.document : typeof document !== "undefined" ? document : null;
  const win = "window" in env ? env.window : typeof window !== "undefined" ? window : null;
  if (!win) {
    return () => {};
  }

  const idleTimeoutMs = env.idleTimeoutMs ?? 4000;
  const fallbackDelayMs = env.fallbackDelayMs ?? 1500;

  let cancelled = false;
  let rafId: number | null = null;
  let idleId: number | null = null;
  let timerId: ReturnType<typeof setTimeout> | null = null;
  let loadListener: (() => void) | null = null;

  const execute = () => {
    if (cancelled) return;
    if (doc?.visibilityState === "hidden") return;
    if (!shouldPrefetchChunks(getConnection())) return;
    // Prefetch is strictly speculative; swallow errors so navigating later
    // can retry without noisy console errors while offline.
    try {
      void Promise.resolve(prefetch()).catch(() => {});
    } catch {
      // Ignore synchronous throw from speculative prefetch.
    }
  };

  const scheduleWhenIdle = () => {
    if (cancelled) return;
    if (typeof win.requestIdleCallback === "function") {
      idleId = win.requestIdleCallback(() => {
        idleId = null;
        execute();
      }, {timeout: idleTimeoutMs});
      return;
    }
    const scheduleTimeout = win.setTimeout?.bind(win) ?? setTimeout;
    timerId = scheduleTimeout(() => {
      timerId = null;
      execute();
    }, fallbackDelayMs);
  };

  const scheduleAfterPaint = () => {
    if (cancelled) return;
    if (typeof win.requestAnimationFrame === "function") {
      rafId = win.requestAnimationFrame(() => {
        rafId = null;
        scheduleWhenIdle();
      });
    } else {
      scheduleWhenIdle();
    }
  };

  if (doc && doc.readyState !== "complete" && typeof win.addEventListener === "function") {
    loadListener = () => {
      loadListener = null;
      scheduleAfterPaint();
    };
    win.addEventListener("load", loadListener, {once: true});
  } else {
    scheduleAfterPaint();
  }

  return () => {
    cancelled = true;
    if (loadListener && typeof win.removeEventListener === "function") {
      win.removeEventListener("load", loadListener);
      loadListener = null;
    }
    if (rafId !== null && typeof win.cancelAnimationFrame === "function") {
      win.cancelAnimationFrame(rafId);
      rafId = null;
    }
    if (idleId !== null && typeof win.cancelIdleCallback === "function") {
      win.cancelIdleCallback(idleId);
      idleId = null;
    }
    if (timerId !== null) {
      const cancelTimeout = win.clearTimeout?.bind(win) ?? clearTimeout;
      cancelTimeout(timerId);
      timerId = null;
    }
  };
}
