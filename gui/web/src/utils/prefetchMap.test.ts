import {describe, expect, it, vi} from "vitest";
import {scheduleIdlePrefetch, shouldPrefetchChunks, type IdleDeadlineLike} from "./prefetchMap";

describe("shouldPrefetchChunks", () => {
  it("allows prefetch when NetworkInformation is absent on desktop or normal", () => {
    expect(shouldPrefetchChunks(undefined)).toBe(true);
    expect(shouldPrefetchChunks(null)).toBe(true);
    expect(shouldPrefetchChunks(null, {viewportWidth: 1440})).toBe(true);
    expect(shouldPrefetchChunks(undefined, {viewportWidth: 768})).toBe(true);
    expect(shouldPrefetchChunks({saveData: false, effectiveType: "4g"})).toBe(true);
    expect(shouldPrefetchChunks({saveData: false, effectiveType: "3g"})).toBe(true);
  });

  it("skips prefetch when NetworkInformation is absent on a small/mobile viewport", () => {
    expect(shouldPrefetchChunks(undefined, {viewportWidth: 390})).toBe(false);
    expect(shouldPrefetchChunks(null, {viewportWidth: 767})).toBe(false);
  });

  it("skips prefetch when saveData, reduced data, or the link is 2g / slow-2g", () => {
    expect(shouldPrefetchChunks({saveData: true, effectiveType: "4g"})).toBe(false);
    expect(shouldPrefetchChunks({saveData: false, effectiveType: "2g"})).toBe(false);
    expect(shouldPrefetchChunks({saveData: false, effectiveType: "4g", type: "cellular"})).toBe(false);
    expect(shouldPrefetchChunks({saveData: false, effectiveType: "4g", type: "wifi"})).toBe(true);
    expect(shouldPrefetchChunks({saveData: false, effectiveType: "slow-2g"})).toBe(false);
    expect(shouldPrefetchChunks({saveData: false, effectiveType: "4g"}, {prefersReducedData: true})).toBe(false);
    expect(shouldPrefetchChunks(null, {viewportWidth: 1440, prefersReducedData: true})).toBe(false);
  });
});

describe("scheduleIdlePrefetch", () => {
  it("waits for load -> animation frame -> idle callback before prefetching", () => {
    let onLoad: (() => void) | null = null;
    let onRaf: (() => void) | null = null;
    let onIdle: ((d: IdleDeadlineLike) => void) | null = null;
    const prefetch = vi.fn(() => Promise.resolve());

    scheduleIdlePrefetch(prefetch, {
      connection: {saveData: false, effectiveType: "4g"},
      document: {readyState: "interactive", visibilityState: "visible"},
      window: {
        addEventListener: (_type, cb) => {
          onLoad = cb;
        },
        removeEventListener: () => {
          onLoad = null;
        },
        requestAnimationFrame: (cb) => {
          onRaf = cb;
          return 1;
        },
        cancelAnimationFrame: () => {
          onRaf = null;
        },
        requestIdleCallback: (cb) => {
          onIdle = cb;
          return 2;
        },
        cancelIdleCallback: () => {
          onIdle = null;
        },
      },
    });

    expect(prefetch).not.toHaveBeenCalled();
    expect(onLoad).not.toBeNull();
    onLoad!();
    expect(prefetch).not.toHaveBeenCalled();
    expect(onRaf).not.toBeNull();
    onRaf!();
    expect(prefetch).not.toHaveBeenCalled();
    expect(onIdle).not.toBeNull();
    onIdle!({didTimeout: false, timeRemaining: () => 50});
    expect(prefetch).toHaveBeenCalledTimes(1);
  });

  it("does not schedule or call prefetch when saveData is true", () => {
    const addEventListener = vi.fn();
    const requestIdleCallback = vi.fn(() => 1);
    const prefetch = vi.fn(() => Promise.resolve());

    scheduleIdlePrefetch(prefetch, {
      connection: {saveData: true},
      document: {readyState: "complete", visibilityState: "visible"},
      window: {addEventListener, requestIdleCallback},
    });

    expect(addEventListener).not.toHaveBeenCalled();
    expect(requestIdleCallback).not.toHaveBeenCalled();
    expect(prefetch).not.toHaveBeenCalled();
  });

  it("skips mobile prefetch when connection info is unavailable", () => {
    const addEventListener = vi.fn();
    const requestIdleCallback = vi.fn(() => 1);
    const prefetch = vi.fn(() => Promise.resolve());

    scheduleIdlePrefetch(prefetch, {
      connection: null,
      viewportWidth: 390,
      document: {readyState: "complete", visibilityState: "visible"},
      window: {addEventListener, requestIdleCallback},
    });

    expect(addEventListener).not.toHaveBeenCalled();
    expect(requestIdleCallback).not.toHaveBeenCalled();
    expect(prefetch).not.toHaveBeenCalled();
  });

  it("reads the viewport and reduced-data media query from the window", () => {
    const requestIdleCallback = vi.fn(() => 1);
    const matchMedia = vi.fn(() => ({matches: true}));
    const prefetch = vi.fn(() => Promise.resolve());

    scheduleIdlePrefetch(prefetch, {
      connection: null,
      document: {readyState: "complete", visibilityState: "visible"},
      window: {innerWidth: 1440, matchMedia, requestIdleCallback},
    });

    expect(matchMedia).toHaveBeenCalledWith("(prefers-reduced-data: reduce)");
    expect(requestIdleCallback).not.toHaveBeenCalled();
    expect(prefetch).not.toHaveBeenCalled();
  });

  it("keeps desktop prefetch when connection info is unavailable and reduced data is off", () => {
    let onIdle: ((d: IdleDeadlineLike) => void) | null = null;
    const requestIdleCallback = vi.fn((cb: (d: IdleDeadlineLike) => void) => {
      onIdle = cb;
      return 1;
    });
    const matchMedia = vi.fn(() => ({matches: false}));
    const prefetch = vi.fn(() => Promise.resolve());

    scheduleIdlePrefetch(prefetch, {
      connection: null,
      document: {readyState: "complete", visibilityState: "visible"},
      window: {innerWidth: 1440, matchMedia, requestIdleCallback},
    });

    expect(requestIdleCallback).toHaveBeenCalledTimes(1);
    onIdle!({didTimeout: false, timeRemaining: () => 50});
    expect(prefetch).toHaveBeenCalledTimes(1);
  });

  it("skips execution when the tab becomes hidden before idle fires", () => {
    let onIdle: ((d: IdleDeadlineLike) => void) | null = null;
    const doc = {readyState: "complete" as DocumentReadyState, visibilityState: "visible" as DocumentVisibilityState};
    const prefetch = vi.fn(() => Promise.resolve());

    scheduleIdlePrefetch(prefetch, {
      connection: {saveData: false},
      document: doc,
      window: {
        requestIdleCallback: (cb) => {
          onIdle = cb;
          return 1;
        },
      },
    });

    doc.visibilityState = "hidden";
    onIdle!({didTimeout: false, timeRemaining: () => 50});
    expect(prefetch).not.toHaveBeenCalled();
  });

  it("falls back to setTimeout when requestIdleCallback is unavailable and supports cancellation", () => {
    vi.useFakeTimers();
    try {
      const prefetch = vi.fn(() => Promise.resolve());
      const cancel = scheduleIdlePrefetch(prefetch, {
        connection: {saveData: false},
        document: {readyState: "complete", visibilityState: "visible"},
        window: {
          setTimeout: (cb, ms) => globalThis.setTimeout(cb, ms),
          clearTimeout: (id) => globalThis.clearTimeout(id),
        },
        fallbackDelayMs: 500,
      });

      vi.advanceTimersByTime(250);
      expect(prefetch).not.toHaveBeenCalled();
      cancel();
      vi.advanceTimersByTime(500);
      expect(prefetch).not.toHaveBeenCalled();

      scheduleIdlePrefetch(prefetch, {
        connection: {saveData: false},
        document: {readyState: "complete", visibilityState: "visible"},
        window: {
          setTimeout: (cb, ms) => globalThis.setTimeout(cb, ms),
          clearTimeout: (id) => globalThis.clearTimeout(id),
        },
        fallbackDelayMs: 500,
      });
      vi.advanceTimersByTime(500);
      expect(prefetch).toHaveBeenCalledTimes(1);
    } finally {
      vi.useRealTimers();
    }
  });
});
