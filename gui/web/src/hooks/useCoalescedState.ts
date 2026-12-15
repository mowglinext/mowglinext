import {useCallback, useEffect, useRef, useState} from 'react';

/** How often readings that merely moved are redrawn. Edges never wait for this. */
export const DISPLAY_TICK_MS = 500;

// One tick for the whole tab: the 10 Hz topics (status, power, emergency, gnss)
// then share ONE React commit instead of causing one each.
const waiting = new Set<() => void>();
let timer: ReturnType<typeof setTimeout> | null = null;
let lastTickAt = -Infinity;

function tick() {
    if (timer !== null) clearTimeout(timer);
    timer = null;
    lastTickAt = performance.now();
    const publishers = [...waiting];
    waiting.clear();
    for (const publish of publishers) publish();
}

/** Run `publish` on the display tick, at most DISPLAY_TICK_MS from now. */
export function publishOnDisplayTick(publish: () => void): void {
    waiting.add(publish);
    const elapsed = performance.now() - lastTickAt;
    // Already due: do not depend on a timer, which a hidden tab may hold back for a minute.
    if (elapsed < 0 || elapsed >= DISPLAY_TICK_MS) tick();
    else timer ??= setTimeout(tick, DISPLAY_TICK_MS - elapsed);
}

/** A reading that resumes after a pause is an edge too: it may have been shown as
 * stale, and must recover at once. Both times come from the same clock. */
export const resumed = (previousAt?: number | null, nextAt?: number | null): boolean =>
    previousAt != null && nextAt != null && nextAt - previousAt > DISPLAY_TICK_MS;

export function cancelDisplayPublish(publish: () => void): void {
    waiting.delete(publish);
}

/** now = render at once; tick = render on the display tick; skip = keep it, render with the next change that matters. */
export type Urgency = 'now' | 'tick' | 'skip';

/**
 * useState for high-rate telemetry. EVERY update is folded into the state as it
 * arrives, in order, so accumulated history and receipt times stay exact and no
 * transient is lost; `urgency` only decides when React renders the result.
 */
export function useCoalescedState<S>(initial: () => S, urgency: (previous: S, next: S) => Urgency) {
    const [state, setState] = useState(initial);
    const latest = useRef(state);
    const urgencyRef = useRef(urgency);
    useEffect(() => { urgencyRef.current = urgency; }, [urgency]);
    const publish = useCallback(() => setState(() => latest.current), []);
    useEffect(() => () => cancelDisplayPublish(publish), [publish]);
    const update = useCallback((reduce: (previous: S) => S) => {
        const previous = latest.current;
        const next = reduce(previous);
        if (Object.is(previous, next)) return;
        latest.current = next;
        const when = urgencyRef.current(previous, next);
        if (when === 'now') {
            cancelDisplayPublish(publish);
            publish();
        } else if (when === 'tick') publishOnDisplayTick(publish);
    }, [publish]);
    return [state, update] as const;
}
