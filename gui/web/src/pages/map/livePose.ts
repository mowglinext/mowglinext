import {useSyncExternalStore} from "react";

/** Robot pose in the map frame: metres and radians, x = east, y = north. */
export interface LivePose {
    x: number;
    y: number;
    heading: number;
}

/**
 * The robot pose as it is drawn, held outside React state: it changes many times
 * a second, and only the components that draw the robot may render for it. The
 * map page, its sidebar and the static map layers must not.
 */
export interface LivePoseStore {
    get: () => LivePose | null;
    set: (pose: LivePose) => void;
    subscribe: (listener: () => void) => () => void;
}

export function createLivePoseStore(): LivePoseStore {
    let pose: LivePose | null = null;
    const listeners = new Set<() => void>();
    return {
        get: () => pose,
        set: (next) => {
            pose = next;
            listeners.forEach(listener => listener());
        },
        subscribe: (listener) => {
            listeners.add(listener);
            return () => { listeners.delete(listener); };
        },
    };
}

export const useLivePose = (store: LivePoseStore) => useSyncExternalStore(store.subscribe, store.get);
