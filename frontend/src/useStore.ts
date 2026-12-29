import { useSyncExternalStore } from "react";
import type { SessionStore } from "./session";

const never = () => () => {};
const zero = () => 0;

/** Re-render when the session store changes (frames at most 10 times a second): for what shows
 * the run as it goes. */
export function useStore(store: SessionStore | null): number {
  return useSyncExternalStore(store ? store.subscribe : never, store ? store.getVersion : zero);
}

/** Re-render when the run says something (its output, its build, its motions) or changes
 * state, not for its frames. */
export function useStoreTold(store: SessionStore | null): number {
  return useSyncExternalStore(store ? store.subscribe : never, store ? store.getTold : zero);
}

/** Re-render when the run changes state, or what's known of it does: not for its frames, nor for
 * its output. */
export function useStoreOutline(store: SessionStore | null): number {
  return useSyncExternalStore(store ? store.subscribe : never, store ? store.getOutline : zero);
}
