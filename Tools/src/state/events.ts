/** Names of the cross-component viewport events. */
export type AppEventName =
  | "camera:reset"
  | "camera:fit"
  | "camera:reset-angle"
  | "camera:reset-distance"
  | "viewport:focus";

const target = new EventTarget();

/** Broadcast an app-level event. Components subscribe with addAppListener. */
export function emitAppEvent(name: AppEventName): void {
  target.dispatchEvent(new Event(name));
}

/** Subscribe to an app-level event. Returns the unsubscribe function. */
export function addAppListener(name: AppEventName, listener: () => void): () => void {
  const handler = (): void => listener();
  target.addEventListener(name, handler);
  return () => target.removeEventListener(name, handler);
}
