/**
 * Post-process worker client. The heavy post-processing runs in an inline worker; when the
 * worker cannot be created, crashes, or times out, the same pure pipeline runs on the main
 * thread so the analysis never fails because of a worker. `usedWorker` reports the truth.
 */

import PostprocessWorker from "../../workers/postprocess.worker?worker&inline";
import { collectSeriesTransferables, runPostprocess } from "./postprocess";
import type { PostprocessOptions, PostprocessRequest, PostprocessResult, RawSampledClip } from "./postprocess";
import { getLocale, t } from "../../i18n";

/** Outcome of the post-processing stage. */
export interface PostprocessRun {
  result: PostprocessResult;
  /** True only when the worker produced the result. */
  usedWorker: boolean;
}

/** Guard against a hung worker; the pipeline takes well under a second for normal clips. */
const WORKER_TIMEOUT_MS = 20_000;

function abortError(): Error {
  const error = new Error(t("analysis-cancelled"));
  error.name = "AbortError";
  return error;
}

function createWorker(): Worker | null {
  if (typeof Worker === "undefined") return null;
  try {
    return new PostprocessWorker();
  } catch {
    return null;
  }
}

function runInWorker(
  worker: Worker,
  raw: RawSampledClip,
  options: PostprocessOptions,
  signal: AbortSignal,
): Promise<PostprocessResult> {
  return new Promise<PostprocessResult>((resolve, reject) => {
    let settled = false;
    let timer: ReturnType<typeof setTimeout> | null = null;
    const onAbort = (): void => finish(() => reject(abortError()));
    const cleanup = (): void => {
      worker.onmessage = null;
      worker.onerror = null;
      worker.onmessageerror = null;
      if (timer !== null) clearTimeout(timer);
      signal.removeEventListener("abort", onAbort);
    };
    const finish = (action: () => void): void => {
      if (settled) return;
      settled = true;
      cleanup();
      action();
    };
    signal.addEventListener("abort", onAbort, { once: true });
    timer = setTimeout(() => finish(() => reject(new Error(t("analysis-worker-timeout")))), WORKER_TIMEOUT_MS);
    worker.onmessage = (event: MessageEvent<PostprocessResult>): void => finish(() => resolve(event.data));
    // ErrorEvent.message is not guaranteed on every platform; the fallback must always run.
    worker.onerror = (event: ErrorEvent): void => {
      const message = typeof event?.message === "string" ? event.message : "";
      finish(() => reject(new Error(message.length > 0 ? message : t("analysis-worker-failed"))));
    };
    worker.onmessageerror = (): void => finish(() => reject(new Error(t("analysis-worker-deserialize"))));
    const request: PostprocessRequest = { raw, options, locale: getLocale() };
    try {
      worker.postMessage(request);
    } catch (error) {
      finish(() => reject(error instanceof Error ? error : new Error(String(error))));
    }
  });
}

/**
 * Run post-processing in the worker, falling back to the main thread on any worker failure.
 * The input arrays are copied into the worker (not transferred) so the fallback can reuse them.
 */
export async function postprocessAsync(
  raw: RawSampledClip,
  options: PostprocessOptions,
  signal: AbortSignal,
): Promise<PostprocessRun> {
  if (signal.aborted) throw abortError();
  const worker = createWorker();
  if (worker === null) return { result: runPostprocess(raw, options), usedWorker: false };
  try {
    const result = await runInWorker(worker, raw, options, signal);
    // The worker transferred the series buffers; they arrive as typed arrays on this side.
    if (result.series.times.buffer.byteLength === 0) throw new Error(t("analysis-worker-empty-series"));
    return { result, usedWorker: true };
  } catch (error) {
    if (signal.aborted || (error instanceof Error && error.name === "AbortError")) throw error;
    return { result: runPostprocess(raw, options), usedWorker: false };
  } finally {
    worker.terminate();
  }
}

/** Transfer helper re-exported for the worker module. */
export { collectSeriesTransferables };
