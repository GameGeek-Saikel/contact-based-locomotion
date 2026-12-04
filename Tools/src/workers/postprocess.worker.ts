/**
 * Inline worker entry: runs the pure post-processing pipeline off the main thread.
 * Every output series buffer is transferred back to the main thread.
 */

import { collectSeriesTransferables, runPostprocess } from "../core/analysis/postprocess";
import type { PostprocessRequest } from "../core/analysis/postprocess";
import { setLocale } from "../i18n";

interface WorkerScope {
  onmessage: ((event: MessageEvent<PostprocessRequest>) => void) | null;
  postMessage: (message: unknown, transfer?: Transferable[]) => void;
}

const scope = self as unknown as WorkerScope;

scope.onmessage = (event: MessageEvent<PostprocessRequest>): void => {
  const { raw, options, locale } = event.data;
  // Labels, notes, and events render in the studio locale, not the worker default.
  setLocale(locale);
  const result = runPostprocess(raw, options);
  scope.postMessage(result, collectSeriesTransferables(result.series));
};
