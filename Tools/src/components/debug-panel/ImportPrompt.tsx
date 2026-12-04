import { useRef, useState } from "react";
import { importAssetFiles } from "../../core/assets/importFlow";
import { loadDemoAssets } from "../../core/assets/demoAssets";
import { useT } from "../../i18n/react";
import { EmptyState } from "../common/EmptyState";

/** File picker filter: every supported container plus glTF dependencies. */
export const ASSET_ACCEPT = ".fbx,.glb,.gltf,.bin,.png,.jpg,.jpeg,.webp,.ktx2,.ktx,.json";

export interface ImportPromptProps {
  title: string;
  description: string;
  hint?: string;
  compact?: boolean;
}

/** Empty state that owns a real file input and the demo-bundle loader. */
export function ImportPrompt({ title, description, hint, compact }: ImportPromptProps): React.JSX.Element {
  const t = useT();
  const inputRef = useRef<HTMLInputElement | null>(null);
  const [busy, setBusy] = useState(false);

  const onFiles = async (files: FileList | null): Promise<void> => {
    if (files === null || files.length === 0) return;
    setBusy(true);
    try {
      await importAssetFiles(Array.from(files));
    } finally {
      setBusy(false);
      if (inputRef.current !== null) inputRef.current.value = "";
    }
  };

  const onDemo = async (): Promise<void> => {
    setBusy(true);
    try {
      await loadDemoAssets();
    } finally {
      setBusy(false);
    }
  };

  return (
    <EmptyState title={title} description={description} hint={hint} compact={compact}>
      <input
        ref={inputRef}
        type="file"
        className="sr-only"
        accept={ASSET_ACCEPT}
        multiple
        aria-label={t("debug-import-choose")}
        onChange={(event) => void onFiles(event.target.files)}
      />
      <button
        type="button"
        className="btn btn--primary"
        disabled={busy}
        onClick={() => inputRef.current?.click()}
      >
        {busy ? t("debug-import-busy") : t("debug-import-choose")}
      </button>
      <button type="button" className="btn" disabled={busy} onClick={() => void onDemo()}>
        {t("debug-import-demo")}
      </button>
    </EmptyState>
  );
}
