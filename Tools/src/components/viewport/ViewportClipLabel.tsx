import { useT } from "../../i18n/react";
import { useStudioStore } from "../../state/studioStore";

/** Top-left label that names the animation currently shown in the preview. */
export function ViewportClipLabel(): React.JSX.Element | null {
  const t = useT();
  const clipName = useStudioStore((state) => state.clip.name);
  if (clipName === null) return null;
  return (
    <div className="viewport-clip-label" role="status" aria-label={t("viewport-clip-label", { name: clipName })}>
      <span className="viewport-clip-label__name">{clipName}</span>
    </div>
  );
}
