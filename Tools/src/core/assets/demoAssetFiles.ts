import type { DemoAssetSpec } from "./demoAssets";

/**
 * True when the page runs from the local-file protocol.
 *
 * Such a page cannot fetch its sibling files, so the demo bundle has to come from a folder the
 * designer selects instead of from a request.
 */
export function isLocalFilePage(): boolean {
  return typeof window !== "undefined" && window.location.protocol === "file:";
}

/**
 * Pair the selected files with the bundle specs.
 *
 * A file matches when its relative path ends with the spec path, so the designer may pick the
 * extracted package folder, its `Demo/Assets` folder, or a folder that holds the packs.
 */
export function matchDemoFiles(
  selected: readonly File[],
  specs: readonly Pick<DemoAssetSpec, "file" | "path">[],
): Map<string, File> {
  const matched = new Map<string, File>();
  for (const spec of specs) {
    const wanted = spec.path.split("/");
    const file = selected.find((candidate) => {
      const relative = candidate.webkitRelativePath === "" ? candidate.name : candidate.webkitRelativePath;
      const parts = relative.split("/");
      return (
        parts.length >= wanted.length &&
        parts.slice(parts.length - wanted.length).every((part, index) => part === wanted[index])
      );
    });
    if (file !== undefined) matched.set(spec.path, file);
  }
  return matched;
}

/**
 * Ask for the extracted package folder.
 *
 * Resolves with the chosen files and an empty list when the designer cancels.
 */
export function pickDemoFolder(): Promise<File[]> {
  return new Promise((resolve) => {
    const input = document.createElement("input");
    input.type = "file";
    input.multiple = true;
    input.setAttribute("webkitdirectory", "");
    input.setAttribute("directory", "");
    input.style.display = "none";
    const finish = (files: FileList | null): void => {
      input.remove();
      resolve(files === null ? [] : Array.from(files));
    };
    input.addEventListener("change", () => finish(input.files));
    input.addEventListener("cancel", () => finish(null));
    document.body.appendChild(input);
    input.click();
  });
}
