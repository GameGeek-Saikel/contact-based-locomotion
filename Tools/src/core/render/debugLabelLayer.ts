import type { ScreenDebugLabel } from "./debugLabels";

/**
 * Screen-space text layer for debug previews.
 *
 * Labels are DOM nodes rather than sprites so the text stays crisp at any camera distance and
 * follows the UI font. One node per label id is reused across frames; the layer never touches
 * React state, so a moving label does not re-render the workspace.
 */
export class DebugLabelLayer {
  private readonly root: HTMLDivElement;
  private readonly nodes = new Map<string, HTMLDivElement>();

  constructor(container: HTMLElement) {
    this.root = document.createElement("div");
    this.root.className = "viewport-debug-labels";
    this.root.setAttribute("aria-hidden", "true");
    container.appendChild(this.root);
  }

  /** Apply one projected frame. Nodes for absent ids are removed. */
  update(labels: readonly ScreenDebugLabel[]): void {
    const live = new Set<string>();
    for (const label of labels) {
      live.add(label.id);
      let node = this.nodes.get(label.id);
      if (node === undefined) {
        node = document.createElement("div");
        node.className = "viewport-debug-label";
        this.root.appendChild(node);
        this.nodes.set(label.id, node);
      }
      node.textContent = label.text;
      node.style.color = label.color;
      node.style.borderColor = label.color;
      node.style.transform = "translate(-50%, -50%) translate(" + label.x.toFixed(1) + "px, " + label.y.toFixed(1) + "px)";
      node.style.display = label.visible ? "" : "none";
    }
    for (const [id, node] of this.nodes) {
      if (live.has(id)) continue;
      node.remove();
      this.nodes.delete(id);
    }
  }

  /** Remove every label node and the layer root. */
  dispose(): void {
    this.nodes.clear();
    this.root.remove();
  }
}
