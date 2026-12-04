import { ArchiveMenu } from "./ArchiveMenu";
import { MenuBar } from "./MenuBar";
import { BrandMark } from "./icons";

/** Two-row shell header: archive name above the application menu bar. */
export function TopBar(): React.JSX.Element {
  return (
    <header className="topbar">
      <div className="topbar-logo">
        <BrandMark />
      </div>
      <div className="topbar-title">
        <ArchiveMenu />
      </div>
      <MenuBar />
    </header>
  );
}
