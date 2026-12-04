import { describe, expect, it } from "vitest";
import { matchDemoFiles } from "../core/assets/demoAssetFiles";

const SPECS = [
  { file: "UAL1.glb", path: "UniversalAnimationLibrary/UAL1.glb" },
  { file: "UAL2.glb", path: "UniversalAnimationLibrary2/UAL2.glb" },
  { file: "UAL_Expanded.glb", path: "AiExpandedAssets/UAL_Expanded.glb" },
];

function selected(relativePath: string): File {
  const name = relativePath.split("/").pop() ?? relativePath;
  const file = new File([new Uint8Array([0])], name);
  Object.defineProperty(file, "webkitRelativePath", { value: relativePath });
  return file;
}

describe("matchDemoFiles", () => {
  it("matches the package folder the launcher ships", () => {
    const matched = matchDemoFiles(
      [
        selected("locomotion-parameter-studio-1.0.0/Demo/Assets/UniversalAnimationLibrary/UAL1.glb"),
        selected("locomotion-parameter-studio-1.0.0/Demo/Assets/UniversalAnimationLibrary2/UAL2.glb"),
        selected("locomotion-parameter-studio-1.0.0/Demo/Assets/AiExpandedAssets/UAL_Expanded.glb"),
        selected("locomotion-parameter-studio-1.0.0/locomotion-studio.html"),
      ],
      SPECS,
    );
    expect([...matched.keys()]).toEqual(SPECS.map((spec) => spec.path));
  });

  it("matches a selection of the Demo/Assets folder itself", () => {
    const matched = matchDemoFiles(
      [selected("Assets/UniversalAnimationLibrary/UAL1.glb")],
      SPECS,
    );
    expect(matched.get("UniversalAnimationLibrary/UAL1.glb")?.name).toBe("UAL1.glb");
    expect(matched.has("UniversalAnimationLibrary2/UAL2.glb")).toBe(false);
  });

  it("ignores a file that only shares the name", () => {
    const matched = matchDemoFiles([selected("somewhere/UAL1.glb")], SPECS);
    expect(matched.size).toBe(0);
  });
});
