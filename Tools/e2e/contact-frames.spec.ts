import { expect, test, type Page } from "./fixtures";
import { loadDemoAndAnalyze, readStudio } from "./helpers";

/** Contact ranges in 30 fps source frames, in clip order. */
function contactFrames(contacts: Array<{ foot: "left" | "right"; startTime: number; endTime: number }>) {
  const frames = (contact: { startTime: number; endTime: number }): [number, number] => [
    Math.round(contact.startTime * 30),
    Math.round(contact.endTime * 30),
  ];
  return {
    left: contacts.filter((contact) => contact.foot === "left").map(frames),
    right: contacts.filter((contact) => contact.foot === "right").map(frames),
  };
}

/** Select one clip and wait for its own analysis, not the previous clip's result. */
async function selectAnalyzedClip(page: Page, clip: string): Promise<void> {
  await page.getByRole("option", { name: new RegExp("^" + clip) }).click();
  await expect
    .poll(async () => {
      const state = await readStudio(page);
      return {
        clip: state.clip.name,
        resultClip: state.analysis.result?.clipName ?? null,
        status: state.analysis.status,
      };
    }, { timeout: 120_000 })
    .toEqual({ clip, resultClip: clip, status: "ready" });
}

test("contact bars keep the mirrored jog plants on the same stance windows", async ({ page }) => {
  await loadDemoAndAnalyze(page);
  await selectAnalyzedClip(page, "Jog_Right_Loop");
  const right = await readStudio(page);
  expect(contactFrames(right.analysis.result?.contacts ?? [])).toEqual({
    left: [[0, 7], [27, 28]],
    right: [[14, 20]],
  });

  await selectAnalyzedClip(page, "Jog_Left_Loop");
  const left = await readStudio(page);
  expect(contactFrames(left.analysis.result?.contacts ?? [])).toEqual({
    left: [[0, 6], [27, 28]],
    right: [[14, 20]],
  });

  await selectAnalyzedClip(page, "Jog_Fwd_Loop");
  const forward = await readStudio(page);
  // Both plants are three source frames; frame 2 is the probe hover, not support.
  expect(contactFrames(forward.analysis.result?.contacts ?? [])).toEqual({
    left: [[3, 5]],
    right: [[17, 19]],
  });
});