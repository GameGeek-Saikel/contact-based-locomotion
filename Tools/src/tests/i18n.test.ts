import { afterEach, describe, expect, it } from "vitest";
import { i18n, setLocale, t } from "../i18n";
import { isUntitledArchiveName } from "../core/session/archive";

describe("studio localization", () => {
  afterEach(() => setLocale("en-US"));

  it("defaults to English and renders source messages", () => {
    setLocale("en-US");
    expect(i18n.getLocale()).toBe("en-US");
    expect(t("common-language")).toBe("Language");
    expect(t("common-cancel")).toBe("Cancel");
  });

  it("switches every message to the Chinese target", () => {
    setLocale("zh-CN");
    expect(i18n.getLocale()).toBe("zh-CN");
    expect(t("common-language")).toBe("语言");
    expect(t("common-cancel")).toBe("取消");
  });

  it("recognizes the untitled archive name in every locale", () => {
    expect(isUntitledArchiveName("Untitled archive")).toBe(true);
    expect(isUntitledArchiveName("未命名存档")).toBe(true);
    expect(isUntitledArchiveName("Demo")).toBe(false);
  });

  it("reports no CLIFF validation issues", () => {
    expect(i18n.validate()).toEqual([]);
  });
});