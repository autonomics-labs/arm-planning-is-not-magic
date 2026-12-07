// ownEntry: a preset table looked up by an attribute's text finds only its own presets.
import { describe, expect, it } from "vitest";
import { ownEntry } from "../widgets/widget";

describe("ownEntry", () => {
  const table = { chapter08: 1, chapter09: 2 };
  it("finds the table's own keys, and nothing an object inherits", () => {
    expect(ownEntry(table, "chapter09")).toBe(2);
    for (const name of ["toString", "constructor", "__proto__", "hasOwnProperty", "valueOf", "", null, undefined]) {
      expect(ownEntry(table, name)).toBeUndefined();
    }
  });
});
