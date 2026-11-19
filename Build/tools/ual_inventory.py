#!/usr/bin/env python3
"""Inventory every clip in the full UAL1/UAL2 GLBs and classify it for CBL."""
from __future__ import annotations
import argparse, json, struct
from collections import Counter, defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_INPUTS = [
    ("UAL1", ROOT / "Demo/Assets/UniversalAnimationLibrary/UAL1.glb"),
    ("UAL2", ROOT / "Demo/Assets/UniversalAnimationLibrary2/UAL2.glb"),
]

def read_glb(path: Path):
    data = path.read_bytes()
    magic, version, length = struct.unpack_from("<III", data, 0)
    if magic != 0x46546C67 or version != 2:
        raise SystemExit(f"not a GLB 2.0 file: {path}")
    off = 12
    doc = None
    while off < length:
        clen, ctype = struct.unpack_from("<II", data, off)
        off += 8
        chunk = data[off:off + clen]
        off += clen
        if ctype == 0x4E4F534A:
            doc = json.loads(chunk.decode("utf-8").rstrip("\x00 \t\r\n"))
    if doc is None:
        raise SystemExit(f"no JSON chunk: {path}")
    return doc

def duration(doc, animation):
    end = 0.0
    for sampler in animation.get("samplers", []):
        accessor = doc.get("accessors", [])[sampler["input"]]
        if accessor.get("max"):
            end = max(end, float(accessor["max"][0]))
    return end

def direction(name: str) -> str | None:
    base = name[:-5] if name.endswith("_Loop") else name
    if base.endswith("_Fwd_LeanL"):
        return "Fwd_LeanL"
    if base.endswith("_Fwd_LeanR"):
        return "Fwd_LeanR"
    if base.endswith("_Fwd_L") or base.endswith("_Bwd_L"):
        return "Fwd_L" if base.endswith("_Fwd_L") else "Bwd_L"
    if base.endswith("_Fwd_R") or base.endswith("_Bwd_R"):
        return "Fwd_R" if base.endswith("_Fwd_R") else "Bwd_R"
    if base.endswith("_Left") or base.endswith("_L"):
        return "Left"
    if base.endswith("_Right") or base.endswith("_R"):
        return "Right"
    if base.endswith("_Fwd"):
        return "Fwd"
    if base.endswith("_Bwd"):
        return "Bwd"
    return None

def gait(name: str) -> str | None:
    if name.startswith("Zombie_Walk") or name.startswith("Zombie_Run"):
        return "Zombie"
    if name.startswith("Walk"):
        return "Walk"
    if name.startswith("Jog"):
        return "Jog"
    if name.startswith("Sprint"):
        return "Sprint"
    if name.startswith("Crouch"):
        return "Crouch"
    if name.startswith("Crawl"):
        return "Crawl"
    if name.startswith("Swim"):
        return "Swim"
    if name.startswith("Turn"):
        return "Turn"
    if name.startswith("Slide"):
        return "Slide"
    return None

def category(name: str) -> str:
    g = gait(name)
    if g in ("Walk", "Jog", "Sprint", "Crouch", "Crawl", "Swim"):
        return "Locomotion"
    if g == "Zombie":
        return "Zombie"
    if name.startswith("Idle") or name in ("Yes", "Surprise", "Celebration", "Dance_Loop", "Crying"):
        return "Idle/Emote"
    if any(k in name for k in ("Sword", "Punch", "Melee", "Bow_", "Shield", "Kick", "Hit_", "Death", "Dodge", "Roll", "BackFlip", "Spell_")):
        return "Combat"
    if any(k in name for k in ("Climb", "WallRun", "NinjaJump", "LiftAir", "StepUp", "SafetyVault", "GetOffWall", "JogToFlip", "DoubleJump", "KipUp")):
        return "Parkour"
    if g == "Slide":
        return "Parkour"
    if name.startswith("Turn"):
        return "Turn"
    if any(k in name for k in ("Farm_", "Fish_", "Mining", "TreeChopping", "Consume", "Bandage", "PickUp", "Sitting", "Driving", "Fixing", "Interact", "Counter_", "Drink", "GroundSit", "Chest_Open", "OverhandThrow")):
        return "Interaction"
    return "Other"

def main() -> int:
    parser = argparse.ArgumentParser(description="Inventory every animation clip in the UAL1/UAL2 GLBs and classify it for CBL.")
    parser.add_argument("--out", type=Path, default=ROOT / "Build/out/dev/ual_inventory.json", help="path of the JSON inventory to write")
    parser.add_argument("--md", type=Path, default=ROOT / "Build/out/dev/ual_inventory.md", help="path of the Markdown summary to write")
    args = parser.parse_args()
    rows = []
    for library, path in DEFAULT_INPUTS:
        doc = read_glb(path)
        for animation in doc.get("animations", []):
            name = animation.get("name", "<unnamed>")
            g = gait(name)
            d = direction(name)
            if d is None and name.endswith("_Loop") and g in ("Walk", "Jog", "Sprint", "Crouch", "Crawl", "Swim"):
                d = "Fwd"
            rows.append({
                "library": library,
                "name": name,
                "duration": round(duration(doc, animation), 4),
                "loop": name.endswith("_Loop"),
                "category": category(name),
                "gait": g,
                "direction": d,
                "channels": len(animation.get("channels", [])),
            })
    rows.sort(key=lambda r: (r["library"], r["category"], r["gait"] or "", r["direction"] or "", r["name"]))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps({"clips": rows}, indent=2) + "\n", encoding="utf-8")

    counts = Counter((r["library"], r["category"]) for r in rows)
    lines = ["# UAL1/UAL2 Full Animation Inventory", "", f"Total clips: {len(rows)}", ""]
    lines.append("| Library | Category | Clips |")
    lines.append("|---|---|---|")
    for (lib, cat), count in sorted(counts.items()):
        lines.append(f"| {lib} | {cat} | {count} |")
    lines.append("")
    for lib in ("UAL1", "UAL2"):
        lib_rows = [r for r in rows if r["library"] == lib]
        lines.append(f"## {lib} ({len(lib_rows)} clips)")
        lines.append("")
        lines.append("| Category | Gait | Direction | Name | Duration | Loop |")
        lines.append("|---|---|---|---|---|---|")
        for r in lib_rows:
            lines.append(f"| {r['category']} | {r['gait'] or '-'} | {r['direction'] or '-'} | {r['name']} | {r['duration']:.3f}s | {'yes' if r['loop'] else 'no'} |")
        lines.append("")
    args.md.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"wrote {args.out}")
    print(f"wrote {args.md}")
    print(f"total {len(rows)} clips")
    return 0

if __name__ == "__main__":
    raise SystemExit(main())