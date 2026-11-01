"""Convert labelImg PascalVOC .xml files into YOLO .txt files.

Use this when labelImg was left in "PascalVOC" mode by mistake: the boxes
are kept, nothing needs to be redrawn. The .xml files are then moved to
data/frames_xml_backup/ so labelImg does not show them twice.

Run from the Vision folder:
    python tools/xml_to_yolo.py
"""
import argparse
import shutil
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import config  # noqa: E402


def convert(xml_path: Path) -> list[str]:
    root = ET.parse(xml_path).getroot()
    w = float(root.find("size/width").text)
    h = float(root.find("size/height").text)
    lines = []
    for obj in root.findall("object"):
        name = obj.find("name").text
        if name not in config.CLASSES:
            raise SystemExit(f"Unknown robot name '{name}' in {xml_path.name}")
        box = obj.find("bndbox")
        x1, y1, x2, y2 = (float(box.find(k).text) for k in ("xmin", "ymin", "xmax", "ymax"))
        cx, cy = (x1 + x2) / 2 / w, (y1 + y2) / 2 / h
        bw, bh = (x2 - x1) / w, (y2 - y1) / h
        lines.append(f"{config.CLASSES.index(name)} {cx:.6f} {cy:.6f} {bw:.6f} {bh:.6f}")
    return lines


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--folder", type=Path, default=config.FRAMES_DIR)
    args = p.parse_args()

    backup = args.folder.parent / f"{args.folder.name}_xml_backup"
    xml_files = sorted(args.folder.glob("*.xml"))
    if not xml_files:
        print("No .xml file found.")
        return

    for xml_path in xml_files:
        txt_path = xml_path.with_suffix(".txt")
        if txt_path.exists():
            print(f"{xml_path.name}: skipped, {txt_path.name} already exists")
            continue
        lines = convert(xml_path)
        txt_path.write_text("\n".join(lines))
        backup.mkdir(exist_ok=True)
        shutil.move(str(xml_path), backup / xml_path.name)
        print(f"{xml_path.name} -> {txt_path.name} ({len(lines)} robots)")


if __name__ == "__main__":
    main()
