"""Copy the finished drawing sheets to the report page: full size PNG plus a small preview.  python -m design.tools.sheets"""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def main():
    from PIL import Image
    out = ROOT / "share" / "img"
    out.mkdir(exist_ok=True)
    n = 0
    for f in sorted((ROOT / "out" / "drawings" / "png" / "large").glob("*.png")):
        im = Image.open(f)
        im.save(out / f.name, optimize=True)
        im.convert("RGB").resize((900, round(900 * im.height / im.width)), Image.LANCZOS).save(out / f"{f.stem}-s.jpg", quality=84, optimize=True)
        n += 1
    print(n, "sheets,", round(sum(p.stat().st_size for p in out.iterdir()) / 1e6, 1), "MB in share/img")


if __name__ == "__main__":
    main()
