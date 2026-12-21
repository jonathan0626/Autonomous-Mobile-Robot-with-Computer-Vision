"""Assemble the standalone site. No ROS bridge or local monitor code ships."""

from pathlib import Path
import shutil

root = Path(__file__).resolve().parents[1]
target = root / "build" / "pages"
files = ("index.html", "style.css", "model.js", "draw.js", "app.js", "geist.ttf", "Geist-OFL.txt")
target.mkdir(parents=True, exist_ok=True)
if target.is_symlink() or any(p.is_symlink() or p.name not in (*files, "traces.js", ".nojekyll")
                               for p in target.iterdir()):
    raise RuntimeError("Unexpected content in build/pages. Use a clean build directory.")
for filename in files:
    shutil.copyfile(root / "demo" / filename, target / filename)
shutil.copyfile(root / "monitor" / "traces.js", target / "traces.js")
(target / ".nojekyll").touch()
print("Static rover demo built in build/pages/")
