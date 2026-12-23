# Pictures of the README

They show the made-up board of the tests, [tests/demo](../../crates/pcb-autorouter/tests/demo/mod.rs), before and
after routing. `ecad-raster`, from the sibling checkout of pcb-viewer-rust, draws it. `render/` is a crate of its
own, so the library does not depend on the renderer.

To make them again, with Python and Pillow, from this folder:

```sh
python3 - <<'PY'
import subprocess, sys, tempfile
from PIL import Image
with tempfile.TemporaryDirectory(prefix="router-pictures-") as work:
    subprocess.run([sys.executable, "../../../scripts/clean-build.py", "run", "--release", "--locked",
                    "--", work], cwd="render", check=True)
    for name in ["open", "routed", "supply", "poured"]:
        image = Image.open(f"{work}/{name}.png").convert("RGB")
        image.save(f"{name}.webp", lossless=True, method=6)
PY
```
