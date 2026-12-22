# Pictures of the README

They show the made-up board of the tests, [tests/demo](../../crates/pcb-autorouter/tests/demo/mod.rs), before and
after routing. `ecad-raster`, from the sibling checkout of pcb-viewer-rust, draws it. `render/` is a crate of its
own, so the library does not depend on the renderer.

To make them again, with Python and Pillow, from this folder:

```sh
work=$(mktemp -d)
CARGO_TARGET_DIR="$work/target" cargo run --release --locked --manifest-path render/Cargo.toml -- "$work"
python3 - "$work" <<'PY'
import sys
from PIL import Image
for name in ["open", "routed", "supply", "poured"]:
    image = Image.open(f"{sys.argv[1]}/{name}.png").convert("RGB")
    image.save(f"{name}.webp", lossless=True, method=6)
PY
```
