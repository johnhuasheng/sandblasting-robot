"""Build the offline SolidWorks showcase with its bundled CAD and Three.js."""
from pathlib import Path

root = Path(__file__).resolve().parents[1]
source = (root / "src" / "page.html").read_text(encoding="utf-8")
assets = root / "assets"
model = (assets / "psr_data.js").read_text(encoding="utf-8")
three = (assets / "psr_three.js").read_text(encoding="utf-8")

for tag, content in (
    ('<script src="../assets/psr_three.js"></script>', three),
    ("<script>/*PSR_DATA*/</script>", model),
):
    if source.count(tag) != 1:
        raise ValueError(f"Expected exactly one asset tag: {tag}")
    source = source.replace(tag, "<script>\n" + content.replace("</script", "<\\/script") + "\n</script>")

output = root / "喷砂机器人三维展示.html"
output.write_text(source, encoding="utf-8")
print(output, output.stat().st_size)