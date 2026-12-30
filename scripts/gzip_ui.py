import gzip
import pathlib

Import("env")

root = pathlib.Path(env["PROJECT_DIR"])
src_html = root / "src" / "web_ui.html"
dst_hdr = root / "src" / "web_ui_gz.h"

if src_html.exists():
    raw = src_html.read_bytes()
    gz = gzip.compress(raw, compresslevel=9)
    lines = [
        "#pragma once",
        "#include <Arduino.h>",
        f"// Auto-generated from src/web_ui.html ({len(raw)} bytes -> {len(gz)} bytes gzip)",
        f"static const uint8_t INDEX_HTML_GZ[{len(gz)}] PROGMEM = {{",
    ]
    for off in range(0, len(gz), 16):
        chunk = ", ".join(f"0x{b:02X}" for b in gz[off : off + 16])
        lines.append("  " + chunk + ("," if off + 16 < len(gz) else ""))
    lines.append("};")
    content = "\n".join(lines) + "\n"
    if not dst_hdr.exists() or dst_hdr.read_text() != content:
        dst_hdr.write_text(content)
        print(f"[gzip_ui] Generated {dst_hdr.name}: {len(raw)} B -> {len(gz)} B ({len(gz)*100/len(raw):.1f}%)")
