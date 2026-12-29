"""page-kaynak.html dosyasını sıkıştırıp ../baymak_klima_esp32/page.h dosyasını üretir.

Kullanım:  python page_h_uret.py
"""
import gzip
from pathlib import Path

burasi = Path(__file__).resolve().parent
ham = (burasi / "page-kaynak.html").read_bytes()
gz = gzip.compress(ham, 9, mtime=0)

satirlar = [
    ",".join(f"0x{b:02x}" for b in gz[i:i + 24]) + ","
    for i in range(0, len(gz), 24)
]
metin = (
    "#pragma once\n#include <pgmspace.h>\n"
    "// Web arayuzu, yer kazanmak icin gzip ile sikistirilmistir "
    f"({len(ham)} -> {len(gz)} bayt).\n"
    "// Okunabilir hali: page-kaynak.html. Bu dosyayi elle duzenlemeyin.\n"
    f"const size_t PAGE_HTML_GZ_LEN = {len(gz)};\n"
    "const uint8_t PAGE_HTML_GZ[] PROGMEM = {\n"
    + "\n".join(satirlar)
    + "\n};\n"
)
hedef = burasi.parent / "baymak_klima_esp32" / "page.h"
hedef.write_text(metin, encoding="utf-8", newline="\n")
print(f"{hedef.name} yazildi: {len(ham)} -> {len(gz)} bayt")
