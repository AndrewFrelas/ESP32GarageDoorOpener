#!/usr/bin/env python3
"""
mkwebpage.py - put web/main.html and web/portal.html into the sketch.

Both pages are stored gzip compressed (served with Content-Encoding: gzip) to save
flash. The portal page reads the hostname from /api/status itself.

Usage (from the sketch folder):   python tools/mkwebpage.py
Run it after every change to web/main.html or web/portal.html, then rebuild.
Only the page data in the .ino is replaced. The same page and Python version give the same file.
"""
import glob
import gzip
import os
import re
import sys

# ---- configuration ----
SKETCH_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PAGES = (("kMainPage", "Main page", os.path.join(SKETCH_DIR, "web", "main.html")),
         ("kPortalPage", "Setup portal page", os.path.join(SKETCH_DIR, "web", "portal.html")))
GZIP_LEVEL = 9
BYTES_PER_LINE = 16


def read_page(path):
    with open(path, "rb") as f:
        data = f.read()
    try:
        data.decode("ascii")
    except UnicodeDecodeError as e:
        sys.exit("%s: non-ASCII byte at offset %d (use HTML entities)" % (path, e.start))
    return data


def replace_once(text, pattern, new, what):
    text, count = re.subn(pattern, lambda m: new, text, flags=re.M | re.S)
    if count != 1:
        sys.exit("%s: found %d times in the sketch, expected 1. Nothing written." % (what, count))
    return text


def main():
    sketches = glob.glob(os.path.join(SKETCH_DIR, "*.ino"))
    if len(sketches) != 1:
        sys.exit("expected one .ino in %s, found %d" % (SKETCH_DIR, len(sketches)))
    with open(sketches[0], "r", encoding="ascii", newline="") as f:
        text = f.read()
    eol = "\r\n" if "\r\n" in text else "\n"

    for name, title, path in PAGES:
        raw = read_page(path)
        gz = gzip.compress(raw, compresslevel=GZIP_LEVEL, mtime=0)
        if gzip.decompress(gz) != raw:
            sys.exit("%s: gzip round trip failed" % path)
        rows = ["static const size_t %sRawLen = %d;" % (name, len(raw)),
                "static const size_t %sGzLen = %d;" % (name, len(gz)),
                "static const uint8_t %sGz[%d] = {" % (name, len(gz))]
        for i in range(0, len(gz), BYTES_PER_LINE):
            rows.append("    " + ", ".join("0x%02X" % b for b in gz[i:i + BYTES_PER_LINE]) + ",")
        rows.append("};")
        text = replace_once(text, r"^static const size_t %sRawLen = .*?^\};" % name, eol.join(rows), name)
        text = replace_once(text, r"^ \* %s: gzip compressed, [^\r\n]*" % title,
                            " * %s: gzip compressed, %d bytes (%d bytes uncompressed)." % (title, len(gz), len(raw)),
                            title + " comment")
        print("%s: %d -> %d bytes (gzip)" % (title, len(raw), len(gz)))

    with open(sketches[0], "w", encoding="ascii", newline="") as f:
        f.write(text)
    print("written: %s" % os.path.basename(sketches[0]))


if __name__ == "__main__":
    main()
