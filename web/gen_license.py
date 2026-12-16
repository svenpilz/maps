#!/usr/bin/env python3
"""Generate web/license.html: third-party license texts for the web build.

Run from the repo root after changing dependencies (and before deploying
web/ to GitHub Pages):

    env -u LD_LIBRARY_PATH python3 web/gen_license.py

Reads `cargo metadata` (filtered to the wasm32-unknown-unknown platform, i.e.
exactly what ships in the web build) and the license files in the local cargo
registry cache. No network access and no external binaries are needed.

The output is a standalone, self-contained page (no external resources) so it
works offline and under a GitHub Pages project subpath.

License texts are deduplicated by content with copyright lines normalized out;
each crate's own copyright notice is still listed next to its name. Crates that
do not ship a license file get their text synthesized from other crates carrying
the same SPDX license id.
"""

import hashlib
import html
import json
import os
import re
import subprocess
import sys
from datetime import date

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT_FILE = os.path.join(REPO_ROOT, "web", "license.html")
WASM_PLATFORM = "wasm32-unknown-unknown"

LICENSE_FILE_RE = re.compile(
    r"^(licen[cs]e|copying|copyright|notice|unlicen[cs]e)", re.IGNORECASE
)
COPYRIGHT_LINE_RE = re.compile(r"copyright", re.IGNORECASE)
SIMPLE_SPDX_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9.+-]*$")

MIT_TEXT = """MIT License

Copyright (c) {year} maps contributors

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
"""


def cargo_metadata():
    env = {k: v for k, v in os.environ.items() if k != "LD_LIBRARY_PATH"}
    out = subprocess.run(
        [
            "cargo", "metadata",
            "--format-version", "1",
            "--filter-platform", WASM_PLATFORM,
            "--offline",
        ],
        cwd=REPO_ROOT, env=env, capture_output=True, text=True, check=True,
    )
    return json.loads(out.stdout)


def shipped_packages(meta):
    """Closure of normal+build deps of the workspace members for the wasm target."""
    nodes = {n["id"]: n for n in meta["resolve"]["nodes"]}
    pkgs = {p["id"]: p for p in meta["packages"]}
    seen, queue = set(), list(meta["workspace_members"])
    while queue:
        nid = queue.pop()
        if nid in seen or nid not in nodes:
            continue
        seen.add(nid)
        for dep in nodes[nid]["deps"]:
            kinds = {k["kind"] for k in dep["dep_kinds"]}
            if kinds == {"dev"}:
                continue  # dev-dependencies never ship
            queue.append(dep["pkg"])
    out = [pkgs[nid] for nid in seen if nid in pkgs]
    return [p for p in out if p["name"] != "maps"]  # handled separately


def license_files(pkg):
    """License file paths shipped inside the crate's registry package."""
    pkg_dir = os.path.dirname(pkg["manifest_path"])
    files = []
    if pkg.get("license_file"):
        f = os.path.join(pkg_dir, pkg["license_file"])
        if os.path.isfile(f):
            files.append(f)
    if not files:
        for name in sorted(os.listdir(pkg_dir)):
            if LICENSE_FILE_RE.match(name) and os.path.isfile(os.path.join(pkg_dir, name)):
                files.append(os.path.join(pkg_dir, name))
    return files


def read_text(files):
    parts = []
    for f in files:
        with open(f, encoding="utf-8", errors="replace") as fh:
            parts.append((os.path.basename(f), fh.read().rstrip()))
    return parts


def join_text(parts):
    return "\n\n".join(f"----- {name} -----\n{body}" for name, body in parts)


def copyright_lines(text):
    return [ln.strip() for ln in text.splitlines() if COPYRIGHT_LINE_RE.search(ln)]


def normalized(text):
    """Dedup key for a license text.

    Drops generator file-header lines and whole copyright paragraphs, then
    hashes a whitespace-insensitive word multiset, so that re-wrapped bodies,
    different file names and different copyright holders map to the same key.
    """
    kept = []
    in_copyright = False
    for ln in text.splitlines():
        if ln.lstrip().startswith("-----"):  # generator header: ----- LICENSE-MIT -----
            continue
        if COPYRIGHT_LINE_RE.search(ln):
            in_copyright = True
            continue
        if in_copyright:
            if not ln.strip():
                in_copyright = False
            else:
                continue  # wrapped continuation of the copyright notice
        kept.append(ln)
    collapsed = " ".join(" ".join(kept).split()).lower()
    words = re.sub(r"[^a-z0-9]+", " ", collapsed).split()
    return " ".join(sorted(words))


def spdx_atoms(expr):
    """Split an SPDX expression into license ids (drops OR/AND/parens/WITH parts)."""
    atoms = []
    for tok in re.split(r"[\s()]+", expr or ""):
        if not tok or tok.upper() in {"OR", "AND", "WITH"}:
            continue
        base = tok.split(" WITH ")[0] if " WITH " in tok.upper() else tok
        if SIMPLE_SPDX_RE.match(base):
            atoms.append(base)
    return atoms


def main():
    meta = cargo_metadata()
    pkgs = shipped_packages(meta)

    # Pass 1: read each package's own license files; collect canonical texts
    # per simple SPDX id for packages that ship no file of their own.
    own = {}       # pkg id -> (parts, text)
    canonical = {}  # SPDX id -> text
    for p in pkgs:
        parts = read_text(license_files(p))
        text = join_text(parts) if parts else None
        own[p["id"]] = (parts, text)
        if text and p.get("license"):
            for atom in spdx_atoms(p["license"]):
                canonical.setdefault(atom, text)

    # Pass 2: synthesize text for packages without their own files.
    for p in pkgs:
        parts, text = own[p["id"]]
        if text is not None:
            continue
        spdx = p.get("license") or "unknown"
        atoms = spdx_atoms(spdx)
        bodies = [canonical[a] for a in atoms if a in canonical]
        if bodies and len(bodies) == len(set(atoms)) and atoms:
            own[p["id"]] = ([], "\n\n".join(bodies))
        else:
            own[p["id"]] = ([], None)  # stays SPDX-only

    # Group by normalized text (copyright lines vary per crate, body does not).
    groups = {}
    for p in sorted(pkgs, key=lambda p: (p["name"], p["version"])):
        parts, text = own[p["id"]]
        spdx = p.get("license") or "unknown"
        if text is not None:
            key = hashlib.sha1(normalized(text).encode()).hexdigest()
        else:
            key = f"spdx:{spdx}"
        g = groups.setdefault(
            key, {"labels": set(), "text": text, "crates": []}
        )
        g["labels"].add(spdx)
        g["crates"].append({
            "name": p["name"], "version": p["version"],
            "repository": p.get("repository"),
            "copyright": "; ".join(copyright_lines(text)) if text else "",
        })

    def group_sort(g):
        return (" / ".join(sorted(g["labels"])), -len(g["crates"]))

    ordered = sorted(groups.values(), key=group_sort)

    esc = html.escape
    today = date.today().isoformat()
    year = date.today().year
    maps_pkg = next(p for p in meta["packages"] if p["name"] == "maps")

    parts = []
    parts.append(f"""<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>maps - licenses &amp; attributions</title>
  <style>
    /* Same palette as web/index.html, taken from the Rust app: page background
       = ClearColor (0.85, 0.83, 0.80), dark UI = spinner (0.20, 0.20, 0.24),
       mid gray = boundary major (0.30, 0.30, 0.36), secondary = boundary minor
       (0.45, 0.45, 0.52), accents = needle red (0.85, 0.20, 0.20), indicator
       orange (1.0, 0.55, 0.10) and dot blue (0.13, 0.39, 0.92), panels =
       white @ 0.72 alpha (overview/compass disks). */
    :root {{ color-scheme: light; }}
    * {{ box-sizing: border-box; }}
    body {{
      margin: 0; background: #d9d4cc; color: #333340;
      font-family: system-ui, -apple-system, "Segoe UI", Roboto, sans-serif;
      line-height: 1.55;
    }}
    main {{ max-width: 860px; margin: 0 auto; padding: 28px 20px 64px; }}
    h1 {{ font-size: 22px; color: #333340; margin: 0 0 4px; }}
    h1 span {{ color: #d93333; }}
    h2 {{
      font-size: 15px; color: #333340; margin: 34px 0 10px;
      border-bottom: 1px solid rgba(51,51,61,.15); padding-bottom: 6px;
    }}
    h3 {{ font-size: 13.5px; color: #4d4d5c; margin: 22px 0 6px; }}
    .gen {{ font-size: 12px; color: #737385; }}
    code {{
      background: rgba(51,51,61,.08); border-radius: 5px; padding: 1px 5px;
      font-size: 12px; color: #333340;
    }}
    a {{ color: #2164eb; }}
    .crates {{ margin: 6px 0 10px; padding-left: 0; list-style: none; }}
    .crates li {{
      font-size: 12.5px; color: #737385; padding: 2px 0;
      font-variant-numeric: tabular-nums;
    }}
    .crates li b {{ color: #333340; font-weight: 600; }}
    .crates li .cr {{ color: rgba(51,51,61,.6); font-size: 11.5px; display: block; }}
    details {{ margin: 4px 0 8px; }}
    summary {{ cursor: pointer; font-size: 12.5px; color: #2164eb; user-select: none; }}
    summary:hover {{ color: #d93333; }}
    pre {{
      background: rgba(255,255,255,.72); border: 1px solid rgba(51,51,61,.15); border-radius: 8px;
      padding: 12px 14px; overflow: auto; font-size: 11.5px; color: #4d4d5c;
      white-space: pre-wrap; word-break: break-word; max-height: 420px;
    }}
    #filter {{
      width: 100%; margin: 10px 0 4px; padding: 8px 12px; border-radius: 8px;
      border: 1px solid rgba(51,51,61,.28); background: rgba(255,255,255,.72); color: #333340;
      font-size: 13px; outline: none;
    }}
    #filter:focus {{ border-color: #ff8c1a; }}
    .count {{ color: #737385; font-weight: 400; font-size: 12px; }}
    .note {{ font-size: 12px; color: #737385; }}
  </style>
</head>
<body>
<main>
  <h1>maps <span>- licenses &amp; attributions</span></h1>
  <p class="gen">Generated {esc(today)} by <code>web/gen_license.py</code> from
  <code>cargo metadata --filter-platform {WASM_PLATFORM}</code> and the local cargo
  registry cache. Regenerate after changing dependencies. This page is
  self-contained and works offline.</p>

  <section>
    <h2>This project</h2>
    <p><b>maps</b> {esc(maps_pkg["version"])} - MIT License (declared in <code>Cargo.toml</code>).</p>
    <details open>
      <summary>MIT License text</summary>
      <pre>{esc(MIT_TEXT.format(year=year))}</pre>
    </details>
  </section>

  <section>
    <h2>Map data</h2>
    <p>The app loads <code>.osm.pbf</code> files supplied by the user, in the browser. Those files
    typically contain <a href="https://www.openstreetmap.org/copyright">OpenStreetMap</a> data:
    &copy; OpenStreetMap contributors, licensed under the
    <a href="https://opendatacommons.org/licenses/odbl/1-0/">Open Database License (ODbL) v1.0</a>.
    If you publish maps or data derived from OpenStreetMap, you must attribute
    &ldquo;&copy; OpenStreetMap contributors&rdquo; and share alike under the ODbL.</p>
  </section>

  <section>
    <h2>Third-party Rust crates - web (WASM) build</h2>
    <p>{len(pkgs)} crates are compiled into the web build. Identical license bodies are
    deduplicated below (copyright lines differ per crate and are listed with each crate);
    each unique body appears once.</p>
    <input id="filter" type="search" placeholder="filter crates by name..." autocomplete="off">
    <div id="groups">
""")

    for g in ordered:
        label = " / ".join(sorted(g["labels"]))
        crates = g["crates"]
        n = len(crates)
        crate_items = []
        for c in crates:
            name = f"<b>{esc(c['name'])}</b> {esc(c['version'])}"
            if c["repository"]:
                name = f'<a href="{esc(c["repository"])}">{name}</a>'
            cr = f'<span class="cr">{esc(c["copyright"])}</span>' if c["copyright"] else ""
            crate_items.append(f"<li>{name}{cr}</li>")
        plural = "s" if n != 1 else ""
        if g["text"] is not None:
            note = (
                "Copyright lines vary per crate and are listed above; the text below is "
                "one representative copy of the shared license body."
                if any(c["copyright"] for c in crates) else ""
            )
            text_html = (
                f'<details><summary>License text ({n} crate{plural})</summary>'
                + (f'<p class="note">{esc(note)}</p>' if note else "")
                + f"<pre>{esc(g['text'])}</pre></details>"
            )
        else:
            text_html = (
                f'<details><summary>No license file shipped in these crates; SPDX '
                f"identifier only</summary><pre>SPDX license expression: {esc(label)}\n"
                "See https://spdx.org/licenses/ for the corresponding text.</pre></details>"
            )
        parts.append(
            f'    <div class="group">\n'
            f'      <h3>{esc(label)} <span class="count">({n} crate{plural})</span></h3>\n'
            f'      <ul class="crates">{"".join(crate_items)}</ul>\n'
            f"      {text_html}\n"
            f"    </div>\n"
        )

    parts.append("""    </div>
  </section>
</main>
<script>
  const filter = document.getElementById('filter');
  filter.addEventListener('input', () => {
    const q = filter.value.trim().toLowerCase();
    document.querySelectorAll('#groups .group').forEach((g) => {
      let any = false;
      g.querySelectorAll('.crates li').forEach((li) => {
        const hit = !q || li.textContent.toLowerCase().includes(q);
        li.style.display = hit ? '' : 'none';
        any = any || hit;
      });
      g.style.display = any ? '' : 'none';
    });
  });
</script>
</body>
</html>
""")

    with open(OUT_FILE, "w", encoding="utf-8") as fh:
        fh.write("".join(parts))
    n_texts = sum(1 for g in ordered if g["text"] is not None)
    n_spdx_only = sum(len(g["crates"]) for g in ordered if g["text"] is None)
    print(
        f"wrote {OUT_FILE}: {len(pkgs)} crates, {len(ordered)} license groups "
        f"({n_texts} with full text, {len(ordered) - n_texts} SPDX-only covering "
        f"{n_spdx_only} crates), {os.path.getsize(OUT_FILE)} bytes"
    )


if __name__ == "__main__":
    sys.exit(main())
