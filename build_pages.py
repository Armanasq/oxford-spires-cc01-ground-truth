"""Build docs/investigation.html (the GitHub Pages copy of INVESTIGATION.md) with pandoc.
Math becomes MathML, so it needs no script. The one mermaid diagram is drawn by mermaid from a CDN and stays
readable as plain text without it. Figures are copied into docs/media and links are made relative to docs/.
usage: python build_pages.py   (needs pandoc >= 2.9)"""
import re, shutil, subprocess
from pathlib import Path

HERE = Path(__file__).parent; DOCS = HERE / "docs"
src = (HERE / "INVESTIGATION.md").read_text()
for f in re.findall(r"\]\(figs/([^)]+)\)", src): shutil.copy(HERE / "figs" / f, DOCS / "media" / f)
src = src.replace("](figs/", "](media/").replace("](docs/media/", "](media/")
css = (DOCS / "index.html").read_text().split("<style>")[1].split("</style>")[0]
head = f"<style>{css}\nmain pre{{overflow-x:auto;background:var(--card);border:1px solid var(--line);border-radius:6px;padding:10px;font-size:.85rem}}\nmain table{{display:block;overflow-x:auto}}\nnav#TOC{{font-size:.9rem;margin:16px 0}}\nnav#TOC ul{{padding-left:1.1em}}\nmath{{font-size:1.05em}}</style>"
(DOCS / "_head.html").write_text(head)
(DOCS / "_after.html").write_text('<script type="module">import mermaid from "https://cdn.jsdelivr.net/npm/mermaid@11/dist/mermaid.esm.min.mjs";mermaid.initialize({startOnLoad:true,theme:matchMedia("(prefers-color-scheme: dark)").matches?"dark":"default"});</script>')
html = subprocess.run(["pandoc", "-f", "markdown_github+tex_math_dollars+yaml_metadata_block-hard_line_breaks-emoji", "-t", "html5", "-s", "--mathml", "--toc", "--toc-depth=2", "--wrap=none",
                       "--metadata", "title=Why the christ-church-01 ground truth missed the map, and how it was recovered",
                       "--metadata", "lang=en", "-H", str(DOCS / "_head.html"), "-A", str(DOCS / "_after.html"), "-"],
                      input=src, text=True, capture_output=True, check=True).stdout
for p in ("_head.html", "_after.html"): (DOCS / p).unlink()
html = re.sub(r'<pre class="mermaid"><code>(.*?)</code></pre>', r'<pre class="mermaid">\1</pre>', html, flags=re.S)
html = html.replace("<body>", '<body><main>', 1).replace("</body>", "</main></body>", 1)
html = html.replace('<meta charset="utf-8" />', '<meta charset="utf-8" />\n<meta name="viewport" content="width=device-width, initial-scale=1">', 1)
(DOCS / "investigation.html").write_text(html); print("wrote docs/investigation.html", len(html), "bytes")
