#!/usr/bin/env python3
"""Turn the manual's Markdown into one standalone HTML page, with no dependencies.

    md2html.py [--version V] TITLE OUT.html FILE.md [FILE.md ...]

Covers the Markdown the manual uses: headings, paragraphs, lists (with
indented continuation, including code blocks), tables, fenced code, **bold**,
`code` and [links]. A link to another file given here, such as
appendix-stretch.md, becomes a link to that part of the page. {{VERSION}}
becomes V.
"""
import html
import re
import sys
from pathlib import Path


def inline(text, files):
    out = []
    for i, part in enumerate(re.split(r"(`[^`]*`)", text)):
        if i % 2:
            out.append("<code>" + html.escape(part[1:-1]) + "</code>")
            continue
        s = html.escape(part, quote=False)
        s = re.sub(r"\*\*(.+?)\*\*", r"<strong>\1</strong>", s)

        def link(m):
            href = m.group(2)
            if href in files:
                href = "#" + Path(href).stem
            return f'<a href="{html.escape(href)}">{m.group(1)}</a>'

        s = re.sub(r"\[([^\]]+)\]\(([^)]+)\)", link, s)
        out.append(s)
    return "".join(out)


def blocks(lines, files, h1_id=None):
    out, i = [], 0
    while i < len(lines):
        line = lines[i]
        if not line.strip():
            i += 1
        elif line.startswith("```"):
            j = i + 1
            while j < len(lines) and not lines[j].startswith("```"):
                j += 1
            out.append("<pre><code>" + html.escape("\n".join(lines[i + 1 : j])) + "</code></pre>")
            i = j + 1
        elif m := re.match(r"(#{1,4}) (.*)", line):
            level, text = len(m.group(1)), m.group(2)
            ident = h1_id if level == 1 and h1_id else None
            attr = f' id="{ident}"' if ident else ""
            out.append(f"<h{level}{attr}>{inline(text, files)}</h{level}>")
            i += 1
        elif line.startswith("|"):
            rows = []
            while i < len(lines) and lines[i].startswith("|"):
                rows.append([c.strip() for c in lines[i].strip().strip("|").split("|")])
                i += 1
            head, body = rows[0], [r for r in rows[1:] if not all(re.fullmatch(r":?-+:?", c) for c in r)]
            t = ["<table><thead><tr>" + "".join(f"<th>{inline(c, files)}</th>" for c in head) + "</tr></thead><tbody>"]
            t += ["<tr>" + "".join(f"<td>{inline(c, files)}</td>" for c in r) + "</tr>" for r in body]
            out.append("\n".join(t) + "</tbody></table>")
        elif re.match(r"(- |\d+\. )", line):
            ordered = not line.startswith("- ")
            items = []
            while i < len(lines) and re.match(r"(- |\d+\. )", lines[i]):
                first = re.sub(r"^(- |\d+\. )", "", lines[i])
                body, i = [first], i + 1
                # The item goes on while lines are indented, across blank lines.
                while i < len(lines):
                    if lines[i].startswith("  "):
                        body.append(lines[i].strip("\n")[3 if ordered else 2 :])
                        i += 1
                    elif not lines[i].strip() and i + 1 < len(lines) and lines[i + 1].startswith("  "):
                        body.append("")
                        i += 1
                    else:
                        break
                inner = blocks(body, files)
                if inner.count("<p>") == 1 and inner.startswith("<p>"):
                    inner = inner[3:-4]
                items.append(f"<li>{inner}</li>")
                while i < len(lines) and not lines[i].strip() and i + 1 < len(lines) and re.match(r"(- |\d+\. )", lines[i + 1]):
                    i += 1
            tag = "ol" if ordered else "ul"
            out.append(f"<{tag}>" + "".join(items) + f"</{tag}>")
        else:
            para = []
            while i < len(lines) and lines[i].strip() and not re.match(r"(#{1,4} |```|\||- |\d+\. )", lines[i]):
                para.append(lines[i].strip())
                i += 1
            out.append("<p>" + inline(" ".join(para), files) + "</p>")
    return "\n".join(out)


STYLE = """
body { font: 16px/1.55 -apple-system, BlinkMacSystemFont, "Helvetica Neue", sans-serif; color: #222;
       max-width: 46em; margin: 2em auto; padding: 0 1.2em; }
h1 { font-size: 1.9em; margin-top: 2.2em; border-bottom: 1px solid #ddd; padding-bottom: .2em; }
h1:first-child { margin-top: 0; }
h2 { font-size: 1.35em; margin-top: 1.8em; }
h3 { font-size: 1.1em; margin-top: 1.5em; }
table { border-collapse: collapse; margin: 1em 0; font-size: .93em; }
th, td { border: 1px solid #ddd; padding: .35em .6em; text-align: left; vertical-align: top; }
th { background: #f4f4f4; }
code { font: .9em ui-monospace, Menlo, monospace; background: #f4f4f4; padding: .1em .3em; border-radius: 3px; }
pre { background: #f4f4f4; padding: .8em 1em; border-radius: 4px; overflow-x: auto; }
pre code { padding: 0; }
a { color: #0a58ca; }
@media (prefers-color-scheme: dark) {
  body { background: #1e1e1e; color: #ddd; }
  th, code, pre { background: #2c2c2c; }
  th, td, h1 { border-color: #444; }
  a { color: #6ea8fe; }
}
"""


def main():
    args = sys.argv[1:]
    version = "unreleased"
    if args[:1] == ["--version"]:
        version, args = args[1], args[2:]
    title, out, paths = args[0], args[1], args[2:]
    files = {Path(p).name for p in paths}
    texts = [Path(p).read_text().replace("{{VERSION}}", version) for p in paths]
    parts = [blocks(t.splitlines(), files, h1_id=Path(p).stem) for p, t in zip(paths, texts)]
    page = (
        f'<!DOCTYPE html>\n<html lang="en"><head><meta charset="utf-8">'
        f'<meta name="viewport" content="width=device-width, initial-scale=1">'
        f"<title>{html.escape(title)}</title><style>{STYLE}</style></head><body>\n"
        + "\n".join(parts)
        + "\n</body></html>\n"
    )
    Path(out).write_text(page)


if __name__ == "__main__":
    main()
