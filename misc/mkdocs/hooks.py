# Copyright 2025-2026 Dimensional Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Build-time shims that let mkdocs render docs/ unmodified.

Two repo conventions are not markdown conventions, so we translate them while
building instead of rewriting 73 documents:

- links are repo-root absolute (`/docs/quickstart.md`, `/dimos/core/module.py`),
  the form `bin/doclinks` maintains and github renders natively
- code fences carry md-babel parameters (```python skip session=rx)

The pages of a package sit in packages/<package>/docs/. The site is docs/ with
every one of those folders laid over it: the path of a file below its docs/
folder is its path on the site.

The site also serves the markdown it was built from, for agents: every page
at its site path, indexed by llms.txt (overrides/llms.txt).
"""

import copy
from datetime import datetime, timezone
import hashlib
import os
from pathlib import Path
import posixpath
import re
import subprocess
from urllib.parse import unquote, urlsplit

from markupsafe import escape
from mkdocs.config.defaults import MkDocsConfig
from mkdocs.exceptions import PluginError
from mkdocs.plugins import event_priority
from mkdocs.structure.files import File, Files, set_exclusions
from mkdocs.structure.pages import Page
from mkdocs.utils import write_file
from mkdocs.utils.templates import TemplateContext
from selectolax.lexbor import LexborHTMLParser

DESCRIPTION_LIMIT = 160
THEME_CSS = Path(__file__).with_name("theme.css")
REPO_ROOT = Path(__file__).resolve().parents[2]
README = REPO_ROOT / "README.md"
README_ASSETS = REPO_ROOT / "assets" / "readme"

GITHUB_BLOB = "https://github.com/dimensionalOS/dimos/blob/main"
GITHUB_TREE = "https://github.com/dimensionalOS/dimos/tree/main"

_FENCE = re.compile(r"^(?P<indent>[ \t]*)(?P<ticks>```+|~~~+)(?P<info>[^\n]*)$")
_LINK = re.compile(r"\]\((?P<target>/[^)\s]+)(?P<title>\s+\"[^\"]*\")?\)")
# What a path from the repository root starts with when the site serves the file.
_DOCS = r"(?:docs|packages/[^/\s\"]+/docs)/"


def _package_docs() -> list[Path]:
    """The docs/ folder of every package."""
    return sorted(folder for folder in REPO_ROOT.glob("packages/*/docs") if folder.is_dir())


def _normalize_fences(markdown: str) -> str:
    """Keep the language, drop md-babel params pygments cannot parse.

    Only opening fences are touched. Nested fences are left verbatim so
    codeblocks.md can keep quoting md-babel syntax at readers.
    """
    out: list[str] = []
    open_ticks: str | None = None
    for line in markdown.split("\n"):
        match = _FENCE.match(line)
        if not match:
            out.append(line)
            continue
        ticks, info = match.group("ticks"), match.group("info").strip()
        if open_ticks is not None:
            # Only a same-or-longer run of the same char can close the block.
            if not info and ticks[0] == open_ticks[0] and len(ticks) >= len(open_ticks):
                open_ticks = None
            out.append(line)
            continue
        open_ticks = ticks
        lang = info.split()[0] if info else ""
        if lang and re.fullmatch(r"[A-Za-z0-9_+-]+", lang):
            line = f"{match.group('indent')}{ticks}{lang}"
        out.append(line)
    return "\n".join(out)


# Github renders `> [!IMPORTANT]` blockquotes as coloured callouts. Material
# has the same thing under a different syntax, so translate rather than ask
# anyone to write one form for the repo and another for the site.
_ALERT_TYPES = {
    "NOTE": "note",
    "TIP": "tip",
    "IMPORTANT": "info",
    "WARNING": "warning",
    "CAUTION": "danger",
}
_ALERT = re.compile(
    r"^(?P<indent>[ \t]*)> \[!(?P<kind>[A-Z]+)\][ \t]*\n"
    r"(?P<body>(?:(?P=indent)>[^\n]*\n?)*)",
    re.M,
)


def _github_alerts(markdown: str) -> str:
    def convert(match: re.Match[str]) -> str:
        kind = _ALERT_TYPES.get(match.group("kind"))
        if kind is None:
            return match.group(0)
        indent = match.group("indent")
        lines = []
        for line in match.group("body").rstrip("\n").split("\n"):
            text = re.sub(r"^[ \t]*> ?", "", line)
            lines.append(f"{indent}    {text}" if text else "")
        # Material has no "important" type, and its default titles differ from
        # github's labels, so carry the label over explicitly.
        label = match.group("kind").capitalize()
        return f'{indent}!!! {kind} "{label}"\n\n' + "\n".join(lines) + "\n"

    return _ALERT.sub(convert, markdown)


def _source_url(target: str) -> str:
    """Keep site URLs local and point paths in the checkout at the repository."""
    url = urlsplit(target)
    path = Path(unquote(url.path.removeprefix("/")))
    if url.scheme or url.netloc or not path.parts or path.is_absolute() or ".." in path.parts:
        return target
    # on_files ships the readme assets, so the site serves them itself.
    if path.parts[:2] == ("assets", "readme"):
        return target
    source = REPO_ROOT / path
    if source.exists():
        base = GITHUB_TREE if source.is_dir() else GITHUB_BLOB
        return f"{base}/{target.removeprefix('/')}"
    return target


def _rewrite_link(match: re.Match[str], src_uri: str) -> str:
    target = match.group("target")
    title = match.group("title") or ""
    docs = re.match("/" + _DOCS, target)
    if docs:
        page, separator, fragment = target[docs.end() :].partition("#")
        # A link to a directory means its index page; relpath would otherwise
        # collapse a link to the page's own directory down to ".".
        if page.endswith("/"):
            page += "index.md"
        rel = posixpath.relpath(page, posixpath.dirname(src_uri))
        return f"]({rel}{separator}{fragment}{title})"

    return f"]({_source_url(target)}{title})"


def _page_url(path: str) -> str:
    """docs/development/testing.md -> development/testing/, the url mkdocs actually builds.

    Only needed for raw html attributes: mkdocs rewrites markdown links itself,
    but never looks inside an <a href> or an <img src>.
    """
    page = re.sub(r"^docs/", "", path).removesuffix(".md")
    page = re.sub(r"(^|/)index$", r"\1", page)
    return page.rstrip("/") + "/" if page else "."


def _readme_as_home() -> str:
    """The repo README, with its links pointed at the site instead of github."""
    text = README.read_text(encoding="utf-8")

    # Badges, star counts and the trendshift ribbon are furniture for a repo
    # landing page. Here they are a wall of images above the first sentence.
    text = re.sub(r"^\[!\[.*img\.shields\.io.*$", "", text, flags=re.M)
    text = re.sub(r"^!\[.*img\.shields\.io.*$", "", text, flags=re.M)
    text = re.sub(r"^<a href=\"https://trendshift\.io.*$", "", text, flags=re.M)

    # A 1px transparent gif forcing a minimum column width is a github table
    # hack. Here the cells already carry width="20%", and the spacer only adds
    # a line box, plus a lightbox anchor around a blank image.
    text = re.sub(r"\s*<img[^>]*spacer\.png[^>]*>", "", text)

    # A bare <br> between blocks becomes an empty paragraph: a 1.5em hole.
    text = re.sub(r"^<br\s*/?>\s*$", "", text, flags=re.M)

    # <big> is deprecated, and being an inline tag it re-blocks markdown even
    # inside a div that asked for it. Material sizes the banner text anyway.
    text = text.replace("<big>", "").replace("</big>", "")

    # Github renders markdown inside a raw html block; python-markdown only
    # does so when the tag asks for it, which is what md_in_html reads.
    # Only on <div>: md_in_html does not treat a <td> as a markdown block, so
    # the attribute would survive into the output as a stray one.
    text = re.sub(r"<div\b(?![^>]*\bmarkdown=)([^>]*)>", r'<div\1 markdown="1">', text)

    # Resolve source links before stripping docs/ from documentation links.
    text = re.sub(
        rf'(href="|(?<!!)\[[^\[\]\n]*\]\()((?!{_DOCS})[^"\s)]+)',
        lambda m: m[1] + _source_url(m[2]),
        text,
    )
    # Raw html links into the docs tree, which mkdocs leaves alone.
    text = re.sub(
        rf'(href="){_DOCS}([^"]+\.md)"',
        lambda match: f'{match.group(1)}{_page_url(match.group(2))}"',
        text,
    )

    # docs/development/testing.md -> development/testing.md, since the site root is docs/.
    text = re.sub(rf"\]\({_DOCS}", "](", text)
    # The readme opens with a centred banner rather than a heading, so give the
    # page a title for the nav and the browser tab.
    return f'---\ntitle: "Welcome to dimOS"\n---\n\n{text}'


def on_config(config):
    """Content-hash the theme stylesheet's name so a restyle busts caches."""
    digest = hashlib.md5(THEME_CSS.read_bytes()).hexdigest()[:8]
    config.extra_css = [f"assets/mkdocs-theme.{digest}.css"]
    return config


# Early: the redirects plugin reads the list of pages in its own on_files.
@event_priority(50)
def on_files(files, config):
    """Ship the theme, the readme-as-home and the packages' pages without adding files to docs/."""
    files.append(File.generated(config, config.extra_css[0], content=THEME_CSS.read_text()))
    files.append(File.generated(config, "index.md", content=_readme_as_home()))

    # The readme's screenshots live outside docs/, so pull them in by path
    # rather than copying 43MB into the docs tree.
    for asset in sorted(README_ASSETS.glob("*")):
        if asset.is_file():
            files.append(
                File.generated(config, f"assets/readme/{asset.name}", abs_src_path=str(asset))
            )

    # A file of a package is on the site at its path below the package's docs/ folder.
    taken = {file.dest_uri: file for file in files}
    nav = config.plugins.get("awesome-nav")
    nav_file = nav.config.filename if nav else None
    for folder in _package_docs():
        for source in sorted(folder.rglob("*")):
            if not source.is_file():
                continue
            file = File.generated(
                config, source.relative_to(folder).as_posix(), abs_src_path=str(source)
            )
            # exclude_docs applies by the site path, as it does for a file in docs/.
            set_exclusions([file], config)
            other = taken.setdefault(file.dest_uri, file)
            if other is not file:
                # Such as a .DS_Store in both folders. Neither is on the site. A navigation
                # file is not on it either, but awesome-nav would read only one of the two.
                if file.inclusion.is_excluded() and source.name != nav_file:
                    continue
                raise PluginError(
                    f"{file.dest_uri} has two sources: {other.abs_src_path or other.src_uri}"
                    f" and {source}. Rename or remove one of them."
                )
            # mkdocs appends this to edit_uri, which ends in docs/.
            file.edit_uri = f"../{source.relative_to(REPO_ROOT).as_posix()}"
            files.append(file)
    return files


def on_serve(server, config, builder):
    """mkdocs serve watches docs/. The pages of the packages are outside it."""
    for folder in _package_docs():
        server.watch(str(folder))
    return server


def on_page_markdown(markdown, page, config, files):
    markdown = _github_alerts(markdown)
    markdown = _normalize_fences(markdown)
    return _LINK.sub(lambda m: _rewrite_link(m, page.file.src_uri), markdown)


def _opening_description(html: str) -> str | None:
    """Use the opening paragraph, stopping when the page starts a section or other block."""
    document = LexborHTMLParser(html)
    for block in document.css("body > :not(h1:first-of-type)"):
        if block.tag != "p":
            break
        for hidden in block.css("script, style, [hidden]"):
            hidden.decompose()
        for br in block.css("br"):
            br.replace_with(" ")
        raw = block.text()
        # Skip directory trees and blocks of labelled fields.
        if raw.startswith(("├──", "└──", "│")) or re.match(r"^[\w -]+: [^\n]+\n[\w -]+: ", raw):
            continue
        text = " ".join(raw.split())
        if not any(char.isalnum() for char in text):
            continue
        if len(text) <= DESCRIPTION_LIMIT:
            return text

        end = 0
        for sentence in re.finditer(r'(?<!\.)[.!?]["\u201d\u2019)]*(?=\s|$)', text):
            if end and sentence.end() > DESCRIPTION_LIMIT:
                break
            end = sentence.end()
        return text[:end] if end else text
    return None


def on_page_content(html: str, page: Page, config: MkDocsConfig, files: Files) -> None:
    description = page.meta.get("description")
    if "description" not in page.meta and not page.is_homepage:
        description = _opening_description(html)
    if description:
        # Material prints this directly inside a quoted HTML attribute.
        page.meta["description"] = escape(description)


_SVG_VIEWBOX = re.compile(r"<svg(?![^>]* width=)[^>]*?viewBox=['\"]0 0 ([\d.]+) ([\d.]+)['\"]")

# An <img> of an svg cannot use the page's stylesheet, so without a font of
# its own every diagram label falls back to the browser's default serif.
_SVG_FONT = "Inter, system-ui, -apple-system, 'Segoe UI', Roboto, Helvetica, Arial, sans-serif"


def on_post_build(config):
    """Pikchr svgs carry only a viewBox; an <img> of one has no intrinsic size,
    so the browser stretches it to the column. Stamp the natural size and the
    font on."""
    for svg in Path(config["site_dir"]).rglob("*.svg"):
        text = svg.read_text(encoding="utf-8")
        if 'class="pikchr"' not in text[:300]:
            continue
        match = _SVG_VIEWBOX.search(text)
        if match:
            size = (
                f'<svg width="{match.group(1)}" height="{match.group(2)}" font-family="{_SVG_FONT}"'
            )
            svg.write_text(text.replace("<svg", size, 1), encoding="utf-8")


def on_post_page(output, page, config):
    """Serve the page's markdown beside its html: usage/modules.md next to usage/modules/."""
    write_file(page.markdown.encode(), str(Path(config.site_dir, page.file.src_uri)))
    return output


_GIT_PROBE = ["rev-parse", "--show-toplevel", "--is-shallow-repository"]
_GIT_LOG = (
    "-c log.follow=false --literal-pathspecs log --no-color --no-show-signature "
    "--root --diff-merges=first-parent --first-parent "
    "--no-renames --name-status -z --pretty=tformat:%x1e%ct --"
).split()


def _page_source(file: File, repo_root: Path) -> str | None:
    if file.abs_src_path is not None:
        source = Path(file.abs_src_path)
    elif file.src_uri == "index.md" and README.is_file():
        source = README
    else:
        return None
    try:
        return source.resolve().relative_to(repo_root).as_posix()
    except ValueError:
        return None


def _git_dates(paths: set[str], repo_root: Path) -> dict[str, str]:
    """UTC YYYY-MM-DD of the latest commit touching each repo-relative path."""
    if not paths:
        return {}
    try:
        probe = subprocess.run(["git", "-C", str(repo_root), *_GIT_PROBE], capture_output=True)
        lines = probe.stdout.splitlines()
        if (
            probe.returncode != 0
            or lines[1:] != [b"false"]
            or Path(os.fsdecode(lines[0])).resolve() != repo_root
        ):
            return {}
        log = subprocess.run(
            ["git", "-C", str(repo_root), *_GIT_LOG, *sorted(paths)], capture_output=True
        )
    except OSError:
        return {}
    if log.returncode != 0:
        return {}

    dates: dict[str, str] = {}
    day = ""
    tokens = iter(log.stdout.split(b"\x00"))
    for token in tokens:
        if token.startswith(b"\x1e"):
            day = datetime.fromtimestamp(int(token[1:]), timezone.utc).strftime("%Y-%m-%d")
        elif status := token.lstrip(b"\n"):
            if (raw_path := next(tokens, None)) is None:
                break
            dates.setdefault(os.fsdecode(raw_path), "" if status == b"D" else day)
    return dates


def on_template_context(
    context: TemplateContext, template_name: str, config: MkDocsConfig
) -> TemplateContext:
    """Stamp each sitemap entry with its source file's last git commit date."""
    if template_name != "sitemap.xml":
        return context
    repo_root = REPO_ROOT.resolve()
    pages = list(context["pages"])
    sources = {f.src_uri: _page_source(f, repo_root) for f in pages if f.page is not None}
    dates = _git_dates({p for p in sources.values() if p is not None}, repo_root)
    resolved = {uri: dates.get(p or "", "") for uri, p in sources.items()}
    if any(resolved.values()):
        for file in pages:
            if file.page is not None:
                file.page.update_date = resolved[file.src_uri]
        return context
    # MkDocs computes sitemap.xml.gz's mtime from max(p.update_date) and fails
    # on "" when every page lacks a date; clear it only on shallow copies.
    blank = []
    for file in pages:
        copied = copy.copy(file)
        if copied.page is not None:
            copied.page = copy.copy(copied.page)
            copied.page.update_date = ""
        blank.append(copied)
    context["pages"] = blank
    return context
