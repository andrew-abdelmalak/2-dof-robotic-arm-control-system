"""Static checks for the GitHub Pages project site under site/."""

import json
import re
from html.parser import HTMLParser
from pathlib import Path
from urllib.parse import parse_qs, urlparse

REPO_ROOT = Path(__file__).resolve().parents[1]
SITE_DIR = REPO_ROOT / "site"
INDEX_HTML = SITE_DIR / "index.html"
CHART_DATA_JS = SITE_DIR / "assets" / "circle-charts-data.js"

REPO_URL_PREFIX = "https://github.com/andrew-abdelmalak/2-dof-robotic-arm-control-system"
ALLOWED_GITHUB_PROFILES = {
    "https://github.com/andrew-abdelmalak",
    "https://github.com/Hazim-Ashraf",
    "https://github.com/SamirYacoub",
}
COURSE_LABEL_RE = re.compile(
    r"\b(?:Milestone|MS\d+|MCTR|ELCT|CSEN|Group\s+\d+|Team\s+\d+)\b",
    re.IGNORECASE,
)
EM_DASH_RE = re.compile(r"\u2014|&mdash;|&#8212;|&#x2014;", re.IGNORECASE)
CSS_URL_RE = re.compile(r'url\(["\']?([^"\')]+)["\']?\)')


class _LinkCollector(HTMLParser):
    def __init__(self) -> None:
        super().__init__()
        self.refs: list[tuple[str, str]] = []

    def handle_starttag(self, tag: str, attrs: list[tuple[str, str | None]]) -> None:
        for name, value in attrs:
            if name in {"href", "src"} and value:
                self.refs.append((name, value.strip()))


def _collect_refs() -> list[tuple[str, str]]:
    parser = _LinkCollector()
    parser.feed(INDEX_HTML.read_text(encoding="utf-8"))
    return parser.refs


def test_local_assets_and_paper_links_exist() -> None:
    """Every local href/src and CSS font url in site/index.html resolves cleanly."""
    html = INDEX_HTML.read_text(encoding="utf-8")
    refs = _collect_refs()

    for attr, target in refs:
        if target.startswith(("#", "http://", "https://", "mailto:", "data:")):
            continue
        parsed = urlparse(target)
        if parsed.path == "pdfjs/web/viewer.html":
            pdf_files = parse_qs(parsed.query).get("file", [])
            assert len(pdf_files) == 1, f"Expected file query param in {target}"
            rel_pdf = pdf_files[0]
            assert rel_pdf.startswith("../../docs/"), f"Unexpected PDF.js path: {target}"
            doc_path = REPO_ROOT / "docs" / rel_pdf.removeprefix("../../docs/")
            assert doc_path.is_file(), f"Missing PDF referenced by {attr}={target}: {doc_path}"
        else:
            asset_path = (SITE_DIR / parsed.path).resolve()
            assert asset_path.is_file(), f"Missing local asset for {attr}={target}: {asset_path}"

    for url in CSS_URL_RE.findall(html):
        if url.startswith(("http://", "https://", "data:")):
            continue
        asset_path = (SITE_DIR / url).resolve()
        assert asset_path.is_file(), f"Missing CSS asset: {url}"


def test_only_allowed_external_links() -> None:
    """No external http(s) URLs except repo links and credited GitHub profiles."""
    for attr, target in _collect_refs():
        if not target.startswith(("http://", "https://")):
            continue
        assert "/blob/" not in target or not target.lower().endswith(".pdf"), (
            f"Do not link directly to GitHub blob PDFs: {target}"
        )
        is_repo_link = target == REPO_URL_PREFIX or target.startswith(
            (f"{REPO_URL_PREFIX}/", f"{REPO_URL_PREFIX}#")
        )
        is_credited_profile = target in ALLOWED_GITHUB_PROFILES
        assert is_repo_link or is_credited_profile, (
            f"Disallowed external {attr} URL in site/index.html: {target}"
        )


def test_no_em_dashes_or_course_labels() -> None:
    """site/index.html contains no em dashes or university course labels."""
    html = INDEX_HTML.read_text(encoding="utf-8")
    assert not EM_DASH_RE.search(html), "Found em dash in site/index.html"
    match = COURSE_LABEL_RE.search(html)
    assert match is None, f"Found course label in site/index.html: {match.group(0)}"


def test_chart_data_file_exists_and_parses() -> None:
    """Every exported live-chart data file under site/assets/ exists and parses cleanly."""
    assert CHART_DATA_JS.is_file(), f"Missing chart data file: {CHART_DATA_JS}"
    raw = CHART_DATA_JS.read_text(encoding="utf-8")
    assert not EM_DASH_RE.search(raw), "Found em dash in circle-charts-data.js"
    prefix = "window.ARM_CIRCLE_CHARTS = "
    idx = raw.find(prefix)
    assert idx != -1, "Expected window.ARM_CIRCLE_CHARTS assignment in circle-charts-data.js"
    payload_str = raw[idx + len(prefix) :].strip().removesuffix(";")
    payload = json.loads(payload_str)

    charts = payload.get("charts")
    assert isinstance(charts, dict), "Expected charts object in exported data"
    for key in ("circle-low-gains", "circle-tuned-gains"):
        assert key in charts, f"Missing chart series: {key}"
        chart = charts[key]
        t_vals = chart["t"]
        assert len(t_vals) == 301, f"Unexpected sample count for {key}: {len(t_vals)}"
        assert t_vals[0] == 0.0 and t_vals[-1] == 15.0
        for series_name in ("q1", "q2", "qd1", "qd2"):
            vals = chart[series_name]
            assert len(vals) == len(t_vals), f"Length mismatch in {key}.{series_name}"
            assert all(abs(v) < 0.5 for v in vals), f"Out-of-range value in {key}.{series_name}"


def test_ask_feature_files_and_pages_workflow() -> None:
    """Ask the paper uses self-hosted vendor files, a committed index, and the pinned PDF viewer."""
    ask_js = (SITE_DIR / "ask.js").read_text(encoding="utf-8")
    index_json = SITE_DIR / "search-index.json"
    pages_yml = (REPO_ROOT / ".github" / "workflows" / "pages.yml").read_text(encoding="utf-8")

    assert index_json.is_file(), "Missing site/search-index.json"
    raw_index = index_json.read_text(encoding="utf-8")
    assert not EM_DASH_RE.search(ask_js), "Found em dash in site/ask.js"
    assert not EM_DASH_RE.search(raw_index), "Found em dash in site/search-index.json"
    assert "cdn.jsdelivr.net" not in ask_js and "unpkg.com" not in ask_js
    assert "./vendor/transformers/transformers.min.js" in ask_js
    assert "pdfjs/web/viewer.html?file=../../docs/" in ask_js

    data = json.loads(raw_index)
    assert data["passages"], "search-index.json must contain passages"
    assert data["dim"] == 384

    assert "python3 scripts/fetch_vendor.py _site/vendor" in pages_yml
    assert "cp docs/*.pdf _site/docs/" in pages_yml
    assert "unzip -q pdfjs.zip -d _site/pdfjs" in pages_yml
    assert re.search(r"PDFJS_SHA256:\s+[0-9a-f]{64}\n", pages_yml)
