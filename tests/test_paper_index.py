"""The paper's search passages come from its LaTeX source; the committed index must match."""

import json
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "scripts"))
import paper_latex  # noqa: E402


def test_paper_passages_match_the_latex():
    """Rebuild site/search-index.json with scripts/build_search_index.py after editing the paper."""
    index = json.loads((REPO / "site" / "search-index.json").read_text(encoding="utf-8"))
    stored = [
        (p["section"], p["text"])
        for p in index["passages"]
        if p["doc"] == "Nonlinear_Control_2DOF_Arm.pdf"
    ]
    assert stored == [(p["section"], p["text"]) for p in paper_latex.passages()]


def test_every_section_is_labelled_like_the_pdf():
    sections = {p["section"] for p in paper_latex.passages()}
    assert {
        "Abstract",
        "I. Introduction",
        "II-A. Manipulator Dynamics via Euler-Lagrange",
        "III-B. Lyapunov Stability Analysis",
        "IV-C. Tuned Circular Tracking and Mode Switching",
        "V-D. Embedded Software",
        "VI-B. Hardware Discrepancy Sources",
        "VII. Conclusion",
    } <= sections


def test_excludes_authors_affiliations_emails_and_references():
    all_text = "\n".join(p["text"] for p in paper_latex.passages())
    for excluded in (
        "Ahmed Mostafa",
        "Andrew Abdelmalak",
        "Dept. of Mechatronics Engineering",
        "German University in Cairo",
        "@",
        "Prentice-Hall",
        "circuitjournal.com",
    ):
        assert excluded not in all_text, f"Excluded text leaked into index: {excluded}"
