"""Read paper/Nonlinear_Control_2DOF_Arm.tex into plain-text search passages.

Reading the LaTeX source keeps each passage inside its section and labels it
the way the PDF does ("II-A. Manipulator Dynamics via Euler-Lagrange",
"V-C. Hardware Architecture"), while excluding the author block, affiliations,
keywords, display equations, figures, and bibliography. Tables become passages
of their own. scripts/build_search_index.py places each passage on its PDF page
and checks its words and numbers against the PDF text.
"""

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TEX = ROOT / "paper" / "Nonlinear_Control_2DOF_Arm.tex"
PASSAGE_WORDS = 90  # a passage ends at the first sentence end past this
MIN_TAIL_WORDS = 30  # a shorter last piece joins the passage before it
DROP = ("figure", "figure*", "equation", "align", "tikzpicture", "IEEEkeywords")
ROMAN = ["", "I", "II", "III", "IV", "V", "VI", "VII", "VIII", "IX", "X", "XI", "XII"]
SYMBOLS = {
    r"\times": "×",
    r"\cdot": "·",
    r"\alpha": "α",
    r"\beta": "β",
    r"\lambda": "λ",
    r"\zeta": "ζ",
    r"\omega": "ω",
    r"\tau": "τ",
    r"\pi": "π",
    r"\sigma": "σ",
    r"\Delta": "Δ",
    r"\in": "∈",
    r"\pm": "±",
    r"\le": "≤",
    r"\leq": "≤",
    r"\ge": "≥",
    r"\geq": "≥",
    r"\approx": "≈",
    r"\sim": "~",
    r"\to": "→",
    r"\circ": "°",
    r"\sin": " sin",
    r"\cos": " cos",
    r"\min": "min",
    r"\{": "",
    r"\}": "",
}
ACCENTS = {r"\i{}": "ı", r"\c{s}": "ş", r"\c{c}": "ç", r"\"o": "ö", r"\"u": "ü"}


def body(src: str) -> str:
    """The text from the abstract to the bibliography, without comments."""
    src = re.sub(r"(?<!\\)%.*", "", src)
    start = src.index(r"\begin{abstract}")
    for marker in (r"\begin{thebibliography}", r"\bibliographystyle"):
        if marker in src[start:]:
            return src[start : src.index(marker, start)]
    return src[start:]


def numbering(src: str) -> dict[str, str]:
    """What each \\ref prints: figures and equations 1, 2, ...; tables and sections I, II, ..."""
    labels: dict[str, str] = {}
    counts = {"fig": 0, "tab": 0, "eq": 0, "sec": 0}
    last = "sec"
    pattern = r"\\begin\{(figure\*?|table|equation|align)\}|\\section\{|\\label\{([^}]+)\}"
    for m in re.finditer(pattern, src):
        env = m.group(1)
        if env:
            if env == "align":
                last = "eq"
            else:
                last = {"figure": "fig", "figure*": "fig", "table": "tab", "equation": "eq"}[env]
                counts[last] += 1
        elif m.group(0).startswith(r"\section"):
            last = "sec"
            counts[last] += 1
        else:
            if last == "eq" and counts["eq"] == 0:
                counts["eq"] += 1
            n = counts[last]
            labels[m.group(2)] = ROMAN[n] if last in ("tab", "sec") else str(n)
    return labels


def citation_numbers(src: str) -> dict[str, int]:
    """IEEEtran numbers references in the order they are first cited."""
    order: dict[str, int] = {}
    for keys in re.findall(r"\\cite\{([^}]+)\}", src):
        for key in keys.split(","):
            order.setdefault(key.strip(), len(order) + 1)
    return order


def _braced(text: str, cmd: str) -> str:
    """Return the balanced-brace argument of the first occurrence of \\cmd{...}."""
    idx = text.index(cmd) + len(cmd)
    if text[idx] != "{":
        raise ValueError(f"expected '{{' after {cmd}")
    depth = 0
    for i in range(idx, len(text)):
        if text[i] == "{":
            depth += 1
        elif text[i] == "}":
            depth -= 1
            if depth == 0:
                return text[idx + 1 : i]
    raise ValueError(f"unclosed brace in {cmd}")


def _clean_math(m: re.Match) -> str:
    s = m[1]
    s = re.sub(r"\\frac\{([^}]*)\}\{([^}]*)\}", r"\1/\2", s)
    s = re.sub(r"\\sqrt\{([^}]*)\}", r"√\1", s)
    # Unwrap font commands (may be nested, e.g. \dot{\mathbf{q}}).
    prev = None
    while prev != s:
        prev = s
        s = re.sub(r"\\(?:math(?:cal|bf|rm|bb)|boldsymbol|text)\{([^}]*)\}", r"\1", s)
    s = re.sub(r"\\ddot\{([^}]*)\}", lambda x: f"{x[1]}\u0308", s)
    s = re.sub(r"\\dot\{([^}]*)\}", lambda x: f"{x[1]}\u0307", s)
    s = s.replace("{,}", ",")
    s = s.replace(r"\%", "%")
    for k, v in sorted(SYMBOLS.items(), key=lambda kv: -len(kv[0])):
        s = s.replace(k, v)
    # Compact subscripts/superscripts into PDF-like form (e.g. K_p -> Kp, 0.183^\circ -> 0.183°).
    s = re.sub(r"\^\{?°\}?", "°", s)
    s = re.sub(r"_\{([^}]*)\}", r"\1", s)
    s = re.sub(r"_([A-Za-z0-9])", r"\1", s)
    s = s.replace("{", "").replace("}", "")
    return s


def inline(text: str, labels: dict[str, str], cites: dict[str, int]) -> str:
    """LaTeX markup to the words the PDF shows. Unknown commands stop the build."""
    for k, v in ACCENTS.items():
        text = text.replace(k, v)
    text = re.sub(
        r"\\cite\{([^}]+)\}",
        lambda m: "[" + "], [".join(str(cites[k.strip()]) for k in m[1].split(",")) + "]",
        text,
    )
    text = re.sub(r"\\eqref\{([^}]+)\}", lambda m: f"({labels[m[1]]})", text)
    text = re.sub(r"\\ref\{([^}]+)\}", lambda m: labels[m[1]], text)
    text = re.sub(r"\\label\{[^}]*\}", "", text)
    text = re.sub(r"\$([^$]+)\$", _clean_math, text)
    prev = None
    while prev != text:
        prev = text
        text = re.sub(r"\\(?:textbf|emph|textit|texttt)\{([^}]*)\}", r"\1", text)
    text = (
        text.replace(r"\%", "%")
        .replace(r"\_", "_")
        .replace(r"\,", " ")
        .replace("\\ ", " ")
        .replace("~", " ")
        .replace("---", " - ")
        .replace("--", "-")
    )
    if re.search(r"\\[A-Za-z]", text):
        raise ValueError(f"unhandled LaTeX command in: {text[:120]}")
    return " ".join(text.split())


def table_text(env: str, labels: dict[str, str], cites: dict[str, int]) -> tuple[str, list[str]]:
    """A table as one sentence per row, plus its cells for the PDF check."""
    caption = inline(_braced(env, r"\caption"), labels, cites)
    number = labels[re.search(r"\\label\{([^}]+)\}", env)[1]]
    top = env.index(r"\toprule") + len(r"\toprule")
    mid = env.index(r"\midrule")
    bottom = env.index(r"\bottomrule")
    head = [inline(c, labels, cites) for c in env[top:mid].split(r"\\")[0].split("&")]
    rows, cells = [], [*head]
    for raw in env[mid + len(r"\midrule") : bottom].split(r"\\"):
        line = raw.replace(r"\midrule", "")
        if r"\multicolumn" in line:
            continue
        row = [inline(c, labels, cites) for c in line.split("&")]
        if len(row) < 2:
            continue
        cells += row
        if [h.lower() for h in head[1:]] == ["value", "unit"]:
            val = f"{row[1]} {row[2]}" if row[2] not in ("", "-") else row[1]
            rows.append(f"{row[0]}: {val}.")
        else:
            parts = ", ".join(f"{v} {h.lower()}" for h, v in zip(head[1:], row[1:], strict=True))
            rows.append(f"{row[0]}: {parts}.")
    return f"Table {number}: {caption}. " + " ".join(rows), cells


def blocks(src: str):
    """Yield (section label, kind, text, table cells) in reading order."""
    labels, cites = numbering(src), citation_numbers(src)
    text = body(src)
    for env in DROP:
        text = re.sub(
            rf"\\begin\{{{re.escape(env)}\}}.*?\\end\{{{re.escape(env)}\}}",
            "\n\n",
            text,
            flags=re.DOTALL,
        )
    section, sec_n, sub_n, pos = "Abstract", 0, 0, 0
    token = re.compile(
        r"\\section\*?\{([^}]*)\}|\\subsection\{([^}]*)\}|\\begin\{table\}.*?\\end\{table\}",
        re.DOTALL,
    )
    for m in [*token.finditer(text), None]:
        chunk = text[pos : m.start() if m else len(text)]
        for raw in re.split(r"\n\s*\n", chunk):
            # Number enumerate items the way IEEEtran prints them ("1) ...", "2) ...").
            def _number_enum(em: re.Match) -> str:
                items = re.split(r"\\item\s*", em.group(1))
                out = [items[0]] + [f"{i}) {it}" for i, it in enumerate(items[1:], 1)]
                return "\n".join(out)

            para = re.sub(
                r"\\begin\{enumerate\}(.*?)\\end\{enumerate\}",
                _number_enum,
                raw,
                flags=re.DOTALL,
            )
            para = re.sub(r"\\(begin|end)\{(abstract|itemize)\}", "", para)
            for item in re.split(r"\\item\s*", para):
                words = inline(item, labels, cites)
                if words:
                    yield section, "text", words, None
        if m is None:
            return
        pos = m.end()
        if m[1] is not None:
            title = inline(m[1], labels, cites)
            if m[0].startswith(r"\section*"):
                section = title
            else:
                sec_n, sub_n = sec_n + 1, 0
                section = f"{ROMAN[sec_n]}. {title}"
        elif m[2] is not None:
            sub_n += 1
            section = f"{ROMAN[sec_n]}-{chr(64 + sub_n)}. {inline(m[2], labels, cites)}"
        else:
            words, cells = table_text(m[0], labels, cites)
            yield section, "table", words, cells


def passages(src: str | None = None) -> list[dict]:
    """Passages of about PASSAGE_WORDS words, cut at sentence ends, never across sections."""
    src = src if src is not None else TEX.read_text(encoding="utf-8")
    out: list[dict] = []
    current: list[str] = []
    current_section = None

    def flush() -> None:
        nonlocal current
        if not current:
            return
        last = out[-1] if out else None
        if (
            last
            and len(current) < MIN_TAIL_WORDS
            and last["section"] == current_section
            and "cells" not in last
        ):
            last["text"] += " " + " ".join(current)
        else:
            out.append({"section": current_section, "text": " ".join(current)})
        current = []

    for section, kind, text, cells in blocks(src):
        if section != current_section:
            flush()
            current_section = section
        if kind == "table":
            flush()
            out.append({"section": section, "text": text, "cells": cells})
            continue
        for sentence in re.split(r"(?<=[.!?])\s+(?=[A-Z(\[])", text):
            current += sentence.split()
            if len(current) >= PASSAGE_WORDS:
                flush()
    flush()
    return out


if __name__ == "__main__":
    for p in passages():
        print(f"[{p['section']}] {len(p['text'].split())}w {p['text'][:100]}")
