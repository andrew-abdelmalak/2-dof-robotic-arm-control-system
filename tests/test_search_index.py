"""Quality of "Ask the paper": the top three passages must hold the answer."""

import json
import re
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
pytest.importorskip("onnxruntime")
sys.path.insert(0, str(REPO / "scripts"))
from build_search_index import Embedder, embed_text, load_vectors, rank  # noqa: E402

# (question a visitor might ask, expected PDF page(s), regex matching the answering passage)
QUESTIONS: list[tuple[str, set[int], str]] = [
    (
        "Why are independent PID loops inadequate for robotic manipulators?",
        {1},
        r"independent PID loops|Coriolis/centrifugal",
    ),
    (
        "Why is gravity neglected in the arm dynamics?",
        {1, 4},
        r"G\(q\)\s*=\s*0|eliminates gravitational",
    ),
    (
        "What electrical simplification is made in the DC motor actuator model?",
        {2},
        r"fast electrical dynamics|armature resistance",
    ),
    (
        "How does feedback linearization cancel the nonlinear dynamics?",
        {1, 2},
        r"cancels (all )?non-linear|computed-torque",
    ),
    (
        "What gain relationship gives critical damping in the Lyapunov analysis?",
        {2},
        r"critical damping|LaSalle",
    ),
    (
        "Which closed-loop eigenvalues were used for pole placement?",
        {2},
        r"-4,\s*-5,\s*-6,\s*-7",
    ),
    (
        "What three operational modes does the Stateflow state machine manage?",
        {2, 3},
        r"OFF.*POS.*CIRCLE|OFF.*Position.*Circle",
    ),
    (
        "What is the settling time for tuned gains Kp = 50 and Kd = 10?",
        {1, 2, 5},
        r"0\.85\s*s",
    ),
    (
        "How do low gains compare with high gains in rise time and noise sensitivity?",
        {2, 3},
        r"Rise time.*Slow.*Fast|Lower gains reduce control effort",
    ),
    (
        "What radius and angular frequency define the Simulink circular reference?",
        {3, 5},
        r"R\s*=\s*0\.3\s*rad.*0\.5\s*rad/s",
    ),
    (
        "What are the stall torque and rated voltage of the 25GA370 motor?",
        {3},
        r"0\.44.*N|Rated voltage:\s*12",
    ),
    (
        "How were the structural links designed and fabricated?",
        {1, 4},
        r"SolidWorks.*Benitez|PLA\+.*couplers",
    ),
    (
        "What gear ratio and encoder counts per revolution were measured on the bench?",
        {4},
        r"44\.727:1.*1968|1968\s*counts/rev",
    ),
    (
        "What minimum loop period and dead-zone compensation does the firmware use?",
        {4},
        r"2\s*ms.*500\s*Hz|dead-zone compensation",
    ),
    (
        "How many workspace grid points were checked in the Lie-bracket controllability analysis?",
        {5},
        r"14,400|322\.29",
    ),
    (
        "What causes differences between simulation and hardware behavior?",
        {5},
        r"Gearbox friction|Encoder quantization|PWM resolution",
    ),
]
MIN_HIT_RATE = 0.75


@pytest.fixture(scope="module")
def setup():
    index = json.loads((REPO / "site" / "search-index.json").read_text(encoding="utf-8"))
    return index, load_vectors(index), Embedder()


def test_index_shape(setup):
    index, vectors, _ = setup
    assert vectors.shape == (len(index["passages"]), 384)
    assert {p["doc"] for p in index["passages"]} == {"Nonlinear_Control_2DOF_Arm.pdf"}


def test_index_matches_the_model(setup):
    """A stale or hand-edited index fails: stored vectors must match fresh embeddings."""
    index, vectors, embed = setup
    for i in (0, len(index["passages"]) // 2, len(index["passages"]) - 1):
        p = index["passages"][i]
        fresh = embed([embed_text(p)])[0]
        assert float(fresh @ vectors[i]) > 0.97, p["section"]


def test_hit_at_3(setup):
    index, vectors, embed = setup
    items = index["passages"]
    queries = embed([q for q, _, _ in QUESTIONS])
    misses = []
    for (question, expected_pages, needle), query in zip(QUESTIONS, queries, strict=True):
        top = [items[i] for i in rank(question, query, items, vectors)[:3]]
        hit = any(
            p["page"] in expected_pages and re.search(needle, p["text"], re.IGNORECASE) for p in top
        )
        if not hit:
            misses.append(question)
    rate = 1 - len(misses) / len(QUESTIONS)
    print(f"hit@3 = {rate:.2f} ({len(QUESTIONS) - len(misses)}/{len(QUESTIONS)}); missed: {misses}")
    assert rate >= MIN_HIT_RATE, misses
