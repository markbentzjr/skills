import json
from pathlib import Path


ROOT = Path(__file__).parents[1]
SKILL_FILE = ROOT / "skills" / "raptor-protocol" / "SKILL.md"
EVAL_FILE = Path(__file__).parent / "skill-evals" / "raptor-protocol.json"
EXPECTED_CASES = {
    "review-only-closes-at-gate",
    "unknown-authority-limitation-continues",
    "mixed-cleanup-and-website-review",
    "mirrored-publication-status",
    "retain-partial-answer",
    "concise-report-and-clear-decision",
}


def test_raptor_skill_has_review_only_and_concise_decision_contracts():
    skill = SKILL_FILE.read_text(encoding="utf-8")

    assert "use `review-only` mode" in skill
    assert "Do not ask what to implement." in skill
    assert "about 150 words" in skill
    assert "One `Keep:` line" in skill
    assert "Numbered `###` headings" in skill
    assert "Do not assign findings or actions IDs such as `R1`." in skill
    assert "minimum decision authority sufficient" in skill
    assert "identifiable authorized person or role" in skill
    assert "Missing authority is actionable only when it prevents" in skill
    assert "Unknown authority alone is a limitation" in skill
    assert "group decision-blocking unnamed or unknown owners once under `Owner: unassigned`" in skill
    assert "One final **Evidence:** line" in skill
    assert "Do not reopen the same choice." in skill


def test_website_example_is_bundled_and_reachable_from_skill_and_catalog():
    example = SKILL_FILE.parent / "references" / "website-cleanup.md"
    assert example.read_text(encoding="utf-8").strip()
    for source in (SKILL_FILE, ROOT / "README.md"):
        link = example.relative_to(source.parent).as_posix()
        assert f"]({link})" in source.read_text(encoding="utf-8")


def test_raptor_behavior_eval_corpus_is_complete_and_runnable():
    suite = json.loads(EVAL_FILE.read_text(encoding="utf-8"))
    cases = suite["cases"]

    assert suite["skill"] == "raptor-protocol"
    assert suite["evaluation_mode"] == "manual-fresh-session"
    assert {case["id"] for case in cases} == EXPECTED_CASES

    for case in cases:
        assert case["prompt"].strip()
        assert case["must"]
        assert case["must_not"]
        assert all(item.strip() for item in case["must"])
        assert all(item.strip() for item in case["must_not"])
