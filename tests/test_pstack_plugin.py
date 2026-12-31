import json
import re
from pathlib import Path


ROOT = Path(__file__).parents[1]
PSTACK = ROOT / "skills" / "pstack"
SKILLS = PSTACK / "skills"

ALLOWED_SKILL_FRONTMATTER = {
    "name",
    "description",
    "argument-hint",
    "model",
    "subagent",
    "agent",
    "allowed-tools",
    "permissions",
    "triggers",
}


def frontmatter_keys(path: Path) -> set[str]:
    text = path.read_text(encoding="utf-8")
    assert text.startswith("---\n"), f"{path} has no YAML frontmatter"
    end = text.find("\n---", 4)
    assert end != -1, f"{path} has unterminated YAML frontmatter"
    block = text[4:end]
    return {
        match.group(1)
        for match in re.finditer(r"(?m)^([A-Za-z0-9_-]+):", block)
    }


def test_pstack_manifest_is_devin_plugin():
    manifest_path = PSTACK / ".devin-plugin" / "plugin.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))

    assert manifest["name"] == "pstack"
    assert manifest["version"]
    assert manifest["license"] == "MIT"
    assert manifest.get("skills", "skills") == "skills"
    assert (PSTACK / "LICENSE").read_text(encoding="utf-8").startswith("MIT License")
    assert SKILLS.is_dir()
    assert (PSTACK / "agents" / "poteto-agent.md").is_file()


def test_every_pstack_skill_uses_documented_devin_frontmatter():
    skill_files = sorted(SKILLS.glob("*/SKILL.md"))
    assert len(skill_files) >= 30

    for skill_file in skill_files:
        keys = frontmatter_keys(skill_file)
        assert "name" in keys, f"{skill_file} missing name"
        assert "description" in keys, f"{skill_file} missing description"
        unknown = keys - ALLOWED_SKILL_FRONTMATTER
        assert not unknown, f"{skill_file} uses unsupported frontmatter: {sorted(unknown)}"
        assert "disable-model-invocation" not in skill_file.read_text(encoding="utf-8")


def test_devin_runtime_translation_is_bundled_and_complete():
    runtime = (PSTACK / "references" / "devin-runtime.md").read_text(encoding="utf-8")

    for required in (
        "run_subagent",
        "pstack:poteto-agent",
        "subagent_general",
        "subagent_explore",
        "is_background",
        "pstack-fast",
        "pstack-deep",
        "pstack-panel-a",
        r"%APPDATA%\devin\cli\transcripts",
        "working_directory",
        "gh pr checks --watch",
    ):
        assert required in runtime


def test_principles_have_one_canonical_skill_copy():
    principle_dirs = sorted(SKILLS.glob("principle-*/SKILL.md"))
    assert len(principle_dirs) >= 24
    for required in (
        "principle-attack-the-premise",
        "principle-model-the-domain",
        "principle-explain-the-number",
        "principle-test-behavior-not-implementation",
    ):
        assert (SKILLS / required / "SKILL.md").is_file()

    assert not (SKILLS / "poteto-mode" / "principles").exists()
    harness = (SKILLS / "poteto-mode" / "references" / "devin-harness.md").read_text(encoding="utf-8")
    assert "../principle-prove-it-works/SKILL.md" in harness


def test_routed_reference_files_are_not_accidentally_installed_as_duplicate_skills():
    routed_files = sorted((SKILLS / "poteto-mode" / "routed").glob("*/SKILL.md"))
    assert len(routed_files) >= 10
    for routed in routed_files:
        assert not routed.read_text(encoding="utf-8").startswith("---" + "\n"), (
            f"{routed} is an internal reference and must not carry installable skill frontmatter"
        )


def test_operational_content_has_no_cursor_only_mechanisms():
    forbidden = (
        "disable-model-invocation",
        "subagent_type",
        "run_in_background",
        "AskQuestion",
        "agent-transcripts",
        "~/.cursor",
        ".cursor/skills",
        ".cursor/rules",
        "composer-2.5",
        "gpt-5.5-high",
        "claude-opus-4-8",
        "cursor-team-kit",
        "control-cli",
        "control-ui",
    )
    allowed_translation_docs = {
        PSTACK / "references" / "devin-runtime.md",
        SKILLS / "poteto-mode" / "references" / "devin-harness.md",
    }
    candidates = list(SKILLS.rglob("*.md")) + list((PSTACK / "agents").glob("*.md"))
    for path in candidates:
        if path in allowed_translation_docs:
            continue
        text = path.read_text(encoding="utf-8")
        for term in forbidden:
            assert term.lower() not in text.lower(), f"{path} still contains {term}"


def test_user_invocable_examples_use_the_pstack_namespace():
    expected = {
        "architect": "/pstack:architect",
        "arena": "/pstack:arena",
        "figure-it-out": "/pstack:figure-it-out",
        "poteto-mode": "/pstack:poteto-mode",
        "reflect": "/pstack:reflect",
        "setup-pstack": "/pstack:setup-pstack",
        "show-me-your-work": "/pstack:show-me-your-work",
    }
    for skill, invocation in expected.items():
        text = (SKILLS / skill / "SKILL.md").read_text(encoding="utf-8")
        assert invocation in text


def test_setup_pstack_defaults_are_cost_conscious_and_exact():
    text = (SKILLS / "setup-pstack" / "SKILL.md").read_text(encoding="utf-8")
    for required in (
        "| `pstack-fast` | fast implementation and mechanical edits | `swe` |",
        "| `pstack-deep` | deep design, judgment, synthesis, and review | `gpt-6-luna` |",
        "| `pstack-panel-a` | independent review panel seat 1 | `swe` |",
        "| `pstack-panel-b` | independent review panel seat 2 | `gpt-6-luna` |",
        "| `pstack-panel-c` | independent review panel seat 3 | `claude-haiku-5.5` |",
    ):
        assert required in text


def test_readmes_document_pstack_as_a_plugin_subfolder():
    expected_install = "devin plugins install markbentzjr/skills#skills/pstack"
    expected_local = "devin plugins install --local ./skills/pstack"

    for readme in (ROOT / "README.md", PSTACK / "README.md"):
        text = readme.read_text(encoding="utf-8")
        assert expected_install in text
        assert expected_local in text

    root_readme = (ROOT / "README.md").read_text(encoding="utf-8")
    assert "skills/poteto-mode" not in root_readme
