#!/usr/bin/env python3
"""Check the publication tree without importing project dependencies.

Run against the clean release before installing dependencies or generating logs.
The manifest is an integrity/selection check, not a cryptographic signature.
"""
import ast
import hashlib
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[1]
PATTERNS = {
    "private-key": re.compile(rb"-----BEGIN (?:RSA |EC |OPENSSH |DSA )?PRIVATE KEY-----"),
    "aws-access-key": re.compile(rb"\b(?:AKIA|ASIA)[A-Z0-9]{16}\b"),
    "github-token": re.compile(rb"\b(?:gh[pousr]_[A-Za-z0-9]{30,}|github_pat_[A-Za-z0-9_]{40,})\b"),
    "slack-token": re.compile(rb"\bxox[baprs]-[A-Za-z0-9-]{20,}\b"),
    "openai-token": re.compile(rb"\bsk-(?:proj-|svcacct-)?[A-Za-z0-9_-]{32,}\b"),
    "google-api-key": re.compile(rb"\bAIza[A-Za-z0-9_-]{35}\b"),
    "credential-url": re.compile(rb"https?://[^\s/:@]+:[^\s/@]+@"),
    "secret-assignment": re.compile(
        rb"(?i)\b(?:password|passwd|api_key|client_secret|access_token|secret_key)\s*[:=]\s*[\"'][^\"'\r\n]{8,}[\"']"
    ),
    "personal-home-path": re.compile(rb"/(?:home|Users)/[A-Za-z0-9_.-]+/"),
    "windows-home-path": re.compile(rb"[A-Za-z]:\\(?:Users|Documents and Settings)\\[^\\\r\n]+\\"),
}
DENIED_PARTS = {
    ".git", ".aws", ".ssh", ".codex", ".agents", ".venv", "venv",
    "__pycache__", ".idea", ".vscode", "CARLA", "leaderboard", "scenario_runner",
    "third_party", "c_generated_code",
}
DENIED_SUFFIXES = {".pem", ".key", ".p12", ".pfx", ".pyc", ".so", ".o", ".a", ".zip", ".gz", ".asv", ".pkl", ".pickle"}


def inspect_bytes(data):
    """Return rule names only; never expose matching credential values."""
    return [name for name, pattern in PATTERNS.items() if pattern.search(data)]


def main():
    errors = []
    expected = {}
    manifest = ROOT / "MANIFEST.sha256"
    if not manifest.is_file():
        print("FAIL: MANIFEST.sha256 is missing", file=sys.stderr)
        return 1
    for line in manifest.read_text(encoding="utf-8").splitlines():
        digest, name = line.split("  ", 1)
        path = Path(name)
        if (not re.fullmatch(r"[0-9a-f]{64}", digest) or path.is_absolute()
                or ".." in path.parts or name in expected):
            errors.append("Malformed or duplicate manifest entry")
            continue
        expected[name] = digest
    actual = set()
    for path in sorted(ROOT.rglob("*")):
        rel = path.relative_to(ROOT)
        name = rel.as_posix()
        if path.is_symlink():
            errors.append(f"Symlink: {name}")
            continue
        if any(part in DENIED_PARTS for part in rel.parts):
            errors.append(f"Excluded local content: {name}")
        if not path.is_file():
            continue
        if name == "MANIFEST.sha256":
            continue
        actual.add(name)
        if path.suffix.lower() in DENIED_SUFFIXES or path.name.startswith(".env"):
            errors.append(f"Excluded file type: {name}")
        if path.stat().st_size >= 50 * 1024 * 1024:
            errors.append(f"File is too large for this release: {name}")
        data = path.read_bytes()
        if expected.get(name) != hashlib.sha256(data).hexdigest():
            errors.append(f"Unlisted or modified file: {name}")
        # NPY files are binary numeric inputs, checked separately during release validation.
        if path.suffix != ".npy":
            for rule in inspect_bytes(data):
                errors.append(f"Sensitive-content pattern ({rule}): {name}")
        if path.suffix == ".py":
            try:
                ast.parse(data.decode("utf-8"), filename=name)
            except (SyntaxError, UnicodeError) as exc:
                errors.append(f"Invalid Python: {name}: {exc}")
    errors.extend(f"Missing file: {name}" for name in sorted(set(expected) - actual))
    if errors:
        print("\n".join("FAIL: " + item for item in errors), file=sys.stderr)
        return 1
    print(f"PASS: {len(actual)} files; manifest, hashes, Python syntax, file types, and credential/path patterns")
    print("Pattern scanning cannot detect every possible secret. Publish with a fresh Git history.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
