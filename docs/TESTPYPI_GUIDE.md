# TestPyPI & Trusted Publishing Preparation Guide (`1.5.0rc1`)

This runbook documents namespace status, GitHub OIDC Trusted Publishing setup, manual dispatch preparation, and post-upload clean-room installation verification for `robotdiff==1.5.0rc1`.

> **Gate:** Do **not** upload packages to TestPyPI or PyPI, create release tags, or publish GitHub releases without explicit owner authorization.

---

## 1. Namespace & Version Availability Check (2026-12-30)

Live unauthenticated metadata queries run during Phase 4:

- `https://pypi.org/pypi/robotdiff/json` -> **`HTTP 404 (Not Found)`**
- `https://test.pypi.org/pypi/robotdiff/json` -> **`HTTP 404 (Not Found)`**

**Interpretation:** Neither PyPI nor TestPyPI currently holds a registered `robotdiff` project or `1.5.0rc1` release. First publication establishes namespace ownership.

---

## 2. Trusted Publishing Setup (OIDC Pending Publishers)

[`.github/workflows/release.yml`](../.github/workflows/release.yml) uses `pypa/gh-action-pypi-publish@release/v1` with `id-token: write` (zero long-lived API tokens stored in repository secrets):

1. **TestPyPI Pending Publisher (`https://test.pypi.org/manage/account/publishing/`):**
   - **PyPI Project Name:** `robotdiff`
   - **Owner:** `paneendrakumar0`
   - **Repository:** `robotdiff`
   - **Workflow name:** `release.yml`
   - **Environment name:** `testpypi`
   - **GitHub Environment Protection:** Create environment `testpypi` in `Settings -> Environments` with optional required reviewers.
2. **Production PyPI Pending Publisher (`https://pypi.org/manage/account/publishing/`):**
   - **PyPI Project Name:** `robotdiff`
   - **Owner:** `paneendrakumar0`
   - **Repository:** `robotdiff`
   - **Workflow name:** `release.yml`
   - **Environment name:** `pypi`
   - **GitHub Environment Protection:** Create environment `pypi` with required reviewer approval before production publishing.

---

## 3. Authorized Publication Commands (`1.5.0rc1`)

### Option A — GitHub Actions OIDC Trusted Publishing (Recommended)

Once PR #5 is merged (after explicit approval) and the `testpypi` pending publisher exists:

```bash
# Publish release candidate 1.5.0rc1 to TestPyPI via manual workflow dispatch
gh workflow run release.yml --ref main -f target=testpypi
```

### Option B — Scoped Local API Token Fallback (Manual)

```bash
rm -rf dist/
uv build
uv tool run twine check dist/*
sha256sum dist/*
# Supply TWINE_USERNAME=__token__ and scoped TestPyPI token via protected env prompt
uv tool run twine upload --repository testpypi dist/*
```

---

## 4. Post-Upload Clean Verification from TestPyPI

Run strictly **after** authorized upload succeeds in an isolated virtual environment without source checkout access:

```bash
uv venv --python 3.11 /tmp/robotdiff-testpypi-check
uv pip install --python /tmp/robotdiff-testpypi-check/bin/python \
  --index-url https://test.pypi.org/simple/ \
  --extra-index-url https://pypi.org/simple/ \
  --index-strategy unsafe-best-match \
  "robotdiff==1.5.0rc1"

env -C /tmp /tmp/robotdiff-testpypi-check/bin/robotdiff --version
env -C /tmp /tmp/robotdiff-testpypi-check/bin/robotdiff models list --limit 5
env -C /tmp /tmp/robotdiff-testpypi-check/bin/robotdiff models search panda --redistribution-only --json
env -C /tmp /tmp/robotdiff-testpypi-check/bin/robotdiff-mcp <<'EOF'
{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2025-03-26","capabilities":{},"clientInfo":{"name":"testpypi","version":"1.0"}}}
EOF
rm -rf /tmp/robotdiff-testpypi-check
```
