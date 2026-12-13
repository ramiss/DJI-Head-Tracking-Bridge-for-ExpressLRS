"""
Publish a new HT-Bridge release.

Run via the PlatformIO tasks (they share this script):

  * publish_release     stable release, tag vMAJOR.MINOR.PATCH.
  * publish_prerelease  beta / RC, tag vMAJOR.MINOR.PATCH-suffix (e.g. v0.2.0-beta.1).
                        CI ticks GitHub's "Pre-release" box, which keeps it out of
                        /releases/latest; the flasher lists it only when
                        "Include pre-releases" is ticked.

Steps:
  1. The working tree must be clean (the release is built from the tagged commit).
  2. An `origin` GitHub remote must exist.
  3. The branch must be on origin; offers to push it if it isn't (or is behind).
  4. Suggests the next version, asks for it and a one-line tag message.
  5. Creates an annotated tag and pushes it.

Then .github/workflows/release.yml builds every board and the flasher .exe and
publishes the GitHub Release with the firmware, flash-manifest.json and
HT-Bridge-Flasher.exe attached.

Mode: --prerelease on the command line, or RELEASE_PRERELEASE=1.

Non-interactive use:
    set RELEASE_VERSION=v1.0.0
    set RELEASE_NOTES=First release
    set RELEASE_YES=1
    pio run -t publish_release
"""

import os
import re
import subprocess
import sys
from pathlib import Path

# PlatformIO runs this with stdout on a pipe, which Python block-buffers: prompts
# would appear before the lines that explain them. Force line buffering.
try:
    sys.stdout.reconfigure(line_buffering=True)
    sys.stderr.reconfigure(line_buffering=True)
except (AttributeError, ValueError):
    pass

REPO_ROOT = Path(__file__).resolve().parent.parent

# CI's tag filter is v*.*.*; a `-` after the triple marks a pre-release.
STABLE_TAG_RE = re.compile(r"^v\d+\.\d+\.\d+$")
PRERELEASE_TAG_RE = re.compile(r"^v\d+\.\d+\.\d+-[A-Za-z0-9][A-Za-z0-9.\-]*$")


def _is_prerelease_mode():
    if "--prerelease" in sys.argv:
        return True
    return os.environ.get("RELEASE_PRERELEASE", "").strip().lower() in ("1", "true", "yes", "y")


def _run(cmd, check=True, **kwargs):
    """Run a command in the repo root and return trimmed stdout."""
    result = subprocess.run(cmd, cwd=str(REPO_ROOT), capture_output=True, text=True,
                            check=check, **kwargs)
    return result.stdout.strip()


def _fail(msg, code=1):
    print(f"\n[ERROR] {msg}", file=sys.stderr)
    sys.exit(code)


def _ask(prompt):
    # Prompt as a whole line, answer on the next: some task runners hold back a
    # partial line, leaving the cursor with no visible question.
    print(prompt, flush=True)
    sys.stdout.write("> ")
    sys.stdout.flush()
    try:
        return input().strip()
    except (EOFError, KeyboardInterrupt):
        print("\n[ABORTED] No input received.")
        sys.exit(1)


def _confirm(prompt, default_no=True):
    if os.environ.get("RELEASE_YES", "").strip().lower() in ("1", "true", "yes", "y"):
        print(f"{prompt} [yes: RELEASE_YES]")
        return True
    ans = _ask(f"{prompt} {'[y/N]' if default_no else '[Y/n]'}").lower()
    if not ans:
        return not default_no
    return ans in ("y", "yes")


def _assert_clean_tree():
    # Generated files are gitignored, so they never show up here.
    # rstrip only: the first column of the first line may be a space.
    porcelain = subprocess.run(["git", "status", "--porcelain"], cwd=str(REPO_ROOT),
                               capture_output=True, text=True, check=True).stdout.rstrip()
    if not porcelain:
        return
    print("\n[ERROR] Working tree has uncommitted changes:\n")
    for line in porcelain.splitlines():
        print(f"  {line}")
    print(
        "\nThe release is built from the tagged commit, so it would not contain\n"
        "these changes. Commit, stash or discard them before publishing."
    )
    sys.exit(1)


def _assert_remote():
    try:
        url = _run(["git", "remote", "get-url", "origin"])
    except subprocess.CalledProcessError:
        _fail("No `origin` git remote configured. Add one with: git remote add origin <url>")
    if "github.com" not in url:
        print(f"\n[WARN] origin is '{url}', which doesn't look like GitHub.")
        print("       The release workflow needs a GitHub remote.")
        if not _confirm("Continue anyway?"):
            sys.exit(1)
    return url


def _ensure_branch_pushed(branch):
    """The tag's commit should be on origin's branch, so the release matches
    what's on GitHub. Offers to push (this also covers the very first push)."""
    try:
        subprocess.run(["git", "fetch", "origin", branch], cwd=str(REPO_ROOT),
                       capture_output=True, text=True, timeout=60)
    except (subprocess.TimeoutExpired, FileNotFoundError):
        print("[WARN] Could not fetch from origin; continuing with the local view.")
    remote_ref = f"refs/remotes/origin/{branch}"
    on_remote = subprocess.run(
        ["git", "merge-base", "--is-ancestor", "HEAD", remote_ref],
        cwd=str(REPO_ROOT), capture_output=True,
    ).returncode == 0
    if on_remote:
        return
    exists = subprocess.run(["git", "rev-parse", "--verify", "-q", remote_ref],
                            cwd=str(REPO_ROOT), capture_output=True).returncode == 0
    what = "is behind your local branch" if exists else "does not exist yet"
    print(f"\n[INFO] origin/{branch} {what}.")
    if not _confirm(f"Push '{branch}' to origin now?", default_no=False):
        _fail(f"Push '{branch}' first (git push -u origin {branch}), then publish.")
    if subprocess.run(["git", "push", "-u", "origin", branch], cwd=str(REPO_ROOT)).returncode != 0:
        _fail(f"git push origin {branch} failed (see above). Resolve it and run this again.")


def _latest_tag():
    try:
        return _run(["git", "describe", "--tags", "--abbrev=0", "--match=v*.*.*"])
    except subprocess.CalledProcessError:
        return None


def _suggest_next_version(current, prerelease=False):
    """Stable:     v1.4.1 -> v1.4.2;  v1.4.2-beta.3 -> v1.4.2;  none -> v1.0.0
    Pre-release:  v1.4.1 -> v1.4.2-beta.1;  v1.4.2-beta.3 -> v1.4.2-beta.4;
                  none -> v1.0.0-beta.1"""
    if not current:
        return "v1.0.0-beta.1" if prerelease else "v1.0.0"
    base = current.split("-", 1)[0]
    suffix = current[len(base) + 1:] if "-" in current else ""
    m = re.match(r"^v(\d+)\.(\d+)\.(\d+)$", base)
    if not m:
        return "v1.0.0-beta.1" if prerelease else "v1.0.0"
    maj, mn, pat = (int(g) for g in m.groups())
    cycle = re.match(r"^(beta|rc|alpha|pre)\.(\d+)$", suffix) if suffix else None
    if prerelease:
        if cycle:
            return f"v{maj}.{mn}.{pat}-{cycle.group(1)}.{int(cycle.group(2)) + 1}"
        return f"v{maj}.{mn}.{pat + 1}-beta.1"
    if cycle:
        return f"v{maj}.{mn}.{pat}"
    return f"v{maj}.{mn}.{pat + 1}"


def _assert_tag_unused(tag):
    if subprocess.run(["git", "rev-parse", "--verify", "-q", f"refs/tags/{tag}"],
                      cwd=str(REPO_ROOT), capture_output=True).returncode == 0:
        _fail(f"Tag {tag} already exists locally. Pick another version, or delete it: git tag -d {tag}")
    try:
        result = subprocess.run(["git", "ls-remote", "--tags", "origin", tag], cwd=str(REPO_ROOT),
                                capture_output=True, text=True, timeout=15)
        if result.returncode == 0 and result.stdout.strip():
            _fail(
                f"Tag {tag} already exists on origin. Pick another version. To replace it:\n"
                f"  git push origin :refs/tags/{tag}\n"
                f"  (then delete the GitHub Release by hand)"
            )
    except (subprocess.TimeoutExpired, FileNotFoundError):
        print("[WARN] Could not reach origin to check the tag; the push will catch a clash.")


def _owner_repo(remote_url):
    m = re.search(r"github\.com[:/]([^/]+)/([^/]+?)(?:\.git)?/?$", remote_url)
    return (m.group(1), m.group(2)) if m else (None, None)


def main():
    prerelease = _is_prerelease_mode()
    mode_label = "Pre-release" if prerelease else "Release"
    print(f"\n=== HT-Bridge {mode_label} Publisher ===\n")
    if prerelease:
        print("Pre-release mode: the tag gets a -beta.N suffix and the GitHub Release is")
        print("flagged Pre-release (kept out of /releases/latest).\n")

    print("[1/7] Working tree clean?")
    _assert_clean_tree()
    print("      OK.")

    print("[2/7] Origin remote configured?")
    remote_url = _assert_remote()
    print(f"      {remote_url}")

    branch = _run(["git", "branch", "--show-current"])
    if not branch:
        _fail("HEAD is detached. Check out a branch first (git switch main).")
    if branch not in ("main", "master"):
        print(f"\n[WARN] You are on branch '{branch}', not main.")
        if not _confirm("Tag this branch and publish?"):
            sys.exit(1)

    print(f"[3/7] '{branch}' pushed to origin?")
    _ensure_branch_pushed(branch)
    print("      OK.")

    latest = _latest_tag()
    suggested = _suggest_next_version(latest, prerelease=prerelease)
    print(f"[4/7] Latest tag: {latest or '(none)'}")
    print(f"      Suggested:  {suggested}")
    version = os.environ.get("RELEASE_VERSION", "").strip()
    if version:
        print(f"      Using RELEASE_VERSION={version}")
    else:
        print()
        version = _ask(f"Version to publish [{suggested}]:") or suggested
    if version[:1].isdigit():
        version = "v" + version

    if prerelease:
        if not PRERELEASE_TAG_RE.match(version):
            _fail(
                f"Invalid pre-release version '{version}'.\n"
                "Use vMAJOR.MINOR.PATCH-suffix (e.g. v1.0.1-beta.1). The `-` after the\n"
                "version is what tells CI to flag the release as a Pre-release."
            )
    elif not STABLE_TAG_RE.match(version):
        if "-" in version:
            _fail(f"'{version}' looks like a pre-release tag. Use the publish_prerelease task for it.")
        _fail(f"Invalid version '{version}'. Use vMAJOR.MINOR.PATCH (e.g. v1.2.0); CI only builds v*.*.* tags.")

    print(f"[5/7] Checking {version} is unused...")
    _assert_tag_unused(version)
    print("      OK.")

    notes = os.environ.get("RELEASE_NOTES", "").strip()
    if not notes:
        print()
        print("One-line tag message (Enter = the version). GitHub also generates release")
        print("notes from the commits since the previous tag.")
        notes = _ask("Message:") or version

    print()
    print("=" * 60)
    print(f"  Mode:    {mode_label}{' (GitHub Pre-release flag will be set)' if prerelease else ''}")
    print(f"  Branch:  {branch}")
    print(f"  Tag:     {version}")
    print(f"  Message: {notes}")
    print(f"  Remote:  {remote_url}")
    print("=" * 60)
    print()
    if not _confirm("Proceed?"):
        print("Aborted.")
        sys.exit(0)

    print(f"\n[6/7] Creating annotated tag {version}...")
    _run(["git", "tag", "-a", version, "-m", notes])
    print("      Done.")

    print(f"[7/7] Pushing {version} to origin...")
    if subprocess.run(["git", "push", "origin", version], cwd=str(REPO_ROOT)).returncode != 0:
        print("\n[ERROR] Push failed. Removing the local tag so you can retry cleanly.")
        subprocess.run(["git", "tag", "-d", version], cwd=str(REPO_ROOT), capture_output=True)
        sys.exit(1)

    print()
    print("=" * 60)
    print("  SUCCESS")
    print("=" * 60)
    print(f"  Tag {version} pushed. GitHub Actions is now building.")
    owner, repo = _owner_repo(remote_url)
    if owner and repo:
        print()
        print("  Watch the build:")
        print(f"    https://github.com/{owner}/{repo}/actions")
        print()
        print("  When it's green (~10 min: four boards + the flasher .exe), the release is at:")
        print(f"    https://github.com/{owner}/{repo}/releases/tag/{version}")
    print()
    print("  The HT-Bridge Flasher lists it under 'Download from GitHub'.")
    print()


if __name__ == "__main__":
    main()
