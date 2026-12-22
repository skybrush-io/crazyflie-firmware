#!/usr/bin/env python3
"""Builds release ZIPs of the Skybrush firmware variants.

For each variant in app/conf, the script compiles the firmware, takes the
official Crazyflie firmware ZIP of the matching platform from GitHub, swaps
our STM32 image into it, removes the files we do not need and writes a new
ZIP that cfclient can flash.

Only the Python standard library is used. Python 3.11 or later is needed
for tomllib.
"""

from __future__ import annotations

import fnmatch
import hashlib
import json
import os
import re
import ssl
import subprocess
import sys
import tomllib
import urllib.error
import urllib.request
import zipfile
from argparse import ArgumentParser
from dataclasses import dataclass
from datetime import date
from io import StringIO
from pathlib import Path
from typing import Any

SCRIPT_DIR = Path(__file__).resolve().parent
APP_ROOT = SCRIPT_DIR.parents[1]
REPO_ROOT = APP_ROOT.parent

sys.path.insert(0, str(SCRIPT_DIR))
from resolve_includes import resolve_file  # noqa: E402

MANIFEST_NAME = "manifest.json"
SUPPORTED_MANIFEST_VERSION = 2
PLATFORM_RE = re.compile(r"^CONFIG_PLATFORM_(\w+)\s*=\s*y\s*$", re.MULTILINE)
UPSTREAM_TAG_PATTERN = "[0-9][0-9][0-9][0-9].[0-9][0-9]"


class ReleaseError(RuntimeError):
    pass


@dataclass
class Variant:
    name: str
    platform: str


def log(message: str) -> None:
    print(message, flush=True)


def warn(message: str) -> None:
    print(f"WARNING: {message}", file=sys.stderr, flush=True)


# --------------------------------------------------------------------------
# Configuration and variants
# --------------------------------------------------------------------------


def load_config(path: Path) -> dict[str, Any]:
    with path.open("rb") as fp:
        config = tomllib.load(fp)

    for section, key in [
        ("upstream", "repository"),
        ("upstream", "release"),
        ("upstream", "asset"),
        ("output", "dir"),
        ("output", "name"),
        ("output", "stm32_name"),
    ]:
        if key not in config.get(section, {}):
            raise ReleaseError(f"missing '{key}' in section [{section}] of {path}")

    package = config.setdefault("package", {})
    package.setdefault("remove", [])
    package.setdefault("remove_targets", [])
    package.setdefault("replace", [])
    config.setdefault("variants", {}).setdefault("include", [])
    return config


def resolve_variant_config(name: str) -> str:
    path = APP_ROOT / "conf" / f"{name}.cfg"
    if not path.is_file():
        raise ReleaseError(f"no such variant: {name} ({path} does not exist)")
    buf = StringIO()
    resolve_file(path, include_path=[REPO_ROOT / "configs"], write=buf.write)
    return buf.getvalue()


def find_variants(names: list[str]) -> list[Variant]:
    if not names:
        names = sorted(p.stem for p in (APP_ROOT / "conf").glob("*.cfg"))
    if not names:
        raise ReleaseError("no variants found in app/conf")

    variants = []
    for name in names:
        # The compile script uses the first CONFIG_PLATFORM_* line as the
        # base board. The same rule applies here.
        match = PLATFORM_RE.search(resolve_variant_config(name))
        if not match:
            raise ReleaseError(f"variant {name} does not set any CONFIG_PLATFORM_... option")
        variants.append(Variant(name=name, platform=match.group(1).lower()))
    return variants


# --------------------------------------------------------------------------
# Git checks
# --------------------------------------------------------------------------


def git(*args: str) -> str | None:
    result = subprocess.run(
        ["git", *args], cwd=REPO_ROOT, capture_output=True, text=True
    )
    return result.stdout.strip() if result.returncode == 0 else None


def check_working_tree() -> None:
    if git("status", "--porcelain", "--untracked-files=no"):
        warn("the working tree has uncommitted changes; this release cannot be reproduced from a commit")
    if git("describe", "--tags", "--exact-match", "HEAD") is None:
        warn("HEAD is not tagged")


def upstream_base_tag() -> str | None:
    """Returns the latest upstream release tag (e.g. 2026.08) merged into HEAD."""
    return git("describe", "--tags", "--abbrev=0", "--match", UPSTREAM_TAG_PATTERN, "HEAD")


# --------------------------------------------------------------------------
# Downloads
# --------------------------------------------------------------------------


# CA bundles of common operating systems. Python builds from python.org on
# macOS ship without a CA bundle until "Install Certificates.command" is run,
# and these files serve as a fallback for them.
SYSTEM_CA_BUNDLES = ["/etc/ssl/cert.pem", "/etc/ssl/certs/ca-certificates.crt"]


def ssl_context() -> ssl.SSLContext:
    context = ssl.create_default_context()
    paths = ssl.get_default_verify_paths()
    has_env_override = os.environ.get(paths.openssl_cafile_env) or os.environ.get(paths.openssl_capath_env)
    if not has_env_override and not Path(paths.openssl_cafile).is_file():
        for bundle in SYSTEM_CA_BUNDLES:
            if Path(bundle).is_file():
                context.load_verify_locations(cafile=bundle)
                break
    return context


def http_get(url: str, accept: str) -> bytes:
    headers = {"Accept": accept, "User-Agent": "firmware-release-script"}
    token = os.environ.get("GITHUB_TOKEN")
    if token:
        headers["Authorization"] = f"Bearer {token}"
    request = urllib.request.Request(url, headers=headers)
    with urllib.request.urlopen(request, timeout=60, context=ssl_context()) as response:
        return response.read()


def fetch_release_assets(repository: str, release: str) -> dict[str, dict[str, Any]]:
    url = f"https://api.github.com/repos/{repository}/releases/tags/{release}"
    log(f"Querying release {release} of {repository}...")
    try:
        data = json.loads(http_get(url, "application/vnd.github+json"))
    except urllib.error.HTTPError as ex:
        if ex.code == 404:
            raise ReleaseError(f"no release tagged {release} in {repository}") from None
        raise
    return {asset["name"]: asset for asset in data.get("assets", [])}


def sha256_of(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as fp:
        for chunk in iter(lambda: fp.read(1 << 16), b""):
            digest.update(chunk)
    return digest.hexdigest()


def download_upstream_zip(
    platform: str, config: dict[str, Any], assets: dict[str, dict[str, Any]], cache_dir: Path
) -> Path:
    upstream = config["upstream"]
    name = upstream["asset"].format(platform=platform, release=upstream["release"])
    asset = assets.get(name)
    if asset is None:
        raise ReleaseError(f"release {upstream['release']} has no asset named {name}")

    # GitHub reports digests as "sha256:<hex>". Older assets may have none.
    expected = None
    digest = asset.get("digest") or ""
    if digest.startswith("sha256:"):
        expected = digest.removeprefix("sha256:")
    else:
        warn(f"GitHub reports no SHA-256 digest for {name}; skipping verification")

    path = cache_dir / name
    if path.is_file() and (expected is None or sha256_of(path) == expected):
        log(f"Using cached {name}")
        return path

    log(f"Downloading {name}...")
    cache_dir.mkdir(parents=True, exist_ok=True)
    tmp_path = path.with_suffix(".part")
    tmp_path.write_bytes(http_get(asset["browser_download_url"], "application/octet-stream"))
    if expected is not None and sha256_of(tmp_path) != expected:
        tmp_path.unlink()
        raise ReleaseError(f"SHA-256 digest mismatch for {name}")
    tmp_path.replace(path)
    return path


# --------------------------------------------------------------------------
# Building
# --------------------------------------------------------------------------


def build_variant(variant: Variant) -> Path:
    log(f"Compiling variant {variant.name}...")
    subprocess.run([str(APP_ROOT / "compile"), variant.name], cwd=APP_ROOT, check=True)
    return find_built_image(variant)


def find_built_image(variant: Variant) -> Path:
    path = APP_ROOT / f"skybrush-{variant.name}.bin"
    if not path.is_file():
        raise ReleaseError(f"compiled firmware not found: {path}")
    return path


# --------------------------------------------------------------------------
# Repackaging
# --------------------------------------------------------------------------


def targets_of(entry: dict[str, Any]) -> list[str]:
    target = entry.get("target", [])
    return [target] if isinstance(target, str) else list(target)


def should_remove(name: str, entry: dict[str, Any], package: dict[str, Any]) -> bool:
    if any(fnmatch.fnmatchcase(name, pattern) for pattern in package["remove"]):
        return True
    return any(
        fnmatch.fnmatchcase(target, pattern)
        for target in targets_of(entry)
        for pattern in package["remove_targets"]
    )


def find_single_entry(
    files: dict[str, dict[str, Any]], target: str, type: str | None = None
) -> str:
    matches = [
        name
        for name, entry in files.items()
        if target in targets_of(entry) and (type is None or entry.get("type") == type)
    ]
    what = f"target '{target}'" + (f" and type '{type}'" if type else "")
    if len(matches) != 1:
        raise ReleaseError(f"expected exactly one manifest entry with {what}, found {len(matches)}")
    return matches[0]


def repackage(
    variant: Variant,
    upstream_zip: Path,
    stm32_image: Path,
    output_zip: Path,
    config: dict[str, Any],
    version: str,
) -> None:
    package = config["package"]
    placeholders = {"platform": variant.platform, "variant": variant.name, "version": version}

    with zipfile.ZipFile(upstream_zip) as zin:
        manifest = json.loads(zin.read(MANIFEST_NAME))
        if manifest.get("version") != SUPPORTED_MANIFEST_VERSION:
            raise ReleaseError(
                f"{upstream_zip.name}: unsupported manifest version {manifest.get('version')}"
            )
        if manifest.get("fw_platform") != variant.platform:
            raise ReleaseError(
                f"{upstream_zip.name} is for platform {manifest.get('fw_platform')}, "
                f"variant {variant.name} is for {variant.platform}"
            )

        files: dict[str, dict[str, Any]] = manifest["files"]
        stm32_old_name = find_single_entry(files, "stm32")
        stm32_new_name = config["output"]["stm32_name"].format(**placeholders)

        # Maps names of upstream files to the local files that replace them
        replacements: dict[str, Path] = {}
        for rule in package["replace"]:
            name = find_single_entry(files, rule["target"], rule.get("type"))
            if name == stm32_old_name:
                raise ReleaseError("[[package.replace]] cannot replace the STM32 image; it is always our build")
            if should_remove(name, files[name], package):
                raise ReleaseError(f"[[package.replace]] matches {name}, which is also set to be removed")
            path = Path(rule["file"].format(**placeholders))
            path = path if path.is_absolute() else APP_ROOT / path
            if not path.is_file():
                raise ReleaseError(f"replacement file not found: {path}")
            replacements[name] = path

        new_files: dict[str, dict[str, Any]] = {}
        for name, entry in files.items():
            if name == stm32_old_name:
                new_files[stm32_new_name] = {**entry, "release": version}
            elif should_remove(name, entry, package):
                log(f"  removing {name}")
            else:
                new_files[name] = entry
        manifest["files"] = new_files

        output_zip.parent.mkdir(parents=True, exist_ok=True)
        tmp_zip = output_zip.with_suffix(".part")
        with zipfile.ZipFile(tmp_zip, "w", compression=zipfile.ZIP_STORED) as zout:
            for info in zin.infolist():
                name = info.filename
                if name == MANIFEST_NAME:
                    data = json.dumps(manifest).encode("utf-8")
                elif name == stm32_old_name:
                    log(f"  replacing {name} with {stm32_image.name} as {stm32_new_name}")
                    info.filename = stm32_new_name
                    data = stm32_image.read_bytes()
                elif name in replacements:
                    log(f"  replacing {name} with {replacements[name]}")
                    data = replacements[name].read_bytes()
                elif name in new_files:
                    data = zin.read(info)
                else:
                    if name not in files:
                        warn(f"{upstream_zip.name}: dropping {name}, it is not in the manifest")
                    continue
                info.compress_type = zipfile.ZIP_STORED
                zout.writestr(info, data)

    verify_package(tmp_zip, variant)
    tmp_zip.replace(output_zip)


def verify_package(path: Path, variant: Variant) -> None:
    with zipfile.ZipFile(path) as z:
        if z.testzip() is not None:
            raise ReleaseError(f"{path}: corrupt archive")
        manifest = json.loads(z.read(MANIFEST_NAME))
        names = set(z.namelist()) - {MANIFEST_NAME}
        listed = set(manifest["files"])
        if names != listed:
            raise ReleaseError(
                f"{path}: archive and manifest disagree; "
                f"not in manifest: {sorted(names - listed)}, missing: {sorted(listed - names)}"
            )
        find_single_entry(manifest["files"], "stm32")
        if manifest.get("fw_platform") != variant.platform:
            raise ReleaseError(f"{path}: wrong fw_platform in manifest")


def output_path(config: dict[str, Any], variant: Variant, version: str) -> Path:
    """Returns the path of the generated ZIP of a variant."""
    placeholders = {
        "platform": variant.platform,
        "release": config["upstream"]["release"],
        "variant": variant.name,
        "version": version,
    }
    output = config["output"]
    try:
        return APP_ROOT / output["dir"].format(**placeholders) / output["name"].format(**placeholders)
    except (KeyError, IndexError) as ex:
        raise ReleaseError(f"unknown placeholder in [output] section: {ex}") from None


# --------------------------------------------------------------------------
# Main
# --------------------------------------------------------------------------


def main() -> int:
    parser = ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "-c", "--config", type=Path, default=SCRIPT_DIR / "release.toml",
        help="configuration file (default: %(default)s)",
    )
    parser.add_argument(
        "--version", default=date.today().strftime("%Y%m%d"),
        help="version number of the release (default: today's date, %(default)s)",
    )
    parser.add_argument(
        "-v", "--variant", action="append", dest="variants", metavar="NAME",
        help="build only this variant; may be repeated (default: from the config file)",
    )
    parser.add_argument(
        "--no-build", action="store_true",
        help="package the existing app/skybrush-<variant>.bin files without compiling",
    )
    parser.add_argument(
        "-k", "--keep-going", action="store_true",
        help="continue with the remaining variants when one of them fails",
    )
    args = parser.parse_args()

    try:
        config = load_config(args.config)
        variants = find_variants(args.variants or config["variants"]["include"])
        upstream = config["upstream"]
        release = upstream["release"]

        # Computing the output paths here catches mistyped placeholders
        # before anything is downloaded or compiled
        output_zips = {v.name: output_path(config, v, args.version) for v in variants}

        check_working_tree()

        # Download everything before compiling. A missing asset fails the
        # run before any time is spent on builds.
        cache_dir = APP_ROOT / "dist" / ".cache" / release
        assets = fetch_release_assets(upstream["repository"], release)
        upstream_zips = {
            platform: download_upstream_zip(platform, config, assets, cache_dir)
            for platform in sorted({v.platform for v in variants})
        }

        base_tag = upstream_base_tag()
        for platform, path in upstream_zips.items():
            with zipfile.ZipFile(path) as z:
                files = json.loads(z.read(MANIFEST_NAME))["files"]
            stm32_release = files[find_single_entry(files, "stm32")].get("release")
            if base_tag and stm32_release != base_tag:
                warn(
                    f"{path.name} ships STM32 firmware {stm32_release}, but this tree "
                    f"is based on upstream {base_tag}; the other images may not match"
                )
    except (ReleaseError, OSError, ValueError) as ex:
        print(f"ERROR: {ex}", file=sys.stderr)
        return 1

    produced: list[Path] = []
    failed: list[str] = []

    for variant in variants:
        try:
            image = find_built_image(variant) if args.no_build else build_variant(variant)
            output_zip = output_zips[variant.name]
            log(f"Packaging {output_zip.relative_to(APP_ROOT)}...")
            repackage(variant, upstream_zips[variant.platform], image, output_zip, config, args.version)
            produced.append(output_zip)
        except (ReleaseError, OSError, ValueError, subprocess.CalledProcessError) as ex:
            print(f"ERROR: variant {variant.name}: {ex}", file=sys.stderr)
            failed.append(variant.name)
            if not args.keep_going:
                break

    log("")
    log("=" * 72)
    for path in produced:
        log(f"{path.stat().st_size:>10}  {path.relative_to(REPO_ROOT)}")
    if failed:
        log(f"Failed variants: {', '.join(failed)}")
    skipped = len(variants) - len(produced) - len(failed)
    if skipped:
        log(f"Skipped variants: {skipped}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
