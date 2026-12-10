#!/usr/bin/env python3
"""Generate ESPHome OTA manifest.json for eMotion Ultra firmware releases."""

import argparse
import hashlib
import json
import os


def compute_md5(file_path: str) -> str:
    """Return lowercase MD5 hex digest for a binary file."""
    digest = hashlib.md5()
    with open(file_path, "rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            digest.update(chunk)
    return digest.hexdigest()


def build_manifest(
    *,
    name: str,
    version: str,
    firmware_url: str,
    md5: str,
    size: int,
    summary: str,
    release_url: str,
) -> dict:
    """Build manifest payload matching main/ota_app/ota_app.cpp expectations."""
    return {
        "name": name,
        "version": version,
        "home_assistant_domain": "esphome",
        "builds": [
            {
                "chipFamily": "ESP32-S3",
                "ota": {
                    "path": firmware_url,
                    "md5": md5,
                    "size": size,
                    "summary": summary,
                    "release_url": release_url,
                },
            }
        ],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate firmware/manifest.json from a built .bin")
    parser.add_argument("--bin", required=True, help="Path to emotion_ultra_esphome.bin")
    parser.add_argument("--version", required=True, help="Firmware version string (must match ESPHOME_PROJECT_VERSION)")
    parser.add_argument("--firmware-url", required=True, help="Download URL or relative path for the .bin asset")
    parser.add_argument("--release-url", required=True, help="GitHub Release page URL")
    parser.add_argument("--summary", default="", help="Release summary text")
    parser.add_argument("--name", default="eMotion Ultra", help="Device/project title in manifest")
    parser.add_argument("--output", default="firmware/manifest.json", help="Output manifest.json path")
    args = parser.parse_args()

    if not os.path.isfile(args.bin):
        raise FileNotFoundError(f"Firmware binary not found: {args.bin}")

    md5_hex = compute_md5(args.bin)
    size_bytes = os.path.getsize(args.bin)
    summary = args.summary.strip() or f"Release {args.version}"

    manifest = build_manifest(
        name=args.name,
        version=args.version,
        firmware_url=args.firmware_url,
        md5=md5_hex,
        size=size_bytes,
        summary=summary,
        release_url=args.release_url,
    )

    out_dir = os.path.dirname(os.path.abspath(args.output))
    os.makedirs(out_dir, exist_ok=True)
    with open(args.output, "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=2, ensure_ascii=False)
        f.write("\n")

    print(f"Generated {args.output} (version={args.version}, md5={md5_hex}, size={size_bytes})")


if __name__ == "__main__":
    main()
