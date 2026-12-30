#!/usr/bin/env python3
"""Run CTest with JUnit XML output and emit GitHub Actions error annotations."""

from __future__ import annotations

import os
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET


def _sanitize_annotation(text: str, max_len: int = 320) -> str:
    lines = [line.strip() for line in text.splitlines() if line.strip()]
    if not lines:
        return "test failed (see job log for full output)"
    interesting = [
        line
        for line in lines
        if any(
            token in line
            for token in (
                "FAIL",
                "ERROR",
                "Error",
                "error",
                "Exception",
                "terminate",
                "Assertion",
                "Check failed",
                "Timeout",
                "SegFault",
                "Aborted",
                "what()",
            )
        )
    ]
    picked = interesting[-4:] if interesting else lines[-4:]
    joined = " | ".join(picked)
    joined = joined.replace("%", "%25").replace("\r", "%0D").replace("\n", "%0A")
    return joined[:max_len]


def main() -> int:
    ctest_args = sys.argv[1:]
    with tempfile.NamedTemporaryFile(suffix=".xml", delete=False) as tmp:
        junit_path = tmp.name

    try:
        cmd = ["ctest", "--output-on-failure", "--output-junit", junit_path, *ctest_args]
        proc = subprocess.run(cmd, check=False)

        if proc.returncode != 0 and os.path.exists(junit_path) and os.path.getsize(junit_path) > 0:
            try:
                tree = ET.parse(junit_path)
                root = tree.getroot()
                emitted = 0
                for tc in root.iter("testcase"):
                    name = tc.attrib.get("name", "unknown")
                    status = tc.attrib.get("status", "")
                    failure = tc.find("failure")
                    error = tc.find("error")
                    if failure is None and error is None and status not in ("fail", "notrun"):
                        continue
                    sys_out = tc.findtext("system-out") or ""
                    sys_err = tc.findtext("system-err") or ""
                    detail_parts = []
                    for node in (failure, error):
                        if node is not None:
                            msg = node.attrib.get("message", "")
                            if msg:
                                detail_parts.append(msg)
                            if node.text:
                                detail_parts.append(node.text)
                    if sys_err:
                        detail_parts.append(sys_err)
                    if sys_out:
                        detail_parts.append(sys_out)
                    summary = _sanitize_annotation("\n".join(detail_parts))
                    if emitted < 10:
                        print(f"::error title=CTest {name}::{summary}", flush=True)
                        emitted += 1
            except ET.ParseError as exc:
                print(f"::warning title=CTest JUnit Parse::Could not parse {junit_path}: {exc}", flush=True)

        return proc.returncode
    finally:
        if os.path.exists(junit_path):
            os.unlink(junit_path)


if __name__ == "__main__":
    raise SystemExit(main())
