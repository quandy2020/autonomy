#!/usr/bin/env python3
"""Run CTest with JUnit XML output and emit GitHub Actions error annotations."""

from __future__ import annotations

import os
import re
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET


def _sanitize_annotation(text: str, max_len: int = 380) -> str:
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
                "SEGFAULT",
                "SegFault",
                "Aborted",
                "what()",
                "#0 ",
                "#1 ",
                "#2 ",
                "#3 ",
            )
        )
    ]
    picked = interesting[-6:] if interesting else lines[-4:]
    joined = " | ".join(picked)
    joined = joined.replace("%", "%25").replace("\r", "%0D").replace("\n", "%0A")
    return joined[:max_len]


def _find_test_command(test_dir: str, test_name: str) -> list[str] | None:
    proc = subprocess.run(
        ["ctest", "--test-dir", test_dir, "-R", f"^{re.escape(test_name)}$", "-V", "-N"],
        capture_output=True,
        text=True,
        check=False,
    )
    for line in proc.stdout.splitlines():
        if "Test command:" in line:
            raw = line.split("Test command:", 1)[1].strip()
            parts = raw.split()
            if parts and os.path.exists(parts[0]):
                return parts
    return None


def _capture_gdb_bt(test_dir: str, test_name: str) -> str:
    if not shutil.which("gdb"):
        return ""
    cmd = _find_test_command(test_dir, test_name)
    if not cmd:
        return ""
    proc = subprocess.run(
        ["gdb", "-batch", "-ex", "run", "-ex", "bt 10", "--args", *cmd],
        capture_output=True,
        text=True,
        timeout=30,
        check=False,
    )
    frames = [
        line.strip()
        for line in (proc.stdout + "\n" + proc.stderr).splitlines()
        if line.strip().startswith("#") or "Program received signal" in line
    ]
    return "\n".join(frames[:10])


def _extract_test_dir(args: list[str]) -> str:
    for i, arg in enumerate(args):
        if arg == "--test-dir" and i + 1 < len(args):
            return args[i + 1]
        if arg.startswith("--test-dir="):
            return arg.split("=", 1)[1]
    return "."


def main() -> int:
    ctest_args = sys.argv[1:]
    test_dir = _extract_test_dir(ctest_args)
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
                bt_captured = False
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
                    joined = "\n".join(detail_parts)
                    if not bt_captured and any(
                        sig in joined for sig in ("SEGFAULT", "SIGABRT", "SIGSEGV", "Subprocess aborted")
                    ):
                        try:
                            bt = _capture_gdb_bt(test_dir, name)
                            if bt:
                                joined = bt + "\n" + joined
                                bt_captured = True
                        except Exception:
                            pass
                    summary = _sanitize_annotation(joined)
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
