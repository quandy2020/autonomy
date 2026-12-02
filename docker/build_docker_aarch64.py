#!/usr/bin/env python3

###############################################################################
# Copyright 2024 The AOpenRobotic Beginner Authors. All Rights Reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
###############################################################################

"""Build Docker images for aarch64/arm64 platform."""

import argparse
import os
import sys
from pathlib import Path

SCRIPT_DIR = Path(__file__).parent.absolute()
sys.path.insert(0, str(SCRIPT_DIR / "scripts"))
from docker_utils import (
    check_image_exists,
    get_image_platform,
    normalize_path,
    print_error,
    print_info,
    print_warning,
    run_command,
)

DEFAULT_BASE_IMAGE = "ros:humble-ros-base"
DOCKER_PLATFORM = "linux/arm64"


def dockerhub_path(image: str) -> str:
    """ros:tag → library/ros:tag; ns/name:tag stays namespaced."""
    name = image.removeprefix("docker.io/")
    short = name.split(":")[0]
    if "/" not in short:
        return f"library/{name}"
    return name


def pull_refs(image: str) -> list[str]:
    """Prefer explicit mirror hosts so Docker Hub registry-mirrors (xuanyuan) are skipped."""
    path = dockerhub_path(image)
    extra = os.environ.get("AUTONOMY_DOCKER_MIRROR", "").strip().rstrip("/")
    refs: list[str] = []
    if extra:
        refs.append(f"{extra}/{path}" if "docker.io" not in extra else f"{extra}/{path}")
        refs.append(f"{extra}/docker.io/{path}")
    refs.extend(
        [
            f"m.daocloud.io/docker.io/{path}",
            f"docker.1ms.run/{path}",
            f"docker.m.daocloud.io/{path}",
            image,
        ]
    )
    ordered: list[str] = []
    for ref in refs:
        if ref and ref not in ordered:
            ordered.append(ref)
    return ordered


class DockerBuilder:
    """Docker image builder for aarch64 platform."""

    def __init__(self):
        self.script_dir = SCRIPT_DIR
        self.dockerfile = ""
        self.use_cache = True
        self.tag = "autonomy.platform.aarch64"
        self.base_image = os.environ.get("AUTONOMY_DOCKER_BASE", DEFAULT_BASE_IMAGE)

    def pull_base_image(self) -> str:
        """Return a local image ref usable as FROM (arm64)."""
        if check_image_exists(self.base_image) and get_image_platform(self.base_image) in (
            "arm64",
            "aarch64",
        ):
            print_info(f"Using local {self.base_image} (arm64)")
            return self.base_image

        for ref in pull_refs(self.base_image):
            print_info(f"Pulling {ref} ({DOCKER_PLATFORM})")
            result = run_command(
                ["docker", "pull", f"--platform={DOCKER_PLATFORM}", ref],
                check=False,
            )
            if result.returncode != 0:
                print_warning(f"docker pull failed: {ref}")
                continue
            if ref != self.base_image:
                run_command(["docker", "tag", ref, self.base_image])
                print_info(f"Tagged {ref} -> {self.base_image}")
            return ref

        print_error(
            f"Cannot pull {self.base_image} for {DOCKER_PLATFORM}. "
            "Current Docker Hub mirror (xuanyuan) is busy. "
            "Tried DaoCloud / 1ms.run. Set AUTONOMY_DOCKER_MIRROR or "
            "AUTONOMY_DOCKER_BASE to a reachable image."
        )
        sys.exit(1)

    def build_image(self):
        """Build the Docker image."""
        if not self.dockerfile:
            print_error("Dockerfile is required. Use -f or --dockerfile option.")
            sys.exit(1)

        self.dockerfile = str(normalize_path(self.dockerfile, self.script_dir))
        if not Path(self.dockerfile).exists():
            print_error(f"Dockerfile not found: {self.dockerfile}")
            sys.exit(1)

        extra_args: list[str] = ["--pull=false"]
        if not self.use_cache:
            extra_args.append("--no-cache=true")
            print_info("Docker use --no-cache flag build")
        if sys.platform != "darwin":
            extra_args.append("--network=host")

        from_image = self.pull_base_image()

        print_info("Building Docker image...")
        print_info(f"  Tag: {self.tag}")
        print_info(f"  Base: {from_image}")
        print_info(f"  Dockerfile: {self.dockerfile}")
        print_info(f"  Context: {self.script_dir}")

        ubuntu_mirror = os.environ.get(
            "AUTONOMY_UBUNTU_MIRROR",
            "https://mirrors.tuna.tsinghua.edu.cn/ubuntu-ports",
        )
        ros2_mirror = os.environ.get(
            "AUTONOMY_ROS2_MIRROR",
            "https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu",
        )
        print_info(f"  Ubuntu-ports: {ubuntu_mirror}")
        print_info(f"  ROS2 apt: {ros2_mirror}")

        cmd = [
            "docker", "build",
            f"--platform={DOCKER_PLATFORM}",
            "--build-arg", f"BASE_IMAGE={from_image}",
            "--build-arg", f"UBUNTU_PORTS_MIRROR={ubuntu_mirror}",
            "--build-arg", f"ROS2_MIRROR={ros2_mirror}",
            *extra_args,
            "-t", self.tag, "-f", self.dockerfile, str(self.script_dir),
        ]

        run_command(cmd)
        print_info(f"Built new image {self.tag}")


def parse_arguments():
    """Parse command-line arguments."""
    parser = argparse.ArgumentParser(
        description="Build Docker image for aarch64 platform",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  %(prog)s -f dockerfile/autonomy.aarch64.dockerfile
  AUTONOMY_DOCKER_MIRROR=m.daocloud.io %(prog)s -f dockerfile/autonomy.aarch64.dockerfile
        """
    )
    parser.add_argument("-c", "--clean", action="store_true", help="Build without docker cache")
    parser.add_argument("-f", "--dockerfile", required=True, help="Dockerfile path (required)")
    return parser.parse_args()


def main():
    """Script entry point."""
    args = parse_arguments()
    builder = DockerBuilder()
    builder.use_cache = not args.clean
    builder.dockerfile = args.dockerfile
    builder.build_image()


if __name__ == "__main__":
    main()
