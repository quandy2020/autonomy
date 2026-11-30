# Copyright 2026 The Openbot Authors (duyongquan)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Module entry: ``python -m autosim``."""

import logging
import sys

logger = logging.getLogger("autosim")


def _configure_logging() -> None:
    """Ensure autosim INFO lines are visible alongside Autolink glog."""
    root = logging.getLogger()
    if not root.handlers:
        logging.basicConfig(
            level=logging.INFO,
            format="%(asctime)s %(levelname)s [%(name)s] %(message)s",
            datefmt="%H:%M:%S",
        )
    logging.getLogger("autosim").setLevel(logging.INFO)


def run() -> None:
    """Start the sensor–actuator bridge with the default config."""
    # Keep --list usable without importing the heavier runtime/autolink stack.
    if "--list" in sys.argv[1:]:
        from autosim.runtime.presets import format_catalog

        print(format_catalog())
        return

    _configure_logging()
    from autosim.runtime import Runner

    try:
        Runner.main()
    except KeyboardInterrupt:
        logger.info("interrupted")
        try:
            from autosim.runtime.process import stop_all_autosim

            stop_all_autosim()
        except Exception as exc:
            logger.warning("failed to stop autosim processes: %s", exc)


if __name__ == "__main__":
    run()
