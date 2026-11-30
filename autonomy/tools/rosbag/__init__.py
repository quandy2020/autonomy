# Copyright 2026 The Openbot Authors (duyongquan)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""ROS1 bag conversion and autolink record utilities."""

from autonomy.tools.rosbag.bag_converter import BagConverter
from autonomy.tools.rosbag.preset_store import PresetStore
from autonomy.tools.rosbag.record_reader import RecordReader
from autonomy.tools.rosbag.record_writer import RecordWriter

__all__ = [
    "BACKPACK_2D_TOPIC_REMAP",
    "BACKPACK_2D_TOPICS",
    "VBR_TOPICS",
    "BagConverter",
    "PresetStore",
    "RecordReader",
    "RecordWriter",
]

_BACKPACK = PresetStore().load_preset("backpack_2d")
BACKPACK_2D_TOPICS = _BACKPACK.topics
BACKPACK_2D_TOPIC_REMAP = _BACKPACK.topic_remap
VBR_TOPICS = PresetStore().load_preset("vbr").topics
