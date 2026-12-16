# Copyright 2026 Dimensional Inc.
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

"""The CBOR tag numbers dimos encodes Python types with; it imports nothing, so a process without dimos can read them."""

TAG_TUPLE = 4040
TAG_NAMEDTUPLE = 4041
TAG_SET = 4042
TAG_FROZENSET = 4043
TAG_NDARRAY = 4044
TAG_NPSCALAR = 4045
TAG_ENUM = 4046
TAG_DIMOSMSG = 4047
TAG_DATACLASS = 4048
TAG_PYDANTIC = 4049
TAG_PATH = 4050
TAG_CLASS = 4051
TAG_FUNCTION = 4052
TAG_PARTIAL = 4053
TAG_CUSTOM = 4054
TAG_REGISTERED = 4055
TAG_DICT = 4056
TAG_GENERIC_ALIAS = 4057
TAG_UNION = 4058
TAG_ELLIPSIS = 4059
TAG_LITERAL = 4060
