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

"""Copy only the Livox lidar and IMU channels (and tf) of a lite_recorder .mcap into a small .mcap; reads records in order, so a file still being copied works up to where it ends."""

import sys

from mcap.records import Channel, Message, Schema
from mcap.stream_reader import StreamReader
from mcap.writer import CompressionType, Writer

KEEP = {"/livox/lidar", "/livox/imu", "/tf_static", "/tf"}

source, out = sys.argv[1], sys.argv[2]
with open(source, "rb") as inp, open(out, "wb") as outf:
    writer = Writer(outf, compression=CompressionType.ZSTD)
    writer.start()
    schemas: dict[int, Schema] = {}
    written_schemas: dict[int, int] = {}
    channels: dict[int, int] = {}
    count = 0
    try:
        for record in StreamReader(inp).records:
            if isinstance(record, Schema):
                schemas[record.id] = record
            elif isinstance(record, Channel) and record.topic in KEEP:
                schema = schemas[record.schema_id]
                if schema.id not in written_schemas:
                    written_schemas[schema.id] = writer.register_schema(
                        schema.name, schema.encoding, schema.data
                    )
                channels[record.id] = writer.register_channel(
                    record.topic,
                    record.message_encoding,
                    written_schemas[schema.id],
                    record.metadata,
                )
            elif isinstance(record, Message) and record.channel_id in channels:
                writer.add_message(
                    channels[record.channel_id], record.log_time, record.data, record.publish_time
                )
                count += 1
    except Exception as error:
        print(f"stopped early: {error!r}", file=sys.stderr)
    writer.finish()
    print(f"{count} messages")
