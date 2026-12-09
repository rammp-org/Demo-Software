#!/usr/bin/env python3
# Copyright 2025 LUCI Mobility, Inc.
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
"""
Stream collision and dropoff line fit data from a LUCI sensor server.

get_curb_height() averages the collision-stream max height for use by
MEBot_control_node; the command line prints that average, or with --raw
streams every line fit.

Usage:
    python3 line_fits_stream.py <ip>
    python3 line_fits_stream.py 192.168.1.100
    python3 line_fits_stream.py 192.168.1.100 --raw

Requires:
    pip install grpcio
"""

import sys
import math
import statistics
import struct
import threading
import argparse

# grpc is imported where it is used, so MEBot_control_node still starts (and
# only the curb height measurement fails) on a machine without grpcio.

SENSOR_PORT = 50051
COLLISION_RPC = "/sensors.Sensors/CollisionLineFitsStream"
DROPOFF_RPC = "/sensors.Sensors/DropoffLineFitsStream"
INCHES_PER_METRE = 39.3701

CURB_HEIGHT_SAMPLES = 10
CURB_HEIGHT_TIMEOUT_S = 3.0
# Subtracted from the averaged max height before it is returned
CURB_HEIGHT_OFFSET_IN = 1.75
# Outliers: further than OUTLIER_MADS scaled MADs from the median, or, when
# the MAD is 0, further than OUTLIER_MIN_BAND_IN from it
OUTLIER_MADS = 3.0
MAD_TO_SIGMA = 1.4826
OUTLIER_MIN_BAND_IN = 0.25
MIN_SAMPLES_AFTER_OUTLIERS = 5


class CurbHeightError(RuntimeError):
    """The curb height could not be determined from the sensor stream."""


# ---------------------------------------------------------------------------
# Minimal protobuf decoder for:
#   LineFit  { float max_height_m = 1; float distance_m = 2; float angle_rad = 3; }
#   LineFits { repeated LineFit lines = 1; }
# ---------------------------------------------------------------------------


def _decode_varint(data, pos):
    result, shift = 0, 0
    while True:
        b = data[pos]
        pos += 1
        result |= (b & 0x7F) << shift
        if not (b & 0x80):
            return result, pos
        shift += 7


def _decode_line_fit(data):
    fields, i = {}, 0
    while i < len(data):
        tag = data[i]
        i += 1
        wire_type = tag & 0x07
        field_num = tag >> 3
        if wire_type == 5:  # 32-bit fixed (float)
            fields[field_num] = struct.unpack_from("<f", data, i)[0]
            i += 4
        else:
            break
    return fields


def _decode_line_fits(data):
    fits, i = [], 0
    while i < len(data):
        tag = data[i]
        i += 1
        wire_type = tag & 0x07
        field_num = tag >> 3
        if wire_type == 2 and field_num == 1:  # length-delimited LineFit
            length, i = _decode_varint(data, i)
            fits.append(_decode_line_fit(data[i : i + length]))
            i += length
        else:
            break
    return fits


# ---------------------------------------------------------------------------
# Curb height
# ---------------------------------------------------------------------------


def _reject_outliers(samples):
    """Drop samples far from the median, using the median absolute deviation."""
    median = statistics.median(samples)
    mad = statistics.median(abs(s - median) for s in samples)
    band = OUTLIER_MADS * MAD_TO_SIGMA * mad if mad > 0 else OUTLIER_MIN_BAND_IN
    return [s for s in samples if abs(s - median) <= band]


def get_curb_height(
    ip,
    num_samples=CURB_HEIGHT_SAMPLES,
    timeout_s=CURB_HEIGHT_TIMEOUT_S,
    port=SENSOR_PORT,
    on_sample=None,
):
    """Curb height [inch] from the collision line-fit stream.

    Takes the first num_samples max heights (one per line fit, as --raw
    prints them), drops outliers, averages the rest and subtracts
    CURB_HEIGHT_OFFSET_IN.  Raises CurbHeightError if num_samples readings do
    not arrive within timeout_s or too few survive the outlier check.

    on_sample, if given, is called with each raw max height [inch] as it
    arrives, on the calling thread.
    """
    try:
        import grpc
    except ImportError as e:
        raise CurbHeightError("grpcio is not installed (pip install grpcio)") from e

    samples = []
    channel = grpc.insecure_channel(f"{ip}:{port}")
    try:
        method = channel.unary_stream(
            COLLISION_RPC,
            request_serializer=lambda _: b"",  # Empty request serialises to nothing
            response_deserializer=_decode_line_fits,
        )
        call = method(None, timeout=timeout_s)
        try:
            for fits in call:
                for fit in fits:
                    max_h_m = fit.get(1, float("nan"))
                    if math.isfinite(max_h_m):
                        samples.append(max_h_m * INCHES_PER_METRE)
                        if on_sample is not None:
                            on_sample(samples[-1])
                if len(samples) >= num_samples:
                    break
        except grpc.RpcError as e:
            if e.code() == grpc.StatusCode.DEADLINE_EXCEEDED:
                raise CurbHeightError(
                    f"only {len(samples)} of {num_samples} readings from "
                    f"{ip}:{port} within {timeout_s:g} s (sensor unreachable, "
                    f"or no curb in view)"
                ) from e
            raise CurbHeightError(
                f"sensor stream from {ip}:{port} failed: {e.code().name}"
            ) from e
        finally:
            call.cancel()
    finally:
        channel.close()

    if len(samples) < num_samples:
        raise CurbHeightError(
            f"stream from {ip}:{port} ended after {len(samples)} of "
            f"{num_samples} readings"
        )
    samples = samples[:num_samples]
    kept = _reject_outliers(samples)
    if len(kept) < MIN_SAMPLES_AFTER_OUTLIERS:
        raise CurbHeightError(
            f"readings too inconsistent: {len(kept)} of {num_samples} left "
            f"after removing outliers ({', '.join(f'{s:.2f}' for s in samples)} in)"
        )
    return statistics.mean(kept) - CURB_HEIGHT_OFFSET_IN


# ---------------------------------------------------------------------------
# Streaming
# ---------------------------------------------------------------------------


def _stream(channel, rpc_path, label):
    import grpc

    method = channel.unary_stream(
        rpc_path,
        request_serializer=lambda _: b"",  # Empty request serialises to nothing
        response_deserializer=_decode_line_fits,
    )
    try:
        for fits in method(None):
            for fit in fits:
                max_h = fit.get(1, float("nan"))
                max_h_in = max_h * INCHES_PER_METRE
                distance = fit.get(2, float("nan"))
                distance_in = distance * INCHES_PER_METRE
                angle = fit.get(3, float("nan"))
                print(
                    f"[{label}]  max_height={max_h_in:+.3f}in  "
                    f"distance={distance_in:.3f}in  "
                    f"angle={angle:.4f}rad"
                )
    except grpc.RpcError as e:
        print(f"[{label}] stream ended: {e.code()}", file=sys.stderr)


def _stream_raw(ip):
    import grpc

    channel = grpc.insecure_channel(f"{ip}:{SENSOR_PORT}")

    threads = [
        threading.Thread(
            target=_stream,
            daemon=True,
            args=(channel, COLLISION_RPC, "COLLISION"),
        ),
        # threading.Thread(target=_stream, daemon=True,
        #                  args=(channel, DROPOFF_RPC, "DROPOFF")),
    ]

    for t in threads:
        t.start()

    try:
        for t in threads:
            t.join()
    except KeyboardInterrupt:
        print("\nStopped.")
        channel.close()


def main():
    parser = argparse.ArgumentParser(description="Stream LUCI line fit data over gRPC")
    parser.add_argument("ip", help="Sensor server IP  e.g. 192.168.1.100")
    parser.add_argument(
        "--raw",
        action="store_true",
        help="stream every line fit instead of printing the averaged curb height",
    )
    args = parser.parse_args()

    if args.raw:
        _stream_raw(args.ip)
        return
    try:
        height_in = get_curb_height(args.ip)
    except CurbHeightError as e:
        print(f"Curb height could not be determined: {e}", file=sys.stderr)
        sys.exit(1)
    print(
        f"curb height = {height_in:.3f} in "
        f"(average minus {CURB_HEIGHT_OFFSET_IN} in offset)"
    )


if __name__ == "__main__":
    main()
