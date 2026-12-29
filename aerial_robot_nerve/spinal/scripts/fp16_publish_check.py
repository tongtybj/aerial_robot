#!/usr/bin/env python3
"""Check the FP32 -> FP16 encoding in spinal, i.e. the FP16 values that spinal publishes.

float32 values are published to fp16_test/input. Spinal encodes them with the encoder of
rpy/pid and rpy/feedback_state, and publishes the FP16 bits to fp16_test/output in the
message type of rpy/pid. Every FP16 value is compared bit by bit with Python's IEEE 754
binary16 codec, which is independent of the C++ codecs.
"""

import argparse
import math
import queue
import random
import struct
import sys
import time

import rospy
from spinal.msg import RollPitchYawTerm, RollPitchYawTerms
from std_msgs.msg import Float32MultiArray

FIELDS = RollPitchYawTerm.__slots__
TAG_PERIOD = 2048  # integers below 2048 are exact in FP16
MAX_TERMS = 10  # MAX_MOTOR_NUMBER of spinal

# exact values, range limits, rounding ties (to even), overflow, and typical values
TYPICAL = [
    0.0, -0.0, 1.0, -1.0, 0.5, 1024.0, 65504.0, -65504.0, 2.0 ** -14, 2.0 ** -24, 2.0 ** -25, 2.0 ** -26,
    1 + 2.0 ** -11, 1 + 3 * 2.0 ** -11, 65519.99, 65520.0, 1e30, -1e30, 1e-30, 1.0 / 3.0,
    40.0, 100.0, 12.34, 0.6, 123.456, 0.0004, 0.001, 32.767, -7.89, 3.14159274, -0.0123,
    float("inf"), float("-inf"), float("nan"),
]


def from_bits(bits):
    return struct.unpack("<f", struct.pack("<I", bits))[0]


def to_bits(value):
    return struct.unpack("<I", struct.pack("<f", value))[0]


def half_value(half):
    return struct.unpack("<e", struct.pack("<H", half))[0]


def expected_half(value):
    """IEEE 754 binary16 bits of a float32 value: nearest, ties to even, overflow to infinity, quiet NaN."""
    sign = 0x8000 if math.copysign(1.0, value) < 0 else 0
    if math.isnan(value):
        return sign | 0x7E00
    try:
        return struct.unpack("<H", struct.pack("<e", value))[0]
    except OverflowError:
        return sign | 0x7C00


def test_values():
    rng = random.Random(0)
    exact = [half_value(half) for half in range(0x10000) if half & 0x7C00 != 0x7C00]
    boundaries = []
    for half in range(0x7C00):
        upper = half_value(half + 1) if half + 1 < 0x7C00 else 65536.0
        middle = to_bits((half_value(half) + upper) / 2)
        for bits in (middle - 1, middle, middle + 1):
            boundaries += [from_bits(bits), from_bits(bits | 0x80000000)]
    in_range = [from_bits(rng.getrandbits(1) << 31 | rng.randint(100, 144) << 23 | rng.getrandbits(23))
                for _ in range(50000)]
    any_bits = [value for value in (from_bits(rng.getrandbits(32)) for _ in range(20000)) if not math.isnan(value)]
    return [("every finite FP16 value (must be kept)", exact),
            ("around every rounding boundary", boundaries),
            ("random float32 in the FP16 range", in_range),
            ("random float32 bit patterns", any_bits)]


class EncoderChecker:
    def __init__(self, terms, timeout, retries):
        self.capacity = 7 * terms - 1  # the first value is a tag to match the response with the request
        self.timeout = timeout
        self.retries = retries
        self.sequence = 0
        self.responses = queue.Queue()
        self.failures = []
        self.pub = rospy.Publisher("fp16_test/input", Float32MultiArray, queue_size=1)
        self.sub = rospy.Subscriber("fp16_test/output", RollPitchYawTerms, self.responses.put, queue_size=10)

    def wait_for_spinal(self):
        deadline = time.monotonic() + 10.0
        while self.pub.get_num_connections() == 0 or self.sub.get_num_connections() == 0:
            if rospy.is_shutdown() or time.monotonic() > deadline:
                return False
            time.sleep(0.1)
        time.sleep(0.5)
        return True

    def encode(self, values):
        """FP16 bits published by spinal for the float32 values, or None without response."""
        self.sequence = (self.sequence + 1) % TAG_PERIOD
        tag = expected_half(float(self.sequence))
        for _ in range(self.retries):
            self.pub.publish(Float32MultiArray(data=[float(self.sequence)] + values))
            deadline = time.monotonic() + self.timeout
            while not rospy.is_shutdown():
                try:
                    message = self.responses.get(timeout=max(0.0, deadline - time.monotonic()))
                except queue.Empty:
                    break
                # int16 is only a bit container
                halves = [getattr(term, field) & 0xFFFF for term in message.motors for field in FIELDS]
                if len(halves) > len(values) and halves[0] == tag:
                    return halves[1:len(values) + 1]
        return None

    def check(self, values):
        """Return the number of failures, or None if spinal does not respond."""
        failures = 0
        for start in range(0, len(values), self.capacity):
            block = values[start:start + self.capacity]
            halves = self.encode(block)
            if halves is None:
                return None
            for value, half in zip(block, halves):
                if half != expected_half(value):
                    failures += 1
                    self.failures.append("float32 %08X (%.9g): expected fp16 %04X, spinal published %04X"
                                         % (to_bits(value), value, expected_half(value), half))
        return failures


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--terms", type=int, default=MAX_TERMS, choices=range(1, MAX_TERMS + 1), metavar="N",
                        help="RollPitchYawTerm entries per message, 7 values each (default: %d)" % MAX_TERMS)
    parser.add_argument("--timeout", type=float, default=1.0, help="seconds to wait for the response to one message")
    parser.add_argument("--retries", type=int, default=3, help="number of attempts per message")
    args = parser.parse_args(rospy.myargv()[1:])

    rospy.init_node("fp16_publish_check", anonymous=True)
    checker = EncoderChecker(args.terms, args.timeout, args.retries)
    if not checker.wait_for_spinal():
        print("No connection on %s and fp16_test/output: is spinal with the FP16 test topics connected?"
              % rospy.resolve_name("fp16_test/input"))
        return 2

    halves = checker.encode(TYPICAL)
    if halves is None:
        print("No response from spinal on %s." % rospy.resolve_name("fp16_test/output"))
        return 2
    print("%15s  %-9s %-9s %-10s %s" % ("float32 input", "expected", "spinal", "", "decoded on ROS"))
    for value, half in zip(TYPICAL, halves):
        ok = half == expected_half(value)
        if not ok:
            checker.failures.append("float32 %08X (%.9g): expected fp16 %04X, spinal published %04X"
                                    % (to_bits(value), value, expected_half(value), half))
        print("%15.9g  %04X      %04X      %-10s %.9g"
              % (value, expected_half(value), half, "OK" if ok else "MISMATCH", half_value(half)))

    print("")
    total = len(TYPICAL)
    started = time.monotonic()
    for name, values in test_values():
        failures = checker.check(values)
        if failures is None:
            print("No response from spinal during '%s'." % name)
            return 2
        total += len(values)
        print("  %-40s %7d values, %d failures" % (name, len(values), failures))

    print("\n%d values compared bit by bit in %.0f s, %d failures"
          % (total, time.monotonic() - started, len(checker.failures)))
    for failure in checker.failures[:20]:
        print("  FAILED " + failure)
    return 1 if checker.failures else 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except rospy.ROSInterruptException:
        sys.exit(2)
