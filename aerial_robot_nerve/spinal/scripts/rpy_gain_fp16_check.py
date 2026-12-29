#!/usr/bin/env python3
"""Check the FP32 -> FP16 -> FP32 gain path from ROS to spinal.

FP16-encoded gains are published directly to rpy/gain, and the "rpy_gain RX" log of
spinal (received FP16 bits and decoded FP32 bits) is compared bit by bit with Python's
IEEE 754 binary16 codec, which is independent of the C++ codecs.

Never run this while a controller publishes gains or the robot is armed: the gains in
spinal are overwritten with test values. Reset spinal afterwards.
"""

import argparse
import queue
import re
import struct
import sys
import time

import rosgraph
import rospy
from rosgraph_msgs.msg import Log
from spinal.msg import Pwms, RollPitchYawTerm, RollPitchYawTerms, UavInfo

FIELDS = RollPitchYawTerm.__slots__
RX_LOG = re.compile(r"rpy_gain RX motor\[(\d+)\] fp16:((?: [0-9A-F]{4}){7}) fp32:((?: [0-9A-F]{8}){7})")
NON_FINITE_ERROR = "rpy gain: non-finite FP16 value"
MOTOR_NUMBER_ERROR = "rpy gain: motor number is not identical"

# exact values, range limits, rounding ties (to even), typical gains, and the legacy x1000 limit
VALUES = [
    0.0, -0.0, 1.0, -1.0, 0.5, 1024.0, 65504.0, -65504.0,
    2.0 ** -14, 2.0 ** -24, -2.0 ** -24, 2.0 ** -25, 2.0 ** -25 * 1.000001, 2.0 ** -26,
    1 + 2.0 ** -11, 1 + 3 * 2.0 ** -11, 1 + 2.0 ** -11 * 1.001, 65519.99, 1.0 / 3.0,
    40.0, 100.0, 3.5, 12.34, 0.6, 123.456, 0.0004, 0.001, 32.767, 32.768, -7.89,
]


def to_float32(value):
    return struct.unpack("<f", struct.pack("<f", value))[0]


def encode(value):
    return struct.unpack("<H", struct.pack("<e", to_float32(value)))[0]


def decode(half):
    return struct.unpack("<e", struct.pack("<H", half))[0]


def float32_bits(value):
    return struct.unpack("<I", struct.pack("<f", value))[0]


class GainChecker:
    def __init__(self, timeout, retries):
        self.timeout = timeout
        self.retries = retries
        self.logs = queue.Queue()
        self.failures = []
        self.checked = 0
        self.gain_pub = rospy.Publisher("rpy/gain", RollPitchYawTerms, queue_size=1)
        self.uav_info_pub = rospy.Publisher("uav_info", UavInfo, queue_size=1)
        self.log_sub = rospy.Subscriber("/rosout", Log, self.log_callback, queue_size=1000)

    def log_callback(self, log):
        match = RX_LOG.search(log.msg)
        if match:
            self.logs.put((int(match.group(1)), [int(v, 16) for v in match.group(2).split()],
                           [int(v, 16) for v in match.group(3).split()]))
        elif NON_FINITE_ERROR in log.msg or MOTOR_NUMBER_ERROR in log.msg:
            self.logs.put(log.msg)

    def wait_for_spinal(self):
        deadline = time.monotonic() + 10.0
        while self.gain_pub.get_num_connections() == 0 or self.uav_info_pub.get_num_connections() == 0:
            if rospy.is_shutdown() or time.monotonic() > deadline:
                return False
            time.sleep(0.1)
        time.sleep(0.5)
        return True

    def motor_number(self):
        """Motor number set in spinal, i.e. the length of motor_pwms; None if spinal does not publish it."""
        try:
            return len(rospy.wait_for_message("motor_pwms", Pwms, timeout=3.0).motor_value)
        except rospy.ROSException:
            return None

    def other_gain_publishers(self):
        topic = rospy.resolve_name("rpy/gain")
        publishers = rosgraph.Master(rospy.get_name()).getSystemState()[0]
        return [node for name, nodes in publishers if name == topic for node in nodes if node != rospy.get_name()]

    def send(self, motors):
        """Publish once; return the RX logs of all motors, an error log, or None on timeout."""
        while not self.logs.empty():
            self.logs.get_nowait()
        message = RollPitchYawTerms()
        for halves in motors:
            # int16 is only a bit container
            message.motors.append(RollPitchYawTerm(*struct.unpack("<7h", struct.pack("<7H", *halves))))
        self.gain_pub.publish(message)
        received = []
        while len(received) < len(motors):
            try:
                log = self.logs.get(timeout=self.timeout)
            except queue.Empty:
                return None
            if isinstance(log, str):
                return log
            received.append(log)
        return received

    def send_with_retry(self, motors):
        for _ in range(self.retries):
            result = self.send(motors)
            if result is not None or rospy.is_shutdown():
                return result
            time.sleep(0.2)
        return None

    def expect_decoded(self, motors, label):
        result = self.send_with_retry(motors)
        if not isinstance(result, list):
            self.failures.append("%s: %s" % (label, result or "no RX log from spinal"))
            return False
        ok = True
        for index, (halves, (motor, received, decoded)) in enumerate(zip(motors, result)):
            for field, half, rx_half, rx_bits in zip(FIELDS, halves, received, decoded):
                self.checked += 1
                expected = float32_bits(decode(half))
                if motor != index or rx_half != half or rx_bits != expected:
                    ok = False
                    self.failures.append(
                        "%s: motor[%d].%s sent fp16 %04X, expected fp32 %08X; spinal motor[%d] received %04X, decoded %08X"
                        % (label, index, field, half, expected, motor, rx_half, rx_bits))
        return ok

    def expect_rejected(self, motors, error, label):
        result = self.send_with_retry(motors)
        ok = isinstance(result, str) and error in result
        if not ok:
            self.failures.append("%s: expected error '%s', got %s" % (label, error, result))
        print("  %-48s %s" % (label, "rejected" if ok else "NOT REJECTED"))
        return ok


def chunks(halves, motor_count):
    size = 7 * motor_count
    for start in range(0, len(halves), size):
        block = halves[start:start + size]
        block += [0] * (size - len(block))
        yield [block[i:i + 7] for i in range(0, size, 7)]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--exhaustive", action="store_true", help="also send all 63488 finite FP16 bit patterns")
    parser.add_argument("--motor-num", type=int, default=4,
                        help="motor number sent by uav_info, only if spinal has no motor number yet (default: 4)")
    parser.add_argument("--timeout", type=float, default=1.0, help="seconds to wait for the RX log of one message")
    parser.add_argument("--retries", type=int, default=3, help="number of attempts per message")
    parser.add_argument("--force", action="store_true", help="run even if another node publishes rpy/gain")
    args = parser.parse_args(rospy.myargv()[1:])

    rospy.init_node("rpy_gain_fp16_check", anonymous=True)
    checker = GainChecker(args.timeout, args.retries)
    if not checker.wait_for_spinal():
        print("No subscriber on %s and uav_info: is spinal connected?" % rospy.resolve_name("rpy/gain"))
        return 2
    others = checker.other_gain_publishers()
    if others and not args.force:
        print("Other publishers of rpy/gain exist (%s): stop the controller first." % ", ".join(others))
        return 2

    # spinal ignores gains without a motor number, and only accepts one entry or one entry per motor
    motor_count = checker.motor_number()
    if motor_count == 0:
        print("Spinal has no motor number: sending uav_info with motor_num=%d" % args.motor_num)
        checker.uav_info_pub.publish(UavInfo(motor_num=args.motor_num, uav_model=UavInfo.DRONE))
        time.sleep(0.5)
        motor_count = checker.motor_number()
    if not motor_count:
        print("Spinal does not report a motor number on %s." % rospy.resolve_name("motor_pwms"))
        return 2
    print("Motor number of spinal: %d" % motor_count)

    one = encode(1.0)
    if checker.send_with_retry([[one] * 7]) is None:
        print("No 'rpy_gain RX' log from spinal: is the firmware with the FP16 RX log flashed?")
        return 2

    print("\n%15s  %-5s %-9s %-16s %s" % ("float32 input", "fp16", "fp32", "decoded", "rounding error"))
    halves = [encode(value) for value in VALUES]
    for value, half in zip(VALUES, halves):
        source, decoded = to_float32(value), decode(half)
        # below the smallest normal FP16 (2^-14) only the absolute error is bounded
        error = ("%.3e (relative)" % (abs(decoded - source) / abs(source)) if abs(source) >= 2.0 ** -14
                 else "%.3e (absolute)" % abs(decoded - source))
        print("%15.9g  %04X  %08X  %-16.9g %s" % (source, half, float32_bits(decoded), decoded, error))

    print("\nDecoding in spinal:")
    ok = all([checker.expect_decoded(motors, "single entry") for motors in list(chunks(halves, 1))[:2]])
    print("  %-48s %s" % ("single entry (torque gains)", "OK" if ok else "FAILED"))
    if motor_count > 1:
        ok = all([checker.expect_decoded(motors, "per motor") for motors in chunks(halves, motor_count)])
        print("  %-48s %s" % ("%d entries (thrust gains)" % motor_count, "OK" if ok else "FAILED"))

    print("\nRejection in spinal (each case makes spinal log an error on purpose):")
    for name, half in (("+inf", 0x7C00), ("-inf", 0xFC00), ("quiet NaN", 0x7E00), ("signaling NaN", 0x7C01)):
        for position in (0, 6):
            motors = [[one] * 7]
            motors[0][position] = half
            checker.expect_rejected(motors, NON_FINITE_ERROR, "%s in %s" % (name, FIELDS[position]))
    wrong = 3 if motor_count == 2 else 2
    checker.expect_rejected([[one] * 7] * wrong, MOTOR_NUMBER_ERROR, "%d entries for %d motors" % (wrong, motor_count))

    if args.exhaustive:
        finite = [half for half in range(0x10000) if half & 0x7C00 != 0x7C00]
        messages = list(chunks(finite, motor_count))
        print("\nAll %d finite FP16 bit patterns in %d messages:" % (len(finite), len(messages)))
        for index, motors in enumerate(messages):
            if rospy.is_shutdown():
                return 2
            checker.expect_decoded(motors, "exhaustive")
            if (index + 1) % max(1, len(messages) // 10) == 0:
                print("  %5d / %d messages, %d failures" % (index + 1, len(messages), len(checker.failures)))

    print("\n%d values compared bit by bit, %d failures" % (checker.checked, len(checker.failures)))
    for failure in checker.failures[:20]:
        print("  FAILED " + failure)
    print("The gains in spinal now hold test values: reset spinal before any other use.")
    return 1 if checker.failures else 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except rospy.ROSInterruptException:
        sys.exit(2)
