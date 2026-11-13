#!/usr/bin/env python3

import argparse
import struct
import sys
import threading

import rospy
import rostopic
import yaml


def decode_field(value, field_type):
    if field_type.endswith("]"):
        element_type = field_type.split("[", 1)[0]
        return [decode_field(element, element_type) for element in value]
    if field_type == "int16":
        return struct.unpack("<e", struct.pack("<h", value))[0]
    if field_type in ("time", "duration"):
        return {"secs": value.secs, "nsecs": value.nsecs}
    if hasattr(value, "_slot_types"):
        return decoded_message(value)
    return value


def decoded_message(message):
    return {
        name: decode_field(getattr(message, name), field_type)
        for name, field_type in zip(message.__slots__, message._slot_types)
    }


def format_message(message):
    return yaml.safe_dump(
        decoded_message(message), default_flow_style=False, sort_keys=False, allow_unicode=True
    ) + "---\n"


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Echo a ROS topic, interpreting every int16 field as IEEE 754 FP16.",
        epilog="Only use on topics whose int16 fields contain FP16 bits; other field types are unchanged.",
    )
    parser.add_argument("topic", help="Topic name; its message type is discovered automatically")
    parser.add_argument("-n", "--count", type=int, help="Exit after displaying this many messages")
    parser.add_argument("-c", "--clear", action="store_true",
                        help="Clear the screen before displaying each message, like rostopic echo -c")
    args = parser.parse_args(rospy.myargv(argv=argv)[1:])
    if args.count is not None and args.count <= 0:
        parser.error("--count must be greater than zero")

    try:
        rospy.init_node("fp16_echo", anonymous=True)
        topic = rospy.resolve_name(args.topic)
        message_class, real_topic, field_filter = rostopic.get_topic_class(topic, blocking=True)
        if message_class is None:
            if rospy.is_shutdown():
                return 0
            rospy.logerr("Cannot determine the message type for %s", topic)
            return 1
        if field_filter is not None:
            rospy.logerr("Specify a topic name, not a topic/field path: %s", topic)
            return 1

        received = 0
        lock = threading.Lock()

        def callback(message):
            nonlocal received
            with lock:
                if args.count is not None and received >= args.count:
                    return
                try:
                    prefix = "\033[2J\033[;H" if args.clear else ""
                    sys.stdout.write(prefix + format_message(message))
                    sys.stdout.flush()
                except BrokenPipeError:
                    rospy.signal_shutdown("Output pipe closed")
                    return
                received += 1
                if received == args.count:
                    rospy.signal_shutdown("Requested message count reached")

        subscriber = rospy.Subscriber(real_topic, message_class, callback)
        try:
            rospy.spin()
        finally:
            subscriber.unregister()
        return 0
    except rospy.ROSInterruptException:
        return 0
    except (rospy.ROSException, rostopic.ROSTopicException) as error:
        rospy.logerr("FP16 echo failed: %s", error)
        return 1


if __name__ == "__main__":
    sys.exit(main())
