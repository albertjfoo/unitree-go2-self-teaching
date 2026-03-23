"""
sniff_range_info.py
Raw cyclonedds subscriber for rt/utlidar/range_info to diagnose QoS / IDL issues.
"""
import sys
import os
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from go2_connection import init_channel

from cyclonedds.domain import DomainParticipant
from cyclonedds.topic import Topic
from cyclonedds.sub import Subscriber, DataReader
from cyclonedds.qos import Qos, Policy
from cyclonedds.idl import IdlStruct
from cyclonedds.idl.types import float64, int32, uint32
import cyclonedds.idl.annotations as annotate

# Minimal PointStamped IDL matching geometry_msgs::msg::dds_::PointStamped_
@annotate.final
@annotate.autoid("sequential")
class Point_(IdlStruct, typename="geometry_msgs::msg::dds_::Point_"):
    x: float64
    y: float64
    z: float64

@annotate.final
@annotate.autoid("sequential")
class Time_(IdlStruct, typename="builtin_interfaces::msg::dds_::Time_"):
    sec: int32
    nanosec: uint32

@annotate.final
@annotate.autoid("sequential")
class Header_(IdlStruct, typename="std_msgs::msg::dds_::Header_"):
    stamp: Time_
    frame_id: str

@annotate.final
@annotate.autoid("sequential")
class PointStamped_(IdlStruct, typename="geometry_msgs::msg::dds_::PointStamped_"):
    header: Header_
    point: Point_


init_channel()

dp = DomainParticipant()

# Try both BEST_EFFORT and RELIABLE
for reliability in ["best_effort", "reliable"]:
    if reliability == "best_effort":
        qos = Qos(Policy.Reliability.BestEffort)
    else:
        qos = Qos(Policy.Reliability.Reliable(max_blocking_time=0))

    print(f"\nTrying {reliability} QoS...")
    try:
        topic = Topic(dp, 'rt/utlidar/range_info', PointStamped_, qos=qos)
        sub = Subscriber(dp)
        reader = DataReader(sub, topic, qos=qos)

        deadline = time.time() + 3.0
        received = 0
        while time.time() < deadline:
            samples = reader.take(N=10)
            for s in samples:
                if s is not None:
                    print(f"  [OK] front={s.point.x:.3f}  left={s.point.y:.3f}  right={s.point.z:.3f}")
                    received += 1
            time.sleep(0.05)

        if received == 0:
            print(f"  No samples received with {reliability}")
        else:
            print(f"  Received {received} samples")

    except Exception as e:
        print(f"  Error: {e}")
