"""
test_range_sub.py
Compare range_info vs cloud subscription — if cloud works but range_info doesn't,
it's an IDL typename issue. Also tries a custom PointStamped_ with :: colons.
"""
import sys
import os
import time
import threading

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from go2_connection import init_channel
from unitree_sdk2py.core.channel import ChannelFactory, ChannelSubscriber
from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import PointCloud2_
from unitree_sdk2py.idl.geometry_msgs.msg.dds_ import PointStamped_

import cyclonedds.idl as idl
import cyclonedds.idl.annotations as annotate
import cyclonedds.idl.types as types

# Custom PointStamped_ with :: colons typename (matching robot's published type name)
@annotate.final
@annotate.autoid("sequential")
class Time_C(idl.IdlStruct, typename="builtin_interfaces::msg::dds_::Time_"):
    sec: types.int32
    nanosec: types.uint32

@annotate.final
@annotate.autoid("sequential")
class Header_C(idl.IdlStruct, typename="std_msgs::msg::dds_::Header_"):
    stamp: Time_C
    frame_id: str

@annotate.final
@annotate.autoid("sequential")
class Point_C(idl.IdlStruct, typename="geometry_msgs::msg::dds_::Point_"):
    x: types.float64
    y: types.float64
    z: types.float64

@annotate.final
@annotate.autoid("sequential")
class PointStamped_C(idl.IdlStruct, typename="geometry_msgs::msg::dds_::PointStamped_"):
    header: Header_C
    point: Point_C


cloud_count   = 0
range_count   = 0
range_c_count = 0

def on_cloud(msg):
    global cloud_count
    cloud_count += 1

def on_range(msg):
    global range_count
    range_count += 1
    print(f"  [range unitree] front={msg.point.x:.2f} left={msg.point.y:.2f} right={msg.point.z:.2f}")

def on_range_c(msg):
    global range_c_count
    range_c_count += 1
    print(f"  [range colon]   front={msg.point.x:.2f} left={msg.point.y:.2f} right={msg.point.z:.2f}")


init_channel()

sub_cloud   = ChannelSubscriber('rt/utlidar/cloud', PointCloud2_)
sub_range   = ChannelSubscriber('rt/utlidar/range_info', PointStamped_)
sub_range_c = ChannelSubscriber('rt/utlidar/range_info', PointStamped_C)

sub_cloud.Init(on_cloud, 10)
sub_range.Init(on_range, 10)
sub_range_c.Init(on_range_c, 10)

print("Listening for 10 seconds...")
time.sleep(10)

print(f"\nResults:")
print(f"  rt/utlidar/cloud      (PointCloud2_)    : {cloud_count} msgs")
print(f"  rt/utlidar/range_info (unitree dots IDL): {range_count} msgs")
print(f"  rt/utlidar/range_info (colon IDL)       : {range_c_count} msgs")
