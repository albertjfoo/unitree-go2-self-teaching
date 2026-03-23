"""
list_topics.py
Discover active DDS topics using cyclonedds participant introspection.
"""
import sys
import os
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from go2_connection import init_channel

from cyclonedds.core import Listener, WaitSet, ReadCondition, ViewState, InstanceState, SampleState
from cyclonedds.domain import DomainParticipant
from cyclonedds.builtin import BuiltinDataReader, BuiltinTopicDcpsSubscription, BuiltinTopicDcpsPublication

init_channel()

dp = DomainParticipant()

pub_reader = BuiltinDataReader(dp, BuiltinTopicDcpsPublication)
sub_reader = BuiltinDataReader(dp, BuiltinTopicDcpsSubscription)

print("Waiting 3s for DDS discovery...")
time.sleep(3)

print("\n=== Published Topics ===")
topics = {}
for sample in pub_reader.read(N=1000):
    if sample is not None and hasattr(sample, 'topic_name'):
        name = sample.topic_name
        dtype = getattr(sample, 'type_name', '?')
        topics[name] = dtype

for name in sorted(topics):
    if 'utlidar' in name or 'lidar' in name.lower() or 'range' in name.lower() or 'obstacle' in name.lower():
        print(f"  ** {name}  [{topics[name]}]")

print("\n--- All topics (utlidar / sport / state) ---")
for name in sorted(topics):
    if any(k in name for k in ('utlidar', 'sport', 'loco', 'range', 'obstacle', 'rt/')):
        print(f"  {name}  [{topics[name]}]")

print(f"\nTotal topics discovered: {len(topics)}")
