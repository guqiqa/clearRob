#!/usr/bin/env python3
"""按 config/interface_register.yaml 校验 ROS 2 接口（存在性/类型/拥有者/发布者数量/QoS/坐标系/频率）。

用法:
  python3 scripts/check_ros_interfaces.py --mode sim|dry_run|bench|hardware [--rate] [--timeout 10]
退出码 0 表示全部 PASS（reserved 缺失记 SKIP，deprecated 记 WARN）。
"""

import argparse
import sys
import time

import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import QoSReliabilityPolicy


class Checker(Node):
    def __init__(self):
        super().__init__('interface_checker')
        self.samples = {}

    def topic_infos(self, name):
        try:
            return list(self.get_publishers_info_by_topic(name))
        except Exception:
            return []

    def service_infos(self, name):
        try:
            return list(self.get_service_names_and_types())
        except Exception:
            return []


def get_message_class(type_str):
    from rosidl_runtime_py.utilities import get_message
    return get_message(type_str)


def sample_messages(node, name, type_str, duration=2.0, limit=60):
    msg_cls = get_message_class(type_str)
    got = []
    sub = node.create_subscription(msg_cls, name, lambda m: got.append(m), 10)
    end = time.time() + duration
    while time.time() < end and len(got) < limit:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_subscription(sub)
    return got


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--register', default='/root/nav_ws/src/config/interface_register.yaml')
    ap.add_argument('--mode', default='sim', choices=['sim', 'dry_run', 'bench', 'hardware'])
    ap.add_argument('--timeout', type=float, default=12.0)
    ap.add_argument('--rate', action='store_true', help='采样 2s 校验 rate_hz')
    args = ap.parse_args()

    reg = yaml.safe_load(open(args.register, encoding='utf-8'))
    rclpy.init()
    node = Checker()

    topics_cfg = reg.get('topics', [])
    services_cfg = reg.get('services', [])

    # 等待 active 话题/服务就绪
    deadline = time.time() + args.timeout
    while time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        ns = dict(node.get_topic_names_and_types())
        sv = dict(node.get_service_names_and_types())
        missing = []
        for e in topics_cfg:
            if e.get('status') == 'active':
                if e['name'] not in ns or e['type'] not in [t for t in ns[e['name']]]:
                    missing.append(e['name'])
        for e in services_cfg:
            if e.get('status') == 'active':
                if e['name'] not in sv or e['type'] not in sv[e['name']]:
                    missing.append(e['name'])
        if not missing:
            break
        time.sleep(0.3)

    ns = dict(node.get_topic_names_and_types())
    sv = dict(node.get_service_names_and_types())
    rows = []
    failed = 0
    warned = 0
    skipped = 0

    def add(status, name, detail):
        nonlocal failed, warned, skipped
        if status == 'FAIL':
            failed += 1
        elif status == 'WARN':
            warned += 1
        elif status == 'SKIP':
            skipped += 1
        rows.append((status, name, detail))

    for e in topics_cfg:
        name = e['name']
        typ = e['type']
        status_cfg = e.get('status', 'active')
        present = name in ns
        type_ok = present and typ in ns[name]
        if status_cfg == 'active':
            if not present:
                add('FAIL', name, '话题不存在')
                continue
            if not type_ok:
                add('FAIL', name, '类型不匹配: ' + ','.join(ns[name]))
                continue
        elif status_cfg == 'reserved':
            if not present:
                add('SKIP', name, '预留接口未启用')
                continue
            if not type_ok:
                add('FAIL', name, '预留接口类型不匹配: ' + ','.join(ns[name]))
                continue
            add('PASS', name, '预留接口已存在且类型正确')
            continue
        elif status_cfg == 'input':
            if present and not type_ok:
                add('FAIL', name, '输入话题类型不匹配')
                continue
            add('PASS', name, '输入话题（无发布者要求）')
            continue
        elif status_cfg == 'deprecated':
            if present:
                add('WARN', name, '弃用接口仍存在')
            continue

        infos = node.topic_infos(name)
        pub_count = len(infos)
        expect = e.get('publishers', {}).get(args.mode)
        detail = 'pubs=%d' % pub_count
        if expect is not None and pub_count != expect:
            add('FAIL', name, detail + ' 期望 ' + str(expect))
            continue
        owners = e.get('owner')
        if owners and pub_count > 0:
            names = [i.node_name for i in infos]
            if not any(any(o in n for n in names) for o in owners):
                add('FAIL', name, '拥有者不符: ' + ','.join(names))
                continue
            detail += ' owner=' + ','.join(names)

        qos_expect = e.get('qos')
        if qos_expect and pub_count > 0:
            rels = [i.qos_profile.reliability for i in infos]
            want = QoSReliabilityPolicy.RELIABLE if qos_expect == 'reliable' else QoSReliabilityPolicy.BEST_EFFORT
            if any(r != want for r in rels):
                add('FAIL', name, 'QoS 不符: ' + ','.join(str(r) for r in rels))
                continue
            detail += ' qos=' + qos_expect

        frame = e.get('frame')
        if frame:
            msgs = sample_messages(node, name, typ, 1.5)
            if not msgs:
                add('FAIL', name, '无法采样消息做 frame 校验')
                continue
            m = msgs[0]
            fid = getattr(getattr(m, 'header', None), 'frame_id', '')
            cid = getattr(m, 'child_frame_id', '')
            if fid != frame.get('frame_id'):
                add('FAIL', name, 'frame_id=%r 期望 %r' % (fid, frame.get('frame_id')))
                continue
            if frame.get('child_frame_id') and cid != frame['child_frame_id']:
                add('FAIL', name, 'child_frame_id=%r 期望 %r' % (cid, frame['child_frame_id']))
                continue
            detail += ' frame=' + fid

        rate_hz = e.get('rate_hz')
        if args.rate and rate_hz and pub_count > 0:
            t0 = time.time()
            msgs = sample_messages(node, name, typ, 2.0, 200)
            dt = time.time() - t0
            measured = len(msgs) / dt if dt > 0 else 0.0
            if measured < rate_hz * 0.5:
                add('FAIL', name, '频率 %.1f Hz 低于期望 %.1f' % (measured, rate_hz))
                continue
            detail += ' rate=%.1fHz' % measured

        add('PASS', name, detail)

    for e in services_cfg:
        name = e['name']
        status_cfg = e.get('status', 'active')
        present = name in sv
        if status_cfg == 'active':
            if not present:
                add('FAIL', name, '服务不存在')
            elif e['type'] not in sv[name]:
                add('FAIL', name, '服务类型不匹配')
            else:
                add('PASS', name, '服务存在')
        elif status_cfg == 'reserved':
            if present:
                add('PASS', name, '预留服务已存在')
            else:
                add('SKIP', name, '预留服务未启用')
        elif status_cfg == 'deprecated':
            if present:
                add('WARN', name, '弃用服务仍存在')

    print('')
    print('mode=%-8s register=%s' % (args.mode, args.register))
    print('%-6s %-34s %s' % ('状态', '接口', '说明'))
    for status, name, detail in rows:
        print('%-6s %-34s %s' % (status, name, detail))
    print('')
    print('结果: PASS=%d FAIL=%d WARN=%d SKIP=%d' % (
        len([r for r in rows if r[0] == 'PASS']), failed, warned, skipped))
    node.destroy_node()
    rclpy.shutdown()
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())