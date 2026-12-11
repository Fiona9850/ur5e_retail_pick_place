"""Send an order and follow its progress until it is finished.

    ros2 run ur5e_retail_orchestrator send_order red_can yellow_box
"""
import sys
import time
import uuid

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile

from ur5e_retail_interfaces.msg import Order, OrderStatus


def main():
    items = [a for a in sys.argv[1:] if not a.startswith('-')]
    if not items:
        print('usage: send_order ITEM [ITEM ...]   e.g. send_order red_can yellow_box')
        return 1
    rclpy.init()
    node = rclpy.create_node('send_order')
    oid = uuid.uuid4().hex[:6]
    done = {}

    def on_status(msg: OrderStatus):
        if msg.order_id != oid:
            return
        print(f'{msg.state:10s} {msg.current_item:13s} {msg.message}', flush=True)
        if msg.state in ('DONE', 'FAILED'):
            done['msg'] = msg

    latched = QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(OrderStatus, '/order_status', on_status, latched)
    pub = node.create_publisher(Order, '/order', 10)
    end = time.time() + 30
    while pub.get_subscription_count() == 0 and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.2)
    if pub.get_subscription_count() == 0:
        print('no orchestrator is listening on /order')
        return 1
    pub.publish(Order(order_id=oid, items=items))
    print(f'order {oid} sent: {items}', flush=True)
    while 'msg' not in done:
        rclpy.spin_once(node, timeout_sec=0.5)
    msg = done['msg']
    print(f'\nRESULT {msg.state}: completed {list(msg.completed)}, failed {list(msg.failed)}')
    node.destroy_node()
    rclpy.shutdown()
    return 0 if msg.state == 'DONE' and not msg.failed else 2


if __name__ == '__main__':
    sys.exit(main())
