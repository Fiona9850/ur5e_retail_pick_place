"""Order orchestrator: turns /order messages into robot work with a behaviour tree (py_trees).

Subscribes  /order         (ur5e_retail_interfaces/msg/Order)        list of item names
Publishes   /order_status  (ur5e_retail_interfaces/msg/OrderStatus)  progress, latched

Orders are queued and done one after another. Items that are not in the store catalogue
(retail_scene.yaml) are rejected at once; the others get a pick-and-place subtree each.
"""
import collections
import os
import uuid

import py_trees
import rclpy
from py_trees.common import Status
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from ur5e_retail_gazebo.scene import load_scene
from ur5e_retail_interfaces.msg import Order, OrderStatus

from .behaviours import Context, build_order_tree
from .worker import Worker


class Orchestrator(Node):
    def __init__(self):
        super().__init__('orchestrator')
        self.declare_parameter('scene_file', '')
        self.declare_parameter('retries', 2)
        self.declare_parameter('tick_rate', 2.0)
        self.declare_parameter('tree_dot_dir', '/tmp/ur5e_order_trees')
        self.scene = load_scene(self.get_parameter('scene_file').value or None)
        self.catalogue = {it.name for it in self.scene.items}
        self.worker = Worker(self.scene, self.get_logger())

        latched = QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(OrderStatus, '/order_status', latched)
        self.create_subscription(Order, '/order', self.on_order, 10)
        self.queue = collections.deque()
        self.tree = None
        self.ctx = None
        self.order_id = ''
        self.items = []
        self.create_timer(1.0 / self.get_parameter('tick_rate').value, self.tick)
        self.report('IDLE', '', 'waiting for orders on /order')
        self.get_logger().info(f'orchestrator ready; catalogue: {sorted(self.catalogue)}')

    # ------------------------------------------------------------------ status
    def report(self, state: str, item: str, message: str):
        msg = OrderStatus(order_id=self.order_id, state=state, current_item=item, message=message)
        if self.ctx is not None:
            msg.completed = list(self.ctx.completed)
            msg.failed = list(self.ctx.failed)
        self.status_pub.publish(msg)
        self.get_logger().info(f'[{self.order_id or "-"}] {state:10s} {item:13s} {message}')

    # ------------------------------------------------------------------ orders
    def on_order(self, msg: Order):
        oid = msg.order_id or uuid.uuid4().hex[:6]
        self.queue.append((oid, list(msg.items)))
        self.get_logger().info(f'order {oid} received: {list(msg.items)} '
                               f'({len(self.queue)} in queue)')

    def start_next(self):
        self.order_id, items = self.queue.popleft()
        self.ctx = Context(self.worker, self.report)
        unknown = [i for i in items if i not in self.catalogue]
        self.items = [i for i in items if i in self.catalogue]
        self.ctx.failed.extend(unknown)
        if unknown:
            self.report('PERCEIVING', '', f'not in the store catalogue: {unknown}')
        if not self.items:
            self.finish()
            return
        root = build_order_tree(self.ctx, self.order_id, self.items,
                                self.get_parameter('retries').value)
        self.tree = py_trees.trees.BehaviourTree(root)
        self.tree.setup(timeout=5.0)
        self.get_logger().info('behaviour tree:\n' + py_trees.display.unicode_tree(root))
        self.save_tree_picture(root)
        self.report('PERCEIVING', '', f'starting order with {self.items}')

    def save_tree_picture(self, root):
        folder = self.get_parameter('tree_dot_dir').value
        if not folder:
            return
        try:
            os.makedirs(folder, exist_ok=True)
            py_trees.display.render_dot_tree(root, name=f'order_{self.order_id}',
                                             target_directory=folder)
        except Exception as e:  # graphviz missing etc.: not important
            self.get_logger().debug(f'could not render tree: {e}')

    def finish(self, tree_failed: bool = False):
        ctx = self.ctx
        # items the tree never reached (e.g. the first move failed) count as failed
        ctx.failed.extend(i for i in self.items if i not in ctx.completed and i not in ctx.failed)
        state = 'FAILED' if tree_failed or not ctx.completed else 'DONE'
        self.report(state, '', f'completed {ctx.completed}, failed {ctx.failed}')
        self.tree = None
        self.ctx = None

    def tick(self):
        if self.tree is None:
            if self.queue:
                self.start_next()
            return
        self.tree.tick()
        if self.tree.root.status in (Status.SUCCESS, Status.FAILURE):
            self.get_logger().info('final tree:\n' +
                                   py_trees.display.unicode_tree(self.tree.root, show_status=True))
            self.finish(tree_failed=self.tree.root.status == Status.FAILURE)


def main():
    rclpy.init()
    node = Orchestrator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.worker.node.destroy_node()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
