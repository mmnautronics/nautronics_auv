import sys

import py_trees
import py_trees_ros
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.task import Future


class MissionRunner:

    def __init__(self, node, ctx, root, label):
        self.node = node
        self.ctx = ctx
        self.root = root
        self.label = label
        self.tree = py_trees_ros.trees.BehaviourTree(root=root, unicode_tree_debug=False)
        self.last_tip = None
        self.last_report = 0.0
        self.done = Future()

    def setup(self):
        self.tree.setup(node=self.node, timeout=15.0)
        self.node.get_logger().info('\n' + py_trees.display.unicode_tree(self.root))
        self.tree.tick_tock(period_ms=1000.0 / self.ctx.p['tick_hz'],
                            post_tick_handler=self.after_tick)

    def after_tick(self, tree):
        log = self.node.get_logger()
        tip = self.root.tip()
        now = self.ctx.now()
        if tip is not None and (tip is not self.last_tip or now - self.last_report > 3.0):
            if tip is not self.last_tip:
                log.info(f'▶ {tip.name}')
            elif tip.feedback_message:
                log.info(f'  {tip.name}: {tip.feedback_message}')
            self.last_tip = tip
            self.last_report = now
        status = self.root.status
        if status in (py_trees.common.Status.SUCCESS, py_trees.common.Status.FAILURE):
            self.tree.timer.cancel()
            if status == py_trees.common.Status.SUCCESS:
                log.info(f'{self.label} TAMAMLANDI')
            else:
                self.ctx.cancel_goal()
                failed = self._failed_leaf(self.root)
                reason = f'{failed.name}: {failed.feedback_message}' if failed else '?'
                log.error(f'{self.label} BAŞARISIZ ({reason}); hareket durduruldu')
            log.info('\n' + py_trees.display.unicode_tree(self.root, show_status=True))
            self.done.set_result(status == py_trees.common.Status.SUCCESS)

    def _failed_leaf(self, behaviour):
        for child in behaviour.iterate():
            if child.status == py_trees.common.Status.FAILURE and not child.children:
                return child
        return None


def load_params(node, defaults):
    params = {}
    for name, default in defaults.items():
        node.declare_parameter(name, default)
        params[name] = node.get_parameter(name).value
    return params


def run_mission(node_name, defaults, make_context, create_tree, label, args=None):
    rclpy.init(args=args)
    node = Node(node_name)
    ctx = make_context(load_params(node, defaults))
    runner = MissionRunner(node, ctx, create_tree(ctx), label)
    ok = False
    try:
        runner.setup()
        rclpy.spin_until_future_complete(node, runner.done)
        ok = bool(runner.done.done() and runner.done.result())
    except (KeyboardInterrupt, ExternalShutdownException):
        if ctx.node is not None:
            ctx.cancel_goal()
    finally:
        runner.tree.shutdown()
        rclpy.try_shutdown()
    sys.exit(0 if ok else 1)
