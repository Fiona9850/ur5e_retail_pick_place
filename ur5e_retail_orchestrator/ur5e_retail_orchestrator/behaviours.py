"""py_trees behaviours and the tree built for one order.

Slow actions (MoveIt, perception, gripper) run in a background thread, so a tick never
blocks: the behaviour returns RUNNING until the thread is finished, then SUCCESS or FAILURE.

Tree for an order ["red_can", "yellow_box"]:

    Order (Sequence)
    ├── go to observe pose
    ├── red_can (Selector)
    │   ├── retry red_can (Retry x2)
    │   │   └── attempt (Selector)
    │   │       ├── pick & place (Sequence): observe -> locate -> pick -> place -> mark done
    │   │       └── recover (Sequence): release + observe -> FAILURE (so Retry tries again)
    │   └── give up on red_can (mark failed, SUCCESS so the order continues)
    ├── yellow_box ... (same)
    └── back to observe pose
"""
import threading
from typing import Callable, List

import py_trees
from py_trees.common import Status


class Context:
    """State shared by all behaviours of one order."""

    def __init__(self, worker, report: Callable[..., None]):
        self.worker = worker
        self.report = report          # report(state, item, message) -> publishes OrderStatus
        self.completed: List[str] = []
        self.failed: List[str] = []


class Job(py_trees.behaviour.Behaviour):
    """Runs `fn()` in a thread. FAILURE if it raises."""

    def __init__(self, name: str, fn: Callable[[], None]):
        super().__init__(name)
        self.fn = fn
        self.thread = None
        self.error = None

    def initialise(self):
        self.error = None
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        try:
            self.fn()
        except Exception as e:  # any failure becomes a FAILURE status
            self.error = e

    def update(self) -> Status:
        if self.thread is not None and self.thread.is_alive():
            return Status.RUNNING
        if self.error is not None:
            self.feedback_message = str(self.error)
            self.logger.warning(f'{self.name} failed: {self.error}')
            return Status.FAILURE
        return Status.SUCCESS


class Do(py_trees.behaviour.Behaviour):
    """Instant bookkeeping step (always SUCCESS)."""

    def __init__(self, name: str, fn: Callable[[], None]):
        super().__init__(name)
        self.fn = fn

    def update(self) -> Status:
        self.fn()
        return Status.SUCCESS


def item_subtree(ctx: Context, item: str, retries: int) -> py_trees.behaviour.Behaviour:
    w = ctx.worker

    def step(state):
        return lambda s: ctx.report(state, item, s)

    def observe():
        ctx.report('PERCEIVING', item, 'moving out of the camera view')
        w.move_named()

    def locate():
        ctx.report('PERCEIVING', item, 'looking for the item')
        w.locate(item)

    def pick():
        w.pick(item, step('PICKING'))

    def place():
        w.place(item, step('PLACING'))

    def done():
        ctx.completed.append(item)
        ctx.report('PLACING', item, 'in the tote')

    def recover():
        ctx.report('PICKING', item, 'recovering after a failure')
        w.recover(item)

    def give_up():
        ctx.failed.append(item)
        ctx.report('PICKING', item, f'gave up on {item}')

    pick_and_place = py_trees.composites.Sequence('pick & place', memory=True, children=[
        Job('observe', observe), Job(f'locate {item}', locate), Job(f'pick {item}', pick),
        Job(f'place {item}', place), Do('mark done', done)])
    recover_seq = py_trees.composites.Sequence('recover', memory=True, children=[
        Job('release + observe', recover), py_trees.behaviours.Failure('attempt failed')])
    attempt = py_trees.composites.Selector('attempt', memory=True,
                                           children=[pick_and_place, recover_seq])
    retry = py_trees.decorators.Retry(f'retry {item}', child=attempt, num_failures=retries)
    return py_trees.composites.Selector(item, memory=True, children=[
        retry, Do(f'give up on {item}', give_up)])


def build_order_tree(ctx: Context, order_id: str, items: List[str],
                     retries: int = 2) -> py_trees.behaviour.Behaviour:
    w = ctx.worker
    children = [Job('go to observe pose', w.move_named)]
    children += [item_subtree(ctx, it, retries) for it in items]
    children.append(Job('back to observe pose', w.move_named))
    return py_trees.composites.Sequence(f'Order {order_id}', memory=True, children=children)
