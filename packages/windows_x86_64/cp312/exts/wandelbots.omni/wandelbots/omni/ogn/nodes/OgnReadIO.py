"""
This is the implementation of the OGN node defined in OgnReadIO.ogn
"""

from wandelbots.omni.ogn import io_nodes
from wandelbots.omni.ogn.io_nodes import WatchingState
from wandelbots.omni.ogn.OgnReadIODatabase import OgnReadIODatabase


class OgnReadIOState(WatchingState):
    bus = False


class OgnReadIO:
    """
    Read an IO value from a controller.
    """

    @staticmethod
    def internal_state():
        """Returns an object that will contain per-node state information"""
        return OgnReadIOState()

    @staticmethod
    def release(node):
        io_nodes.release(OgnReadIODatabase, node)

    @staticmethod
    def update_node_version(context, node, old_version, new_version):
        return io_nodes.update_node_version(node, old_version, new_version)

    @staticmethod
    def compute(db: OgnReadIODatabase) -> bool:
        """Compute the outputs from the current input"""
        return io_nodes.compute_read(db, db.per_instance_state)
