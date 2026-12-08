"""
This is the implementation of the OGN node defined in OgnReadBusIO.ogn
"""

from wandelbots.omni.ogn import io_nodes
from wandelbots.omni.ogn.io_nodes import WatchingState
from wandelbots.omni.ogn.OgnReadBusIODatabase import OgnReadBusIODatabase


class OgnReadBusIOState(WatchingState):
    bus = True


class OgnReadBusIO:
    """
    Read a Bus IO value from a cell.
    """

    @staticmethod
    def internal_state():
        """Returns an object that will contain per-node state information"""
        return OgnReadBusIOState()

    @staticmethod
    def release(node):
        io_nodes.release(OgnReadBusIODatabase, node)

    @staticmethod
    def update_node_version(context, node, old_version, new_version):
        return io_nodes.update_node_version(node, old_version, new_version)

    @staticmethod
    def compute(db: OgnReadBusIODatabase) -> bool:
        """Compute the outputs from the current input"""
        return io_nodes.compute_read(db, db.per_instance_state)
