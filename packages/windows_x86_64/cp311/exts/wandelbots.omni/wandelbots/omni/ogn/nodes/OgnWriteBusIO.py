"""
This is the implementation of the OGN node defined in OgnWriteBusIO.ogn
"""

from wandelbots.omni.ogn import io_nodes
from wandelbots.omni.ogn.io_nodes import WritingState
from wandelbots.omni.ogn.OgnWriteBusIODatabase import OgnWriteBusIODatabase


class OgnWriteBusIOState(WritingState):
    bus = True


class OgnWriteBusIO:
    """
    Write a Bus IO value to a cell.
    """

    @staticmethod
    def internal_state():
        """Returns an object that will contain per-node state information"""
        return OgnWriteBusIOState()

    @staticmethod
    def release(node):
        io_nodes.release(OgnWriteBusIODatabase, node)

    @staticmethod
    def update_node_version(context, node, old_version, new_version):
        return io_nodes.update_node_version(node, old_version, new_version)

    @staticmethod
    def compute(db: OgnWriteBusIODatabase) -> bool:
        """Compute the outputs from the current input"""
        return io_nodes.compute_write(db, db.per_instance_state)
