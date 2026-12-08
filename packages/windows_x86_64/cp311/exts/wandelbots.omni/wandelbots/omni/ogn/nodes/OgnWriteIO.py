"""
This is the implementation of the OGN node defined in OgnWriteIO.ogn
"""

from wandelbots.omni.ogn import io_nodes
from wandelbots.omni.ogn.io_nodes import WritingState
from wandelbots.omni.ogn.OgnWriteIODatabase import OgnWriteIODatabase


class OgnWriteIOState(WritingState):
    bus = False


class OgnWriteIO:
    """
    Write an IO value to a controller.
    """

    @staticmethod
    def internal_state():
        """Returns an object that will contain per-node state information"""
        return OgnWriteIOState()

    @staticmethod
    def release(node):
        io_nodes.release(OgnWriteIODatabase, node)

    @staticmethod
    def update_node_version(context, node, old_version, new_version):
        return io_nodes.update_node_version(node, old_version, new_version)

    @staticmethod
    def compute(db: OgnWriteIODatabase) -> bool:
        """Compute the outputs from the current input"""
        return io_nodes.compute_write(db, db.per_instance_state)
