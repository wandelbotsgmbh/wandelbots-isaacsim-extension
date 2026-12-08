"""
This is the implementation of the OGN node defined in OgnOnIOChange.ogn
"""

from wandelbots.omni.ogn import io_nodes
from wandelbots.omni.ogn.io_nodes import WatchingState
from wandelbots.omni.ogn.OgnOnIOChangeDatabase import OgnOnIOChangeDatabase


class OgnOnIOChangeState(WatchingState):
    bus = False


class OgnOnIOChange:
    """
    Triggers once the selected IO value changes.
    """

    @staticmethod
    def internal_state():
        """Returns an object that will contain per-node state information"""
        return OgnOnIOChangeState()

    @staticmethod
    def release(node):
        io_nodes.release(OgnOnIOChangeDatabase, node)

    @staticmethod
    def update_node_version(context, node, old_version, new_version):
        return io_nodes.update_node_version(node, old_version, new_version)

    @staticmethod
    def compute(db: OgnOnIOChangeDatabase) -> bool:
        """Compute the outputs from the current input"""
        return io_nodes.compute_on_change(db, db.per_instance_state)
