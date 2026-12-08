"""The extension's side of nova-sim-sdk.

Only this package imports ``nova_sim_sdk``. ``session`` keeps the SDK's stores
(providers, tokens, custom instances, the host-to-provider lookup) and turns
its records into the extension's models; ``hosts`` checks and compares host
names; ``io`` watches and writes controller and bus IOs; ``errors`` holds the
errors it raises and ``describe`` for messages.
"""

import nova_sim_sdk

# The built-in production provider. Tokens stored under this id belong to it.
DEFAULT_PROVIDER_ID = nova_sim_sdk.default_auth_config_entry().identifier
