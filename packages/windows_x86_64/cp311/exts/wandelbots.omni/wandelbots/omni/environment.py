from wandelbots.omni.utils.database import InMemoryDatabase
from decouple import Config, RepositoryEnv
import os

host_database = InMemoryDatabase()


def find_env_file(start_path):
    for root, dirs, files in os.walk(start_path):
        if ".env" in files:
            return os.path.join(root, ".env")
    return None


def load_env() -> Config | None:
    start_path = os.path.dirname(os.path.dirname(os.path.dirname(__file__)))
    env_path = find_env_file(start_path)

    if env_path is None:
        return None

    config = Config(RepositoryEnv(env_path))
    return config


def config_file_path(filename: str) -> str | None:
    """Path of *filename* in the extension's config folder, or None when the
    file does not exist."""
    start_path = os.path.dirname(os.path.dirname(os.path.dirname(__file__)))
    config_path = os.path.join(start_path, "config", filename)
    return config_path if os.path.isfile(config_path) else None
