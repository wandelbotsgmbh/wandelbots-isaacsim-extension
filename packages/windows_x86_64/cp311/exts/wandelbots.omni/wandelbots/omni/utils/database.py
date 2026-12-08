import json
import os
from dataclasses import dataclass, field
from collections.abc import MutableMapping
import carb


def data_file_path(file_name: str, folder_name: str = "wandelbots") -> str:
    """Path of *file_name* in Kit's data folder, whose folder is created."""
    data_path = carb.tokens.get_tokens_interface().resolve("${data}")
    folder = os.path.join(data_path, folder_name)
    os.makedirs(folder, exist_ok=True)
    return os.path.join(folder, file_name)


def get_or_create_data_file(file_name: str, folder_name: str = "wandelbots") -> str:
    """Path of *file_name* in Kit's data folder, created as an empty JSON object
    when it does not exist yet."""
    file_path = data_file_path(file_name, folder_name)
    if not os.path.exists(file_path):
        with open(file_path, "w") as f:
            json.dump({}, f)
        carb.log_verbose(f"File created at {file_path}")
    return file_path


class BaseStore:
    def __init__(self, file_name: str, folder_name: str = "wandelbots"):
        self._file_name = file_name
        self._folder_name = folder_name
        self._file_path = get_or_create_data_file(self._file_name)
        self._data = self.load_data() or {}

    def load_data(self):
        if not os.path.exists(self._file_path):
            carb.log_verbose(
                f"Store file not found at {self._file_path}, returning empty data."
            )
            return {}
        with open(self._file_path, "r") as f:
            try:
                return json.load(f)
            except json.JSONDecodeError:
                carb.log_error(f"Failed to decode JSON from {self._file_path}")
                return {}

    def save_data(self):
        try:
            with open(self._file_path, "w") as f:
                json.dump(self._data, f)
        except (OSError, TypeError, ValueError) as e:
            raise IOError(f"Could not write {self._file_path}: {e}") from e

    def clear(self):
        carb.log_verbose(f"Clearing {self._file_path}")
        self._data.clear()
        self.save_data()


@dataclass
class InMemoryDatabase(MutableMapping):
    data: dict = field(default_factory=dict)

    def __getitem__(self, key):
        current_node = self.data
        parts = key.split(".")
        for part in parts:
            current_node = current_node.get(part, {})
        return current_node

    def __setitem__(self, key, value):
        parts = key.split(".")
        current_node = self.data
        for part in parts[:-1]:
            current_node = current_node.setdefault(part, {})
        current_node[parts[-1]] = value

    def __delitem__(self, key):
        parts = key.split(".")
        current_node = self.data
        for part in parts[:-1]:
            current_node = current_node[part]
        del current_node[parts[-1]]

    @staticmethod
    def _is_dict_empty_or_none(value: dict) -> bool:
        return not value

    def __contains__(self, key):
        current_node = self.data
        parts = key.split(".")
        current_node_found = not InMemoryDatabase._is_dict_empty_or_none(current_node)
        if not current_node_found:
            return False

        for part in parts:
            current_node = current_node.get(part, {})
            if InMemoryDatabase._is_dict_empty_or_none(current_node):
                return False
        return current_node_found

    def __iter__(self):
        return iter(self.data)

    def __len__(self):
        return len(self.data)

    def __repr__(self):
        return repr(self.data)

    def clear_all(self):
        carb.log_verbose("Clearing host database")
        self.data.clear()
