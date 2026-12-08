"""Edits on the prim specs of one layer: internal references pointed elsewhere and
prim specs removed.

They change the layer directly, so none of them is an undo step.
"""

from pxr import Sdf


def prim_specs(layer: Sdf.Layer) -> list[Sdf.PrimSpec]:
    specs: list[Sdf.PrimSpec] = []

    def collect(path: Sdf.Path) -> None:
        if path.IsPrimPath():
            specs.append(layer.GetPrimAtPath(path))

    layer.Traverse(Sdf.Path.absoluteRootPath, collect)
    return specs


def internal_references_to(spec: Sdf.PrimSpec, target: Sdf.Path) -> list[Sdf.Reference]:
    return [
        reference
        for reference in spec.referenceList.GetAddedOrExplicitItems()
        if not reference.assetPath and reference.primPath == target
    ]


def has_internal_reference_to(layer: Sdf.Layer, target: Sdf.Path) -> bool:
    return any(internal_references_to(spec, target) for spec in prim_specs(layer))


def repoint_internal_references(
    layer: Sdf.Layer, old_target: Sdf.Path, new_target: Sdf.Path
) -> None:
    for spec in prim_specs(layer):
        for reference in internal_references_to(spec, old_target):
            spec.referenceList.ReplaceItemEdits(
                reference,
                Sdf.Reference(
                    "", new_target, reference.layerOffset, reference.customData
                ),
            )


def remove_prim_spec(layer: Sdf.Layer, path: Sdf.Path) -> None:
    if layer.GetPrimAtPath(path) is None:
        return
    edit = Sdf.BatchNamespaceEdit()
    edit.Add(path, Sdf.Path.emptyPath)
    layer.Apply(edit)


def remove_prim_spec_if_empty(layer: Sdf.Layer, path: Sdf.Path) -> None:
    spec = layer.GetPrimAtPath(path)
    if spec is not None and not spec.nameChildren and not spec.properties:
        remove_prim_spec(layer, path)
