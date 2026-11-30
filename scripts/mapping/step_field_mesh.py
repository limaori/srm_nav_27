"""OCCT assembly traversal and compact, metre-based Gazebo STL output."""

from collections import Counter

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_AsciiString, TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_LabelSequence, TDF_Tool
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool


def _name(label):
    attribute = TDataStd_Name()
    return attribute.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), attribute) else ""


def _entry(label):
    entry = TCollection_AsciiString()
    TDF_Tool.Entry_s(label, entry)
    return entry.ToCString()


def _placement(location):
    transform = location.Transformation()
    return (
        np.array([[transform.Value(i, j) for j in range(1, 4)] for i in range(1, 4)]),
        np.asarray(transform.TranslationPart().Coord()),
    )


def _tessellate(shape, deflection):
    mesh_operation = BRepMesh_IncrementalMesh(shape, deflection, False, 0.35, False)
    if not mesh_operation.IsDone():
        raise ValueError("OCCT tessellation did not finish")
    blocks = []
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    while explorer.More():
        face = TopoDS.Face_s(explorer.Current())
        explorer.Next()
        location = TopLoc_Location()
        mesh = BRep_Tool.Triangulation_s(face, location)
        if mesh is None or mesh.NbTriangles() == 0:
            continue
        transform = location.Transformation()
        vertices = np.array([mesh.Node(i).Transformed(transform).Coord()
                             for i in range(1, mesh.NbNodes() + 1)])
        triangles = np.array([mesh.Triangle(i).Get()
                              for i in range(1, mesh.NbTriangles() + 1)]) - 1
        if face.Orientation() == TopAbs_REVERSED:
            triangles = triangles[:, [0, 2, 1]]
        blocks.append(vertices[triangles])
    if not blocks:
        raise ValueError("STEP definition has no triangles")
    return np.concatenate(blocks).astype(np.float32)


def read_assembly(source, deflection_mm):
    reader = STEPCAFControl_Reader()
    reader.SetColorMode(False)
    reader.SetPropsMode(False)
    reader.SetLayerMode(False)
    reader.SetGDTMode(False)
    reader.SetSHUOMode(False)
    document = TDocStd_Document(TCollection_ExtendedString("MDTV-XCAF"))
    if reader.ReadFile(str(source)) != IFSelect_RetDone or not reader.Transfer(document):
        raise ValueError(f"could not read STEP assembly {source}")
    # The XCAF document owns the transferred topology. Release the STEP entity graph
    # before meshing, especially for the 624 MiB UC assembly.
    del reader
    tool = XCAFDoc_DocumentTool.ShapeTool_s(document.Main())
    roots = TDF_LabelSequence()
    tool.GetFreeShapes(roots)
    definitions, instances = {}, []

    def visit(label, parent):
        definition = TDF_Label()
        if tool.GetReferredShape_s(label, definition):
            location = parent.Multiplied(tool.GetLocation_s(label))
        else:
            definition, location = label, parent
        children = TDF_LabelSequence()
        tool.GetComponents_s(definition, children)
        if children.Length():
            for index in range(1, children.Length() + 1):
                visit(children.Value(index), location)
            return
        key = _entry(definition)
        if key not in definitions:
            name = _name(definition)
            shape = tool.GetShape_s(definition)
            definitions[key] = name, _tessellate(shape, deflection_mm)
        rotation, offset = _placement(location)
        instances.append((key, rotation, offset))

    for index in range(1, roots.Length() + 1):
        visit(roots.Value(index), TopLoc_Location())
    return definitions, instances


def triangles_and_normals(triangles):
    edges = triangles[:, 1:] - triangles[:, :1]
    normal = np.cross(edges[:, 0], edges[:, 1])
    area2 = np.linalg.norm(normal, axis=1)
    valid = area2 > 1e-10
    return triangles[valid], normal[valid] / area2[valid, None]


def write_stl(path, triangles):
    triangles, normals = triangles_and_normals(triangles)
    dtype = np.dtype([("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("attributes", "<u2")])
    records = np.zeros(len(triangles), dtype=dtype)
    records["normal"] = normals
    records["vertices"] = triangles
    with path.open("wb") as output:
        output.write(b"SRM27 official STEP field, metres".ljust(80, b"\0"))
        output.write(len(records).to_bytes(4, "little"))
        records.tofile(output)
    return len(records)


def assembly_counts(definitions, instances):
    counts = Counter(key for key, _, _ in instances)
    return {key: {"name": name, "instances": counts[key], "unique_triangles": len(triangles)}
            for key, (name, triangles) in definitions.items()}
