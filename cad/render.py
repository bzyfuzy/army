"""Off-screen renders of the assembly for review: cad/out/render_*.png

    .venv/Scripts/python cad/render.py            # selected concept: iso/rear/front/top/exploded/mech
    .venv/Scripts/python cad/render.py --concepts # + iso of every exterior concept (A/B/C)
"""
from __future__ import annotations

import sys
from pathlib import Path

import vtk

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from bzycad.assembly import build  # noqa: E402

EXPLODE = {"base": (0, 0, 0), "link1": (0, 0, 60), "link2": (0, 0, 120), "link3": (60, -60, 180),
           "link4": (120, -90, 180), "link5": (180, -120, 180), "link6": (240, -120, 180)}


def actor(shape, color):
    verts, tris = shape.tessellate(0.15, 0.3)
    pts = vtk.vtkPoints()
    for v in verts:
        pts.InsertNextPoint(v.x, v.y, v.z)
    cells = vtk.vtkCellArray()
    for t in tris:
        cells.InsertNextCell(3, t)
    pd = vtk.vtkPolyData()
    pd.SetPoints(pts)
    pd.SetPolys(cells)
    nrm = vtk.vtkPolyDataNormals()
    nrm.SetInputData(pd)
    nrm.SetFeatureAngle(35)
    m = vtk.vtkPolyDataMapper()
    m.SetInputConnection(nrm.GetOutputPort())
    a = vtk.vtkActor()
    a.SetMapper(m)
    a.GetProperty().SetColor(*color)
    a.GetProperty().SetSpecular(0.25)
    a.GetProperty().SetSpecularPower(20)
    return a


def render(parts, path, view, size=(1400, 1400), explode=False, filt=None):
    ren = vtk.vtkRenderer()
    ren.SetBackground(0.80, 0.81, 0.83)          # neutral studio grey: red/black/graphite all read
    ren.SetBackground2(0.97, 0.97, 0.98)
    ren.GradientBackgroundOn()
    for p in parts:
        if filt and not filt(p):
            continue
        s = p.solid
        if explode:
            import cadquery as cq
            s = s.translate(cq.Vector(*EXPLODE[p.link]))
        ren.AddActor(actor(s, p.color))
    win = vtk.vtkRenderWindow()
    win.SetOffScreenRendering(1)
    win.AddRenderer(ren)
    win.SetSize(*size)
    cam = ren.GetActiveCamera()
    cam.SetViewUp(0, 0, 1)
    cam.SetPosition(*view)
    cam.SetFocalPoint(0, 0, 0)
    ren.ResetCamera()
    cam.Zoom(1.25)
    light = vtk.vtkLight()
    light.SetPosition(view[0], view[1], view[2] + 800)
    ren.AddLight(light)
    win.Render()
    w2i = vtk.vtkWindowToImageFilter()
    w2i.SetInput(win)
    w2i.Update()
    wr = vtk.vtkPNGWriter()
    wr.SetFileName(str(path))
    wr.SetInputConnection(w2i.GetOutputPort())
    wr.Write()
    print("wrote", path)


if __name__ == "__main__":
    B = build()
    out = HERE / "out"
    out.mkdir(exist_ok=True)
    if "--concepts" in sys.argv:
        for c in ("A", "B", "C"):
            render(build(c).parts, out / f"render_concept_{c}.png", (900, -1100, 700))
    render(B.parts, out / "render_mech.png", (900, -1100, 700), filt=lambda p: p.layer == "mech")
    render(B.parts, out / "render_iso.png", (900, -1100, 700))
    render(B.parts, out / "render_rear_iso.png", (-900, 1100, 600))
    render(B.parts, out / "render_front.png", (0, -2000, 0))
    render(B.parts, out / "render_top.png", (0, 0, 2000))
    render(B.parts, out / "render_exploded.png", (900, -1100, 700), explode=True)
