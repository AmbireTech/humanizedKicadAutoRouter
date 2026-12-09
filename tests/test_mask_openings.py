"""A solder mask opening drawn in a footprint lets through only the net of the pad it bares.

    kicad-python tests/test_mask_openings.py

A part J1 has a shield tab pad on SHIELD and a signal pin on SIG. Its own drawing on F.Mask
bares the tab (a solder tab, as connectors and shields have) and a stretch of board beside
it. A track of SHIELD may cross the opening; one of SIG, the part's other net, may not: it
would lie bare next to the tab and bridge to it when soldered. An opening of the part that
bares no pad lets no net through, and one on the bottom mask does not take the top pad's net.
"""
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

import pcbnew  # noqa: E402

from boardModel import B, F, maskOpenings  # noqa: E402

MM = 1e6
v = lambda x, y: pcbnew.VECTOR2I(int(round(x * MM)), int(round(y * MM)))
FAILS = []


def check(cond, what):
    print(("ok   " if cond else "FAIL ") + what)
    if not cond:
        FAILS.append(what)


def rect(fp, layer, x0, y0, x1, y1):
    s = pcbnew.PCB_SHAPE(fp)
    s.SetShape(pcbnew.SHAPE_T_RECT)
    s.SetFilled(True)
    s.SetStart(v(x0, y0))
    s.SetEnd(v(x1, y1))
    s.SetLayer(layer)
    s.SetWidth(0)
    fp.Add(s)


if __name__ == "__main__":
    b = pcbnew.BOARD()
    nets = {}
    for n in ("SHIELD", "SIG"):
        nets[n] = pcbnew.NETINFO_ITEM(b, n)
        b.Add(nets[n])
    fp = pcbnew.FOOTPRINT(b)
    fp.SetReference("J1")
    b.Add(fp)
    for num, net, x in (("S", "SHIELD", 10.0), ("1", "SIG", 14.0)):
        pd = pcbnew.PAD(fp)
        pd.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
        pd.SetShape(pcbnew.PAD_SHAPE_RECT)
        pd.SetLayerSet(pd.SMDMask())
        pd.SetSize(v(1.0, 1.0))
        pd.SetPosition(v(x, 10.0))
        pd.SetNumber(num)
        pd.SetNet(nets[net])
        fp.Add(pd)
    rect(fp, pcbnew.F_Mask, 9.0, 9.0, 12.0, 11.0)    # bares the tab and board beside it
    rect(fp, pcbnew.F_Mask, 9.0, 20.0, 11.0, 21.0)   # bares no pad
    rect(fp, pcbnew.B_Mask, 9.0, 9.0, 12.0, 11.0)    # under the tab, on the bottom
    path = os.path.join(tempfile.mkdtemp(), "m.kicad_pcb")
    b.Save(path)
    b = pcbnew.LoadBoard(path)
    kos = maskOpenings(b)
    byPlace = {(ko.layers[0], round(ko.poly.bounds[1])): ko for ko in kos}
    tab, bare, bottom = byPlace.get((F, 9)), byPlace.get((F, 20)), byPlace.get((B, 9))
    check(len(kos) == 3 and None not in (tab, bare, bottom), f"three openings read ({len(kos)})")
    if tab is not None:
        check(tab.noTracks and tab.exempt == {"SHIELD"},
              f"the tab's opening lets SHIELD through and not SIG ({sorted(tab.exempt)})")
    if bare is not None:
        check(bare.exempt == frozenset(), f"an opening over no pad lets no net through ({sorted(bare.exempt)})")
    if bottom is not None:
        check(bottom.exempt == frozenset(), f"the bottom opening does not take the top pad's net "
              f"({sorted(bottom.exempt)})")
    if FAILS:
        print(f"FAIL: {len(FAILS)} checks")
        sys.exit(1)
    print("PASS: a footprint's mask opening lets through only the net of the pad it bares")
