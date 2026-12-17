"""xref.py EXE STRING... : find each ASCII string's VA, then code sites doing a rip-relative LEA/MOV to it."""
import sys, re, struct, pickle, os, pefile
exe = sys.argv[1]
data = open(exe, 'rb').read()
pe = pefile.PE(exe, fast_load=True)
base = pe.OPTIONAL_HEADER.ImageBase
secs = [(s.Name.rstrip(b'\0').decode(), s.VirtualAddress, s.PointerToRawData, s.SizeOfRawData) for s in pe.sections]
def off2va(o):
    for n, va, ro, rs in secs:
        if ro <= o < ro + rs: return base + va + o - ro
text = next(s for s in secs if s[0] == '.text')
cache = exe.replace('/', '_')[-60:] + '.leas.pkl'
cache = os.path.join(os.path.dirname(__file__) or '.', 'leas.pkl')
if os.path.exists(cache):
    targets = pickle.load(open(cache, 'rb'))
else:
    targets = {}
    _, tva, tro, trs = text
    buf = data[tro:tro + trs]
    # REX(48/4C) 8D modrm(rip) disp32  = lea reg,[rip+disp]
    for m in re.finditer(rb'[\x48\x4c]\x8d[\x05\x0d\x15\x1d\x25\x2d\x35\x3d]', buf):
        i = m.start()
        disp = struct.unpack_from('<i', buf, i + 3)[0]
        ins_va = base + tva + i
        targets.setdefault(ins_va + 7 + disp, []).append(ins_va)
    pickle.dump(targets, open(cache, 'wb'))
for s in sys.argv[2:]:
    for m in re.finditer(re.escape(s.encode()) + b'\0', data):
        if m.start() and data[m.start() - 1] != 0: continue  # whole string only
        va = off2va(m.start())
        print(f"{s} @ {va:#x}: refs", [hex(x) for x in targets.get(va, [])])
# data pointers: qword holding the string VA, and code LEAs to that qword's neighbourhood
for s in sys.argv[2:]:
    for m in re.finditer(re.escape(s.encode()) + b'\0', data):
        if m.start() and data[m.start() - 1] != 0: continue
        va = off2va(m.start())
        for p in re.finditer(re.escape(struct.pack('<Q', va)), data):
            pva = off2va(p.start())
            near = {hex(t): [hex(x) for x in targets[t]][:4] for t in range(pva - 32, pva + 33, 8) if t in targets}
            print(f"  {s}: ptr at {pva:#x} code-near {near}")
