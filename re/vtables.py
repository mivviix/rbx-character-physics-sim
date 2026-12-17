"""vtables.py EXE MANGLED... : MSVC RTTI -> vtable(s) and their virtual function addresses."""
import sys, re, struct, pefile
exe = sys.argv[1]; data = open(exe, 'rb').read()
pe = pefile.PE(exe, fast_load=True); base = pe.OPTIONAL_HEADER.ImageBase
secs = [(s.VirtualAddress, s.PointerToRawData, s.SizeOfRawData, s.Name.rstrip(b'\0')) for s in pe.sections]
def o2r(o):
    for va, ro, rs, _ in secs:
        if ro <= o < ro + rs: return va + o - ro
def r2o(r):
    for va, ro, rs, _ in secs:
        if va <= r < va + rs: return ro + r - va
tva, tro, trs = next((v, r, s) for v, r, s, n in secs if n == b'.text')
for name in sys.argv[2:]:
    m = re.search(re.escape(name.encode()) + b'\0', data)
    td = o2r(m.start()) - 0x10                     # TypeDescriptor: vftable ptr, spare, name
    for c in re.finditer(re.escape(struct.pack('<I', td)), data):
        col = c.start() - 12                       # COL: sig, off, cdOff, pTypeDescriptor, pClassDesc, pSelf
        sig, off = struct.unpack_from('<II', data, col)
        if sig != 1 or struct.unpack_from('<I', data, col + 20)[0] != o2r(col): continue
        colva = base + o2r(col)
        for v in re.finditer(re.escape(struct.pack('<Q', colva)), data):
            vt = v.start() + 8
            fns = []
            for k in range(40):
                f = struct.unpack_from('<Q', data, vt + 8 * k)[0] - base
                if not (tva <= f < tva + trs): break
                fns.append(hex(base + f))
            print(f"{name} off={off} vtable={base + o2r(vt):#x} n={len(fns)}: {' '.join(fns)}")
