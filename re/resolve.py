"""resolve.py FILE.c... : list every DAT_ address in decompiled C with its section and initial file value
(float32 / int32 / double). .rdata = compile-time constant; .data = mutable (usually a flag/global, file value = default)."""
import sys, re, struct, pefile, functools
EXE = "/home/cherry/.local/share/bloxite/studio/RobloxStudioBeta.exe"
data = open(EXE, 'rb').read()
pe = pefile.PE(EXE, fast_load=True); base = pe.OPTIONAL_HEADER.ImageBase
secs = [(s.Name.rstrip(b'\0').decode(), base + s.VirtualAddress, s.PointerToRawData, s.SizeOfRawData, s.Misc_VirtualSize) for s in pe.sections]
def look(va):
    for n, sva, ro, rs, vs in secs:
        if sva <= va < sva + vs:
            o = va - sva
            if o + 8 > rs: return n, None   # bss part: zero-initialised, set at runtime
            b = data[ro + o: ro + o + 8]
            return n, (struct.unpack('<f', b[:4])[0], struct.unpack('<i', b[:4])[0], struct.unpack('<d', b)[0])
    return '?', None
for path in sys.argv[1:]:
    src = open(path).read()
    print(f"== {path}")
    for a in sorted(set(re.findall(r'(?:DAT|UNK)_([0-9a-f]{9,})', src))):
        n, v = look(int(a, 16))
        print(f"  {a} {n:7}", "bss(runtime)" if v is None else f"f32={v[0]:.9g} i32={v[1]} f64={v[2]:.9g}")
