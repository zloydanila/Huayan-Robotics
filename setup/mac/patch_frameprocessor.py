"""Let Orbbec's closed-source frame processor accept the CR-Scan Ferret (PID 0x069C) -- any OS, any CPU.

The library keeps a static list Gemini210DevPids = {0x0808 Gemini 215, 0x0809 Gemini 210} in 6 places
(one copy per translation unit). Without the Ferret in it, depth processing (DisparityTransform,
FrameUnpacker...) refuses the camera and depth does not work. We put the Ferret in place of the
Gemini 210, as vendor/orbbec-sdk/tools/patch_frameprocessor.py does for the Windows DLL.

How the list is built differs per CPU:
  x86_64 (Windows DLL, Linux .so, the x86_64 half of the macOS dylib):
      mov dword [rax], 0x08090808        -> bytes 08 08 09 08  ->  08 08 9C 06
  arm64 (the Apple Silicon half of the macOS dylib):
      mov  wN, #0x808
      movk wN, #0x809, lsl #16           -> movk wN, #0x69c, lsl #16
  Linux aarch64 .so keeps the list as data (.rodata): the same 4 bytes as on x86_64.

A macOS universal ("fat") dylib holds both halves; each is patched with its own rule. On macOS the
file must be signed again afterwards (an arm64 library with a broken signature is killed on load):
this script runs `codesign --force --sign -` itself when it runs on a Mac.

Usage:  python3 patch_frameprocessor.py <libob_frame_processor.dylib|.so|.dll> [--check]
Exit code 0 when the file is patched (now or before), 1 otherwise. A copy <file>.orig is kept.
"""
import os
import shutil
import struct
import subprocess
import sys

X86_OLD = bytes([0x08, 0x08, 0x09, 0x08])
X86_NEW = bytes([0x08, 0x08, 0x9C, 0x06])

GEMINI215, GEMINI210, FERRET = 0x0808, 0x0809, 0x069C


def _movz_w(imm, rd):      # MOVZ Wd, #imm (lsl 0)
    return 0x52800000 | (imm << 5) | rd


def _movk_w16(imm, rd):    # MOVK Wd, #imm, lsl #16
    return 0x72A00000 | (imm << 5) | rd


def _patch_bytes(buf, start, end):
    """(patched, already) counts in buf[start:end]."""
    n = already = 0
    i = buf.find(X86_OLD, start, end)
    while i != -1:
        buf[i:i + 4] = X86_NEW
        n += 1
        i = buf.find(X86_OLD, i + 4, end)
    already = buf.count(X86_NEW, start, end) - n
    return n, already


def _patch_arm64(buf, start, end):
    n = already = 0
    start += (-start) % 4
    for i in range(start, end - 7, 4):
        w0 = struct.unpack_from("<I", buf, i)[0]
        if (w0 & 0xFFFFFFE0) != _movz_w(GEMINI215, 0):
            continue
        rd = w0 & 0x1F
        w1 = struct.unpack_from("<I", buf, i + 4)[0]
        if w1 == _movk_w16(GEMINI210, rd):
            struct.pack_into("<I", buf, i + 4, _movk_w16(FERRET, rd))
            n += 1
        elif w1 == _movk_w16(FERRET, rd):
            already += 1
    return n, already


FAT_MAGIC, FAT_MAGIC_64 = 0xCAFEBABE, 0xCAFEBABF
MH_MAGIC_64 = 0xFEEDFACF
CPU_X86_64, CPU_ARM64 = 0x01000007, 0x0100000C


def _slices(buf):
    """[(arch, start, end)] with arch 'x86_64' / 'arm64' / '?'."""
    magic_be = struct.unpack_from(">I", buf, 0)[0]
    if magic_be in (FAT_MAGIC, FAT_MAGIC_64):
        n = struct.unpack_from(">I", buf, 4)[0]
        out = []
        for k in range(n):
            if magic_be == FAT_MAGIC:
                cpu, _sub, off, size, _al = struct.unpack_from(">5I", buf, 8 + 20 * k)
            else:
                cpu, _sub, off, size, _al, _r = struct.unpack_from(">2I2Q2I", buf, 8 + 32 * k)
            out.append(({CPU_X86_64: "x86_64", CPU_ARM64: "arm64"}.get(cpu, "?"), off, off + size))
        return out
    if struct.unpack_from("<I", buf, 0)[0] == MH_MAGIC_64:
        cpu = struct.unpack_from("<I", buf, 4)[0]
        return [({CPU_X86_64: "x86_64", CPU_ARM64: "arm64"}.get(cpu, "?"), 0, len(buf))]
    if buf[:4] == b"\x7fELF":
        machine = struct.unpack_from("<H", buf, 18)[0]
        return [({62: "x86_64", 183: "arm64"}.get(machine, "?"), 0, len(buf))]
    if buf[:2] == b"MZ":
        return [("x86_64", 0, len(buf))]
    return [("?", 0, len(buf))]


def patch(path, check_only=False):
    buf = bytearray(open(path, "rb").read())
    total = total_already = 0
    for arch, s, e in _slices(buf):
        if arch == "x86_64":
            n, a = _patch_bytes(buf, s, e)
        elif arch == "arm64":
            n, a = _patch_arm64(buf, s, e)
            n2, a2 = _patch_bytes(buf, s, e)   # Linux aarch64 keeps the list as data in .rodata
            n, a = n + n2, a + a2
        else:
            print(f"  {arch} slice: unknown CPU, skipped")
            continue
        print(f"  {arch}: {a + n} Ferret entries ({n} patched now, {a} already)")
        total += n
        total_already += a
    if total == 0:
        ok = total_already > 0
        print(f"{'OK, already patched' if ok else 'NOT FOUND: no Gemini210DevPids list'}: {path}")
        return ok
    if check_only:
        print(f"NOT PATCHED yet: {path}")
        return False
    bak = path + ".orig"
    if not os.path.exists(bak):
        shutil.copy2(path, bak)
    open(path, "wb").write(buf)
    print(f"PATCHED: {path}")
    if sys.platform == "darwin":
        r = subprocess.run(["codesign", "--force", "--sign", "-", path], capture_output=True, text=True)
        if r.returncode != 0:
            print("codesign failed:", r.stderr.strip())
            return False
        print("  signed again (ad-hoc)")
    return True


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    if len(args) != 1:
        print(__doc__)
        sys.exit(2)
    sys.exit(0 if patch(args[0], check_only="--check" in sys.argv) else 1)
