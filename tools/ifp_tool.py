import json, math, struct, sys

u32 = lambda b, p: struct.unpack_from('<I', b, p)[0]
str24 = lambda b, p: b[p:p+24].split(b'\x00', 1)[0].decode('ascii', errors='replace')
pack24 = lambda s: s.encode('ascii', errors='ignore')[:23].ljust(24, b'\x00')
clamp16 = lambda v, lim=4096: max(-lim, min(lim, int(round(v))))

def q2e(qx, qy, qz, qw):
    x, y, z, w = qx/4096.0, qy/4096.0, qz/4096.0, qw/4096.0
    rx = math.degrees(math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)))
    ry = math.degrees(math.asin(max(-1.0, min(1.0, 2*(w*y-z*x)))))
    rz = math.degrees(math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))
    return round(rx, 1), round(ry, 1), round(rz, 1)

def decompile_ifp(in_p, out_j, out_t=None):
    d = open(in_p, 'rb').read()
    if d[:4] != b'ANP3': raise ValueError("Only ANP3 supported")
    internal, na, p, anims = str24(d, 8), u32(d, 32), 36, []
    lines = [f"FILE={in_p} MAGIC=ANP3 SIZE={u32(d,4)} INTERNAL={internal} ANIMS={na}"]
    for a in range(na):
        an = str24(d, p); no, fsz, unk = struct.unpack_from('<III', d, p+24); p += 36
        bones = []; lines.append(f"\nANIM[{a+1}] {an} objs={no} fdata={fsz} unk={unk}")
        for _ in range(no):
            bn = str24(d, p); ft, nf, bid = struct.unpack_from('<IIi', d, p+24); p += 36
            frs = []
            for _ in range(nf):
                if ft == 4:
                    qx,qy,qz,qw,t,tx,ty,tz = struct.unpack_from('<8h', d, p); p += 16
                    frs.append({"t": t, "q": [qx,qy,qz,qw], "pos": [tx,ty,tz]})
                else:
                    qx,qy,qz,qw,t = struct.unpack_from('<5h', d, p); p += 10
                    frs.append({"t": t, "q": [qx,qy,qz,qw]})
            bones.append({"name": bn, "id": bid, "frame_type": ft, "frames": frs})
            if frs:
                f0 = frs[0]; ex = f" pos={f0['pos']}" if "pos" in f0 else ""
                lines.append(f"  BONE {bn:<18} id={bid:<3} type={ft} frames={nf:<3} dur={frs[-1]['t']/60:.2f}s e0={q2e(*f0['q'])}{ex}")
        anims.append({"name": an, "unknown": unk, "bones": bones})
    json.dump({"format": "ANP3", "internal_name": internal, "animations": anims}, open(out_j, 'w'), indent=2)
    if out_t: open(out_t, 'w').write("\n".join(lines) + "\n")
    print(f"DECOMPILED {in_p} -> {out_j} ({len(anims)} anims, end={p}/{len(d)})")

def compile_ifp(in_j, out_p):
    doc = json.load(open(in_j, 'r'))
    body = bytearray(pack24(doc.get("internal_name", "CUSTOM")) + struct.pack('<I', len(doc["animations"])))
    for an in doc["animations"]:
        ob, ftot = bytearray(), 0
        for bn in an["bones"]:
            ft, bid, frs, fb = int(bn["frame_type"]), int(bn["id"]), bn["frames"], bytearray()
            for fr in frs:
                t = int(fr["t"])
                q = fr["q"] if "q" in fr else [v*4096.0 for v in fr["qf"]]
                qx,qy,qz,qw = (clamp16(v) for v in q)
                if ft == 4:
                    ps = fr["pos"] if "pos" in fr else [v*1024.0 for v in fr.get("posf", [0,0,0])]
                    tx,ty,tz = (clamp16(v, 32767) for v in ps)
                    fb += struct.pack('<8h', qx,qy,qz,qw,t,tx,ty,tz)
                else:
                    fb += struct.pack('<5h', qx,qy,qz,qw,t)
            ftot += len(fb)
            ob += pack24(bn["name"]) + struct.pack('<IIi', ft, len(frs), bid) + fb
        body += pack24(an["name"]) + struct.pack('<III', len(an["bones"]), ftot, int(an.get("unknown", 1))) + ob
    open(out_p, 'wb').write(b'ANP3' + struct.pack('<I', len(body)) + body)
    print(f"COMPILED {in_j} -> {out_p} ({len(body)+8} bytes, {len(doc['animations'])} anims)")

def verify_ifp(p_in):
    d = open(p_in, 'rb').read()
    sz, nm, na, p = u32(d, 4), str24(d, 8), u32(d, 32), 36
    ok, names = (d[:4] == b'ANP3' and sz + 8 == len(d)), []
    for _ in range(na):
        an = str24(d, p); no, fsz, _ = struct.unpack_from('<III', d, p+24); p += 36; c = 0
        for _ in range(no):
            ft, nf, _ = struct.unpack_from('<IIi', d, p+24); p += 36
            st = 16 if ft == 4 else 10; c += nf*st; p += nf*st
        if c != fsz: ok = False
        names.append(f"{an}({no}b)")
    ok = ok and (p == len(d))
    print(f"VERIFY [{'EXACT_OK' if ok else 'MISMATCH'}] {p_in}: internal={nm} bytes={len(d)} anims={na} [{', '.join(names)}]")
    if not ok: sys.exit(1)

cmd = sys.argv[1]
if cmd == 'decompile': decompile_ifp(sys.argv[2], sys.argv[3], sys.argv[4] if len(sys.argv)>4 else None)
elif cmd == 'compile': compile_ifp(sys.argv[2], sys.argv[3])
elif cmd == 'verify': verify_ifp(sys.argv[2])
