import json, math, struct, sys

def qnorm(q):
    x,y,z,w = q; n = math.sqrt(x*x+y*y+z*z+w*w)
    return (0.0,0.0,0.0,1.0) if n < 1e-8 else (x/n,y/n,z/n,w/n)

def qmul(a, b):
    ax,ay,az,aw = a; bx,by,bz,bw = b
    return qnorm((aw*bx+ax*bw+ay*bz-az*by, aw*by-ax*bz+ay*bw+az*bx, aw*bz+ax*by-ay*bx+az*bw, aw*bw-ax*bx-ay*by-az*bz))

def qaxis(ax, deg):
    r = math.radians(deg)*0.5; s, c = math.sin(r), math.cos(r)
    return (s,0,0,c) if ax=='x' else ((0,s,0,c) if ax=='y' else (0,0,s,c))

def qeuler(rx=0.0, ry=0.0, rz=0.0):
    q = (0.0,0.0,0.0,1.0)
    if rx: q = qmul(q, qaxis('x', rx))
    if ry: q = qmul(q, qaxis('y', ry))
    if rz: q = qmul(q, qaxis('z', rz))
    return q

qfrom = lambda x,y,z,w: qnorm((x/4096.0,y/4096.0,z/4096.0,w/4096.0))
q16 = lambda v: max(-4096, min(4096, int(round(v*4096.0))))
p16 = lambda v: max(-32767, min(32767, int(round(v*1024.0))))
pack24 = lambda s: s.encode('ascii')[:23].ljust(24, b'\x00')

def qslerp(a, b, t):
    ax,ay,az,aw = a; bx,by,bz,bw = b; dot = ax*bx+ay*by+az*bz+aw*bw
    if dot < 0: bx,by,bz,bw,dot = -bx,-by,-bz,-bw,-dot
    if dot > 0.9995: return qnorm((ax+t*(bx-ax), ay+t*(by-ay), az+t*(bz-az), aw+t*(bw-aw)))
    th0 = math.acos(max(-1.0, min(1.0, dot))); s0 = math.cos(th0*t)-dot*math.sin(th0*t)/math.sin(th0); s1 = math.sin(th0*t)/math.sin(th0)
    return qnorm((s0*ax+s1*bx, s0*ay+s1*by, s0*az+s1*bz, s0*aw+s1*bw))

BONES = [
    ("Root",0,4),(" Pelvis",1,3),(" Spine",2,3),(" Spine1",3,3),(" Neck",4,3),(" Head",5,3),
    ("Jaw",8,3),("L Brow",6,3),("R Brow",7,3),("Bip01 L Clavicle",31,3),(" L UpperArm",32,3),
    (" L ForeArm",33,3),(" L Hand",34,3),(" L Finger",35,3),("L Finger01",36,3),
    ("Bip01 R Clavicle",21,3),(" R UpperArm",22,3),(" R ForeArm",23,3),(" R Hand",24,3),
    (" R Finger",25,3),("R Finger01",26,3),("L breast",302,3),("R breast",301,3),("Belly",201,3),
    (" L Thigh",41,3),(" L Calf",42,3),(" L Foot",43,3),(" L Toe0",44,3),
    (" R Thigh",51,3),(" R Calf",52,3),(" R Foot",53,3),(" R Toe0",54,3),
]

BASE = {
    0:qfrom(0,0,2896,2896), 1:qfrom(-2087,-2087,-2007,2007), 2:qfrom(4,131,1,4093),
    3:qfrom(-10,350,-178,4077), 4:qfrom(0,0,515,4063), 5:qfrom(-63,-390,-308,4065),
    8:qfrom(0,0,3383,2308), 6:qfrom(162,-233,2378,3322), 7:qfrom(-128,273,2381,3319),
    31:qfrom(-2645,336,-3084,-392), 32:qfrom(-246,2536,550,3158), 33:qfrom(0,0,-557,4057),
    34:qfrom(-2910,8,-62,2881), 35:qfrom(0,0,781,4020), 36:qfrom(0,0,0,4096),
    21:qfrom(2534,-389,-3175,-349), 22:qfrom(-60,-2073,238,3523), 23:qfrom(0,0,-583,4054),
    24:qfrom(2905,139,162,2878), 25:qfrom(0,0,726,4031), 26:qfrom(0,0,0,4096),
    302:qfrom(0,0,0,4096), 301:qfrom(0,0,0,4096), 201:qfrom(0,0,2848,2943),
    41:qfrom(-411,-4025,-504,382), 42:qfrom(0,0,-500,4065), 43:qfrom(21,-111,524,4060), 44:qfrom(0,0,2896,2896),
    51:qfrom(-108,-4076,30,379), 52:qfrom(0,0,-280,4086), 53:qfrom(239,-130,178,4083), 54:qfrom(0,0,2896,2896),
}

def root_q(yaw=0.0, pitch=0.0, roll=0.0):
    q = qaxis('z', 90.0+yaw)
    if roll: q = qmul(qaxis('y', roll), q)
    if pitch: q = qmul(qaxis('x', pitch), q)
    return q

arm_l = lambda d=75.0, f=0.0, t=0.0: qeuler(t, d, f)
arm_r = lambda d=75.0, f=0.0, t=0.0: qeuler(-t, -d, f)
bend_z = lambda deg: qaxis('z', -abs(deg))
thigh_l = lambda f=0.0, o=0.0, t=0.0: qmul(BASE[41], qeuler(-f, t, o))
thigh_r = lambda f=0.0, o=0.0, t=0.0: qmul(BASE[51], qeuler(-f, -t, -o))
spine_q = lambda bid, t=0.0, l=0.0, p=0.0: qmul(BASE[bid], qeuler(t, l, p))
make_pose = lambda ov, pos=(0.0,0.0,0.05): ({**BASE, **ov}, pos)

def ride_pose(sway=0.0, crouch=0.0, carve=0.0):
    return make_pose({
        0: root_q(-68+carve*10, 6+crouch*8, carve*24+sway*6),
        2: spine_q(2, 16+carve*7, carve*12, 18+crouch*8), 3: spine_q(3, 22+carve*8, carve*10, 14+crouch*6),
        4: spine_q(4, 14, -carve*6, -10), 5: spine_q(5, 38-carve*10, -carve*8, -20),
        32: arm_l(8-sway*14+carve*18, 38+carve*22, -16), 33: bend_z(36+crouch*12),
        22: arm_r(10+sway*14-carve*18, -34+carve*18, 16), 23: bend_z(42+crouch*10),
        41: thigh_l(38+crouch*14, 24, -10), 42: bend_z(52+crouch*18+max(0,carve)*12), 43: qmul(BASE[43], qaxis('z', 18)),
        51: thigh_r(28+crouch*14, 28, 12), 52: bend_z(48+crouch*18+max(0,-carve)*12), 53: qmul(BASE[53], qaxis('z', 16)),
    }, (0.0, 0.0, -0.14 - crouch*0.10 + sway*0.03))

def prone_pose(ph=0.0):
    ls, rs, lc, rc = math.sin(ph), math.sin(ph+math.pi), math.cos(ph), math.cos(ph+math.pi)
    return make_pose({
        0: root_q(0, -76, ls*9), 2: spine_q(2, ls*6, 0, -16), 3: spine_q(3, ls*8, 0, -28),
        4: spine_q(4, 0, 0, -18), 5: spine_q(5, 0, 0, -32),
        32: arm_l(20+max(0,-lc)*42, ls*70+22, lc*20), 33: bend_z(28+max(0,lc)*46),
        22: arm_r(20+max(0,-rc)*42, rs*70+22, rc*20), 23: bend_z(28+max(0,rc)*46),
        41: thigh_l(-10+ls*10, 8), 42: bend_z(20+max(0,ls)*22),
        51: thigh_r(-10+rs*10, 8), 52: bend_z(20+max(0,rs)*22),
    }, (0.0, 0.0, 0.05 + 0.02*math.sin(2*ph)))

def build_anims():
    p0,pos0 = prone_pose(0.0)
    pp,posp = make_pose({0:root_q(0,-56,0),2:spine_q(2,0,0,-8),3:spine_q(3,0,0,-14),5:spine_q(5,0,0,-22),
        32:arm_l(42,55),33:bend_z(35),22:arm_r(42,55),23:bend_z(35),41:thigh_l(18,10),42:bend_z(34),51:thigh_r(8,10),52:bend_z(28)}, (0,0,-0.04))
    pt,post = make_pose({0:root_q(-38,-24,0),2:spine_q(2,10,0,26),3:spine_q(3,14,0,24),5:spine_q(5,22,0,-26),
        32:arm_l(34,42),33:bend_z(44),22:arm_r(34,22),23:bend_z(44),41:thigh_l(54,18),42:bend_z(72),51:thigh_r(44,20),52:bend_z(68)}, (0,0,-0.18))
    pe,pose = ride_pose(0,0.2,0); pm = {k:qslerp(pt[k],pe[k],0.55) for k in BASE}; ps,poss = ride_pose(0,0,0)
    w0,wp0 = ride_pose(0,0.1,0)
    w1,wp1 = make_pose({0:root_q(-50,14,-18),2:spine_q(2,-10,0,-12),3:spine_q(3,-15,0,-16),5:spine_q(5,0,0,-14),
        32:arm_l(-35,40),33:bend_z(25),22:arm_r(-40,30),23:bend_z(30),41:thigh_l(30,26),42:bend_z(24),51:thigh_r(12,24),52:bend_z(18)}, (0,0,0.04))
    w2,wp2 = make_pose({0:root_q(-35,48,-35),2:spine_q(2,0,0,-18),3:spine_q(3,0,0,-22),
        32:arm_l(-55,55),33:bend_z(18),22:arm_r(-50,50),23:bend_z(18),41:thigh_l(45,32),42:bend_z(40),51:thigh_r(35,30),52:bend_z(36)}, (0,-0.18,-0.08))
    w3,wp3 = make_pose({0:root_q(-20,82,-45),2:spine_q(2,0,0,-10),3:spine_q(3,0,0,-10),
        32:arm_l(-30,65),33:bend_z(32),22:arm_r(-25,60),23:bend_z(32),41:thigh_l(38,28),42:bend_z(48),51:thigh_r(25,26),52:bend_z(42)}, (0,-0.45,-0.45))
    w4,wp4 = make_pose({0:root_q(-10,92,-30),32:arm_l(10,45),33:bend_z(40),22:arm_r(15,40),23:bend_z(40),
        41:thigh_l(20,18),42:bend_z(30),51:thigh_r(15,16),52:bend_z(28)}, (0,-0.60,-0.70))
    d6 = lambda i: 0.55 + 0.45*math.sin((i/6.0)*2*math.pi - math.pi/2)
    return [
        ("surf_paddle", [(i*11, *prone_pose((i/8.0)*2*math.pi)) for i in range(9)]),
        ("surf_popup",  [(0,p0,pos0),(10,pp,posp),(22,pt,post),(36,pm,(0,0,-0.14)),(48,pe,pose),(60,ps,poss)]),
        ("surf_ride",   [(i*18, *ride_pose(math.sin(i*math.pi/4), 0.25+0.25*math.sin(i*math.pi/2), 0.22*math.sin(i*math.pi/4+0.5))) for i in range(9)]),
        ("surf_carve_l",[(i*16, *ride_pose(-d6(i)*0.6, 0.45+0.35*d6(i), -0.45-1.05*d6(i))) for i in range(7)]),
        ("surf_carve_r",[(i*16, *ride_pose(d6(i)*0.6, 0.45+0.35*d6(i), 0.45+1.05*d6(i))) for i in range(7)]),
        ("surf_wipeout",[(0,w0,wp0),(12,w1,wp1),(26,w2,wp2),(48,w3,wp3),(72,w4,wp4)]),
    ]

def write_out(out_ifp, out_json=None, internal="SURFING"):
    anims = build_anims(); body = bytearray(pack24(internal) + struct.pack('<I', len(anims))); ja = []
    for an, kfs in anims:
        ob, ftot, jb = bytearray(), 0, []
        for bn, bid, ft in BONES:
            pq, fb, jf = None, bytearray(), []
            for t, pose, pos in kfs:
                q = pose[bid]
                if pq and sum(a*b for a,b in zip(pq,q)) < 0: q = tuple(-v for v in q)
                pq = q; qx,qy,qz,qw = (q16(v) for v in q)
                if ft == 4:
                    tx,ty,tz = (p16(v) for v in pos)
                    fb += struct.pack('<8h', qx,qy,qz,qw,t,tx,ty,tz); jf.append({"t":t,"q":[qx,qy,qz,qw],"pos":[tx,ty,tz]})
                else:
                    fb += struct.pack('<5h', qx,qy,qz,qw,t); jf.append({"t":t,"q":[qx,qy,qz,qw]})
            ftot += len(fb); ob += pack24(bn) + struct.pack('<IIi', ft, len(kfs), bid) + fb
            jb.append({"name":bn,"id":bid,"frame_type":ft,"frames":jf})
        body += pack24(an) + struct.pack('<III', len(BONES), ftot, 1) + ob
        ja.append({"name":an,"unknown":1,"bones":jb})
    open(out_ifp, 'wb').write(b'ANP3' + struct.pack('<I', len(body)) + body)
    if out_json: json.dump({"format":"ANP3","internal_name":internal,"animations":ja}, open(out_json,'w'), indent=2)
    print(f"BUILT {out_ifp}: {len(body)+8} bytes, {len(anims)} anims, {len(BONES)} bones")

write_out(sys.argv[1] if len(sys.argv)>1 else 'surfing.ifp', sys.argv[2] if len(sys.argv)>2 else None)
