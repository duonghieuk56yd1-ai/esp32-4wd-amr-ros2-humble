"""In ra lưới tam giác và biên dạng từng mặt lưu trong file SolidWorks .SLDASM.

Dùng: python extract_sldasm.py Assem.SLDASM
Kết quả dùng để lấy số liệu hình dạng cho build_from_sldasm.py.
"""
import sys, zlib, struct, numpy as np
from collections import defaultdict
raw = open(sys.argv[1], "rb").read()
d = b""
i = 0
while i < len(raw):
    try:
        o = zlib.decompressobj(-15); s = o.decompress(raw[i:i + 400000])
        if o.eof and len(s) > 16:
            if b"uoTempFaceTessData_c" in s: d = s
            i += len(raw[i:i + 400000]) - len(o.unused_data); continue
    except zlib.error:
        pass
    i += 1
assert d, "Khong co du lieu luoi"
HDR=struct.pack('<3i',4,8,2)
VH=struct.pack('<3i',12,100,2)
faces=[]; i=0
while True:
    i=d.find(HDR,i)
    if i<0: break
    try:
        k=struct.unpack_from('<i',d,i+12)[0]
        if not (0<k<5000): i+=1; continue
        lens=struct.unpack_from('<%di'%k,d,i+16)
        j=i+16+4*k
        if d[j:j+12]!=VH: i+=1; continue
        n=struct.unpack_from('<i',d,j+12)[0]
        if n!=sum(lens): i+=1; continue
        v=np.frombuffer(d,dtype='<f4',count=n*3,offset=j+16).reshape(-1,3).astype(float)
        j2=j+16+n*12
        nrm=None
        if d[j2:j2+12]==VH and struct.unpack_from('<i',d,j2+12)[0]==n:
            nrm=np.frombuffer(d,dtype='<f4',count=n*3,offset=j2+16).reshape(-1,3).astype(float); j2+=16+n*12
        faces.append(dict(off=i,lens=lens,v=v,n=nrm)); i=j2
    except struct.error: i+=1
def tris(f):
    out=[];s=0;v=f['v']
    for L in f['lens']:
        for k in range(L-2):
            a,b,c=s+k,s+k+1,s+k+2
            out.append((v[a],v[b],v[c]) if k%2==0 else (v[b],v[a],v[c]))
        s+=L
    return out
def boundary_loops(f, drop_axis):
    keep=[i for i in range(3) if i!=drop_axis]
    key=lambda p: (round(p[keep[0]]*1e6), round(p[keep[1]]*1e6))
    cnt=defaultdict(int); pts={}
    for t in tris(f):
        ks=[key(p) for p in t]
        if len(set(ks))<3: continue
        for a,b in ((0,1),(1,2),(2,0)):
            e=tuple(sorted((ks[a],ks[b]))); cnt[e]+=1
    edges=[e for e,c in cnt.items() if c==1]
    adj=defaultdict(list)
    for a,b in edges: adj[a].append(b); adj[b].append(a)
    used=set(); loops=[]
    for a,b in edges:
        if (a,b) in used: continue
        loop=[a]; prev=a; cur=b; used.add((a,b))
        while cur!=a:
            loop.append(cur)
            nx=[n for n in adj[cur] if n!=prev and tuple(sorted((cur,n))) not in used] 
            if not nx: break
            used.add(tuple(sorted((cur,n:=nx[0])))); prev,cur=cur,n
        used.add(tuple(sorted((a,b))))
        loops.append(np.array(loop,float)/1e6)
    return loops
print(len(faces), "mat")
for f in faces:
    v = f["v"] * 1000
    ax = int(np.argmin(np.ptp(v, 0)))
    print(f"@{f['off']:7d} {len(v):4d} dinh  min {v.min(0).round(2)}  max {v.max(0).round(2)}")
    if np.ptp(v, 0)[ax] < 1e-6 and len(v) > 20:
        for l in boundary_loops(f, ax):
            l = l * 1000; c = l.mean(0); r = np.linalg.norm(l - c, axis=1)
            kind = f"lo tron D{2*r.mean():.2f} tam {c.round(2)}" if r.std() < 1e-3 else f"bien {len(l)} diem"
            print("        ", kind)
