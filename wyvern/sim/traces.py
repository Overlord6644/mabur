import csv,glob,os
for f in sorted(glob.glob("C:/git/wyvern/pc/recordings/flightlog_2026122[567]*.csv")):
    R=list(csv.DictReader(open(f,encoding="utf-8",errors="replace")))
    def g(r,k):
        try: return float(r[k])
        except: return 0.0
    A=[r for r in R if g(r,"throttle_us")>1150 and r.get("armed") in("1","True","true")]
    if len(A)<50: continue
    t0=g(A[0],"t_s"); t1=g(A[-1],"t_s"); K=[r for r in R if t0<=g(r,"t_s")<=t1]
    fps=sorted(g(r,"fps") for r in K)[len(K)//2]
    n=os.path.basename(f)[10:25]
    with open("tr/%s.txt"%n,"w",newline="\n") as o:
        o.write("%d %d\n"%((90,0) if fps>60 else (30,7000)))
        for r in K: o.write("%.3f %.1f %.2f %.1f\n"%(g(r,"t_s")-t0,max(g(r,"rssi_a"),g(r,"rssi_b")),g(r,"mbps"),g(r,"fps")))
print(len(os.listdir("tr")),"traces")
