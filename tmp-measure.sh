set +e
cat > m.py <<'P'
import subprocess,os,statistics as st,sys,time,shutil,resource
D='ref/demos'; B={'vme':f'{D}/vme-wren/vme-wren',"pic":f'{D}/pic_programmer/pic_programmer','jetson':f'{D}/jetson-agx-thor-baseboard/jetson-agx-thor-baseboard'}
def run(argv):
    t=time.perf_counter(); p=subprocess.Popen(argv,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL); _,s,r=os.wait4(p.pid,0)
    return (time.perf_counter()-t)*1000,(r.ru_utime+r.ru_stime)*1000,r.ru_maxrss/2**20,s
def jobs(b):
    p=B[b]+'.kicad_pcb'
    yield 'gerbers',['pcb','export','gerbers','-o','out/',p]
    yield 'svg',['pcb','export','svg','-l','F.Cu,B.Cu,Edge.Cuts','-o','out/a.svg',p]
    yield 'drc',['pcb','drc','--format','json','-o','out/d.json',p]
    yield 'fill',['pcb','drc','--refill-zones','--format','json','-o','out/d.json',p]
    yield 'step',['pcb','export','step','--board-only','-f','-o','out/a.step',p]
    yield 'netlist',['sch','export','netlist','-o','out/n.net',B[b]+'.kicad_sch']
    yield 'bom',['sch','export','bom','-o','out/b.csv',B[b]+'.kicad_sch']
V=['base','mimalloc','speed']
def table(name,cases,n):
    r={v:[] for v in cases}
    for i in range(n+2):
        for v in list(cases)[i%len(cases):]+list(cases)[:i%len(cases)]:
            shutil.rmtree('out',ignore_errors=True); os.mkdir('out')
            x=run(cases[v])
            if i>1: r[v].append(x)
    print(name,' '.join(f"{v}: {st.median(a[0] for a in r[v]):.1f}ms cpu {st.median(a[1] for a in r[v]):.1f} peak {st.median(a[2] for a in r[v]):.0f}MB rc{r[v][0][3]} |" for v in cases),flush=True)
for v in V:
    c=f'apps/{v}/Kelvin.app/Contents'; os.makedirs(c+'/MacOS'); shutil.copy('bins/'+v,c+'/MacOS/kelvin'); shutil.copy('bins/'+v,c+'/MacOS/kelvin-app')
    open(c+'/Info.plist','w').write(PL) if (PL:='<?xml version="1.0" encoding="UTF-8"?>\n<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">\n<plist version="1.0"><dict>\n<key>CFBundleIdentifier</key>\n<string>'+os.environ['BID']+'</string>\n<key>CFBundleShortVersionString</key>\n<string>0.3.0</string>\n</dict></plist>\n') else 0
app={v:f'apps/{v}/Kelvin.app/Contents/MacOS/kelvin' for v in V}
table('version, plain',{v:['bins/'+v,'--version'] for v in V},25)
table('version, in app',{v:[app[v],'--version'] for v in V},25)
for b in B:
    if not os.path.exists(B[b]+'.kicad_pcb'): print('no',b); continue
    for j,a in jobs(b): table(f'{b} {j}',{v:['bins/'+v]+a for v in V},7 if b!='pic' else 15)
P
export BID=$(grep -rhoE 'BUNDLE_ID[^=]*= *"[^"]+"' crates/engine/src/update/target.rs | sed 's/.*"\(.*\)"/\1/'); echo bid $BID
python3 m.py
