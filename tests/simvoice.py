"""fake chip + fake bluetoothd around the real daemon: a headset call. checks both voice directions, a stalled bluetoothd and packet damage"""
import os,pty,tty,select,struct,subprocess,time,array,math,sys
here=os.path.dirname(os.path.abspath(__file__)); os.chdir(here)
cm,cs=pty.openpty(); hm,hs=pty.openpty()
for f in(cm,cs,hm,hs): tty.setraw(f)
for f in(cm,hm): os.set_blocking(f,False)
p=subprocess.Popen(['../daemon/tenorbtd'],env=dict(os.environ,UART=os.ttyname(cs),MASTER=os.ttyname(hs),FWDIR=here+'/../firmware'),stdout=subprocess.PIPE)
phase=0;wave=[]
for i in range(61200):      # 3.8 s, 16 kHz: a gliding tone with overtones and a changing loudness
    phase+=2*math.pi*(140+60*math.sin(i/9000))/16000; wave.append(int(6000*(.6+.4*math.sin(i/2500))*(math.sin(phase)+.5*math.sin(3*phase)+.25*math.sin(9*phase))))
pcm=array.array('h',wave).tobytes(); sbc=subprocess.run(['./msbc_tool','e'],input=pcm,capture_output=True).stdout; frames=[sbc[i:i+57] for i in range(0,len(sbc),57)]; sn=[8,0x38,0xc8,0xf8]
cb=b'';hb=b'';air=b'';got=b'';up=0;fi=0;pi=0;gaps=[];lastair=None
def take(b,host):
    out=[]
    while b:
        h={1:4,2:5,3:4,4:3}.get(b[0]); 
        if not h: b=b[1:]; continue
        if len(b)<h: break
        n=h+(b[2] if b[0]==4 else b[3] if b[0]!=2 else b[3]|b[4]<<8)
        if len(b)<n: break
        out.append(b[:n]); b=b[n:]
    return out,b
def cc(op,d=b'\0'): os.write(cm,bytes([4,0x0e,3+len(d),1])+struct.pack('<H',op)+d)
t0=None; end=time.time()+25; ver=0; stall=False; ftotal=0
while time.time()<end:
    r=select.select([cm]+([] if stall else [hm]),[],[],.001)[0]
    if cm in r:
        cb+=os.read(cm,65536); ps,cb=take(cb,0)
        for k in ps:
            if k[0]==3: air+=k[4:]; 
            if k[0]==1:
                op=k[1]|k[2]<<8
                if op==0xfc48: pass
                elif op==0xfc00 and k[4]==0x19: cc(op,bytes.fromhex('00190c100000002b0d000200020a40')); ver+=1
                elif op==0xfc00 and k[4]==0x1e:
                    ftotal+=len(k)-6
                    if ftotal>=210704: cc(op,b'\0\x1e')
                elif op==0x1009: cc(op,b'\0\1\2\3\4\5\6'); t0=time.time()+.3
                else: cc(op)
    if hm in r:
        hb+=os.read(hm,65536); ps,hb=take(hb,1)
        for k in ps:
            if k[0]==3: got+=k[4:]
    if t0 and time.time()>t0:
        if not up: os.write(cm,bytes.fromhex('042c11000500dce297e8c988020c043c003c0003')); up=1
        t=time.time()-t0; stall=1.0<t<1.6
        while fi<len(frames) and fi*.0075<t:
            f=frames[fi]; f=f if fi!=300 else f[:20]+b'\xff'*37; f=f if fi!=310 else b'\0'*57
            os.write(cm,b'\3\5\0\x3c\1'+bytes([sn[fi&3]])+f+b'\0'); fi+=1
        while pi*640<len(pcm) and pi*.02<t:
            b=pcm[pi*640:pi*640+640]; pi+=1
            for i in range(0,len(b),120): c=b[i:i+120]; os.write(hm,bytes([3,5,0,len(c)])+c)
        if fi>=len(frames) and t>len(frames)*.0075+.4: break
os.set_blocking(hm,False); p.terminate(); bye=b''; end=time.time()+5   # like a restart of the computer: the chip must be sent back to its boot ROM
while time.time()<end and (p.poll() is None or select.select([cm],[],[],0)[0]):
    if select.select([cm],[],[],.05)[0]: bye+=os.read(cm,65536)
rc=p.poll(); p.kill(); print(p.stdout.read().decode()); assert rc==0 and bye.endswith(b'\xfd\1\0\xfc\1\5'),('no chip reset on SIGTERM',rc,bye[-12:].hex()); print('chip reset on SIGTERM: ok')
A=array.array('h',pcm); G=array.array('h',got); fr=[air[i:i+60] for i in range(0,len(air),60)]
assert all(f[0]==1 and f[2]==0xad for f in fr),'frame sync broken'; assert [f[1] for f in fr[:8]]==sn*2
D=array.array('h',subprocess.run(['./msbc_tool','d'],input=b''.join(f[2:59] for f in fr),capture_output=True).stdout)
def snr(o,d,rng):
    b=max(rng,key=lambda k:-sum((o[i]-d[i+k])**2 for i in range(4000,12000)))
    n=min(len(o),len(d)-b); return 10*math.log10(sum(o[i]**2 for i in range(8000,n))/max(1,sum((o[i]-d[i+b])**2 for i in range(8000,n)))),b
print('frames sent to headset',len(fr),'of',len(pcm)//240,'| samples to macOS',len(G),'of',len(frames)*120)
mic=snr(A,G,range(60,90)); spk=snr(A,D,range(60,90))
print('mic direction SNR %.1f dB (2 frames damaged on purpose) delay %d'%mic); print('speaker direction SNR %.1f dB delay %d'%spk)
assert len(fr)>500 and len(G)>58000 and mic[0]>8 and spk[0]>12,'voice path broken'; print('PASS')
