import serial, struct, time, math
def pkt(cmd, params=b""):
    body = bytes([0x12,0x4C,cmd,len(params)])+params
    return body+bytes([sum(body)&0xFF])
def parse(buf):
    out=[]; i=0
    while i+5 <= len(buf):
        if buf[i]==0x05 and buf[i+1]==0x1C:
            n=buf[i+3]
            if i+5+n <= len(buf):
                frame=buf[i:i+4+n]
                if (sum(frame)&0xFF)==buf[i+4+n]: out.append((buf[i+2], buf[i+4:i+4+n])); i+=5+n; continue
        i+=1
    return out
def xact(ser, cmd, params, wait=0.03):
    ser.reset_input_buffer(); ser.write(pkt(cmd,params)); ser.flush(); time.sleep(wait)
    return parse(ser.read(128))
found=[]
for baud in (1000000, 115200, 500000):
    ser = serial.Serial("/dev/ttyUSB0", baud, timeout=0.05)
    found=[]
    for sid in range(0,32):
        for cmd,p in xact(ser,0x01,bytes([sid]),0.015):
            if cmd==1 and p and p[0]==sid: found.append(sid)
    print(f"baud {baud}: responding IDs -> {found}")
    if found: break
    ser.close()
if found:
    print(f"{'id':>3} {'angle':>8} {'turns':>5} {'volt':>6} {'mA':>5} {'mW':>6} {'temp':>6} status   | baud36 pwrOn46 limSw48 limLo51 limHi52")
    for sid in found:
        mon = [p for c,p in xact(ser,0x16,bytes([sid])) if c==0x16]
        if mon and len(mon[0])>=16:
            _id,v,cur,pw,tadc,st,ang,turns = struct.unpack('<BHHHHBih', mon[0][:16])
            try: temp = 1/(math.log(tadc/(4096-tadc))/3435 + 1/298.15) - 273.15
            except Exception: temp=float('nan')
            row=f"{sid:>3} {ang/10:>+8.1f} {turns:>5} {v/1000:>6.2f} {cur:>5} {pw:>6} {temp:>6.1f} {st:08b}"
        else:
            row=f"{sid:>3} (no monitor reply)"
        regs=[]
        for addr,fmt in ((36,'<B'),(46,'<B'),(48,'<B'),(51,'<h'),(52,'<h')):
            r=[p for c,p in xact(ser,0x03,bytes([sid,addr])) if c==3 and len(p)>=2 and p[1]==addr]
            if r:
                raw=r[0][2:]
                try: val=struct.unpack(fmt, raw[:struct.calcsize(fmt)])[0]
                except Exception: val=raw.hex()
                regs.append(str(val if addr<51 else val/10))
            else: regs.append("?")
        print(row, " | ", "  ".join(regs))
    ser.close()
