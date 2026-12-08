"""Exercise YNET through Ethernet core + reliable transport + CPU byte ports."""
from pathlib import Path
import struct, zlib, subprocess, json
HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
BUILD=HERE/"e2e_build"; BUILD.mkdir(exist_ok=True)
LOCAL_MAC=bytes.fromhex("0250414e4755"); PEER_MAC=bytes.fromhex("102030405060")
LOCAL_IP=bytes.fromhex("c0a8010b"); PEER_IP=bytes.fromhex("c0a80169")
SESSION=0x11223344; EPOCH=0x01020304
def checksum(data):
    data+=b"\0"*(len(data)&1)
    total=sum(struct.unpack(f"!{len(data)//2}H",data))
    while total>>16: total=(total&65535)+(total>>16)
    return ~total&65535
def ynet(kind,body=b"",seq=0,ack=0,epoch=EPOCH):
    return struct.pack("!4sBBHIIII",b"YNET",1,kind,len(body),SESSION,seq,ack,epoch)+body
def packet(payload,bad_ip=False,bad_udp=False):
    udp=struct.pack("!HHHH",9001,8000,len(payload)+8,0)+payload
    c=checksum(PEER_IP+LOCAL_IP+struct.pack("!BBH",0,17,len(udp))+udp) or 65535
    udp=udp[:6]+struct.pack("!H",c^(1 if bad_udp else 0))+udp[8:]
    ip=struct.pack("!BBHHHBBH4s4s",0x45,0,len(udp)+20,7,0x4000,64,17,0,PEER_IP,LOCAL_IP)
    ip=ip[:10]+struct.pack("!H",checksum(ip)^(1 if bad_ip else 0))+ip[12:]
    frame=LOCAL_MAC+PEER_MAC+b"\x08\x00"+ip+udp
    frame+=bytes(max(0,60-len(frame)))
    return b"\x55"*7+b"\xd5"+frame+struct.pack("<I",zlib.crc32(frame))
vectors=[]; cases=[]; labels=[]; expected_cpu=b""
def vec(data):
    offset=len(vectors); vectors.extend(data); return offset,len(data)
def emit_frame(data):
    offset,length=vec(data); cases.append(f"send_frame({offset},{length});")
def emit_cpu(data):
    offset,length=vec(data); cases.append(f"send_cpu({offset},{length});")
def wait(count=2000): cases.append(f"wait_clocks({count});")
def check(): cases.append(f"check_cpu({len(expected_cpu)});")
def label(s): labels.append(s); cases.append(f'$display("CASE {s}");')

label("boot-buffer-before-hello"); emit_cpu(b"BOOT\n"); wait(100)
cases.append('if(tx_count!=0 || session_active) $fatal(1,"unsolicited session");')
label("bad-hello-fcs"); bad=bytearray(packet(ynet(1,epoch=0))); bad[-1]^=1
emit_frame(bad); wait(); cases.append('if(session_active || tx_count) $fatal(1,"bad HELLO accepted");')
label("hello-and-buffered-boot"); emit_frame(packet(ynet(1,epoch=0))); wait()
cases.append('if(!session_active || tx_count!=2) $fatal(1,"HELLO/boot handshake");')
emit_frame(packet(ynet(3,ack=1))); wait(1000)

body0=b"YFW1"+bytes(range(32))
label("host-data-to-cpu"); emit_frame(packet(ynet(2,body0,seq=0,ack=1))); expected_cpu+=body0; wait(); check()
label("duplicate-not-redelivered"); emit_frame(packet(ynet(2,body0,seq=0,ack=1))); wait(); check()
label("bad-ip-cannot-reach-cpu"); emit_frame(packet(ynet(2,b"bad-ip",seq=1,ack=1),bad_ip=True)); wait(); check()
label("bad-udp-cannot-reach-cpu"); emit_frame(packet(ynet(2,b"bad-udp",seq=1,ack=1),bad_udp=True)); wait(); check()
label("stale-epoch-rejected"); emit_frame(packet(ynet(2,b"stale",seq=1,ack=1,epoch=EPOCH-1))); wait(); check()

body1=b"model-block-odd!"
label("cpu-backpressure-duplicate-ack"); cases.append("to_cpu_ready=0;")
emit_frame(packet(ynet(2,body1,seq=1,ack=1))); wait(); check()
emit_frame(packet(ynet(2,body1,seq=1,ack=1))); wait(); check()
cases.append("to_cpu_ready=1;"); expected_cpu+=body1; wait(); check()

body2=b"next-block"
label("bidirectional-data-and-ack-contention")
host_data=packet(ynet(2,body2,seq=2,ack=1)); ho,hl=vec(host_data)
co,cl=vec(b"MODEL_OK\n")
cases.append(f"fork send_frame({ho},{hl}); send_cpu({co},{cl}); join")
expected_cpu+=body2; wait(); check()
emit_frame(packet(ynet(3,ack=2))); wait(1000)

label("outbound-retry-until-ack"); emit_cpu(b"RETRY\n"); wait(11000)
emit_frame(packet(ynet(3,ack=3))); wait(1000)

label("link-reset-interrupted-app-rx")
body3=bytes(range(225))*4
frame3=packet(ynet(2,body3,seq=3,ack=3)); fo,fl=vec(frame3)
cases += [f"fork send_frame({fo},{fl}); begin wait(app_rx_valid); wait_clocks(10);",
          "link_resetn=0; wait_clocks(5); link_resetn=1; end join"]
wait(); check()
# Remaining transport header state is flushed by the first complete retry;
# the subsequent retry must deliver the original packet once, never a tail.
emit_frame(frame3); wait(3500); check()
emit_frame(frame3); expected_cpu+=body3; wait(3500); check()
label("duplicate-after-link-recovery"); emit_frame(frame3); wait(3500); check()

(BUILD/"e2e_vectors.hex").write_text("\n".join(f"{b:02x}" for b in vectors)+"\n")
(BUILD/"e2e_cases.vh").write_text("\n".join(cases)+"\n")
commands=[
 ["iverilog","-g2012","-Wall",f"-DE2E_VECTOR_LAST={len(vectors)-1}","-I",str(BUILD),"-s","tb_eth_e2e","-o",str(BUILD/"e2e_sim.vvp"),str(HERE/"tb_eth_e2e.sv"),str(ROOT/"source_demo/ethernet/eth_udp_core.v"),str(ROOT/"source_demo/ethernet/eth_stream_transport.v")],
 ["vvp",str(BUILD/"e2e_sim.vvp")]
]
logs=[]
for command in commands:
    result=subprocess.run(command,cwd=BUILD,text=True,capture_output=True)
    logs.append(result.stdout+result.stderr); print(logs[-1],end="")
    (BUILD/"e2e_run.log").write_text("\n".join(logs))
    if result.returncode: raise SystemExit(result.returncode)
actual_cpu=bytes.fromhex((BUILD/"e2e_cpu.log").read_text())
assert actual_cpu==expected_cpu,(len(actual_cpu),len(expected_cpu))
decoded=[]
for line in (BUILD/"e2e_tx.log").read_text().splitlines():
    wire=bytes.fromhex(line.split()[1]); assert wire[:8]==b"\x55"*7+b"\xd5"
    body=wire[8:-4]; assert zlib.crc32(body)==struct.unpack("<I",wire[-4:])[0]
    assert body[:14]==PEER_MAC+LOCAL_MAC+b"\x08\x00"
    assert checksum(body[14:34])==0
    assert body[26:34]==LOCAL_IP+PEER_IP
    source,destination,length,udp_cs=struct.unpack("!HHHH",body[34:42])
    assert (source,destination,udp_cs)==(8000,9001,0)
    assert struct.unpack("!H",body[16:18])[0]==length+20
    payload=body[42:34+length]
    magic,version,kind,n,sid,seq,ack,epoch=struct.unpack("!4sBBHIIII",payload[:24])
    assert magic==b"YNET" and version==1 and sid==SESSION and epoch==EPOCH
    assert n==len(payload)-24
    decoded.append({"kind":kind,"seq":seq,"ack":ack,"body":payload[24:]})
assert decoded[0]=={"kind":4,"seq":0,"ack":0,"body":b""}
outgoing=[p for p in decoded if p["kind"]==2]
assert any(p["seq"]==0 and p["body"]==b"BOOT\n" for p in outgoing)
assert any(p["seq"]==1 and p["body"]==b"MODEL_OK\n" for p in outgoing)
assert sum(p["seq"]==2 and p["body"]==b"RETRY\n" for p in outgoing)>=2
assert all(p["body"] in (b"BOOT\n",b"MODEL_OK\n",b"RETRY\n") for p in outgoing)
acks=[p["ack"] for p in decoded if p["kind"]==3]
assert all(n in acks for n in (1,2,3,4)),acks
assert acks.count(1)>=2 and acks.count(4)>=2,acks
summary={"status":"PASS","cases":labels,"cpu_bytes":len(expected_cpu),"tx_frames":len(decoded),"outbound_data_frames":len(outgoing),"ack_values":acks}
(BUILD/"e2e_result.json").write_text(json.dumps(summary,indent=2))
print(json.dumps(summary))
