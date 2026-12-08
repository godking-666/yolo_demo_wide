"""Packet-level Icarus test; independent Python/zlib Ethernet construction."""
from pathlib import Path
import struct, subprocess, zlib, json

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
BUILD = HERE / "core_build"
BUILD.mkdir(exist_ok=True)
LOCAL_MAC = bytes.fromhex("0250414e4755")
PEER_MAC = bytes.fromhex("102030405060")
LOCAL_IP = bytes.fromhex("c0a8010b")
PEER_IP = bytes.fromhex("c0a80169")

def checksum(data):
    data += b"\0" * (len(data) & 1)
    total = sum(struct.unpack(f"!{len(data)//2}H", data))
    while total >> 16:
        total = (total & 65535) + (total >> 16)
    return (~total) & 65535

def ethernet(data, pad=True):
    if pad:
        data += bytes(max(0, 60-len(data)))
    return b"\x55"*7+b"\xd5"+data+struct.pack("<I",zlib.crc32(data))

def udp(payload, *, destination=LOCAL_IP, port=8000, udp_check=True,
        fragment=0x4000, version=0x45, bad_ip=False, bad_udp=False,
        udp_length_delta=0, ethertype=0x0800, pad=True):
    length = 8+len(payload)+udp_length_delta
    u = struct.pack("!HHHH",9001,port,length,0)+payload
    if udp_check:
        c = checksum(PEER_IP+destination+struct.pack("!BBH",0,17,length)+u) or 65535
        if bad_udp: c ^= 1
        u = u[:6]+struct.pack("!H",c)+u[8:]
    ip = struct.pack("!BBHHHBBH4s4s",version,0,28+len(payload),0x1234,fragment,64,17,0,PEER_IP,destination)
    c=checksum(ip) ^ (1 if bad_ip else 0)
    ip=ip[:10]+struct.pack("!H",c)+ip[12:]
    return ethernet(LOCAL_MAC+PEER_MAC+struct.pack("!H",ethertype)+ip+u,pad)

def arp(destination=LOCAL_IP):
    a=struct.pack("!HHBBH",1,0x0800,6,4,1)+PEER_MAC+PEER_IP+bytes(6)+destination
    return ethernet(bytes.fromhex("ffffffffffff")+PEER_MAC+b"\x08\x06"+a)

vectors=[]; cases=[]; expected_rx=[]; expected_tx=[]; labels=[]
rx_count=0; tx_count=0
def vector(data):
    start=len(vectors); vectors.extend(data); return start,len(data)
def emit_frame(data,error=-1):
    start,length=vector(data); cases.append(f"send_frame({start},{length},{error});")
def counts(): cases.append(f"check_counts({rx_count},{tx_count});")
def test(label,data,payload=None,error=-1,tx=None):
    global rx_count,tx_count
    labels.append(label); cases.append(f'$display("CASE {label}");')
    emit_frame(data,error)
    if payload is not None:
        expected_rx.append(payload); rx_count+=1
    if tx is not None: expected_tx.append(tx); tx_count+=1
    counts()

test("arp-local",arp(),tx=("arp",None))
test("arp-other-ip-subset",arp(bytes.fromhex("c0a8010a")))
test("udp-odd-checksum",udp(bytes(range(21))),bytes(range(21)))
test("udp-checksum-disabled",udp(b"ABCDEFG",udp_check=False),b"ABCDEFG")
maximum=bytes(range(256))*4
test("udp-maximum",udp(maximum),maximum)
test("udp-zero-payload-rejected",udp(b""))
bad=bytearray(udp(b"badfcs")); bad[-1]^=1
test("bad-fcs",bytes(bad))
test("truncated",udp(bytes(range(80)))[:-10])
test("wrong-ip",udp(b"ip",destination=bytes.fromhex("c0a8010a")))
test("wrong-port",udp(b"port",port=8001))
test("bad-ip-checksum",udp(b"ipsum",bad_ip=True))
test("bad-udp-checksum",udp(b"udpsum",bad_udp=True))
test("fragment-mf",udp(b"fragment",fragment=0x2000))
test("ip-options-rejected",udp(b"options",version=0x46))
test("udp-length-mismatch",udp(b"length",udp_check=False,udp_length_delta=1))
test("oversize-payload",udp(maximum+b"x"))
test("phy-error",udp(b"phyerror"),error=40)
test("vlan-rejected",udp(b"vlan",ethertype=0x8100))
test("runt-frame",udp(b"x",pad=False))
bad_preamble=bytearray(udp(b"preamble")); bad_preamble[3]=0
test("bad-preamble",bytes(bad_preamble))
test("invalid-zero-udp-length",udp(b"",udp_check=False,udp_length_delta=-8))
test("invalid-short-udp-length",udp(b"",udp_check=False,udp_length_delta=-1))
test("recovery-after-errors",udp(b"recovered"),b"recovered")

labels.append("backpressure-and-busy-drop")
cases.append("app_rx_ready=0;")
emit_frame(udp(b"held-packet")); cases.append("wait_clocks(300);")
emit_frame(udp(b"must-be-dropped")); cases.append("wait_clocks(100);")
cases.append("app_rx_ready=1;")
expected_rx.append(b"held-packet"); rx_count+=1; counts()

labels.append("minimum-gap-busy-drop")
emit_frame(udp(bytes(range(80)))); cases.append("repeat(12) @(negedge rx_clk);")
emit_frame(udp(b"second-busy-packet"))
expected_rx.append(bytes(range(80))); rx_count+=1; counts()
test("retry-after-busy",udp(b"second-busy-packet"),b"second-busy-packet")

tx_cases=[(1,1,3,1),(21,21,17,1),(1024,1024,32,0),(8,3,40,0),(3,8,50,0)]
# Exercise the byte-prefetch pipeline around padding and RAM-index boundaries.
tx_cases += [(n,n,83,1) for n in (2,16,17,18,19,63,64,65,1023)]
for length,actual,seed,gaps in tx_cases:
    labels.append(f"tx-{length}-{actual}")
    cases.append(f"send_app({length},{actual},{seed},{gaps});")
    if length==actual:
        expected_tx.append(("udp",bytes((seed+k)&255 for k in range(length)))); tx_count+=1
    counts()

labels.append("arp-pending-during-udp-tx")
arp_offset,arp_length=vector(arp())
cases.append(f"fork send_app(513,513,90,0); begin wait(gmii_tx_en); send_frame({arp_offset},{arp_length},-1); end join")
expected_tx.append(("udp",bytes((90+k)&255 for k in range(513))))
expected_tx.append(("arp",None)); tx_count+=2; counts()

# Reset mid-application-packet, then continue the tail with the original length.
# The incomplete tail must be discarded; a full retransmission must work.
labels.append("tx-link-reset-tail-recovery")
cases += ["@(negedge clk); app_tx_valid=1; app_tx_data=8'h11; app_tx_length=5; app_tx_last=0;",
          "@(posedge clk); @(negedge clk); app_tx_valid=0; resetn=0; rx_resetn=0;",
          "wait_clocks(5); resetn=1; rx_resetn=1; wait_clocks(10);",
          "send_app(5,4,70,1);"]
counts()
cases.append("send_app(5,5,70,1);")
expected_tx.append(("udp",bytes(range(70,75)))); tx_count+=1; counts()
test("rx-after-link-reset",udp(b"new-session"),b"new-session")

labels.append("rx-link-reset-mid-frame")
reset_frame=udp(bytes(range(100)))
offset,length=vector(reset_frame)
cases += [f"send_frame({offset},40,-1);", "resetn=0; rx_resetn=0; wait_clocks(5);",
          "resetn=1; rx_resetn=1; wait_clocks(10);",
          f"send_frame({offset+40},{length-40},-1);"]
counts()
test("rx-retransmit-after-mid-frame-reset",udp(b"retry-reset"),b"retry-reset")

(BUILD/"core_vectors.hex").write_text("\n".join(f"{b:02x}" for b in vectors)+"\n",encoding="ascii")
(BUILD/"core_cases.vh").write_text("\n".join(cases)+"\n",encoding="ascii")
commands=[
    ["iverilog","-g2012","-Wall",f"-DCORE_VECTOR_LAST={len(vectors)-1}","-I",str(BUILD),"-s","tb_eth_udp_core","-o",str(BUILD/"core_sim.vvp"),str(HERE/"tb_eth_udp_core.sv"),str(ROOT/"source_demo/ethernet/eth_udp_core.v")],
    ["vvp",str(BUILD/"core_sim.vvp")],
]
logs=[]
for command in commands:
    result=subprocess.run(command,cwd=BUILD,text=True,capture_output=True)
    logs.append(result.stdout+result.stderr)
    print(result.stdout+result.stderr,end="")
    if result.returncode:
        (BUILD/"core_run.log").write_text("\n".join(logs),encoding="utf-8")
        raise SystemExit(result.returncode)

rx_lines=(BUILD/"core_rx.log").read_text().splitlines()
assert len(rx_lines)==len(expected_rx)
for line,payload in zip(rx_lines,expected_rx):
    _,mac,ip,port,length,data=line.split()
    assert (mac,ip,port)==(PEER_MAC.hex(),PEER_IP.hex(),"2329"),line
    assert int(length)==len(payload) and bytes.fromhex(data)==payload,line

tx_lines=(BUILD/"core_tx.log").read_text().splitlines()
assert len(tx_lines)==len(expected_tx)
for line,(kind,payload) in zip(tx_lines,expected_tx):
    wire=bytes.fromhex(line.split()[1]); assert wire[:8]==b"\x55"*7+b"\xd5"
    body=wire[8:-4]; assert struct.unpack("<I",wire[-4:])[0]==zlib.crc32(body)
    assert len(body)>=60 and body[:6]==PEER_MAC and body[6:12]==LOCAL_MAC
    if kind=="arp":
        expected=struct.pack("!HHBBH",1,0x0800,6,4,2)+LOCAL_MAC+LOCAL_IP+PEER_MAC+PEER_IP
        assert body[12:14]==b"\x08\x06" and body[14:42]==expected
    else:
        assert body[12:14]==b"\x08\x00" and checksum(body[14:34])==0
        assert body[26:30]==LOCAL_IP and body[30:34]==PEER_IP
        assert struct.unpack("!HHHH",body[34:42])==(8000,9001,len(payload)+8,0)
        assert struct.unpack("!H",body[16:18])[0]==len(payload)+28
        assert body[42:42+len(payload)]==payload
        assert all(b==0 for b in body[42+len(payload):])

summary={"status":"PASS","cases":len(labels),"labels":labels,"rx_packets":len(expected_rx),"tx_packets":len(expected_tx),"cdc_clocks_ns":[8.0,6.6]}
(BUILD/"core_run.log").write_text("\n".join(logs),encoding="utf-8")
(BUILD/"core_result.json").write_text(json.dumps(summary,indent=2),encoding="utf-8")
print(json.dumps(summary))
