import struct, csv
ram=open('ram.bin','rb').read()
BASE=0x130  # file offset of g_follow within the 0x20000000 SRAM dump
TURN=BASE+1636; NAV=BASE+3380
U16=struct.Struct('<H').unpack_from; U32=struct.Struct('<I').unpack_from; F=struct.Struct('<f').unpack_from

tt=[]
next_i,count=U16(ram,TURN+1728+0),U16(ram,TURN+1728+2)  # TurnTrace next(4B last_ms first) careful
# TurnTrace: samples[48] 1728, last_ms(4), next(1), count(1)
next_b,count_b=ram[TURN+1728+4], ram[TURN+1728+5]
n=count_b
for i in range(n):
    idx=(next_b + i) % 48
    o=TURN+idx*36
    tt.append(dict(ms=U32(ram,o)[0], distance=F(ram,o+4)[0], turn=F(ram,o+8)[0],
        position=F(ram,o+12)[0], lt=F(ram,o+16)[0], rt=F(ram,o+20)[0],
        ls=F(ram,o+24)[0], rs=F(ram,o+28)[0], mask=ram[o+32], kind=ram[o+33],
        route=ram[o+34], capturing=ram[o+35]))
with open('turn_trace.csv','w',newline='') as f:
    w=csv.DictWriter(f, fieldnames=list(tt[0].keys())); w.writeheader(); w.writerows(tt)

nav=[]; NAVN=6144
naxt,navc=U16(ram,NAV+NAVN)[0],U16(ram,NAV+NAVN+2)[0]
for i in range(navc):
    idx=(naxt+i)%128
    o=NAV+idx*48
    nav.append(dict(ms=U32(ram,o)[0], dt=F(ram,o+4)[0], heading=F(ram,o+8)[0],
      distance=F(ram,o+12)[0], ls=F(ram,o+16)[0], rs=F(ram,o+20)[0],
      route_index=U32(ram,o+24)[0], junctions=U16(ram,o+28)[0],
      cnt_l=U16(ram,o+30)[0], cnt_r=U16(ram,o+32)[0],
      raw=ram[o+34], line=ram[o+35], prefilter=ram[o+36], obs=ram[o+37],
      rbefore=ram[o+38], rafter=ram[o+39], ev=ram[o+40], sides=ram[o+41],
      rej=ram[o+42], hsrc=ram[o+43], cand=ram[o+44], stop=ram[o+45]))
with open('navigation_trace.csv','w',newline='') as f:
    w=csv.DictWriter(f, fieldnames=list(nav[0].keys())); w.writeheader(); w.writerows(nav)
print('turn samples',len(tt),'nav samples',len(nav))
print('turn ms range',tt[0]['ms'],tt[-1]['ms'])
print('nav ms range',nav[0]['ms'],nav[-1]['ms'])
