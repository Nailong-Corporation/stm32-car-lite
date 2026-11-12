import sys, math, struct, zlib
exec(open('measure_photo.py').read().split("def main()")[0])
w,h,c,img = read_png(sys.argv[1])
def px(x,y):
    i=(y*w+x)*c; return img[i],img[i+1],img[i+2]
step=4
W,H=w//step,h//step
out=bytearray(W*H*3)
for Y in range(H):
    for X in range(W):
        x,y=X*step,Y*step
        r,g,b=px(x,y)
        if r>175 and g>175 and b>160 and abs(r-b)<40 and abs(r-g)<40: col=(0,255,0)      # white line
        elif r>140 and g<90 and b<100 and r>g+60 and r>b+50: col=(255,0,0)               # red strip (bar front)
        elif b>150 and b>r+90 and b>g+70 and r<110: col=(0,128,255)                      # vivid blue pots
        else: col=(r//3,g//3,b//3)
        i=(Y*W+X)*3; out[i:i+3]=bytes(col)
def write_png(path,W,H,rgb):
    raw=bytearray()
    for y in range(H):
        raw.append(0); raw+=rgb[y*W*3:(y+1)*W*3]
    def chunk(t,d):
        return struct.pack('>I',len(d))+t+d+struct.pack('>I',zlib.crc32(t+d)&0xffffffff)
    png=b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',struct.pack('>IIBBBBB',W,H,8,2,0,0,0))
    png+=chunk(b'IDAT',zlib.compress(bytes(raw),6))+chunk(b'IEND',b'')
    open(path,'wb').write(png)
write_png(sys.argv[2],W,H,out)
print('wrote',sys.argv[2],W,H)
