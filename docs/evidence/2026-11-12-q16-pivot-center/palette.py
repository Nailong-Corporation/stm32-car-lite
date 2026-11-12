import sys, zlib, struct
exec(open('measure_photo.py').read().split("def main()")[0])
w,h,c,img = read_png(sys.argv[1])
step=8
from collections import Counter
cnt=Counter()
for y in range(0,h,step):
    for x in range(0,w,step):
        i=(y*w+x)*c
        r,g,b=img[i],img[i+1],img[i+2]
        cnt[(r//32*32,g//32*32,b//32*32)]+=1
for k,v in cnt.most_common(12):
    print(k,v)
