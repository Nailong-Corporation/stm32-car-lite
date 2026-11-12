import sys, math
exec(open('measure_photo.py').read().split("def main()")[0])
w,h,c,img = read_png(sys.argv[1])
def px(x,y):
    i=(y*w+x)*c; return img[i],img[i+1],img[i+2]
bin=64
from collections import Counter
blue=Counter(); red=Counter()
for y in range(0,h,2):
    for x in range(0,w,2):
        r,g,b=px(x,y)
        if b>150 and b>r+90 and b>g+70 and r<110: blue[(x//bin,y//bin)]+=1
        if r>150 and g<80 and b<90: red[(x//bin,y//bin)]+=1
print('blue bins', blue.most_common(6))
print('red bins', red.most_common(6))
