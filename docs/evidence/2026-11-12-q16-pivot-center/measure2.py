import sys, math
exec(open('measure_photo.py').read().split("def main()")[0])
w,h,c,img = read_png(sys.argv[1])
def px(x,y):
    i=(y*w+x)*c; return img[i],img[i+1],img[i+2]
red=[]
for y in range(0,h,2):
    for x in range(0,w,2):
        r,g,b=px(x,y)
        if r>140 and g<90 and b<100 and r>g+60 and r>b+50: red.append((x,y))
# dominant cluster: keep points within 250 px of the median
xs=sorted(p[0] for p in red); ys=sorted(p[1] for p in red)
cx=xs[len(xs)//2]; cy=ys[len(ys)//2]
cl=[p for p in red if math.hypot(p[0]-cx,p[1]-cy)<260]
n=float(len(cl)); mx=sum(p[0] for p in cl)/n; my=sum(p[1] for p in cl)/n
sxx=sum((p[0]-mx)**2 for p in cl)/n; syy=sum((p[1]-my)**2 for p in cl)/n
sxy=sum((p[0]-mx)*(p[1]-my) for p in cl)/n
ang=0.5*math.atan2(2*sxy,sxx-syy)
u=(math.cos(ang),math.sin(ang))
proj=[(p[0]-mx)*u[0]+(p[1]-my)*u[1] for p in cl]
span=max(proj)-min(proj)
print('red strip: n=%d centre=(%.1f,%.1f) axis=%.2f deg span=%.1f px'%(len(cl),mx,my,math.degrees(ang),span))
px_cm = span/7.7  # red strip spans the 8-channel bar
print('scale=%.2f px/cm'%px_cm)
# car heading is the bar normal
nx,ny=-u[1],u[0]
# white line points
white=[]
for y in range(int(my)-700,int(my)+700,2):
    if y<0 or y>=h: continue
    for x in range(int(mx)-700,int(mx)+700,2):
        if x<0 or x>=w: continue
        r,g,b=px(x,y)
        if r>170 and g>170 and b>150 and abs(r-b)<45: white.append((x,y))
print('white points near car:',len(white))
# distance from the bar centre along the car axis to the line: pick the line
# samples, project each onto the normal, take the median of the closest band
s=math.sin(math.radians(math.degrees(ang)+90))
best=None
for p in white:
    d=(p[0]-mx)*nx+(p[1]-my)*ny
    t=(p[0]-mx)*u[0]+(p[1]-my)*u[1]
    if abs(t)<span*0.6:
        if best is None or abs(d)<abs(best[0]): best=(d,t,p)
print('nearest line along car axis: %.2f px = %.2f cm (t=%.1f px)'%(best[0],best[0]/px_cm,best[1]))
# line direction: PCA of white points near the car
cl2=[p for p in white if math.hypot(p[0]-mx,p[1]-my)<400]
n2=float(len(cl2)); lx=sum(p[0] for p in cl2)/n2; ly=sum(p[1] for p in cl2)/n2
lxx=sum((p[0]-lx)**2 for p in cl2)/n2; lyy=sum((p[1]-ly)**2 for p in cl2)/n2
lxy=sum((p[0]-lx)*(p[1]-ly) for p in cl2)/n2
lang=0.5*math.atan2(2*lxy,lxx-lyy)
print('line direction near car=%.2f deg (vs bar axis %.2f) -> %.1f deg apart'%(math.degrees(lang),math.degrees(ang),((math.degrees(lang)-math.degrees(ang)+90)%180)-90))
