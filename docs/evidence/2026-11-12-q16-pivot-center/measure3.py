import sys, math, struct, zlib
exec(open('measure_photo.py').read().split("def main()")[0])
w,h,c,img = read_png(sys.argv[1])
def px(x,y):
    i=(y*w+x)*c; return img[i],img[i+1],img[i+2]
# --- bar (vivid red strip at the very front of the sensor board)
red=[]
for y in range(0,h,2):
    for x in range(0,w,2):
        r,g,b=px(x,y)
        if r>140 and g<90 and b<100 and r>g+60 and r>b+50: red.append((x,y))
xs=sorted(p[0] for p in red); ys=sorted(p[1] for p in red)
cx=xs[len(xs)//2]; cy=ys[len(ys)//2]
cl=[p for p in red if math.hypot(p[0]-cx,p[1]-cy)<260]
n=float(len(cl)); mx=sum(p[0] for p in cl)/n; my=sum(p[1] for p in cl)/n
sxx=sum((p[0]-mx)**2 for p in cl)/n; syy=sum((p[1]-my)**2 for p in cl)/n
sxy=sum((p[0]-mx)*(p[1]-my) for p in cl)/n
ang=0.5*math.atan2(2*sxy,sxx-syy)
u=(math.cos(ang),math.sin(ang)); nrm=(-u[1],u[0])
proj=[(p[0]-mx)*u[0]+(p[1]-my)*u[1] for p in cl]
span=max(proj)-min(proj); px_cm=span/7.7
print('bar centre=(%.0f,%.0f) axis=%.1f deg span=%.0f px scale=%.2f px/cm'%(mx,my,math.degrees(ang),span,px_cm))
# --- white line pixels in an annulus, then robust line fit (perpendicular median)
pts=[]
for y in range(0,h,2):
    for x in range(0,w,2):
        d=math.hypot(x-mx,y-my)
        if d<220 or d>800: continue
        r,g,b=px(x,y)
        if r>175 and g>175 and b>160 and abs(r-b)<40 and abs(r-g)<40: pts.append((x,y))
n2=float(len(pts)); lx=sum(p[0] for p in pts)/n2; ly=sum(p[1] for p in pts)/n2
lxx=sum((p[0]-lx)**2 for p in pts)/n2; lyy=sum((p[1]-ly)**2 for p in pts)/n2
lxy=sum((p[0]-lx)*(p[1]-ly) for p in pts)/n2
lang=0.5*math.atan2(2*lxy,lxx-lyy)
lu=(math.cos(lang),math.sin(lang)); ln=(-lu[1],lu[0])
print('line points=%d direction=%.1f deg'%(len(pts),math.degrees(lang)))
# distance from bar centre to the line: median perpendicular offset of points
# close to the bar centre band (so we measure the line the car is next to)
offs=sorted(((p[0]-mx)*ln[0]+(p[1]-my)*ln[1],(p[0]-lx)*ln[0]+(p[1]-ly)*ln[1]) for p in pts)
import statistics
# cluster offsets of nearby points (within 500 px along the line)
near=[o for o,t in offs if abs(t)<500]
print('near offsets: n=%d min=%.1f max=%.1f'%(len(near),min(near),max(near)))
print('=> bar-to-line perpendicular distance candidates: %.2f cm / %.2f cm'%(min(near)/px_cm,max(near)/px_cm))
print('angle between car axis and line: %.1f deg'%(((math.degrees(lang)-math.degrees(ang)-90+90)%180)-90))
print('heading error (car axis vs line): %.1f deg'%(abs(((math.degrees(lang)-(math.degrees(ang)+90)+90)%180)-90)))

# --- refine: keep white pixels within 140 px of the bar along the normal and
# fit only that band (the line the car is next to)
band=[p for p in pts if abs((p[0]-mx)*ln[0]+(p[1]-my)*ln[1])<140]
print('band points=%d'%len(band))
if len(band)>50:
    n3=float(len(band)); bx=sum(p[0] for p in band)/n3; by=sum(p[1] for p in band)/n3
    bxx=sum((p[0]-bx)**2 for p in band)/n3; byy=sum((p[1]-by)**2 for p in band)/n3
    bxy=sum((p[0]-bx)*(p[1]-by) for p in band)/n3
    bang=0.5*math.atan2(2*bxy,bxx-byy)
    bu=(math.cos(bang),math.sin(bang)); bn=(-bu[1],bu[0])
    doff=sorted((p[0]-mx)*bn[0]+(p[1]-my)*bn[1] for p in band)
    med=doff[len(doff)//2]
    print('band line direction=%.1f deg  median offset=%.1f px = %.2f cm'%(math.degrees(bang),med,med/px_cm))
    print('heading (bar normal) vs line: %.1f deg'%(((math.degrees(bang)-(math.degrees(ang)+90)+90)%180)-90))
    # spread of along-line positions to confirm it is a line, not a blob
    t=[(p[0]-mx)*bu[0]+(p[1]-my)*bu[1] for p in band]
    print('along extent=%.0f px (%.1f cm)'%(max(t)-min(t),(max(t)-min(t))/px_cm))
