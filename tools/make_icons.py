import math, sys, os
from PIL import Image, ImageDraw, ImageFont
S=4; N=64; W=N*S
GROUPS={'proc':(41,98,184),'vec':(214,110,22),'tree':(46,140,62),'view':(120,72,170),'check':(196,48,48)}
F=lambda sz: ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', sz*S)
def base(g):
    c=GROUPS[g]; im=Image.new('RGB',(W,W),c); d=ImageDraw.Draw(im,'RGBA')
    d.rounded_rectangle([2*S,2*S,W-2*S,W//2],radius=12*S,fill=tuple(min(255,int(v*1.12)) for v in c)+(255,))
    d.rectangle([2*S,W//2-12*S,W-2*S,W//2],fill=tuple(min(255,int(v*1.12)) for v in c)+(255,))
    return im,d
P=lambda pts:[(x*S,y*S) for x,y in pts]
WH=(255,255,255,255); LW=lambda w:int(w*S)
def arrow(d,x0,y0,x1,y1,w=3,h=6,col=WH):
    d.line(P([(x0,y0),(x1,y1)]),fill=col,width=LW(w))
    a=math.atan2(y1-y0,x1-x0)
    d.polygon(P([(x1+h*math.cos(a),y1+h*math.sin(a)),(x1+h*math.cos(a+2.3),y1+h*math.sin(a+2.3)),(x1+h*math.cos(a-2.3),y1+h*math.sin(a-2.3))]),fill=col)
def dots(d,pts,r=2.2,col=WH):
    for x,y in pts: d.ellipse(P([(x-r,y-r),(x+r,y+r)]),fill=col)
def tree(d,cx,cy,s=1,col=WH):
    d.rectangle(P([(cx-2*s,cy+6*s),(cx+2*s,cy+18*s)]),fill=col)
    d.ellipse(P([(cx-13*s,cy-16*s),(cx+13*s,cy+9*s)]),fill=col)
def icons():
    out={}
    # 1 normals
    im,d=base('proc')
    pts=[(x,44-10*math.sin((x-10)/44*math.pi)) for x in range(10,55,2)]
    d.line(P(pts),fill=WH,width=LW(3))
    for x in (14,24,34,44,52):
        y=44-10*math.sin((x-10)/44*math.pi); dy=-10*math.cos((x-10)/44*math.pi)*math.pi/44
        n=(dy,-1); l=math.hypot(*n); arrow(d,x,y,x+13*n[0]/l,y+13*n[1]/l,2.5,5)
    out['qSlamNormals/images/icon.png']=im
    # 2 ground
    im,d=base('proc')
    d.polygon(P([(8,46),(20,40),(32,44),(44,36),(56,40),(56,56),(8,56)]),fill=(255,255,255,120))
    d.line(P([(8,46),(20,40),(32,44),(44,36),(56,40)]),fill=WH,width=LW(3.5))
    dots(d,[(14,30),(24,22),(30,32),(40,18),(48,26),(20,12),(52,14),(36,26)],1.8,(255,255,255,170))
    out['qSlamGround/images/icon.png']=im
    # 3 ghosts
    im,d=base('check')
    d.rectangle(P([(29,8),(35,56)]),fill=(220,235,255,255))
    def ghost(x,col):
        d.pieslice(P([(x-9,12),(x+9,30)]),180,360,fill=col); d.rectangle(P([(x-9,21),(x+9,40)]),fill=col)
        for k in range(3): d.polygon(P([(x-9+6*k,40),(x-6+6*k,45),(x-3+6*k,40)]),fill=col)
    ghost(17,WH); ghost(47,(255,255,255,90))
    out['qGhostFilter/images/icon.png']=im
    # 4 planes / shapes (vector edge)
    im,d=base('vec')
    top=P([(32,10),(54,21),(32,32),(10,21)]); d.polygon(top,fill=(255,255,255,235))
    d.polygon(P([(10,21),(32,32),(32,56),(10,44)]),fill=(255,255,255,150))
    d.polygon(P([(54,21),(32,32),(32,56),(54,44)]),fill=(255,255,255,90))
    d.line(P([(32,32),(32,56)]),fill=(255,230,60,255),width=LW(3.5))
    d.line(P([(10,21),(32,32),(54,21)]),fill=(255,230,60,255),width=LW(3.5))
    out['qSlamVector/images/edge.png']=im
    # 5 line tracing
    im,d=base('vec')
    path=[(8,52),(18,44),(28,40),(38,32),(48,20)]
    d.line(P(path),fill=WH,width=LW(3)); 
    d.line(P([(x+5,y+5) for x,y in path]),fill=(255,255,255,140),width=LW(2))
    arrow(d,48,20,55,11,3,6)
    # small profile glyph
    d.line(P([(9,12),(9,22),(14,22),(14,16),(24,16)]),fill=(255,230,60,255),width=LW(2.5))
    out['qSlamVector/images/line.png']=im
    # 6 pipes / columns
    im,d=base('vec')
    d.rectangle(P([(20,14),(44,50)]),fill=(255,255,255,200))
    d.ellipse(P([(20,44),(44,56)]),fill=(255,255,255,200))
    d.ellipse(P([(20,8),(44,20)]),fill=WH,outline=(255,230,60,255),width=LW(2))
    d.line(P([(32,6),(32,58)]),fill=(255,230,60,255),width=LW(2))
    out['qSlamVector/images/pipe.png']=im
    # 7 deviations
    im,d=base('check')
    cols=[(60,90,230),(90,170,250),(120,220,120),(250,220,70),(240,120,50),(220,40,40)]
    for i in range(4):
        for j in range(4):
            v=(i*1.3+j*0.9+ (i*j)%3)/9.0; c=cols[min(5,int(v*6))]
            x0=10+11*i; y0=10+11*j
            d.rectangle(P([(x0,y0),(x0+10,y0+10)]),fill=c+(255,))
    d.rectangle(P([(10,10),(54,54)]),outline=WH,width=LW(2))
    out['qSlamVector/images/dev.png']=im
    # 8 height clip
    im,d=base('view')
    d.rectangle(P([(10,22),(54,42)]),fill=(255,255,255,90))
    dots(d,[(16,32),(24,28),(30,36),(38,30),(46,34),(50,27)],2,WH)
    dots(d,[(18,12),(34,10),(46,52),(22,54)],1.6,(255,255,255,110))
    d.line(P([(6,22),(58,22)]),fill=(255,230,60,255),width=LW(3)); d.line(P([(6,42),(58,42)]),fill=(255,230,60,255),width=LW(3))
    out['qSlamVector/images/clip.png']=im
    # 9 DXF export
    im,d=base('vec')
    d.polygon(P([(14,8),(40,8),(50,18),(50,56),(14,56)]),fill=WH)
    d.polygon(P([(40,8),(40,18),(50,18)]),fill=(230,200,170,255))
    d.text((32*S,40*S),"DXF",font=F(11),fill=GROUPS['vec']+(255,),anchor='mm')
    d.line(P([(19,22),(32,16),(44,24)]),fill=GROUPS['vec']+(255,),width=LW(2.5))
    out['qSlamVector/images/dxf.png']=im
    # 10 tree segmentation
    im,d=base('tree')
    tree(d,22,26,0.85); tree(d,44,24,0.85,(255,255,255,170))
    d.rectangle(P([(9,9),(35,55)]),outline=(255,230,60,255),width=LW(2.5))
    out['qTreeSeg/images/icon.png']=im
    # 11 tree export
    im,d=base('tree')
    tree(d,22,26,0.85)
    d.polygon(P([(38,22),(56,22),(56,50),(38,50)]),fill=WH)
    d.text((47*S,36*S),"CSV",font=F(7),fill=GROUPS['tree']+(255,),anchor='mm')
    arrow(d,30,52,44,56,2.5,5,(255,230,60,255))
    out['qTreeSeg/images/export.png']=im
    # 12 tree editor
    im,d=base('tree')
    tree(d,24,26,0.85)
    d.polygon(P([(40,52),(36,56),(37,50),(52,30),(56,34)]),fill=(255,230,60,255))
    out['qTreeSeg/images/edit.png']=im
    # 13 batch
    im,d=base('tree')
    for k,a in ((0,110),(1,170),(2,255)):
        x=12+k*7; y=10+k*7
        d.rounded_rectangle(P([(x,y),(x+30,y+30)]),radius=4*S,fill=(255,255,255,a),outline=GROUPS['tree']+(255,),width=LW(1.5))
    tree(d,41,37,0.55,GROUPS['tree']+(255,))
    out['qTreeSeg/images/batch.png']=im
    # 14 xray view
    im,d=base('view')
    d.polygon(P([(12,52),(12,24),(32,10),(52,24),(52,52)]),outline=WH,width=LW(3))
    d.line(P([(12,24),(52,24)]),fill=(255,255,255,140),width=LW(2))
    d.line(P([(22,36),(42,36)]),fill=(255,255,255,140),width=LW(2))
    d.line(P([(32,24),(32,52)]),fill=(255,255,255,140),width=LW(2))
    d.text((32*S,44*S),"X",font=F(14),fill=(255,230,60,255),anchor='mm')
    out['qXRay/images/icon.png']=im
    # 15 xray export
    im,d=base('view')
    d.rectangle(P([(8,10),(46,44)]),fill=(255,255,255,60),outline=WH,width=LW(2.5))
    for k in range(3):
        d.line(P([(8,21+11*k-11+11),(46,21+11*k-11+11)]),fill=(255,255,255,110),width=LW(1))
        d.line(P([(8+12.7*(k+1),10),(8+12.7*(k+1),44)]),fill=(255,255,255,110),width=LW(1))
    arrow(d,36,40,52,54,3,6,(255,230,60,255))
    out['qXRay/images/export.png']=im
    # 16 GCP
    im,d=base('check')
    cx,cy,r=32,32,20
    for i in range(2):
        for j in range(2):
            d.rectangle(P([(cx-r+i*r,cy-r+j*r),(cx+i*r,cy+j*r)]),fill=WH if (i+j)%2==0 else (60,90,200,255))
    d.rectangle(P([(cx-r,cy-r),(cx+r,cy+r)]),outline=WH,width=LW(2))
    d.ellipse(P([(cx-3.5,cy-3.5),(cx+3.5,cy+3.5)]),fill=(255,230,60,255))
    out['qSlamCheck/images/icon.png']=im
    return out
root=sys.argv[1]
ic=icons()
MASK=Image.new('L',(W,W),0); ImageDraw.Draw(MASK).rounded_rectangle([2*S,2*S,W-2*S,W-2*S],radius=12*S,fill=255)
for k in ic:
    a=ic[k].convert('RGBA'); a.putalpha(MASK); ic[k]=a
for k,im in ic.items():
    p=os.path.join(root,k); os.makedirs(os.path.dirname(p),exist_ok=True)
    im.resize((N,N),Image.LANCZOS).save(p)
# preview sheet
labels={'qSlamNormals/images/icon.png':'SLAM normály','qSlamGround/images/icon.png':'Klasifikácia terénu','qGhostFilter/images/icon.png':'Ghosty',
'qSlamVector/images/edge.png':'Roviny a útvary','qSlamVector/images/line.png':'Sledovanie línie','qSlamVector/images/pipe.png':'Potrubia / stĺpy',
'qSlamVector/images/dev.png':'Odchýlky od roviny','qSlamVector/images/clip.png':'Orez výšky','qSlamVector/images/dxf.png':'Export DXF',
'qTreeSeg/images/icon.png':'Segmentácia stromov','qTreeSeg/images/export.png':'Export stromov','qTreeSeg/images/edit.png':'Editor stromov',
'qTreeSeg/images/batch.png':'Dávkové spracovanie','qXRay/images/icon.png':'X-ray','qXRay/images/export.png':'Export obrazu X-ray','qSlamCheck/images/icon.png':'Kontrola na GCP'}
cols=4; cw,ch=230,130; sheet=Image.new('RGB',(cols*cw,((len(ic)+cols-1)//cols)*ch+10),(246,246,246)); sd=ImageDraw.Draw(sheet)
f=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',15)
for i,(k,im) in enumerate(ic.items()):
    x=(i%cols)*cw; y=(i//cols)*ch+10
    big=im.resize((64,64),Image.LANCZOS); small=im.resize((24,24),Image.LANCZOS)
    sheet.paste(big,(x+20,y),big); sheet.paste(small,(x+100,y+20),small)
    sd.text((x+20,y+74),labels[k],font=f,fill=(30,30,30))
sheet.save(os.path.join(root,'icons_preview.png'))
print(len(ic))
