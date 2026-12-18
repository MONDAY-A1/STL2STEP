"""Extract the enclosed logo from the original non-transparent PNG."""
from pathlib import Path
from PIL import Image,ImageDraw,ImageOps
root=Path(__file__).resolve().parent
im=Image.open(root.parent/'发布/LOGO.png').convert('L')
background=im.getpixel((0,0))
mask=im.point(lambda x:255 if x<background-10 else 0)
ImageDraw.floodfill(mask,(0,0),128)
mask=mask.point(lambda x:0 if x==128 else 255)
mask=mask.crop(mask.getbbox())
assert mask.size==(410,287), 'Check logo contour against source'
glyph=Image.new('RGBA',mask.size,(255,255,255,0))
glyph.putalpha(mask)
glyph.save(root/'qt/mark.png')
def icon(size):
    u=4
    n=u*size
    a=Image.new('RGBA',(n,n))
    d=ImageDraw.Draw(a)
    d.rounded_rectangle((1,1,n-2,n-2),radius=n*.22,fill='#262626',outline='#818181',width=max(1,round(n*.008)))
    # At taskbar sizes widen the narrow gap by shifting each component out.
    img=ImageOps.contain(glyph,(round(n*.80),round(n*.80)),Image.Resampling.LANCZOS)
    if size<=48:
        left=mask.copy()
        ImageDraw.floodfill(left,(245,10),0)
        right=mask.copy()
        ImageDraw.floodfill(right,(110,12),0)
        for part,shift in [(left,-2),(right,2)]:
            piece=glyph.copy();piece.putalpha(part)
            a.alpha_composite(piece.resize(img.size,Image.Resampling.LANCZOS),((n-img.width)//2+shift,(n-img.height)//2))
    else:a.alpha_composite(img,((n-img.width)//2,(n-img.height)//2))
    return a.resize((size,size),Image.Resampling.LANCZOS)
sizes=[16,20,24,32,40,48,64,96,128,256]
icons=[icon(k) for k in sizes]
# Use conventional BGRA DIBs with AND masks at shell sizes and PNG at 256.
from io import BytesIO
import struct
def encode(im):
    n=im.width
    if n==256:
        data=BytesIO()
        im.save(data,format='PNG')
        return data.getvalue()
    bottom=im.transpose(Image.Transpose.FLIP_TOP_BOTTOM)
    bgra=bottom.tobytes('raw','BGRA')
    stride=((n+31)//32)*4
    bits=bytearray(stride*n)
    for i,a in enumerate(bottom.getchannel('A').tobytes()):
        y,x=divmod(i,n)
        if a<128:bits[y*stride+x//8]|=128>>(x%8)
    return struct.pack('<IiiHHIIiiII',40,n,2*n,1,32,0,len(bgra),0,0,0,0)+bgra+bits
entries=bytearray(struct.pack('<HHH',0,1,len(icons)))
frames=bytearray()
for im in icons:
    raw=encode(im)
    entries.extend(struct.pack('<BBBBHHII',im.width%256,im.height%256,0,0,1,32,len(raw),6+16*len(icons)+len(frames)))
    frames.extend(raw)
(root/'build/app.ico').write_bytes(entries+frames)
icons[-1].save(root/'qt/logo.png')
