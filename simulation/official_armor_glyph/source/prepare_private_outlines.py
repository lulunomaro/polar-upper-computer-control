"""Public 2025 decal -> private outlines, registered to mechanical screw axes.
White screw circles are cutout/alignment marks. Keep every interior glyph
component (including separate sentry symbol strokes and enclosed holes).
"""
import cv2,numpy as np,json,pathlib,hashlib
R=pathlib.Path(__file__).resolve().parents[1];G=R.parent/'official-armor-geometry-v1';O=R/'private_outlines';O.mkdir(exist_ok=True)
physical=[x['center_local_yz_mm'] for x in json.loads((R/'config/screw_axes.json').read_text())['rows']]
physical=np.array(sorted(physical,key=lambda p:(p[1]<0,p[0])));rows={}
for name,file in [('numeral3','02.jpg'),('sentry','07.jpg')]:
 p=R/'private_assets/decal_images'/file;g=cv2.imread(str(p),0);h,w=g.shape;n,labels,stats,cens=cv2.connectedComponentsWithStats((g>200).astype(np.uint8));holes=[];holeids=[]
 for i in range(1,n):
  x,y,ww,hh,area=stats[i];u,v=cens[i]
  if area>200 and .8<ww/hh<1.2 and (u<.25*w or u>.75*w) and (v<.2*h or v>.8*h):holes.append([float(u),float(v)]);holeids.append(i)
 assert len(holes)==4;holes=np.array(sorted(holes,key=lambda p:(p[1]>h/2,p[0])));A=np.c_[holes,np.ones(4)];M=np.linalg.lstsq(A,physical,rcond=None)[0].T;res=np.linalg.norm(A@M.T-physical,axis=1)
 # No small speckles or corner backing fragments; independent published artwork topology.
 ids=[i for i in range(1,n) if i not in holeids and stats[i,4]>200 and .15*w<cens[i,0]<.85*w and .05*h<cens[i,1]<.95*h];mask=np.isin(labels,ids).astype(np.uint8);cs,hierarchy=cv2.findContours(mask,cv2.RETR_CCOMP,cv2.CHAIN_APPROX_SIMPLE);polys=[]
 for i,c in enumerate(cs):
  pts=cv2.approxPolyDP(c,.25,True).reshape(-1,2);yz=(np.c_[pts,np.ones(len(pts))]@M.T)/1000;polys.append(dict(index=i,parent=int(hierarchy[0,i,3]),yz_m=yz.tolist()))
 (O/(name+'.json')).write_text(json.dumps(polys));cv2.imwrite(str(O/(name+'_mask.png')),mask*255)
 rows[name]=dict(source_image_sha256=hashlib.sha256(p.read_bytes()).hexdigest(),source_file=file,image_pixels=[w,h],hole_centroids_px=holes.tolist(),screw_centers_local_yz_mm=physical.tolist(),pixel_to_local_yz_mm=M.tolist(),hole_fit_residual_mm=res.tolist(),glyph_connected_components=len(ids),contours=len(cs),contour_simplification_px=.25,white_threshold=200,paint_relief_m=.00002,registration='Mechanical four-hole artwork/CAD fit; not detector feedback. Not proof of actual sticker manufacture tolerance.')
(R/'config/alignments.json').write_text(json.dumps(rows,indent=2));print(json.dumps(rows,indent=2))
