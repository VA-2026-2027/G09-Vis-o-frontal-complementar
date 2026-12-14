"""CPU baseline: lane markings, metric ground projection, pedestrian HOG.

OpenCV is a container dependency. No fabricated intrinsic/extrinsic calibration.
Ground projection requires measured K and base_from_optical transform.
"""
import cv2
import numpy as np


def ground_point(u, v, k, rotation, origin):
    ray = rotation @ np.linalg.solve(k, np.array([u, v, 1.0]))
    if ray[2] >= -1e-6 or origin[2] <= 0:
        return None
    p = origin - origin[2] / ray[2] * ray
    return p[:2] if 2.0 < p[0] < 25.0 else None


def lane_path(image, k, rotation, origin):
    """Require two plausible boundaries; return [] when evidence is missing.

    This baseline is for marked, approximately planar roads. Fit y=a*x+b
    with fixed-seed RANSAC and residual rejection; report no lane on failure.
    """
    if k is None or k[0,0] <= 0 or rotation is None:
        return [],0.0
    h,w=image.shape[:2]
    if w < 100 or h < 100:return [],0.0
    hsv=cv2.cvtColor(image,cv2.COLOR_BGR2HSV)
    mask=cv2.bitwise_or(cv2.inRange(hsv,(0,0,175),(180,70,255)),
                       cv2.inRange(hsv,(15,70,80),(40,255,255)))
    mask[:int(.45*h)]=0
    candidates_ground=[]
    for v in range(int(.48*h),h-5,7):
        idx=np.flatnonzero(mask[v])
        if len(idx)==0:continue
        runs=np.split(idx,np.where(np.diff(idx)>3)[0]+1)
        # Exclude broad white regions; classify lines after projection. Image
        # centre splitting fails when both boundaries lie on the same side
        # of the optical axis during a lane change.
        candidates=[float(np.median(r)) for r in runs if 2<=len(r)<w*.10]
        for u in candidates:
            p=ground_point(u,v,k,rotation,origin)
            if p is not None:candidates_ground.append(p)
    if len(candidates_ground)<12:return [],0.0
    points=np.asarray(candidates_ground);rng=np.random.default_rng(9);fits=[]
    for _ in range(4):
        if len(points)<6:break
        best=None;best_count=0
        for trial in range(120):
            a,b=points[rng.choice(len(points),2,replace=False)]
            if abs(a[0]-b[0])<2:continue
            slope=(a[1]-b[1])/(a[0]-b[0]);intercept=a[1]-slope*a[0]
            keep=np.abs(points[:,1]-(slope*points[:,0]+intercept))<.20
            if keep.sum()>best_count and np.ptp(points[keep,0])>=3:
                best,best_count=keep,int(keep.sum())
        if best is None or best_count<6:break
        fit=np.polyfit(points[best,0],points[best,1],1)
        fits.append((fit,best_count));points=points[~best]
    left=[(f,n) for f,n in fits if f[1]>0]
    right=[(f,n) for f,n in fits if f[1]<0]
    if not left or not right:return [],0.0
    lf,ln=min(left,key=lambda v:v[0][1]);rf,rn=max(right,key=lambda v:v[0][1])
    xs=np.linspace(3,15,25)
    ly,ry=np.polyval(lf,xs),np.polyval(rf,xs)
    widths=ly-ry
    if np.any(widths<2.4) or np.any(widths>4.6):return [],0.0
    return list(zip(xs.tolist(),((ly+ry)/2).tolist())),float(min(1,ln/25,rn/25))


def lane_markings_image(image,roi_top=.55):
    """Ego-lane boundaries in pixel coordinates; needs no calibration.

    For recorded images without K or extrinsics (e.g. ATLAS_records). Returns
    {"left":line|None,"right":line|None,"score":float}, each line a dict with
    u=a*v+b (pixels), v_top, v_bottom and inliers. Non-metric: it does not
    give lateral position in metres and must not feed the controller.
    Thresholds scale with image width so 640 px and 964 px inputs behave alike.
    """
    h,w=image.shape[:2]
    empty={"left":None,"right":None,"score":0.0}
    if w<100 or h<100:return empty
    hsv=cv2.cvtColor(image,cv2.COLOR_BGR2HSV)
    gray=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY)
    # Top-hat keeps thin bright structures relative to the local road surface,
    # which tolerates sun and overcast exposure better than a fixed V threshold.
    kernel=cv2.getStructuringElement(cv2.MORPH_RECT,(max(9,w//38)|1,1))
    tophat=cv2.morphologyEx(gray,cv2.MORPH_TOPHAT,kernel)
    white=((tophat>35)&(hsv[...,1]<70)).astype(np.uint8)*255
    yellow=cv2.inRange(hsv,(15,70,80),(40,255,255))
    mask=cv2.bitwise_or(white,yellow);mask[:int(roi_top*h)]=0
    points=[]
    for v in range(int(roi_top*h),h-3,max(2,h//180)):
        idx=np.flatnonzero(mask[v])
        if len(idx)==0:continue
        runs=np.split(idx,np.where(np.diff(idx)>3)[0]+1)
        points+=[(float(np.median(r)),float(v)) for r in runs if 2<=len(r)<w*.06]
    if len(points)<10:return empty
    points=np.asarray(points);rng=np.random.default_rng(9);lines=[]
    tolerance=max(2.,w/240)
    for _ in range(5):
        if len(points)<8:break
        best=None;best_count=0
        for trial in range(200):
            a,b=points[rng.choice(len(points),2,replace=False)]
            if abs(a[1]-b[1])<8:continue
            slope=(a[0]-b[0])/(a[1]-b[1]);intercept=a[0]-slope*a[1]
            keep=np.abs(points[:,0]-(slope*points[:,1]+intercept))<tolerance
            if keep.sum()>best_count and np.ptp(points[keep,1])>=.12*h:
                best,best_count=keep,int(keep.sum())
        if best is None or best_count<8:break
        a,b=np.polyfit(points[best,1],points[best,0],1)
        lines.append({"a":float(a),"b":float(b),"v_top":float(points[best,1].min()),
                      "v_bottom":float(points[best,1].max()),"inliers":best_count})
        points=points[~best]
    left=right=None
    for line in lines:
        # Near-vertical fits are sensor streaks; near-horizontal are crossings.
        if not .3<abs(line["a"])<4:continue
        u=line["a"]*h+line["b"]
        if line["a"]<0 and u<w*.6 and (left is None or u>left["a"]*h+left["b"]):left=line
        if line["a"]>0 and u>w*.4 and (right is None or u<right["a"]*h+right["b"]):right=line
    if left and right and right["a"]*h+right["b"]-(left["a"]*h+left["b"])<w*.15:
        right=None # Two fits on one marking are not a lane.
    found=[l for l in (left,right) if l]
    score=float(min(1,sum(min(1,l["inliers"]/25) for l in found)/2))
    return {"left":left,"right":right,"score":score}


class Detector:
    def __init__(self, model=""):
        if not hasattr(cv2,"HOGDescriptor"):
            # OpenCV 5.x pip wheels moved HOG out of the main module.
            raise RuntimeError("HOGDescriptor unavailable in OpenCV "+cv2.__version__+
                               "; install OpenCV 4.x (as in the Docker image) or use --no-detect")
        self.hog=cv2.HOGDescriptor()
        self.hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
        self.net=cv2.dnn.readNetFromONNX(model) if model else None

    def detect(self,image):
        """Return (x,y,w,h,class,score). Optional YOLOv5 COCO ONNX only.

        Expected output: [1,N,85], xywh in 640x640 letterbox coordinates,
        objectness and 80 probabilities, no built-in NMS. Other contracts fail.
        """
        h,w=image.shape[:2]
        if self.net is None:
            scale=min(1,640/w)
            small=cv2.resize(image,(int(w*scale),int(h*scale)))
            if small.shape[0]<128 or small.shape[1]<64:return []
            boxes,scores=self.hog.detectMultiScale(small,winStride=(8,8),padding=(8,8),scale=1.05)
            return [(int(x/scale),int(y/scale),int(bw/scale),int(bh/scale),"person",float(1/(1+np.exp(-float(s)))))
                    for (x,y,bw,bh),s in zip(boxes,scores) if float(s)>.5]
        scale=min(640/w,640/h); nw,nh=round(w*scale),round(h*scale)
        canvas=np.full((640,640,3),114,dtype=np.uint8)
        px,py=(640-nw)//2,(640-nh)//2
        canvas[py:py+nh,px:px+nw]=cv2.resize(image,(nw,nh))
        self.net.setInput(cv2.dnn.blobFromImage(canvas,1/255,(640,640),swapRB=True))
        raw=self.net.forward()
        if raw.ndim!=3 or raw.shape[0]!=1 or raw.shape[2]!=85:
            raise ValueError("Expected YOLOv5 COCO ONNX output [1,N,85]")
        boxes=[];scores=[];labels=[]
        names={0:"person",1:"bicycle",2:"car",3:"motorcycle",5:"bus",7:"truck"}
        for row in raw[0]:
            cls=int(np.argmax(row[5:])); score=float(row[4]*row[5+cls])
            if cls not in names or score<.4:continue
            cx,cy,bw,bh=row[:4]
            x1=max(0,(cx-bw/2-px)/scale);y1=max(0,(cy-bh/2-py)/scale)
            x2=min(w,(cx+bw/2-px)/scale);y2=min(h,(cy+bh/2-py)/scale)
            if x2<=x1 or y2<=y1:continue
            boxes.append([int(x1),int(y1),int(x2-x1),int(y2-y1)])
            scores.append(score);labels.append(names[cls])
        kept=[]
        for label in sorted(set(labels)):
            ids=[i for i,l in enumerate(labels) if l==label]
            selected=cv2.dnn.NMSBoxes([boxes[i] for i in ids],[scores[i] for i in ids],.4,.45)
            for j in np.asarray(selected).reshape(-1):
                i=ids[int(j)];kept.append((*boxes[i],labels[i],scores[i]))
        return kept
