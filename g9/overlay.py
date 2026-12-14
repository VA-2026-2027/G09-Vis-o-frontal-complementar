"""Visual representation of perception results, kept apart from processing.

The perception node publishes data only (lane path, pixel lanes, detections).
The visualiser node and g9.images use these functions to draw them. The pixel
lane message is a flat Float32MultiArray so no custom ROS message is needed:

  [left_valid, left_a, left_b, left_v_top,
   right_valid, right_a, right_b, right_v_top, score]

Each line is u = a*v + b in image pixels, drawn from v_top to the bottom row.
"""
LANE_FIELDS=("left_valid","left_a","left_b","left_v_top",
             "right_valid","right_a","right_b","right_v_top","score")


def encode_pixel_lanes(result):
    values=[]
    for side in ("left","right"):
        line=result.get(side)
        values+= [1.0,float(line["a"]),float(line["b"]),float(line["v_top"])] if line else [0.0,0.0,0.0,0.0]
    return values+[float(result.get("score",0.0))]


def decode_pixel_lanes(values):
    values=list(values)
    if len(values)!=len(LANE_FIELDS):raise ValueError(f"Expected {len(LANE_FIELDS)} values, got {len(values)}")
    out={"score":float(values[8])}
    for side,i in (("left",0),("right",4)):
        out[side]={"a":values[i+1],"b":values[i+2],"v_top":values[i+3]} if values[i]>.5 else None
    return out


def draw_overlay(image,lanes,boxes,metric=None):
    """Draw pixel lanes, detection boxes and a status line on a BGR image.

    lanes: lane_markings_image() or decode_pixel_lanes() result, or None.
    boxes: (x, y, w, h, label, score) in image pixels.
    metric: True/False when the metric lane path is valid/empty, None if unknown.
    """
    import cv2
    h=image.shape[0]
    lanes=lanes or {"left":None,"right":None,"score":0.0}
    for side,colour in (("left",(0,0,255)),("right",(255,0,0))):
        line=lanes.get(side)
        if line:
            v0=int(line["v_top"])
            cv2.line(image,(int(line["a"]*v0+line["b"]),v0),(int(line["a"]*h+line["b"]),h),colour,3)
    for x,y,bw,bh,label,score in boxes:
        x,y,bw,bh=int(x),int(y),int(bw),int(bh)
        cv2.rectangle(image,(x,y),(x+bw,y+bh),(0,180,255),2)
        cv2.putText(image,f"{label} {score:.2f}",(x,max(15,y-5)),cv2.FONT_HERSHEY_SIMPLEX,.5,(0,180,255),1)
    both=lanes.get("left") and lanes.get("right")
    state="2 linhas" if both else "1 linha" if lanes.get("left") or lanes.get("right") else "sem faixa"
    text=f"faixa (pixeis): {state} {lanes.get('score',0.0):.2f}"
    if metric is not None:text+=" | metrica: "+("valida" if metric else "indisponivel")
    cv2.putText(image,text,(12,25),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,255,0),2)
    return image
