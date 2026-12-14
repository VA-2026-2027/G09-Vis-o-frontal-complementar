"""Evaluate manually annotated bounding boxes; does not invent annotations."""
import argparse
import csv
import json
from collections import defaultdict
from pathlib import Path


def iou(a,b):
    x=max(a[0],b[0]);y=max(a[1],b[1])
    w=max(0,min(a[0]+a[2],b[0]+b[2])-x)
    h=max(0,min(a[1]+a[3],b[1]+b[3])-y)
    intersection=w*h
    union=a[2]*a[3]+b[2]*b[3]-intersection
    return intersection/union if union>0 else 0


def load(path):
    rows=[]
    with open(path,newline="",encoding="utf-8-sig") as f:
        for row in csv.DictReader(f):
            box=tuple(float(row[k]) for k in ("x","y","w","h"))
            if box[2]<=0 or box[3]<=0:raise ValueError("Non-positive box size")
            rows.append((row["frame_id"],row["class"],box,float(row.get("score") or 1)))
    return rows


def evaluate(truth,prediction,threshold=.5):
    """One-to-one greedy matching in descending prediction confidence order."""
    results={}
    for label in sorted({v[1] for v in truth+prediction}):
        gt=defaultdict(list)
        for frame,cls,box,_ in truth:
            if cls==label:gt[frame].append(box)
        used=set();tp=fp=0
        for frame,cls,box,_ in sorted(prediction,key=lambda x:-x[3]):
            if cls!=label:continue
            options=[(iou(box,b),i) for i,b in enumerate(gt[frame]) if (frame,i) not in used]
            best=max(options,default=(0,-1))
            if best[0]>=threshold:tp+=1;used.add((frame,best[1]))
            else:fp+=1
        fn=sum(map(len,gt.values()))-tp
        results[label]={"tp":tp,"fp":fp,"fn":fn,"precision":tp/(tp+fp) if tp+fp else None,
                        "recall":tp/(tp+fn) if tp+fn else None}
    return results


def main():
    p=argparse.ArgumentParser();p.add_argument("truth");p.add_argument("predictions")
    p.add_argument("--iou",type=float,default=.5);p.add_argument("--output",default="results/detection_metrics.json")
    args=p.parse_args()
    if not 0<args.iou<=1:p.error("IoU must be in (0,1]")
    result={"iou":args.iou,"classes":evaluate(load(args.truth),load(args.predictions),args.iou)}
    out=Path(args.output);out.parent.mkdir(parents=True,exist_ok=True)
    out.write_text(json.dumps(result,indent=2),encoding="utf-8");print(json.dumps(result,indent=2))


if __name__=="__main__":main()
