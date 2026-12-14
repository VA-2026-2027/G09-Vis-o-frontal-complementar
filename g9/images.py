"""Run the camera perception on a folder of recorded JPG/PNG images.

Intended for the ATLASCAR2 recordings supplied as loose images (for example
ATLAS_records/g02_camera_front_YYYYMMDD_HHMMSS_<stamp_ns>.jpg), without ROS.

    python -m g9.images CAMINHO/ATLAS_records --output results/atlas_records

Outputs (same CSV schema as export_bag/evaluate where applicable):
  frames.csv            frame_id, filename, session, stamp_ns
  predictions.csv       frame_id, class, x, y, w, h, score   (g9.evaluate input)
  lanes.csv             per-frame ego-lane boundaries in pixels
  annotation_sample.csv frames to annotate by hand (every --sample-every)
  annotated/            overlays for every --annotate-every frame
  summary.json          totals per session and processing time

Without --camera-info and extrinsics there is no metric lane path: the lane
result is in pixel coordinates only (vision.lane_markings_image).
"""
import argparse
import csv
import json
import re
import time
from collections import Counter,defaultdict
from pathlib import Path

NAME=re.compile(r"^(?P<prefix>.+?)_(?P<date>\d{8})_(?P<time>\d{6})_(?P<ns>\d{16,20})$")


def parse_name(path):
    """Return (frame_id, session, stamp_ns) from the file name.

    frame_id uses the export_bag convention <sec>_<nsec>. Files without a
    nanosecond stamp keep their stem as frame_id and have stamp_ns None.
    """
    stem=Path(path).stem;m=NAME.match(stem)
    if not m:return stem,Path(path).parent.name,None
    ns=int(m["ns"])
    return f"{ns//10**9}_{ns%10**9:09d}",f"{m['date']}_{m['time']}",ns


def list_images(root):
    root=Path(root)
    files=[p for p in root.rglob("*") if p.suffix.lower() in (".jpg",".jpeg",".png") and p.is_file()]
    if not files:raise SystemExit(f"Sem imagens em {root}")
    keyed=[]
    for p in files:
        frame,session,ns=parse_name(p)
        keyed.append((ns if ns is not None else -1,str(p),p,frame,session))
    keyed.sort()
    seen=set();unique=[]
    for ns,_,p,frame,session in keyed:
        if frame in seen:continue # identical stamp in two copies of a folder
        seen.add(frame);unique.append((p,frame,session,ns))
    return unique


def load_predictions(path):
    boxes=defaultdict(list)
    with open(path,newline="",encoding="utf-8-sig") as f:
        for r in csv.DictReader(f):
            boxes[r["frame_id"]].append((int(float(r["x"])),int(float(r["y"])),int(float(r["w"])),
                                         int(float(r["h"])),r["class"],float(r.get("score") or 1)))
    return boxes


def run(source,output,detect=True,model="",annotate_every=10,sample_every=30,limit=0,every=1,predictions_from="",video="",video_fps=5.0):
    import cv2
    from .vision import Detector,lane_markings_image
    from .overlay import draw_overlay
    out=Path(output);(out/"annotated").mkdir(parents=True,exist_ok=True)
    items=list_images(source)[::max(1,every)]
    if limit:items=items[:limit]
    detector=None;detector_note=None
    imported=load_predictions(predictions_from) if predictions_from else None
    if detect and imported is None:
        try:detector=Detector(model)
        except RuntimeError as error:detector_note=str(error);print("AVISO:",error)
    per_session=defaultdict(Counter);classes=Counter();times=[];size=Counter();writer=None
    with open(out/"frames.csv","w",newline="",encoding="utf-8") as ff,\
         open(out/"predictions.csv","w",newline="",encoding="utf-8") as pf,\
         open(out/"lanes.csv","w",newline="",encoding="utf-8") as lf,\
         open(out/"annotation_sample.csv","w",newline="",encoding="utf-8") as sf:
        frames=csv.writer(ff);frames.writerow(["frame_id","filename","session","stamp_ns"])
        preds=csv.writer(pf);preds.writerow(["frame_id","class","x","y","w","h","score"])
        lanes_csv=csv.writer(lf)
        lanes_csv.writerow(["frame_id","left","left_a","left_b","left_v_top","right","right_a","right_b","right_v_top",
                            "width_px_bottom","centre_offset_px_bottom","score"])
        sample=csv.writer(sf);sample.writerow(["frame_id","filename"])
        for i,(path,frame,session,ns) in enumerate(items):
            image=cv2.imread(str(path))
            stats=per_session[session];stats["frames"]+=1
            if image is None:stats["unreadable"]+=1;continue
            h,w=image.shape[:2];size[f"{w}x{h}"]+=1
            rel=path.relative_to(source).as_posix()
            frames.writerow([frame,rel,session,"" if ns is None else ns])
            if i%sample_every==0:sample.writerow([frame,rel])
            start=time.perf_counter()
            lanes=lane_markings_image(image)
            boxes=imported.get(frame,[]) if imported is not None else detector.detect(image) if detector else []
            times.append(time.perf_counter()-start)
            left,right=lanes["left"],lanes["right"]
            width=offset=""
            if left and right:
                ul,ur=left["a"]*h+left["b"],right["a"]*h+right["b"]
                width=round(ur-ul,1);offset=round((ul+ur)/2-w/2,1)
                stats["both_lines"]+=1
            elif left or right:stats["one_line"]+=1
            else:stats["no_lane"]+=1
            def cols(line):return ("%.5f"%line["a"],"%.2f"%line["b"],"%.0f"%line["v_top"]) if line else ("","","")
            lanes_csv.writerow([frame,int(bool(left)),*cols(left),int(bool(right)),*cols(right),
                                width,offset,"%.3f"%lanes["score"]])
            for x,y,bw,bh,label,score in boxes:
                preds.writerow([frame,label,x,y,bw,bh,"%.4f"%score]);classes[label]+=1
                stats["detections"]+=1
            if boxes:stats["frames_with_detections"]+=1
            keep=annotate_every and i%annotate_every==0
            if keep or video:
                drawn=draw_overlay(image,lanes,boxes)
                label=f"{session[6:8]}/{session[4:6]} {session[9:11]}:{session[11:13]}  imagem {i+1}/{len(items)}" if len(session)==15 else session
                cv2.putText(drawn,label,(12,h-14),cv2.FONT_HERSHEY_SIMPLEX,.6,(255,255,255),2)
                if keep:cv2.imwrite(str(out/"annotated"/f"{session}_{frame}.jpg"),drawn,[cv2.IMWRITE_JPEG_QUALITY,85])
                if video:
                    if writer is None:
                        vsize=(w,h);writer=cv2.VideoWriter(str(video),cv2.VideoWriter_fourcc(*"mp4v"),float(video_fps),vsize)
                        if not writer.isOpened():raise SystemExit(f"Não foi possível criar o vídeo {video}")
                    writer.write(drawn if (w,h)==vsize else cv2.resize(drawn,vsize))
            if (i+1)%200==0:print(f"{i+1}/{len(items)}",flush=True)
    if writer is not None:writer.release()
    total=Counter()
    for c in per_session.values():total.update(c)
    summary={"source":str(source),"frames":total["frames"],"image_sizes":dict(size),
             "opencv":cv2.__version__,"detector":("importado de "+str(predictions_from)) if imported is not None else "desligado" if not detector else ("YOLOv5 ONNX" if model else "HOG peões"),
             "detector_note":detector_note,"detections_per_class":dict(classes),
             "lane_both_lines_pct":round(100*total["both_lines"]/max(1,total["frames"]),1),
             "lane_one_line_pct":round(100*total["one_line"]/max(1,total["frames"]),1),
             "lane_none_pct":round(100*total["no_lane"]/max(1,total["frames"]),1),
             "mean_processing_ms":round(1000*sum(times)/max(1,len(times)),1),
             "processing_ms_includes":"faixas" if imported is not None or not detector else "faixas e deteção",
             "sessions":{k:dict(v) for k,v in sorted(per_session.items())},
             "notes":["Faixas em píxeis, sem calibração: não há distância lateral em metros.",
                      "Contagens de deteção não são precisão/recall; anotar annotation_sample.csv e usar g9.evaluate."]}
    (out/"summary.json").write_text(json.dumps(summary,indent=2,ensure_ascii=False),encoding="utf-8")
    return summary


def main():
    p=argparse.ArgumentParser(description="Perceção sobre uma pasta de imagens gravadas")
    p.add_argument("source",help="pasta com as imagens (procura em subpastas)")
    p.add_argument("--output",default="results/atlas_records")
    p.add_argument("--no-detect",action="store_true",help="só faixas")
    p.add_argument("--model",default="",help="YOLOv5 COCO ONNX opcional (ver README)")
    p.add_argument("--annotate-every",type=int,default=10,help="0 desliga as imagens anotadas")
    p.add_argument("--sample-every",type=int,default=30)
    p.add_argument("--every",type=int,default=1,help="processar uma em cada N imagens")
    p.add_argument("--limit",type=int,default=0)
    p.add_argument("--video",default="",help="grava um vídeo MP4 com todas as imagens anotadas")
    p.add_argument("--video-fps",type=float,default=5.0,help="imagens por segundo do vídeo (a gravação tem ~1)")
    p.add_argument("--predictions-from",default="",help="usar deteções de um predictions.csv já calculado")
    a=p.parse_args()
    s=run(a.source,a.output,not a.no_detect,a.model,a.annotate_every,max(1,a.sample_every),a.limit,a.every,a.predictions_from,a.video,a.video_fps)
    print(json.dumps({k:v for k,v in s.items() if k!="sessions"},indent=2,ensure_ascii=False))


if __name__=="__main__":main()
