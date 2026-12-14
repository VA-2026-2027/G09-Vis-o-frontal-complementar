"""Export sampled source frames and matching stored detections from MCAP."""
import argparse
import csv
from pathlib import Path
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def key(header):return f"{header.stamp.sec}_{header.stamp.nanosec:09d}"


def main():
    p=argparse.ArgumentParser();p.add_argument("bag");p.add_argument("output")
    p.add_argument("--every",type=int,default=30)
    p.add_argument("--prefix",default="/sensors/camera_front")
    args=p.parse_args()
    if args.every<1:p.error("--every must be positive")
    out=Path(args.output);images=out/"images";images.mkdir(parents=True,exist_ok=True)
    def open_reader(topic):
        reader=rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=args.bag,storage_id="mcap"),rosbag2_py.ConverterOptions("",""))
        reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
        return reader
    reader=open_reader("/perception/camera_front/detections")
    types={t.name:get_message(t.type) for t in reader.get_all_topics_and_types()}
    selected=set();detections=[];frames=[];count=0;executed=set()
    while reader.has_next():
        topic,data,_=reader.read_next()
        msg=deserialize_message(data,types[topic])
        executed.add(key(msg.header))
        for d in msg.detections:
            if not d.results:continue
            result=max(d.results,key=lambda v:v.hypothesis.score).hypothesis
            b=d.bbox
            detections.append((key(msg.header),result.class_id,b.center.position.x-b.size_x/2,
                               b.center.position.y-b.size_y/2,b.size_x,b.size_y,result.score))
    # Two passes keep JPEG payloads out of RAM. Sampling is over eligible
    # frames, avoiding a fixed phase mismatch with detector throttling.
    reader=open_reader(args.prefix+"/image_raw/compressed")
    while reader.has_next():
        topic,data,_=reader.read_next();msg=deserialize_message(data,types[topic])
        if key(msg.header) in executed:
            if count%args.every==0:
                frame=key(msg.header);selected.add(frame)
                extension="png" if "png" in msg.format.lower() else "jpg"
                filename=f"{frame}.{extension}";(images/filename).write_bytes(bytes(msg.data))
                frames.append((frame,filename))
            count+=1
    with (out/"frames.csv").open("w",newline="",encoding="utf-8") as f:
        writer=csv.writer(f);writer.writerow(["frame_id","filename"]);writer.writerows(frames)
    with (out/"predictions.csv").open("w",newline="",encoding="utf-8") as f:
        writer=csv.writer(f);writer.writerow(["frame_id","class","x","y","w","h","score"])
        writer.writerows(row for row in detections if row[0] in selected)
    print(f"Exported {len(selected)} sampled frames. Predictions include only matching timestamps.")
    print("frames.csv excludes images without an associated detector execution message.")


if __name__=="__main__":main()
