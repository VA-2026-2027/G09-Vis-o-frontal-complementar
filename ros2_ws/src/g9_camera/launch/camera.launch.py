import os
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    ns=os.getenv("CAMERA_NAMESPACE","/sensors/camera_front")
    params={"video_device":"/dev/video0","image_width":int(os.getenv("IMAGE_WIDTH","640")),
            "image_height":int(os.getenv("IMAGE_HEIGHT","480")),"framerate":float(os.getenv("FPS","30")),
            "pixel_format":os.getenv("PIXEL_FORMAT","mjpeg2rgb"),"io_method":"mmap",
            "camera_name":"camera_front","frame_id":"camera_front_optical_frame",
            "camera_info_url":os.getenv("CAMERA_INFO_URL","")}
    nodes=[
        Node(package="usb_cam",executable="usb_cam_node_exe",namespace=ns,parameters=[params],output="screen"),
        # Jazzy image_transport uses named transport parameters. Both raw base
        # topics map to image_raw; compressed transport adds /compressed.
        Node(package="image_transport",executable="republish",namespace=ns,
             parameters=[{"in_transport":"raw","out_transport":"compressed"}],
             remappings=[("in","image_raw"),("out","image_raw")],output="screen")]
    keys=("CAMERA_X","CAMERA_Y","CAMERA_Z","CAMERA_ROLL","CAMERA_PITCH","CAMERA_YAW")
    values=[os.getenv(k,"") for k in keys]
    if all(v!="" for v in values):
        # base_link -> mechanical camera link: measured extrinsics.
        # camera link -> optical: REP 103 fixed coordinate convention.
        x,y,z,roll,pitch,yaw=[str(float(v)) for v in values]
        nodes.extend([
            Node(package="tf2_ros",executable="static_transform_publisher",
                 arguments=["--x",x,"--y",y,"--z",z,"--roll",roll,"--pitch",pitch,"--yaw",yaw,
                            "--frame-id","base_link","--child-frame-id","camera_front_link"]),
            Node(package="tf2_ros",executable="static_transform_publisher",
                 arguments=["--qx","-0.5","--qy","0.5","--qz","-0.5","--qw","0.5",
                            "--frame-id","camera_front_link","--child-frame-id","camera_front_optical_frame"])])
    elif any(v!="" for v in values):
        raise ValueError("Provide all six CAMERA_X/Y/Z/ROLL/PITCH/YAW extrinsic parameters")
    return LaunchDescription(nodes)
