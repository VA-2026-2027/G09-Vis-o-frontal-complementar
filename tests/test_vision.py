import importlib.util
import unittest


@unittest.skipUnless(importlib.util.find_spec("cv2"),"OpenCV only in ROS/Docker environment")
class VisionTests(unittest.TestCase):
    def test_camera_guided_overtake_completes(self):
        from g9.camera_simulation import run
        result=run()
        self.assertIn('COMPLETE',result['states'])
        self.assertEqual(result['collisions'],0)
        self.assertLess(abs(result['final_y_m']),.2)
        self.assertGreater(result['valid_lane_frames']/result['frames'],.95)

    def test_projection_and_missing_calibration(self):
        import numpy as np
        from g9.vision import ground_point,lane_path
        k=np.array([[500.,0,320],[0,500,240],[0,0,1]])
        r=np.array([[0,0,1],[-1,0,0],[0,-1,0]],dtype=float)
        p=ground_point(320,340,k,r,np.array([0.,0,1.]))
        np.testing.assert_allclose(p,[5,0],atol=1e-8)
        blank=np.zeros((480,640,3),dtype=np.uint8)
        self.assertEqual(lane_path(blank,None,None,None),([],0.0))
        self.assertEqual(lane_path(blank,k,r,np.array([0,0,1.])),([],0.0))

    def test_synthetic_parallel_markings(self):
        import cv2
        import numpy as np
        from g9.vision import lane_path
        k=np.array([[500.,0,320],[0,500,240],[0,0,1]])
        r=np.array([[0,0,1],[-1,0,0],[0,-1,0]],dtype=float)
        import math
        for offset,yaw in [(0,0),(.45,.25),(1.7,.2),(2.3,.1)]:
            with self.subTest(offset=offset,yaw=yaw):
                image=np.zeros((480,640,3),dtype=np.uint8)
                for lateral in (-1.75,1.75,5.25):
                    points=[]
                    for distance in np.linspace(2.2,40,160):
                        x=math.cos(yaw)*distance+math.sin(yaw)*(lateral-offset)
                        y=-math.sin(yaw)*distance+math.cos(yaw)*(lateral-offset)
                        if x>.5:points.append([round(320-500*y/x),round(240+500/x)])
                    cv2.polylines(image,[np.array(points,dtype=np.int32)],False,(255,255,255),5)
                path,score=lane_path(image,k,r,np.array([0,0,1.]))
                self.assertGreater(len(path),10)
                centre=0 if offset<1.75 else 3.5
                self.assertLess(max(abs(y-((centre-offset)/math.cos(yaw)-math.tan(yaw)*x)) for x,y in path),.22)

    def test_pixel_lane_without_calibration(self):
        import cv2
        import numpy as np
        from g9.vision import lane_markings_image
        image=np.full((724,964,3),70,dtype=np.uint8)
        cv2.line(image,(420,400),(120,724),(255,255,255),6)
        cv2.line(image,(540,400),(860,724),(255,255,255),6)
        result=lane_markings_image(image)
        self.assertIsNotNone(result["left"]);self.assertIsNotNone(result["right"])
        self.assertLess(abs(result["left"]["a"]*724+result["left"]["b"]-120),8)
        self.assertLess(abs(result["right"]["a"]*724+result["right"]["b"]-860),8)
        self.assertEqual(lane_markings_image(np.full((724,964,3),70,np.uint8))["score"],0.0)


class OverlayTests(unittest.TestCase):
    def test_pixel_lane_message_round_trip(self):
        from g9.overlay import encode_pixel_lanes,decode_pixel_lanes
        lanes={"left":{"a":-.9,"b":800.,"v_top":420.,"inliers":30},"right":None,"score":.5}
        values=encode_pixel_lanes(lanes)
        self.assertEqual(len(values),9)
        back=decode_pixel_lanes(values)
        self.assertAlmostEqual(back["left"]["a"],-.9);self.assertIsNone(back["right"])
        self.assertEqual(back["score"],.5)
        with self.assertRaises(ValueError):decode_pixel_lanes(values[:-1])

    @unittest.skipUnless(importlib.util.find_spec("cv2"),"OpenCV only in ROS/Docker environment")
    def test_overlay_draws_without_changing_size(self):
        import numpy as np
        from g9.overlay import draw_overlay
        image=np.zeros((724,964,3),np.uint8)
        lanes={"left":{"a":-.9,"b":800.,"v_top":420.},"right":None,"score":.5}
        out=draw_overlay(image,lanes,[(10,20,30,60,"person",.8)],metric=False)
        self.assertEqual(out.shape,(724,964,3));self.assertGreater(int(out.sum()),0)
        draw_overlay(np.zeros((480,640,3),np.uint8),None,[])


class ImageFolderTests(unittest.TestCase):
    def test_atlas_file_name(self):
        from g9.images import parse_name
        frame,session,ns=parse_name("g02_camera_front_20261104_122314_1793795050359155029.jpg")
        self.assertEqual((frame,session,ns),("1793795050_359155029","20261104_122314",1793795050359155029))
        self.assertEqual(parse_name("x/outra.jpg")[0],"outra")


if __name__=="__main__":unittest.main()
