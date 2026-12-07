"""Timestamp, cross-room geometry, deduplication and task cancellation regressions."""
import copy
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import Mock
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"robot_ws/src/robocup_navigation"))
from robocup_navigation.search import SearchSession
from robocup_navigation.semantic import validate_rooms,room_at,locate_boxes
from robocup_navigation.server import ConsoleApp,RequestError

ROOMS=[{"name":"客厅","vertices":[[0,0],[3,0],[3,3],[0,3]]},
       {"name":"餐厅","vertices":[[3,0],[6,0],[6,3],[3,3]]}]
IDENTITY=((0.,0.,0.),(0.,0.,0.,1.))


class SemanticTests(unittest.TestCase):
    def test_delayed_rigid_camera_tf_does_not_require_image_time(self):
        from robocup_navigation.search_vision import capture_geometry
        stamp=100_000_000_000
        calls=[]
        def lookup(target,source,when):
            calls.append((target,source,when))
            if target=="camera_color_optical_frame" and when!=0:
                raise LookupError("Factory dynamic TF has not reached the image stamp")
            return IDENTITY
        self.assertEqual(capture_geometry(lookup,stamp,True),(IDENTITY,IDENTITY,IDENTITY))
        self.assertEqual(calls,[("camera_color_optical_frame","camera_depth_optical_frame",0),
            ("base_footprint","robocup_depth_optical_frame",stamp),
            ("map","robocup_depth_optical_frame",stamp)])

    def test_map_tf_never_falls_back_to_latest_pose(self):
        from robocup_navigation.search_vision import capture_geometry
        def lookup(target,source,when):
            if target=="map":raise LookupError("Capture pose unavailable")
            return IDENTITY
        with self.assertRaises(LookupError):capture_geometry(lookup,100_000_000_000,True)
        self.assertEqual(capture_geometry(lookup,100_000_000_000,False),
                         (IDENTITY,IDENTITY,None))

    def test_depth_diagnostics_distinguish_missing_depth_and_floor_rejection(self):
        k=[100.,0,100.,0,100.,100.,0,0,1.]
        details=[]
        self.assertEqual(locate_boxes([],[[90,90,110,110]],k,[],IDENTITY,
                         IDENTITY,IDENTITY,diagnostics=details),[None])
        self.assertEqual(details[0]["reason"],"no_valid_depth")
        points=np.array([[i*.0001,0.,1.] for i in range(20)])
        details=[]
        self.assertEqual(locate_boxes(points,[[90,90,110,110]],k,[],IDENTITY,
            ((0,0,-1),(0,0,0,1)),IDENTITY,diagnostics=details),[None])
        self.assertEqual(details[0]["reason"],"insufficient_roi_depth")
        self.assertEqual(details[0]["roi_points_before_height"],20)
        self.assertEqual(details[0]["roi_points_after_height"],0)

    def test_rgb_padding_and_channel_order(self):
        from types import SimpleNamespace as NS
        from robocup_navigation.search_vision import bgr_image
        rgb=NS(encoding="rgb8",width=2,height=1,step=8,data=bytes([1,2,3,4,5,6,99,99]))
        np.testing.assert_array_equal(bgr_image(rgb),np.array([[[3,2,1],[6,5,4]]],dtype=np.uint8))
        mono=NS(encoding="mono8",width=1,height=1,step=1,data=bytes([7]))
        np.testing.assert_array_equal(bgr_image(mono),np.array([[[7,7,7]]],dtype=np.uint8))

    def test_cross_room_point_and_uncertain_shared_boundary(self):
        rooms=validate_rooms(ROOMS)
        self.assertEqual(room_at(rooms,(1,1)),"客厅")
        self.assertEqual(room_at(rooms,(4,1)),"餐厅")
        self.assertIsNone(room_at(rooms,(3,1)))
        self.assertIsNone(room_at(rooms,(2.95,1)))
        self.assertIsNone(room_at(rooms,(8,1)))

    def test_overlapping_regions_remain_unassigned(self):
        rooms=validate_rooms([ROOMS[0],{"name":"重叠","vertices":[[1,1],[4,1],[4,4],[1,4]]}])
        self.assertIsNone(room_at(rooms,(2,2)))

    def test_invalid_polygons_are_rejected(self):
        invalid=[[],[[0,0],[1,0],[0,0]],[[0,0],[2,2],[0,2],[2,0]],
                 [[0,0],[1,0],[1,float("nan")]]]
        for vertices in invalid:
            with self.subTest(vertices=vertices),self.assertRaises(ValueError):
                validate_rooms([{"name":"房间","vertices":vertices}])

    def test_rgb_depth_extrinsics_and_capture_pose_are_applied(self):
        # Depth pixel u=140 projects into RGB at u=150 after the RGB baseline.
        points=np.array([[.4+i*.0001,j*.0001,1.] for i in range(8) for j in range(8)])
        k=[100.,0,100.,0,100.,100.,0,0,1.]
        color_tf=((.1,0,0),(0,0,0,1))
        map_tf=((4.,1.,0.),(0,0,0,1))
        result=locate_boxes(points,[[146,96,154,104]],k,[0.]*5,color_tf,IDENTITY,map_tf)[0]
        self.assertIsNotNone(result)
        self.assertAlmostEqual(result["x"],4.40035,places=5)
        self.assertAlmostEqual(result["y"],1.00035,places=5)
        self.assertIsNone(locate_boxes(points,[[136,96,144,104]],k,[0.]*5,color_tf,IDENTITY,map_tf)[0])

    def test_floor_returns_cannot_locate_a_floor_detection(self):
        points=np.array([[.4+i*.0001,0.,1.] for i in range(20)])
        base_tf=((0,0,-1),(0,0,0,1))
        self.assertIsNone(locate_boxes(points,[[100,50,200,150]],
            [100.,0,100.,0,100.,100.,0,0,1.],[0.]*5,IDENTITY,base_tf,IDENTITY)[0])


class SearchSessionTests(unittest.TestCase):
    def setUp(self):
        self.search=SearchSession()
        self.now=100_000_000_000
        self.search.start("map","epoch",{"banana":1},ROOMS,self.now)
        self.callback=Mock()
        self.search.observe(self.callback,{"name":"客厅观察点"},self.now)

    def batch(self,stamp,label="banana",x=4.,y=1.):
        return {"map_id":"map","epoch":"epoch","run_id":self.search.run_id,"stamp_ns":stamp,
                "detections":[{"label":label,"score":.9,"position":{"x":x,"y":y,"uncertainty":.04}}]}

    def test_two_second_inference_and_speech_delay_preserve_object_room(self):
        for offset in [1.,2.,3.]:
            stamp=self.now+int(offset*1e9)
            findings=self.search.ingest(self.batch(stamp),stamp+2_000_000_000)
        self.assertEqual(len(findings),1)
        result=findings[0]
        self.assertEqual(result["room"],"餐厅")
        self.assertEqual(result["text"],"在餐厅找到香蕉")
        self.assertEqual(result["stamp_ns"],103_000_000_000)
        # A later view/callback must not change the immutable finding.
        self.search.ingest(self.batch(104_000_000_000,x=1.),106_000_000_000)
        self.assertEqual(result,self.search.snapshot()["findings"][0])
        self.assertTrue(self.search.all_found())

    def test_old_map_epoch_session_future_and_expired_frames_are_rejected(self):
        original=self.batch(self.now+1_000_000_000)
        cases=[{**original,"map_id":"old"},{**original,"epoch":"old"},
               {**original,"run_id":"old"},{**original,"stamp_ns":self.now-1}]
        for packet in cases:
            self.assertEqual(self.search.ingest(packet,self.now+3_000_000_000),[])
        self.assertEqual(self.search.ingest(original,self.now+9_000_000_000),[])
        self.assertEqual(self.search.ingest(original,self.now),[])

    def test_repeated_frame_does_not_confirm_or_duplicate(self):
        packet=self.batch(self.now+1_000_000_000)
        for _ in range(10):
            self.search.ingest(packet,self.now+2_000_000_000)
        self.assertFalse(self.search.findings)
        for offset in [2,3,4,5]:
            self.search.ingest(self.batch(self.now+offset*1_000_000_000),self.now+(offset+1)*1_000_000_000)
        self.assertEqual(len(self.search.findings),1)

    def test_multiple_classes_and_two_separate_instances(self):
        self.search.stop()
        self.search.start("map","epoch",{"banana":1,"cup":2},ROOMS,self.now)
        self.search.observe(self.callback,{},self.now)
        for offset in [1,2,3]:
            stamp=self.now+offset*1_000_000_000
            packet=self.batch(stamp)
            packet["detections"] += [
                {"label":"cup","score":.8,"position":{"x":4.5,"y":1.,"uncertainty":.03}},
                {"label":"cup","score":.8,"position":{"x":5.5,"y":1.,"uncertainty":.03}}]
            self.search.ingest(packet,stamp+1_000_000_000)
        self.assertEqual(len(self.search.findings),3)
        self.assertTrue(self.search.all_found())

    def test_observation_drains_delayed_results_without_full_timeout(self):
        through=self.search.pending["through_ns"]
        packet=self.batch(through+10_000_000)
        packet["detections"]=[]
        self.search.ingest(packet,through+2_000_000_000)
        self.search.tick_observation(through+2_000_000_000)
        self.callback.assert_called_once_with("SUCCEEDED", {"search_observed":True})
        self.assertIsNone(self.search.pending)

    def test_canceling_observation_acknowledges_once_and_rejects_late_frames(self):
        self.search.pause()
        self.assertTrue(self.search.cancel_observation())
        self.assertFalse(self.search.cancel_observation())
        self.callback.assert_called_once()
        self.assertEqual(self.callback.call_args.args[0],"CANCELED")
        self.assertEqual(self.search.ingest(self.batch(self.now+1_000_000_000),self.now+2_000_000_000),[])


class SearchApplicationTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory()
        self.app=ConsoleApp(self.tmp.name)
        self.app.store.save_rooms(self.app.active_map_id,ROOMS)
        self.app.command("/api/search/prepare",{})
        deadline=time.monotonic()+2
        while self.app.robot_mode=="transition" and time.monotonic()<deadline:
            time.sleep(.01)
        self.app.command("/api/initial-pose",{"x":1.5,"y":1.5,"yaw":0})
        self.app.set_motion(True)
        self.goals=[]
        self.app.backend.send_goal=lambda goal,callback:self.goals.append((goal,callback))
        self.app.backend.say_search=Mock()
        self.clock=100_000_000_000
        self.app._clock_ns=lambda:self.clock
        self.point=self.app.store.waypoints(self.app.active_map_id)[1]

    def tearDown(self):
        self.app.close()
        self.tmp.cleanup()

    def start(self):
        return self.app.command("/api/search/start",{"map_id":self.app.active_map_id,
            "waypoint_ids":[self.point["id"]],"targets":{"banana":1}})

    def test_prepare_automatically_enables_depth_and_defers_next_heading(self):
        self.assertTrue(self.app.depth_navigation)
        self.assertTrue(self.app.processes.search_enabled)
        self.start()
        self.goals[0][1]("SUCCEEDED",{})
        self.assertIsNotNone(self.app.search.pending)
        self.assertEqual(len(self.goals),1)
        deadline=self.app.search.pending["until_ns"]
        self.app.search.tick_observation(deadline-1)
        self.assertEqual(len(self.goals),1)
        self.app.search.tick_observation(deadline+1)
        self.assertEqual(len(self.goals),2)

    def test_preparing_healthy_search_does_not_clear_initial_localization(self):
        self.assertTrue(self.app.health()["localization_ready"])
        result=self.app.command("/api/search/prepare",{})
        self.assertTrue(result["already_prepared"])
        self.assertTrue(self.app.health()["localization_ready"])

    def test_pause_and_stop_cancel_observation_without_dispatching_more_goals(self):
        self.start()
        self.goals[0][1]("SUCCEEDED",{})
        self.app.command("/api/tasks/pause",{})
        self.assertEqual(self.app.task.snapshot()["state"],"paused")
        self.assertEqual(self.app.search.state,"paused")
        self.assertEqual(len(self.goals),1)
        self.app.command("/api/tasks/stop",{})
        self.app.search.tick_observation(self.clock+20_000_000_000)
        self.assertEqual(len(self.goals),1)

    def test_pause_racing_with_arrival_does_not_skip_observation(self):
        self.start()
        self.app.command("/api/tasks/pause",{})
        self.assertEqual(self.app.task.snapshot()["state"],"canceling")
        self.goals[0][1]("SUCCEEDED",{})
        self.assertEqual(self.app.task.snapshot()["state"],"paused")
        self.assertEqual(self.app.task.snapshot()["index"],0)
        self.app.command("/api/tasks/resume",{})
        self.assertEqual(len(self.goals),2)
        self.assertEqual(self.goals[0][0]["yaw"],self.goals[1][0]["yaw"])

    def test_room_edits_are_map_bound_and_busy_tasks_lock_edits(self):
        with self.assertRaises(RequestError):
            self.app.command("/api/rooms",{"map_id":"wrong","rooms":[]})
        self.start()
        with self.assertRaises(RequestError):
            self.app.command("/api/rooms",{"map_id":self.app.active_map_id,"rooms":[]})
        self.app.set_motion(False)
        self.assertFalse(self.app.search.active())
        self.assertEqual(self.app.command("/api/rooms",{"map_id":self.app.active_map_id,"rooms":[]})["rooms"],[])


if __name__=="__main__":
    unittest.main()
