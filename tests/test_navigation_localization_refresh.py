"""Stationary AMCL confirmation: fresh scans, bounded service requests, no motion."""
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock,patch
import sys,unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'robot_ws/src/robocup_navigation'))
from robocup_navigation.ros_backend import RosBackend,_BackendNode
import robocup_navigation.ros_backend as module

def message(stamp_ns=1_000_000_000):
 return NS(header=NS(frame_id='map',stamp=NS(sec=stamp_ns//1_000_000_000,nanosec=stamp_ns%1_000_000_000)),pose=NS(pose=NS(position=NS(x=0.,y=0.),orientation=NS(z=0.,w=1.)),covariance=[0.]*36))

class LocalizationRefreshTests(unittest.TestCase):
 def setUp(self):
  self.b=RosBackend('.');self.b._started=True;self.b._map={};self.b._map_key='current-map'
  future=NS(done=lambda:True,result=lambda:object())
  self.client=NS(service_is_ready=Mock(return_value=True),call_async=Mock(return_value=future))
  self.initial=Mock();self.node=NS(initial_pose=self.initial,nomotion_update=self.client,get_clock=lambda:NS(now=lambda:NS(to_msg=lambda:message().header.stamp)))
  self.node.publish_mode=Mock()
  self.b._node=self.node
  self.empty=patch.object(module,'Empty',NS(Request=object),create=True);self.empty.start();self.addCleanup(self.empty.stop)
 def submit(self,at=0.):
  with patch.object(module,'PoseWithCovarianceStamped',message,create=True),patch.object(module.time,'monotonic',return_value=at):self.b.set_initial_pose({'x':1.,'y':2.,'yaw':.2})
 def tick(self,at):
  with patch.object(module.time,'monotonic',return_value=at):self.b._refresh_initial_pose()
 def amcl(self,stamp_ns,frame='map',variance=.05):
  m=message(stamp_ns);m.header.frame_id=frame
  for i in (0,7,35):m.pose.covariance[i]=variance
  _BackendNode.on_amcl(NS(backend=self.b),m)
 def test_initial_scan_18ms_early_is_rejected_then_fresh_scan_confirms(self):
  self.submit();self.amcl(982_000_000);self.assertFalse(self.b._amcl_seen)
  self.tick(.1);self.client.call_async.assert_not_called()
  self.tick(.3);self.assertEqual(self.client.call_async.call_count,1)
  self.assertFalse(self.b._amcl_seen,'service completion alone must not confirm localization')
  self.amcl(1_200_000_000);self.assertTrue(self.b._amcl_seen);self.assertEqual(self.b._amcl_covariance,[.05]*3)
  self.tick(1.);self.assertEqual(self.client.call_async.call_count,1)
  self.assertEqual(set(vars(self.node)),{'initial_pose','nomotion_update','get_clock','publish_mode'})
 def test_unavailable_service_has_bounded_retries_and_does_not_confirm(self):
  self.client.service_is_ready.return_value=False;self.submit()
  for t in (.3,.9,1.5,2.1,2.7):self.tick(t)
  self.assertEqual(self.b._initial_refresh_attempts,3);self.assertIsNone(self.b._initial_refresh_due)
  self.assertFalse(self.b._amcl_seen);self.client.call_async.assert_not_called()
 def test_hung_future_is_not_reissued_and_expires(self):
  self.client.call_async.return_value=NS(done=lambda:False);self.submit()
  for t in (.3,.9,1.5,2.1,3.):self.tick(t)
  self.assertEqual(self.client.call_async.call_count,1)
  self.tick(4.1);self.assertIsNone(self.b._initial_refresh_due);self.assertIn('timed out',self.b._initial_refresh_error)
 def test_mode_and_map_changes_cancel_pending_refresh(self):
  self.submit();self.b._map_key='other-map';self.tick(.3);self.client.call_async.assert_not_called()
  self.b._map_key='current-map';self.submit();self.b._mode='manual';self.tick(.3);self.client.call_async.assert_not_called()
 def test_old_map_and_invalid_covariance_cannot_confirm(self):
  self.submit();self.b._map_key='other-map';self.amcl(1_200_000_000);self.assertFalse(self.b._amcl_seen)
  self.b._map_key='current-map';self.amcl(1_200_000_000,variance=float('nan'));self.assertFalse(self.b._amcl_seen)
  self.amcl(1_200_000_000,frame='odom');self.assertFalse(self.b._amcl_seen)
 def test_repeated_submission_replaces_previous_refresh_epoch(self):
  self.submit();self.tick(.3);self.submit(at=.4)
  self.assertEqual(self.b._initial_refresh_attempts,0);self.assertIsNone(self.b._initial_refresh_future)
  self.tick(.5);self.assertEqual(self.client.call_async.call_count,1)
  self.tick(.7);self.assertEqual(self.client.call_async.call_count,2)
 def test_map_invalidation_clears_refresh(self):
  self.submit();self.b.invalidate_localization();self.tick(.3)
  self.client.call_async.assert_not_called();self.assertIsNone(self.b._initial_refresh_due)
 def test_service_failure_is_recorded_and_cannot_set_amcl_seen(self):
  self.client.call_async.side_effect=RuntimeError('service unavailable');self.submit();self.tick(.3)
  self.assertIn('service unavailable',self.b._initial_refresh_error);self.assertFalse(self.b._amcl_seen)

if __name__=='__main__':unittest.main()
