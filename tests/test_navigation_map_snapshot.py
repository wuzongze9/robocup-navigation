"""Large map reads must not block incoming control/guard state updates."""
from pathlib import Path
import sys,tempfile,threading,unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'robot_ws/src/robocup_navigation'))
from robocup_navigation.ros_backend import RosBackend
class MapSnapshotTests(unittest.TestCase):
 def test_snapshot_preserves_metadata_and_isolates_mutable_cells_and_origin(self):
  with tempfile.TemporaryDirectory() as d:
   b=RosBackend(d);self.assertIsNone(b.get_map())
   b._map={'width':314,'height':504,'resolution':.05,'origin':{'x':1.,'y':2.,'yaw':.3},'data':[-1,0,100]*(314*504//3),'frame_id':'map'}
   result=b.get_map();self.assertEqual(result,b._map)
   result['data'][0]=100;result['origin']['x']=999
   self.assertEqual(b._map['data'][0],-1);self.assertEqual(b._map['origin']['x'],1.)
 def test_slow_map_consumer_does_not_lock_out_sensor_update(self):
  entered=threading.Event();release=threading.Event();done=threading.Event()
  class SlowCells(list):
   def __iter__(self):
    entered.set();release.wait(3);return super().__iter__()
  with tempfile.TemporaryDirectory() as d:
   b=RosBackend(d);b._map={'origin':{'x':0.,'y':0.,'yaw':0.},'data':SlowCells([0,100])}
   t=threading.Thread(target=b.get_map);t.start()
   try:
    self.assertTrue(entered.wait(1))
    def sensor():
     with b._lock:b._guard_received=123.;done.set()
    writer=threading.Thread(target=sensor);writer.start()
    self.assertTrue(done.wait(.5),'map snapshot blocked the guard callback')
   finally:release.set();t.join(2)
   writer.join(2);self.assertEqual(b._guard_received,123.)
if __name__=='__main__':unittest.main()
