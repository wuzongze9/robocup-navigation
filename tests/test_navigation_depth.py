"""Depth addon regressions without ROS initialization or wheel commands."""
from pathlib import Path
from types import SimpleNamespace
import sys,tempfile,unittest,threading,json
from unittest.mock import Mock,patch
import numpy as np
import yaml
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'robot_ws/src/robocup_navigation'))
from robocup_navigation.depth_filter import xyz_samples,image_xyz_samples,reduce_points,rotation_matrix,approved_depth_config
from robocup_navigation.server import ConsoleApp,RequestError
from robocup_navigation.guard import VelocityGuard
import robocup_navigation.guard as guard_module
from robocup_navigation.processes import ProcessManager,package_root

class DepthGeometryTests(unittest.TestCase):
 def test_vehicle_calibration_is_bound_to_exact_measured_config(self):
  import hashlib
  with tempfile.TemporaryDirectory() as d:
   config=Path(d)/'config.yaml';marker=Path(d)/'approval.json';config.write_text('mount_z: 0.154')
   self.assertFalse(approved_depth_config(config,marker))
   marker.write_text(json.dumps({'schema':1,'approved':True,'config_sha256':hashlib.sha256(config.read_bytes()).hexdigest()}))
   self.assertTrue(approved_depth_config(config,marker))
   config.write_text('mount_z: 0.2')
   self.assertFalse(approved_depth_config(config,marker))
 def test_invalid_calibration_record_cannot_grant_permission(self):
  with tempfile.TemporaryDirectory() as d:
   config=Path(d)/'config';config.write_text('test');marker=Path(d)/'record'
   for text in ('invalid','[]','null','{"schema":1,"approved":"true"}'):
    marker.write_text(text);self.assertFalse(approved_depth_config(config,marker))

 def test_depth_image_projection_respects_padding_and_millimeters(self):
  data=bytearray(12);np.ndarray((2,2),dtype='<u2',buffer=data,strides=(6,2))[:]=[[1000,2000],[0,500]]
  p=image_xyz_samples(data,2,2,6,'16UC1',False,[2,0,1,0,2,1,0,0,1],1)
  np.testing.assert_allclose(p[[0,1,3]],[[-.5,-.5,1],[0,-1,2],[0,0,.5]])
  self.assertTrue(np.isnan(p[2]).all())
 def test_depth_image_big_endian_float_and_invalid_values(self):
  a=np.array([[1,np.inf],[np.nan,2]],dtype='>f4')
  p=image_xyz_samples(a.tobytes(),2,2,8,'32FC1',True,[1,0,0,0,1,0,0,0,1],1)
  np.testing.assert_allclose(p[[0,3]],[[0,0,1],[2,2,2]])
  self.assertTrue(np.isnan(p[[1,2]]).all())
 def test_depth_image_rejects_wrong_intrinsics_and_layout(self):
  with self.assertRaises(ValueError):image_xyz_samples(b'0000',2,2,4,'16UC1',False,[1,0,0,0,1,0,0,0,1])
  with self.assertRaises(ValueError):image_xyz_samples(bytes(8),2,2,4,'16UC1',False,[0,0,0,0,1,0,0,0,1])
  with self.assertRaises(ValueError):image_xyz_samples(bytes(8),2,2,4,'rgb8',False,[1,0,0,0,1,0,0,0,1])

 def test_floor_estimate_recovers_downward_pitch_and_height(self):
  from robocup_navigation.depth_calibrate import fit_floor
  theta=np.deg2rad(18);rng=np.random.default_rng(1)
  x=rng.uniform(-.5,.5,1000);z=rng.uniform(.3,1.,1000)
  y=(.15-np.sin(theta)*z)/np.cos(theta)
  result=fit_floor(np.column_stack([x,y,z]))
  self.assertAlmostEqual(result['pitch_down_deg'],18,places=3)
  self.assertAlmostEqual(result['camera_height_m'],.15,places=3)
  self.assertFalse(result['calibration_verified'])
 def test_wall_plane_is_not_accepted_as_floor(self):
  from robocup_navigation.depth_calibrate import fit_floor
  rng=np.random.default_rng(1);points=np.column_stack([np.full(500,.15),rng.uniform(-.4,.4,500),rng.uniform(.3,1.5,500)])
  with self.assertRaises(ValueError):fit_floor(points)

 def test_rows_padding_offsets_and_big_endian_are_respected(self):
  fields=[SimpleNamespace(name=n,offset=i*4,datatype=7,count=1) for i,n in enumerate(('x','y','z'))]
  data=bytearray(64)
  for row in range(2):
   array=np.ndarray((2,3),dtype='>f4',buffer=data,offset=row*32,strides=(12,4));array[:]=[[1,2,3],[4,5,6]]
  result=xyz_samples(data,2,2,12,32,fields,True,1)
  self.assertEqual(result.tolist(),[[1,2,3],[4,5,6],[1,2,3],[4,5,6]])
 def test_full_3d_rotation_changes_height_not_just_yaw(self):
  points=np.array([[0,0,1],[0,0,2.]])
  marked,clear=reduce_points(points,(0,0,.1),(0,np.sin(np.pi/4),0,np.cos(np.pi/4)),max_height=.2)
  self.assertEqual(len(marked),2);self.assertEqual(len(clear),2)
  np.testing.assert_allclose(marked,points)
 def test_floor_is_not_marked_but_is_available_for_clearing(self):
  points=np.array([[1,0,0],[1,0,.1],[1,0,.9],[np.nan,0,0],[.01,0,0]])
  marked,clear=reduce_points(points,(0,0,0),(0,0,0,1))
  self.assertEqual(len(marked),1);self.assertEqual(len(clear),3)
 def test_background_beyond_marking_range_still_provides_clearing_ray(self):
  marked,clear=reduce_points([[3.5,0,.1]],(0,0,0),(0,0,0,1),max_range=2.5,clear_max_range=4.)
  self.assertEqual(len(marked),0);self.assertEqual(len(clear),1)
 def test_point_budget_and_invalid_configuration(self):
  points=np.column_stack([np.linspace(.3,2,1000),np.zeros(1000),np.full(1000,.1)])
  marked,clear=reduce_points(points,(0,0,0),(0,0,0,1),leaf=.001,max_points=100)
  self.assertLessEqual(len(marked),100);self.assertLessEqual(len(clear),100)
  with self.assertRaises(ValueError):rotation_matrix((0,0,0,0))
  with self.assertRaises(ValueError):reduce_points(points,(0,0,0),(0,0,0,1),min_height=.8,max_height=.1)

class DepthProfileTests(unittest.TestCase):
 def setUp(self):self.tmp=tempfile.TemporaryDirectory();self.app=ConsoleApp(self.tmp.name)
 def tearDown(self):self.app.close();self.tmp.cleanup()
 def test_profile_switch_is_explicit_and_turns_motion_off(self):
  self.assertFalse(self.app.depth_navigation);self.app.motion_enabled=True
  self.app.command('/api/navigation-profile',{'depth_enabled':True})
  self.assertTrue(self.app.processes.depth_enabled);self.assertFalse(self.app.motion_enabled)
  self.app.robot_mode='mapping'
  with self.assertRaises(RequestError):self.app.command('/api/navigation-profile',{'depth_enabled':False})
 def test_depth_fault_blocks_motion_even_with_good_nav_and_guard(self):
  self.app.depth_navigation=True;self.app.robot_mode='navigation';self.app.motion_enabled=True
  health={'connected':True,'guard_ready':True,'localization_ready':True,'action_ready':True,'depth_required':True,'depth_ready':False}
  with patch.object(self.app,'health',return_value=health):
   with self.assertRaises(RequestError):self.app._motion_ready()
 def test_manager_starts_one_camera_chain_only_for_depth_navigation(self):
  manager=ProcessManager(Path(self.tmp.name));manager.depth_enabled=True
  with patch.object(manager,'_stop') as stop,patch.object(manager,'_start') as start:
   manager.switch('navigation',Path('/tmp/map.yaml'))
   names=[item.args[0] for item in start.call_args_list]
   self.assertEqual(names,['base','depth','navigation'])
   self.assertTrue(start.call_args_list[-1].args[2][-1].endswith('nav2_depth.yaml'))
 def test_depth_configuration_preserves_laser_and_adds_separate_layer(self):
  cfg=yaml.safe_load((package_root()/'config/nav2_depth.yaml').read_text())
  local=cfg['local_costmap']['local_costmap']['ros__parameters']
  self.assertIn('voxel_layer',local['plugins']);self.assertIn('depth_voxel_layer',local['plugins'])
  self.assertTrue(local['depth_voxel_layer']['depth_mark']['marking'])
  self.assertFalse(local['depth_voxel_layer']['depth_clear']['marking'])
  depth=yaml.safe_load((package_root()/'config/depth_filter.yaml').read_text())
  self.assertFalse(depth['robocup_depth_filter']['ros__parameters']['calibration_verified'])

class DepthGuardTests(unittest.TestCase):
 def test_required_depth_missing_or_expired_forces_zero(self):
  from test_navigation_speed import GuardModeSpeedTests,FakeTwist
  helper=GuardModeSpeedTests();g=helper.tick('manual')
  g._depth_required=True;g._depth_ready=True;g._depth_received=9.0
  with patch.object(guard_module,'Twist',FakeTwist,create=True),patch.object(guard_module,'String',lambda:SimpleNamespace(data=''),create=True),patch.object(guard_module.time,'monotonic',return_value=10.):VelocityGuard.tick(g)
  self.assertEqual(g._last_output,(0,0,0))
  self.assertFalse(json.loads(g.status.publish.call_args[0][0].data)['ready'])
 def test_depth_protocol_is_rejected_by_old_modes_but_explicit_in_new_guard(self):
  from test_navigation_speed import GuardModeSpeedTests,FakeTwist
  g=GuardModeSpeedTests().tick('manual')
  with patch.object(guard_module,'Twist',FakeTwist,create=True),patch.object(guard_module.time,'monotonic',return_value=10.):VelocityGuard.on_mode(g,SimpleNamespace(data='nav_depth'))
  self.assertEqual(g._mode,'nav');self.assertTrue(g._depth_required)

if __name__=='__main__':unittest.main()
