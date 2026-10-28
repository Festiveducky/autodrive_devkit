from pathlib import Path
import json,time
import numpy as np
import rclpy
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParameters
from autodrive_roboracer.race_session_node import RaceSession
from autodrive_roboracer.race_workflow import PathAcquisition
from autodrive_roboracer.local_odometry import compose,inverse
parent=Path(Path('/tmp/full_speed_recording').read_text().strip())
old=parent/'run'
plan=next(json.loads(s) for s in (old/'session.jsonl').open() if json.loads(s)['phase']=='planning')
initial=np.load(old/'old_path_refined_alignment.npz')['alignment'].tolist()
root=parent/f'parameterized_lat6_{int(time.time())}'
Path('/tmp/speed_trial_dir').write_text(str(root))
rclpy.init(args=['--ros-args','-p','output_dir:='+str(root)])
n=RaceSession()
common={'use_sim_time':True}
try:
 n.start('bridge','autodrive_roboracer','autodrive_bridge','autodrive_bridge',parameters=dict(publish_world_tf=False,publish_wheel_tf=False,publish_camera_images=False,use_simulator_clock=True,command_owner='/race_driver'))
 n.start('frontend','autodrive_roboracer','local_odometry_node','local_odometry_node',parameters=dict(common,output_dir=str(root/'odometry'),refine_encoder_scale=False,allow_partial_geometry=True,meters_per_encoder_unit=.059,encoder_calibration_file=''))
 n.start('ekf','robot_localization','ekf_node','local_odometry_ekf',n.share/'config/local_odometry_ekf.yaml',common,[('odometry/filtered','/local_odometry/filtered'),('set_pose','/local_odometry/set_pose')])
 n.start('localizer','autodrive_roboracer','map_localization_node','map_localization',parameters=dict(common,map_file=plan['map_prefix']+'.yaml',initial_pose=initial,output_dir=str(root/'localization')))
 n.start('monitor','autodrive_roboracer','mapping_session_node','mapping_session',parameters=dict(common,output_dir=str(root/'localization'),mode='localization',localization_health_topic='/map_localization/status'))
 n.driver_service='/nmpc'
 n.start('driver','autodrive_roboracer','nmpc_tracker_node','race_driver',str(parent/'parameterized_lateral6.yaml'),dict(common,pace=.5,enabled=False,speed_reference_preview=.12,map_file=plan['map_prefix']+'.yaml',path_file=str(old/'parameterized_optimizer/path.npz'),output_dir=str(root/'racing')))
 n.record('stationary_check',initial_pose=initial)
 n.wait(lambda:n.fresh('localization') and n.values['localization'].get('valid') and n.fresh('control') and n.values['control'].get('input_ready'),30.,'stationary validation failed',.5)
 n.collision_start=n.values.get('collisions',0)
 target=float(n.values['control']['unrestricted_profile_peak_m_s'])
 req=SetParameters.Request();req.parameters=[Parameter('pace',value=target).to_parameter_msg()]
 reply=n.call('/race_driver/set_parameters',SetParameters,req)
 if not all(r.successful for r in reply.results):raise RuntimeError(str(reply))
 n.wait(lambda:n.fresh('control') and n.values['control'].get('input_ready') and abs(n.values['control'].get('pace_m_s',0)-target)<1e-6 and n.fresh('localization') and n.values['localization'].get('tracking_valid'),15.,'fresh post-profile inputs unavailable',.5)
 n.enable('/nmpc',True)
 n.record('racing',pace=target)
 n.wait(lambda:n.fresh('control') and n.values['control'].get('progress_m') is not None,10.,'no racing progress')
 start=n.values['control']['progress_m'];length=n.values['control']['route_length_m']
 def completed():
  control=n.values.get('control',{})
  if control.get('fault'):raise RuntimeError('tracker: '+control['fault'])
  return control.get('progress_m',start)-start>=3*length
 n.wait(completed,150.,'three-lap validation timed out')
 n.enable('/nmpc',False)
 n.wait(lambda:n.fresh('velocity') and abs(n.speed)<.1,15.,'coasting timed out',.8)
 n.record('finished',route_laps=3)
except Exception as exc:
 n.record('stopped',reason=str(exc))
 raise
finally:
 n.close();n.destroy_node()
 if rclpy.ok():rclpy.shutdown()
