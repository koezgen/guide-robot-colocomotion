"""Tests against installed official SDK protobuf/builders; no robot required."""
import math
import time
import unittest
try:
    from bosdyn.api import basic_command_pb2 as basic,robot_command_pb2,robot_state_pb2,geometry_pb2
    from bosdyn.api.spot import robot_command_pb2 as spot
    SDK_AVAILABLE = True
except ImportError: SDK_AVAILABLE=False
from spot_imu.mobility import MotionConfig,Velocity,Pose
from spot_imu.spot_backend import velocity_command,trajectory_command,SpotBackend

@unittest.skipUnless(SDK_AVAILABLE,'Install/use existing bosdyn-client to run SDK tests')
class SDKTests(unittest.TestCase):
    def test_velocity_proto(self):
        cfg=MotionConfig()
        command=velocity_command(Velocity(.1,0.,.2),cfg)
        mobility=command.synchronized_command.mobility_command
        self.assertEqual(mobility.se2_velocity_request.se2_frame_name,'body')
        self.assertAlmostEqual(mobility.se2_velocity_request.velocity.linear.x,.1)
        params=spot.MobilityParams()
        self.assertTrue(mobility.params.Unpack(params))
        self.assertFalse(params.obstacle_params.disable_vision_body_obstacle_avoidance)
        self.assertFalse(params.obstacle_params.disable_vision_negative_obstacles)
        self.assertAlmostEqual(params.vel_limit.max_vel.linear.x,.2)
        with self.assertRaises(ValueError):velocity_command(Velocity(10.),cfg)
    def test_goal_proto(self):
        command=trajectory_command(Pose(1.,2.,.3),MotionConfig(),.1)
        request=command.synchronized_command.mobility_command.se2_trajectory_request
        self.assertEqual(request.se2_frame_name,'odom')
        self.assertAlmostEqual(request.trajectory.points[0].pose.position.x,1.)
        self.assertAlmostEqual(request.trajectory.points[0].pose.angle,.3)
    def test_robot_state_transform_freshness(self):
        backend=SpotBackend('unused','unused',MotionConfig())
        state=robot_state_pb2.RobotState()
        state.power_state.motor_power_state=robot_state_pb2.PowerState.STATE_ON
        state.kinematic_state.acquisition_timestamp.seconds=100
        edge=state.kinematic_state.transforms_snapshot.child_to_parent_edge_map['body']
        edge.parent_frame_name='odom'
        edge.parent_tform_child.position.x=2
        edge.parent_tform_child.rotation.w=1
        root=state.kinematic_state.transforms_snapshot.child_to_parent_edge_map['odom']
        root.parent_frame_name=''
        state.kinematic_state.velocity_of_body_in_odom.linear.x=.1
        backend._accept_state(state,1.)
        self.assertAlmostEqual(backend.observation.pose.x,2.)
        backend._accept_state(state,2.)
        self.assertEqual(backend.observation.received_s,1.)
        state.estop_states.add(state=robot_state_pb2.EStopState.STATE_ESTOPPED)
        with self.assertRaisesRegex(RuntimeError,'E-stop'):backend._accept_state(state,3.)
    def test_blocked_feedback(self):
        backend=SpotBackend('unused','unused',MotionConfig())
        backend.command_id=7
        response=robot_command_pb2.RobotCommandFeedbackResponse()
        m=response.feedback.synchronized_feedback.mobility_command_feedback
        m.status=basic.RobotCommandFeedbackStatus.STATUS_PROCESSING
        m.se2_trajectory_feedback.final_goal_status=basic.SE2TrajectoryCommand.Feedback.FINAL_GOAL_STATUS_BLOCKED
        with self.assertRaisesRegex(RuntimeError,'blocked'):backend._accept_feedback(response,7)
    def test_one_inflight_and_expiry_arguments(self):
        class F:
            def done(self):return False
        class Client:
            def __init__(self):self.calls=[]
            def robot_command_async(self,**kw):self.calls.append(kw);return F()
        backend=SpotBackend('unused','unused',MotionConfig())
        backend.client=Client()
        now=time.time()
        self.assertTrue(backend.send_velocity(Velocity(.1)))
        self.assertFalse(backend.send_velocity(Velocity(.2)))
        call=backend.client.calls[0]
        self.assertGreater(call['end_time_secs'],now)
        self.assertLess(call['end_time_secs'],now+1)
        self.assertEqual(len(backend.client.calls),1)

if __name__=='__main__':unittest.main()
