"""ROS 2 adapter for encoder-driven local state and motion history."""

from dataclasses import asdict
import json
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.clock import JumpThreshold
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from .core.estimation import Estimator, Settings
from .core.inertial import imu_sample
from .core.kinematics import Geometry, quaternion, wheel_positions
from .core.sensor_alignment import Alignment


def rotation(q):
    v=np.array([q.x,q.y,q.z])
    if not np.isclose(np.linalg.norm([*v,q.w]),1.,atol=1e-5):
        raise ValueError("invalid IMU rotation")
    eye=np.eye(3)
    return (eye+2*np.cross(v,np.cross(v,eye)+q.w*eye)).T


def embed(cov, axes):
    matrix=np.eye(6)*1e3
    matrix[np.ix_(axes,axes)]=cov
    return matrix.ravel().tolist()


class StateEstimation(Node):
    def __init__(self, trace=None):
        super().__init__("state_estimation")
        self.trace=trace
        self.geometry=Geometry(**self.parameters(Geometry()))
        self.settings=Settings(**self.parameters(Settings()))
        self.estimator=Estimator(self.geometry,self.settings)
        self.alignment=Alignment(self.estimator,self.param("alignment_wait_s",.020),
                                 self.param("wheel_stale_s",.10),self.param("imu_stale_s",.05))
        self.parent=self.param("odom_frame","odom")
        self.child=self.param("base_frame","base_footprint")
        self.imu_target=self.param("imu_target_frame",self.child)
        topic=self.param("odom_topic","/odom")
        if self.parent==self.child or not self.parent or not self.child:
            raise ValueError("odom_frame and base_frame must be two different names")
        self.left=self.param("left_joint","Left_Wheel_Joint")
        self.right=self.param("right_joint","Right_Wheel_Joint")
        self.publisher=self.create_publisher(Odometry,topic,5)
        self.tf=TransformBroadcaster(self) if self.param("publish_tf",False) else None
        self.diagnostics=(self.create_publisher(DiagnosticArray,self.param("diagnostics_topic","diagnostics"),5)
                          if self.param("publish_diagnostics",True) else None)
        self.query_output=None
        if self.param("enable_history_queries",False):
            self.query_output=self.create_publisher(String,"~/history_result",5)
            self.create_subscription(String,"~/history_query",self.query,5)
        self.last_valid=None
        self.said=""
        self.need_gyro=self.param("require_gyro_calibration",False)  # no odometry before it
        self.calibrated=False
        self.stamps={}
        self.last_gyro=None
        self.sync_ms=None
        self.processing_ms=None
        self.buffer=Buffer(node=self)
        self.listener=TransformListener(self.buffer,self)
        self.create_subscription(JointState,self.param("joint_topic","/joint_states"),
                                 self.wheel,qos_profile_sensor_data)
        self.create_subscription(Imu,self.param("imu_topic","/imu/data"),self.imu,qos_profile_sensor_data)
        self.create_timer(.005,self.tick)
        self.create_timer(.05,self.report)
        self.create_service(Trigger,"~/reset",self.reset)
        self.jump=self.get_clock().create_jump_callback(
            JumpThreshold(min_forward=Duration(seconds=1),min_backward=Duration(nanoseconds=-1),
                          on_clock_change=True),post_callback=lambda _:self.reset())

    def param(self,name,default):
        return self.declare_parameter(name,default).value

    def parameters(self,obj):
        return {name:self.param(name,value) for name,value in asdict(obj).items()}

    def now(self):
        return self.get_clock().now().nanoseconds/1e9

    def reset(self,_request=None,response=None):
        self.alignment.reset()
        self.stamps.clear()
        self.last_valid=self.last_gyro=None
        self.sync_ms=self.processing_ms=None
        self.report()
        if response is not None:
            response.success=True
            response.message="local origin reset; initialization restarted"
            return response

    def wheel(self,msg):
        started=time.perf_counter_ns()
        try:
            stamp=Time.from_msg(msg.header.stamp).nanoseconds/1e9
            positions=wheel_positions(msg.name,msg.position,self.left,self.right)
            if msg.velocity and (len(msg.velocity)!=len(msg.name) or not np.isfinite(msg.velocity).all()):
                raise ValueError("invalid optional joint velocities")
            now=self.now()
        except ValueError:
            self.alignment.rejected_wheels+=1
            return
        if self.alignment.wheel(stamp,positions,now):
            self.stamps[stamp]=msg.header.stamp
            self.drain(now,started)

    def imu(self,msg):
        started=time.perf_counter_ns()
        if self.settings.method=="M1":
            return
        try:
            t=Time.from_msg(msg.header.stamp)
            stamp=t.nanoseconds/1e9
            now=self.now()
            if not self.alignment.fresh(stamp,now,self.alignment.imu_stale):
                raise ValueError("invalid IMU timestamp")
            if self.alignment.last_imu is not None and stamp<=self.alignment.last_imu:
                self.alignment.rejected_imu+=1
                return
            q=self.buffer.lookup_transform(self.imu_target,msg.header.frame_id,t).transform.rotation
            angular,acceleration=msg.angular_velocity,msg.linear_acceleration
            if msg.linear_acceleration_covariance[0]==-1:
                raise ValueError("acceleration unavailable for stationary gate")
            sample=imu_sample(stamp,[angular.x,angular.y,angular.z],
                              [acceleration.x,acceleration.y,acceleration.z],
                              msg.angular_velocity_covariance,rotation(q))
        except (ValueError,TransformException):
            self.alignment.rejected_imu+=1
            self.estimator.imu.samples.clear()
            self.last_gyro=None
            return
        if self.alignment.imu(sample,now):
            self.last_gyro=sample
            self.drain(now,started)

    def tick(self):
        last=self.estimator.status
        self.drain(self.now(),time.perf_counter_ns())
        if self.estimator.status!=last:
            self.report()
        if self.estimator.cal.valid!=self.calibrated:
            self.calibrated=self.estimator.cal.valid
            if self.calibrated:
                self.get_logger().info(f"Gyro calibrated, {np.degrees(self.estimator.cal.bias):+.2f} deg/s at rest. Ready to drive.")
        problem=self.estimator.reason if self.estimator.status=="INVALID" else ""
        if problem!=self.said:
            self.said=problem
            if problem:
                self.get_logger().warning(f"No position: {problem}",throttle_duration_sec=2.0)

    def drain(self,now,started):
        start_core=time.perf_counter_ns()
        outputs=self.alignment.drain(now)
        core_ms=(time.perf_counter_ns()-start_core)/1e6
        for motion,delay in outputs:
            source=self.stamps.pop(motion.stamp,None)
            if source is None:
                continue
            if motion.valid and (self.estimator.cal.valid or not self.need_gyro):
                self.emit(motion,source)
                self.last_valid=motion.stamp
            self.processing_ms=core_ms/len(outputs)
            self.sync_ms=delay*1000
            if self.trace:
                self.trace(source,motion.status,self.processing_ms,(time.perf_counter_ns()-started)/1e6,self.sync_ms)
        while self.stamps and next(iter(self.stamps))<now-.25:
            del self.stamps[next(iter(self.stamps))]

    def emit(self,motion,stamp):
        msg=Odometry()
        msg.header.stamp=stamp
        msg.header.frame_id=self.parent
        msg.child_frame_id=self.child
        msg.pose.pose.position.x,msg.pose.pose.position.y=map(float,motion.pose[:2])
        q=msg.pose.pose.orientation
        q.x,q.y,q.z,q.w=quaternion(motion.pose[2])
        msg.twist.twist.linear.x,msg.twist.twist.linear.y,msg.twist.twist.angular.z=map(float,motion.twist)
        msg.pose.covariance=embed(motion.pose_cov,[0,1,5])
        msg.twist.covariance=embed(motion.twist_cov,[0,1,5])
        self.publisher.publish(msg)
        if self.tf:
            transform=TransformStamped(header=msg.header,child_frame_id=self.child)
            transform.transform.translation.x=msg.pose.pose.position.x
            transform.transform.translation.y=msg.pose.pose.position.y
            transform.transform.rotation=q
            self.tf.sendTransform(transform)

    def query(self,msg):
        try:
            request=json.loads(msg.data)
            start=float(request["start_s"])
            end=float(request.get("end_s",start))
            pose=(self.estimator.history.query(start) if start==end else self.estimator.history.between(start,end))
            payload=dict(start_s=start,end_s=end,valid=pose is not None,
                         xy_yaw=pose.tolist() if pose is not None else None)
            encoded=json.dumps(payload,allow_nan=False)
        except (KeyError,TypeError,ValueError,AttributeError):
            encoded='{"valid": false, "xy_yaw": null}'
        self.query_output.publish(String(data=encoded))

    def report(self):
        if not self.diagnostics:
            return
        est=self.estimator
        a=self.alignment
        now=self.now()
        latest=est.latest
        twist_fresh=latest is not None and a.fresh(latest.stamp,now,a.wheel_stale)
        pose_valid=twist_fresh and latest.valid
        imu_fresh=self.last_gyro is not None and a.fresh(self.last_gyro.stamp,now,a.imu_stale)
        gyro_only=imu_fresh and est.cal.valid
        history=est.history.entries
        values=dict(method=self.settings.method,status=est.status,reason=est.reason,
            full_pose_valid=pose_valid,position_valid=pose_valid,heading_valid=pose_valid,
            forward_velocity_valid=twist_fresh,angular_velocity_valid=twist_fresh or gyro_only,
            forward_velocity_mps=float(latest.twist[0]) if twist_fresh else None,
            angular_velocity_radps=float(latest.twist[2]) if twist_fresh else
                self.last_gyro.yaw_rate-est.cal.bias if gyro_only else None,
            angular_velocity_source="interval" if twist_fresh else "gyro" if gyro_only else None,
            bias_valid=est.cal.valid,bias_radps=est.evidence.get("bias",est.cal.bias) if est.cal.valid else None,
            bias_variance=est.evidence.get("bias_variance",est.cal.variance) if est.cal.valid else None,
            stationary=est.cal.stationary and imu_fresh and twist_fresh,history_valid=bool(history) and pose_valid,
            history_start_s=history[0].stamp if history else None,history_end_s=history[-1].stamp if history else None,
            encoder_available=a.last_wheel is not None and a.fresh(a.last_wheel,now,a.wheel_stale),
            imu_available=imu_fresh,encoder_age_s=now-a.last_wheel if a.last_wheel else None,
            imu_age_s=now-a.last_imu if a.last_imu else None,alignment_pending=len(a.pending),
            sync_ms=self.sync_ms,processing_ms=self.processing_ms,state_stamp_s=latest.stamp if latest else None,
            last_valid_pose_s=self.last_valid,rejected_wheels=a.rejected_wheels,rejected_imu=a.rejected_imu,
            discontinuities=est.discontinuities,
            covariance_healthy=bool(np.isfinite(latest.pose_cov).all() and np.isfinite(latest.twist_cov).all())
                if latest else None,**{k:v for k,v in est.evidence.items() if k not in ("bias_variance","bias")})
        msg=DiagnosticArray()
        msg.header.stamp=self.get_clock().now().to_msg()
        status=DiagnosticStatus(name="state_estimation",hardware_id="encoder_imu",
                                level=DiagnosticStatus.OK if est.status=="VALID" else DiagnosticStatus.WARN,message=est.status)
        status.values=[KeyValue(key=k,value=json.dumps(v,allow_nan=False)) for k,v in values.items()]
        msg.status=[status]
        self.diagnostics.publish(msg)


def main():
    rclpy.init()
    node=None
    try:
        node=StateEstimation()
        rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    except rclpy_implementation.RCLError:
        if rclpy.ok():
            raise
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
