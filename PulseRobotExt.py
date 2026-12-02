from pulseapi import  RobotPulse, pose, position, PulseApiException, MT_JOINT, MT_LINEAR,jog,create_box_obstacle,LinearMotionParameters,InterpolationType,tool_info
from pdhttp import Position,Point,Rotation,Pose,MotorStatus,PoseTimestamp,PositionTimestamp,ToolInfo
from PulseUtil import *
from api.robot_api_v2 import *
from api.robot_api import *
from threading import Thread
#from api.robot_api_rc5.API.rc_api import *  # type: ignore
from API38.rc_api import *
from enum import Enum
import datetime
import time
from  api.robot_api_rc5v15.API.rc_api import *
from servo_smoother import JointSmoother

def posit_to_list(posit:Position):
    p3d = position_to_p3d(posit)
    return p3d_to_list(p3d)

def posit_to_list_rc5(posit:Position):
    p3d = position_to_p3d(posit)
    return p3d_to_list_rc5(p3d)

def p3d_to_list(p3d:Point3D):
    return [p3d.x,p3d.y,p3d.z,p3d.roll,p3d.pitch,p3d.yaw]

def p3d_to_list_rc5(p3d:Point3D):
    return [p3d.x,p3d.y,p3d.z,p3d.pitch,p3d.roll,p3d.yaw]



def pos_v3_to_v1(p_l):
    p = Point3D(p_l[0],p_l[1],p_l[2], _roll= p_l[3],_pitch= p_l[4],_yaw= p_l[5])
    m = pulse_matrix_p_v3(p)
    #print("m_v3: ",m)
    p = position_from_matrix_pulse(m)
    return [p.x,p.y,p.z,p.roll,p.pitch,p.yaw]

def pos_v1_to_v3(p_l):
    p = Point3D(p_l[0],p_l[1],p_l[2], _roll= p_l[3],_pitch= p_l[4],_yaw= p_l[5])
    m = pulse_matrix_p(p)
    p = p3d_from_matrix_pulse_v3(m)
    return [p.x,p.y,p.z,p.roll,p.pitch,p.yaw]


host_old = "http://10.10.10.20:8081"

#host_v3 = "192.168.0.50"#cyto 
host_v3 = "192.168.10.71"#misis
#host_v36 = "192.168.0.10"#old rc5
host_v36 = "10.10.10.3"#new rc5
#host_v36b = "10.10.10.3"#new rc5
host_v36b = "127.0.0.1"#new rc5

TARGET_BURST: int = 16  # Максимальный размер пачки за один цикл
SAFETY_MARGIN: int = 1  # Резерв слотов для избежания переполнения
ACK_TIMEOUT_S: float = 0.05  # Таймаут ожидания подтверждения от контроллера
POLL_INTERVAL_S: float = 0.002  # Базовый интервал опроса RTD-статуса
CYCLE_TIME_S: float = 0.002  # 2 мс (500 Гц)


class PulseRobotExt(object):
    zg = False
    robot: RobotPulse
    robot_v3: RobotAPI
    robot_v36: RobotApi
    robot_v36b: RobotApi15
    base: Point3D = Point3D(0,0,0)
    tool: Point3D = Point3D(0,0,0)
    cur_posit :str = ""
    cur_angles :tuple[float] = (0,0,0,0,0,0)
    buf_pos_3d : list[Point3D] = []
    buf_len:int = 20
    cur_posit_3d : Point3D = None
    cur_prog_3d : list[Point3D] = None
    cur_i_prog:int = 0
    cur_progr_line:float = 0
    rem_thr = None
    controller_v3:RobotType = None
    pos_v3 = None


    def update_buf(self):
        self.buf_pos_3d.append(self.cur_posit_3d)
        if len(self.buf_pos_3d)> self.buf_len:
            del self.buf_pos_3d[0]

    def __init__(self,controller_v3:RobotType = RobotType.pulse_v3) -> None:
        self.controller_v3 = controller_v3
        # плавное ведение уставки в режиме servoj: скорость и ускорение суставов при servo_speed = 1
        # уставку уже сглаживает основное ПО (CartesianServo): здесь - только ограничитель на случай рывков
        self.servo_smoother = JointSmoother(v_max=150.0, a_max=600.0)   # град/с, град/с^2
        # жёсткое слежение: тот же сглаживатель, но с предельными для робота скоростью и ускорением и без servo_speed.
        # Совсем без ограничения ускорения нельзя: скачок уставки (0 -> 300 град/с за 2 мс) контроллер не исполняет.
        self.servo_direct = False
        self.servo_direct_smoother = JointSmoother(v_max=180.0, a_max=3000.0)   # град/с, град/с^2
        self._servo_q_last = None
        # лог слежения (servo_logs/*.csv, разбор - servo_lag.py): на каждом такте цель, уставка, факт
        self.servo_log_enabled = True
        self.servo_log_dir = "servo_logs"
        self._servo_log, self._servo_log_rx = [], []
        # Контроллер в servoj ведет себя как звено первого порядка: скорость факта = (уставка - факт) / tau,
        # по логу 02.12 при gain 1600 tau = 0.32 с (1/3.1 с^-1) во всех суставах - отсюда отставание ~0.3 с.
        # Упреждение: отправляем уставку + tau * скорость уставки, тогда факт идет почти без запаздывания.
        # Скорость берется у сглаживателя и дополнительно фильтруется: в ней шум камеры (цель дрожит на 0.2-0.3 град
        # с частотой кадров), а упреждение без фильтра его усиливает - 02.12 робот раскачивался (до 600 град/с^2).
        # По модели на логах: tau 0.25 + фильтр 0.1 с -> отставание ~60-100 мс вместо ~300, ускорения от шума в 4 раза меньше.
        # tau меняется командой "ff", 0 - выключено.
        self.servo_gain = 1600.0
        self.servo_ff_tau = 0.25
        self.servo_ff_filter = 0.10  # с: постоянная времени фильтра скорости для упреждения (больше - спокойнее, но медленнее)
        self.servo_ff_max = 5.0      # град: предел упреждения по суставу (защита)
        self._servo_ff_v = None
        self._servo_cmd_last = None
        self.servo_queue_depth = 6   # точек в очереди контроллера (по CYCLE_TIME_S): задержка ~12 мс и запас на паузы цикла
        self.servo_speed = 0.3   # скорость реакции, доля от v_max (0..1), меняется командой "speed"
        if self.controller_v3 is RobotType.pulse_v3:   
            print("connect v3")    
            self.robot_v3 = RobotAPI(host_v3)
            self.robot_v3.init_robot()
        elif self.controller_v3 is RobotType.pulse_v36:   
            print("connect v36")    
            self.robot_v36 = RobotApi(host_v36,enable_logger=False,log_std_level=logging.DEBUG,enable_logfile=True, logfile_level=logging.INFO)
            #self.robot_v36.controller_state.set('off')
            self.robot_v36.controller_state.set('run')
            self.robot_v36.motion.scale_setup.set(velocity=0.2, acceleration=0.2)
            #print(self.robot_v36.controller_state.get())
            #self.robot_v36.
            #print("self.robot_v36.get_robot_info()")
            #print(self.robot_v36.get_robot_info())
            #print("________________________-")
        elif self.controller_v3 is RobotType.pulse_v36b:   
            print("connect v36b")    
            self.robot_v36b = RobotApi15(host_v36b,enable_logger=False,log_std_level=logging.DEBUG,enable_logfile=True, logfile_level=logging.INFO)
            #self.robot_v36.controller_state.set('off')
            self.robot_v36b.controller.state.set('run')
            self.robot_v36b.motion.scale_setup.set(velocity=0.2, acceleration=0.2)
            #print(self.robot_v36.controller_state.get())
            #self.robot_v36.
            #print("self.robot_v36.get_robot_info()")
            #print(self.robot_v36.get_robot_info())
            #print("________________________-")
        else:
            self.robot = RobotPulse(host_old)
                


    def get_pose(self):
        if self.controller_v3 is RobotType.pulse_v3:  
            return Pose(self.robot_v3.get_act_pos_q())
        elif self.controller_v3 is RobotType.pulse_v36:  
            #print(self.robot_v36.motion.joint.get_actual_position())
            return Pose(self.robot_v36.motion.joint.get_actual_position())
        elif self.controller_v3 is RobotType.pulse_v36b:  
            #print(self.robot_v36.motion.joint.get_actual_position())
            return Pose(self.robot_v36b.motion.joint.get_actual_position())
        else:
            #pose_deg = 

            return self.robot.get_pose()
    
    def get_position(self):
        if self.controller_v3 is RobotType.pulse_v3:  
            list_pos = self.robot_v3.get_act_pos_cartesian()

            #angles = self.get_pose().angles
            #pose = Pose3D(angles)
            #position_c:Point3D = q_to_p(pose,False,RobotType.pulse_v3)
            
            #list_pos =  [ position_c.x,position_c.y,position_c.z,position_c.roll,position_c.pitch,position_c.yaw]
            #print("list1: ",list_pos)
            list_pos =  pos_v3_to_v1(list_pos)
            #print("list2: ",list_pos)
            return position(list_pos[0:3],list_pos[3:6])
        elif self.controller_v3 is RobotType.pulse_v36:  
            list_pos = self.robot_v36.motion.linear.get_actual_position("rad")
            #print("list1: ",list_pos)
            #list_pos =  pos_v3_to_v1(list_pos)
            #print("list2: ",list_pos)
            return position(list_pos[0:3],list_pos[3:6])
        elif self.controller_v3 is RobotType.pulse_v36b:  
            list_pos = self.robot_v36b.motion.linear.get_actual_position("rad")
            #print("list1: ",list_pos)
            #list_pos =  pos_v3_to_v1(list_pos)
            #print("list2: ",list_pos)
            return position(list_pos[0:3],list_pos[3:6])
        else:
            return self.robot.get_position()
    
    def stop(self):
        if self.controller_v3 is RobotType.pulse_v3:  
            return self.robot_v3.hold()
            #return self.robot_v3.stby()
        elif self.controller_v3 is RobotType.pulse_v36:  
            return self.robot_v36.motion.mode.set('hold')
        elif self.controller_v3 is RobotType.pulse_v36b:  
            return self.robot_v36b.motion.mode.set('hold')
        else:
            
            
            #return self.robot.zg_on()
            return self.robot.stop()
    def off(self):
        if self.controller_v3 is RobotType.pulse_v36:  
            self.robot_v36.controller_state.set('off')
        if self.controller_v3 is RobotType.pulse_v36b:  
            self.robot_v36b.controller.state.set('off')
    def recover(self):
        if self.controller_v3 is RobotType.pulse_v3:  
            pass
            #return self.robot_v3.stby()
        else:
            return self.robot.recover()
    
    def set_position(self,_t_p:Position,
                     _velocity = None,
                     _acceleration = None,
                     _tcp_max_velocity = None, 
                     _motion_type: str = MT_LINEAR):
        if self.controller_v3 is RobotType.pulse_v3:  
            t = Thread(target=self.run_position_v3(_t_p,_velocity,_acceleration,_tcp_max_velocity,_motion_type))
            t.start()
            return
        elif self.controller_v3 is RobotType.pulse_v36:  
            self.run_position_v36(_t_p,_velocity,_acceleration,_tcp_max_velocity,_motion_type)
            return
        elif self.controller_v3 is RobotType.pulse_v36b:  
            self.run_position_v36b(_t_p,_velocity,_acceleration,_tcp_max_velocity,_motion_type)
            return
        elif self.controller_v3 is RobotType.pulse_v1:
            return self.robot.set_position(target_position=_t_p,
                                       velocity=_velocity,
                                       acceleration=_acceleration,
                                       #tcp_max_velocity=_tcp_max_velocity,
                                         motion_type=_motion_type)
    
    def set_pose(self,target_pose:Pose,
                speed= None,
                velocity = None,
                acceleration = None,
                tcp_max_velocity = None,
                motion_type: str = MT_JOINT):
        if self.controller_v3 is RobotType.pulse_v3:  
            self.run_pose_v3(target_pose,speed,
                velocity,
                acceleration,
                tcp_max_velocity,
                motion_type)
            return 
        elif self.controller_v3 is RobotType.pulse_v36:  
            self.run_pose_v36(target_pose,speed,
                velocity,
                acceleration,
                tcp_max_velocity,
                motion_type)
            return 
        elif self.controller_v3 is RobotType.pulse_v36b:  
            self.run_pose_v36b(target_pose,speed,
                velocity,
                acceleration,
                tcp_max_velocity,
                motion_type)
            return 
        else:
            return self.robot.set_pose(target_pose,speed,velocity ,acceleration, tcp_max_velocity,motion_type)
        #return self.robot.set_pose(target_pose,speed,velocity ,acceleration, tcp_max_velocity,motion_type)
    
    def run_position_v3(self,_t_p:Position,
                     _velocity = None,
                     _acceleration = None,
                     _tcp_max_velocity = None, 
                     _motion_type: str = MT_LINEAR):
        #pos v1_to_v3
        #print("1",self.robot_v3.get_act_pos_cartesian())
        #print("2",pos_v1_to_v3(posit_to_list(  _t_p)))
        self.robot_v3.move_l(pos_v1_to_v3(posit_to_list(  _t_p)),_velocity,_acceleration)
        self.robot_v3.run_wps()
        #self.robot_v3.await_motion()
        return
    
    def run_position_v36(self,_t_p:Position,
                         
                     _velocity = None,
                     _acceleration = None,
                     _tcp_max_velocity = None, 
                     _motion_type: str = MT_LINEAR):
        self.robot_v36.motion.linear.add_new_waypoint(posit_to_list(_t_p),_velocity,_acceleration,orientation_units="rad")
        self.robot_v36.motion.mode.set('move')
        #self.robot_v36.motion.wait_waypoint_completion(0)
        return
    
    def run_position_v36b(self,_t_p:Position,
                         
                     _velocity = None,
                     _acceleration = None,
                     _tcp_max_velocity = None, 
                     _motion_type: str = MT_LINEAR):
        self.robot_v36b.motion.linear.add_new_waypoint(posit_to_list(_t_p),_velocity,_acceleration,orientation_units="rad")
        self.robot_v36b.motion.mode.set('move')
        return
    
    def run_pose_v3(self,target_pose:Pose,
                speed= None,
                velocity = None,
                acceleration = None,
                tcp_max_velocity = None,
                motion_type: str = MT_JOINT):
        if speed is None: speed = 0.1
        if acceleration is None: acceleration = 0.1
        self.robot_v3.move_j(target_pose.angles,speed,acceleration)
        self.robot_v3.run_wps()
        #self.robot_v3.colab_await_buffer(0)
        #self.robot_v3.a
        #self.robot_v3.await_motion()
        return
    def run_pose_v36(self,target_pose:Pose,
                speed= None,
                velocity = None,
                acceleration = None,
                tcp_max_velocity = None,
                motion_type: str = MT_JOINT):
        if speed is None: speed = 1
        if acceleration is None: acceleration = 0.5
        print(target_pose.angles)
        self.robot_v36.motion.joint.add_new_waypoint(target_pose.angles,None,speed,acceleration)
        self.robot_v36.motion.mode.set('move')
        self.robot_v36.motion.wait_waypoint_completion(0)
        return
    
    def run_pose_v36b(self,target_pose:Pose,
                speed= None,
                velocity = None,
                acceleration = None,
                tcp_max_velocity = None,
                motion_type: str = MT_JOINT):
        if speed is None: speed = 1
        if acceleration is None: acceleration = 0.5
        #print(target_pose.angles)
        self.robot_v36b.motion.joint.add_new_waypoint(target_pose.angles,None,speed,acceleration)
        self.robot_v36b.motion.mode.set('move')
        self.robot_v36b.motion.wait_waypoint_completion(0)
        return

    def run_positions_v3(self,positions: list[Position],
                                motion_parameters: LinearMotionParameters):
        for pos in positions: self.robot_v3.move_l(pos_v1_to_v3(posit_to_list(pos)),motion_parameters.velocity,motion_parameters.acceleration) 
        self.robot_v3.run_wps()
        #self.robot_v3.await_motion()

    def run_positions_v36(self,positions: list[Position],
                                motion_parameters: LinearMotionParameters):
        for pos in positions: self.robot_v36.motion.linear.add_new_waypoint(posit_to_list(pos),motion_parameters.velocity,motion_parameters.acceleration,orientation_units='rad',blend=0.001) 
        self.robot_v36.motion.mode.set('move')
        return
    
    def run_positions_v36b(self,positions: list[Position],
                                motion_parameters: LinearMotionParameters):
        for pos in positions: self.robot_v36b.motion.linear.add_new_waypoint(posit_to_list(pos),motion_parameters.velocity,motion_parameters.acceleration,orientation_units='rad',blend=0.001) 
        self.robot_v36b.motion.mode.set('move')
        return

    def run_linear_positions(self,positions: list[Position],
                                motion_parameters: LinearMotionParameters):
        self.cur_prog_3d = positions_to_p3ds(positions)
        self.cur_i_prog = 0

        

        if self.controller_v3 is RobotType.pulse_v3:  
            t = Thread(target=self.run_positions_v3(positions,motion_parameters))
            t.start()
        elif self.controller_v3 is RobotType.pulse_v36:  
            t = Thread(target=self.run_positions_v36(positions,motion_parameters))
            t.start()
        elif self.controller_v3 is RobotType.pulse_v36b:  
            t = Thread(target=self.run_positions_v36b(positions,motion_parameters))
            t.start()
        else:
            return self.robot.run_linear_positions(positions,motion_parameters)
    
    """def run_linear_positions(self,positions: list[Position],ps: list[Point3D],
                                motion_parameters: LinearMotionParameters):
        self.cur_prog_3d = ps
        self.cur_i_prog = 0
        if self.controller_v3 is RobotType.pulse_v3:  
            for pos in positions: self.robot_v3.move_l(posit_to_list(pos),motion_parameters.velocity,motion_parameters.acceleration) 
            return
            #return self.robot_v3.move_j(target_pose.angles,speed,acceleration)
        else:
            return self.robot.run_linear_positions(positions,motion_parameters)"""
    
    """def run_poses(self,positions: list[Pose],ps: list[Point3D],
                                motion_parameters: LinearMotionParameters):
        self.cur_prog_3d = ps
        self.cur_i_prog = 0
        return self.robot.run_poses(positions,motion_parameters)"""
    
    def change_base(self,base_position):
        self.base = pos_dict_to_point3d(base_position.to_dict())
        if self.controller_v3 is RobotType.pulse_v3:  
            return
        elif self.controller_v3 is RobotType.pulse_v3:  
            return
        elif self.controller_v3 is RobotType.pulse_v36b:  
            return
        else:
            return self.robot.change_base(base_position)
    
    def get_base(self):
        if self.controller_v3 is RobotType.pulse_v3:  
            return
        elif self.controller_v3 is RobotType.pulse_v36b:  
            return
        elif self.controller_v3 is RobotType.pulse_v36:  
            return
        else:
            return self.robot.get_base()
    
    def change_tool_info(self,new_tool_info:ToolInfo):
        self.tool = pos_dict_to_point3d(new_tool_info.tcp.to_dict())
        if self.controller_v3 is RobotType.pulse_v3:  
            self.robot_v3.set_tool(pos_v1_to_v3(p3d_to_list( self.tool)))
            self.robot_v3.hold()
            return 
        elif self.controller_v3 is RobotType.pulse_v36:  
            self.robot_v36.tool.set(p3d_to_list( self.tool))
            return
        elif self.controller_v3 is RobotType.pulse_v36b:  
            self.robot_v36b.tool.set(p3d_to_list( self.tool))
            return
        else:
            return self.robot.change_tool_info(new_tool_info)
        #return self.robot.change_tool_info(new_tool_info)
    
    def get_tool_info(self):
        if self.controller_v3 is RobotType.pulse_v3:  
            return
        elif self.controller_v3 is RobotType.pulse_v36:  
            return
        elif self.controller_v3 is RobotType.pulse_v36b:  
            return
        else:
            return self.robot.get_tool_info()
        #return self.robot.get_tool_info()
    
    def freeze(self):
        if self.controller_v3 is RobotType.pulse_v3:  
            self.robot_v3.hold()
            return
        elif self.controller_v3 is RobotType.pulse_v1:
            return self.robot.freeze()
        elif self.controller_v3 is RobotType.pulse_v36:
            return self.robot_v36.motion.mode.set('hold')
        elif self.controller_v3 is RobotType.pulse_v36b:
            return self.robot_v36b.motion.mode.set('hold')
        else:
            return

    def get_input(self,ind)->bool:
        if self.controller_v3 is RobotType.pulse_v36b:
            return self.robot_v36b.io.digital.get_input(ind)
        else:
            return
            
    
    def jogging(self,jogs):
        if len(jogs)<6: return
        koords = jogs
        if self.controller_v3 is RobotType.pulse_v3:  
            speed = 0.1
            acs = 0.2
            return #self.robot_v3.set_jog_param([0,0,0,0,0,0],[0,0,0,0,0,0],[0,0,0,0,0,0],[speed]*6,[acs]*6,[acs]*6)
        elif self.controller_v3 is RobotType.pulse_v36 or self.controller_v3 is RobotType.pulse_v36b:  
            val = -10
            sign = None
            for i in range(len(koords)): 
                if koords[i]!=0:
                    val = i
                    if koords[i]>0: sign='+'
                    else: sign='-'

            if sign is None: return
            axis_name = None
            if val == 0: axis_name = 'X'
            elif val == 1: axis_name = 'Y'
            elif val == 2: axis_name = 'Z'
            elif val == 3: axis_name = 'Rx'
            elif val == 4: axis_name = 'Ry'
            elif val == 5: axis_name = 'Rz'
            else: return
            if self.controller_v3 is RobotType.pulse_v36:
                return self.robot_v36.motion.linear.jog_once(axis_name,sign)
            if self.controller_v3 is RobotType.pulse_v36b:
                return self.robot_v36b.motion.linear.jog_once(axis_name,sign)
            
            #return self.robot_v36.motion.joint.jog_once(val,sign)
        else:
            return #self.robot.jogging(jog(x,y,z,rx,ry,rz))
    
    def await_stop(self):
        if self.controller_v3 is RobotType.pulse_v3:  
            return
        elif self.controller_v3 is RobotType.pulse_v36:  
            return
        elif self.controller_v3 is RobotType.pulse_v36b:  
            return
        else:
            return self.robot.await_stop()
    
    def relax(self):
        if self.controller_v3 is RobotType.pulse_v3:  
            if self.zg==False:
                self.robot_v3.zg(True)
                self.zg = True
            else:
                self.robot_v3.zg(False)
                self.zg = False
            return
        elif self.controller_v3 is RobotType.pulse_v36: 
            return self.robot_v36.motion.mode.set('move')
        elif self.controller_v3 is RobotType.pulse_v36b: 
            return self.robot_v36b.motion.mode.set('move')
        else:
            pass
            #return self.robot.zg_on()
            #return self.robot.relax()
    
    def status_motors(self):
        if self.controller_v3 is RobotType.pulse_v3:  
            return
        elif self.controller_v3 is RobotType.pulse_v36:  
            return
        elif self.controller_v3 is RobotType.pulse_v36b:  
            return
        else:
            return self.robot.status_motors()

    def current_progress_prog(self):

        dist_err = 0.3
        ang_err = 0.1
        if self.cur_prog_3d is None or self.cur_posit_3d is None or len(self.buf_pos_3d)<2:
            return None
        ds = []
        for i in range(1,len(self.cur_prog_3d)):
            d = self.cur_posit_3d.dist_to_sect(self.cur_prog_3d[i-1], self.cur_prog_3d[i])
            ds.append((d,i))

        ds.sort(reverse=False)
        
        #self.cur_i_prog = self.correct_cur_progress(ds,dist_err,ang_err)
        if ds[0][1]-self.cur_i_prog == 1:
            self.cur_i_prog+=1
        prog_line = self.cur_posit_3d.part_of_sect(self.cur_prog_3d[self.cur_i_prog-1], self.cur_prog_3d[self.cur_i_prog])
        
        self.cur_progr_line = prog_line

    
    def correct_cur_progress(self,sort_ds,dist_err,ang_err):
        ds_win =[]
        angs = []
        for i in range(len(sort_ds)):
            j = sort_ds[i][1]

            v1 = self.cur_prog_3d[j]-self.cur_prog_3d[j-1]
            v2 = self.buf_pos_3d[-1]-self.buf_pos_3d[0]
            alph = Point3D.ang(v1,v2)
            angs.append(alph)
            if alph<ang_err:
                ds_win.append(sort_ds[i])
        if len(ds_win)==0: return 0
        return ds_win[0][1]
    
    def fk_robot(self):
        if self.controller_v3 is RobotType.pulse_v36:
            pos = self.robot_v36.motion.kinematics.get_forward([0,-90,0,-90,0,0],units="deg")
            #pos = self.robot_v36.motion.kinematics.get_dh_model()
            print(pos)

        if self.controller_v3 is RobotType.pulse_v36b:
            pos = self.robot_v36b.motion.kinematics.get_forward([0,-90,0,-90,0,0],units="deg")
            #pos = self.robot_v36.motion.kinematics.get_dh_model()
            print(pos)

    
    samples_sent =0
    last_rtd_ts = None
    servo_running = False

    def set_servo_speed(self, speed: float):
        """скорость реакции в режиме servoj, доля от v_max (0.01..1); действует сразу, в том числе во время движения"""
        self.servo_speed = min(max(float(speed), 0.01), 1.0)
        print("servo speed", self.servo_speed)

    # ---------- лог слежения ----------
    def servo_log_rx(self, pose_str):
        """момент приёма цели по TCP (вызывается из потока приёма)"""
        if self.servo_log_enabled and self.servo_running:
            self._servo_log_rx.append((time.perf_counter(), pose_str))

    def servo_log_dump(self, why=""):
        """записать накопленный лог в servo_logs/servo_<время>_<режим>.csv и начать новый"""
        rows, rx = self._servo_log, self._servo_log_rx
        self._servo_log, self._servo_log_rx = [], []
        if len(rows) < 100:
            return
        # запись - в отдельном потоке: файл на 100 тыс. строк пишется ~0.5 с, цикл servo ждать не должен
        Thread(target=self._servo_log_write, args=(rows, rx, why), daemon=True).start()

    def _servo_log_write(self, rows, rx, why):
        try:
            import os
            os.makedirs(self.servo_log_dir, exist_ok=True)
            n_dir = sum(1 for r in rows if r[1])
            mode = "hard" if n_dir > 0.9 * len(rows) else ("soft" if n_dir < 0.1 * len(rows) else "mixed")
            if self.servo_ff_tau > 0:
                mode += "_ff%.2f" % self.servo_ff_tau
            name = os.path.join(self.servo_log_dir, "servo_%s_%s.csv" % (time.strftime("%Y%m%d_%H%M%S"), mode))
            t0 = rows[0][0]
            with open(name, "w", encoding="utf-8") as f:
                f.write("kind,t_s,direct,speed,queued,sent,"
                        + ",".join("tgt%d" % i for i in range(1, 7)) + ","
                        + ",".join("set%d" % i for i in range(1, 7)) + ","
                        + ",".join("act%d" % i for i in range(1, 7)) + "\n")
                for t, d, sp, qd, ns, tg, sq, ac in rows:
                    f.write("h,%.6f,%d,%.3f,%d,%d,%s,%s,%s\n" % (
                        t - t0, d, sp, qd, ns,
                        ",".join("%.5f" % float(v) for v in tg),
                        ",".join("%.5f" % float(v) for v in sq),
                        ",".join("%.5f" % float(v) for v in ac)))
                for t, ps in rx:
                    f.write("rx,%.6f,,,,,%s%s\n" % (t - t0, ps, ",," * 6))
            print("лог слежения записан: %s (%d тактов, %.1f с, %s)%s"
                  % (name, len(rows), rows[-1][0] - t0, mode, (" - " + why) if why else ""))
        except Exception as e:
            print("не удалось записать лог слежения:", e)

    def set_servo_ff(self, tau: float):
        """упреждение под запаздывание контроллера, с (0 - выключено)"""
        self.servo_ff_tau = min(max(float(tau), 0.0), 1.0)
        print("servo ff tau", self.servo_ff_tau)

    def set_servo_direct(self, on: bool):
        """жёсткое слежение: сглаживатель с предельными для робота скоростью и ускорением, без servo_speed"""
        on = bool(on)
        if on != self.servo_direct:
            self.servo_log_dump("смена режима")       # один файл - один режим
            # новый сглаживатель продолжает с текущей уставки и скорости - без рывка при переключении
            src, dst = ((self.servo_smoother, self.servo_direct_smoother) if on
                        else (self.servo_direct_smoother, self.servo_smoother))
            if src.q is not None:
                dst.q = list(src.q)
                dst.v = list(src.v)
            elif self._servo_q_last is not None:
                dst.reset(self._servo_q_last)
        self.servo_direct = on
        print("servo direct", self.servo_direct, "(v %.0f град/с, a %.0f град/с^2)"
              % (self.servo_direct_smoother.v_max, self.servo_direct_smoother.a_max) if on else "")

    def start_servo_control(self):
        if self.controller_v3 is RobotType.pulse_v36b:
            # уставка начинает движение из текущего положения робота
            self.servo_smoother.reset(self.get_pose().angles)
            self.servo_direct_smoother.reset(self.servo_smoother.q)
            self._servo_q_last = tuple(self.servo_smoother.q)
            self._servo_cmd_last = None
            self._servo_ff_v = None
            self.robot_v36b.motion.realtime.set_servoj_params(gain=self.servo_gain, lookahead_time=0.005)            
            self.robot_v36b.motion.mode.set("realtime")
            st = self.robot_v36b.motion.realtime.get_motion_queue_status()
            self._servo_sent = st.received_count if st is not None else 0
            self._servo_stats = [time.perf_counter(), 0, 0, 0]   # начало, точек, вызовов, опустошений очереди
            self._servo_log, self._servo_log_rx = [], []
            self.servo_running = True

    def stop_servo_control(self):
        if self.controller_v3 is RobotType.pulse_v36b:
            self.servo_running = False
            self.servo_log_dump("servo выключен")
            #self.robot_v36b.motion.realtime.stopj()
            #self.robot_v36b.motion.mode.set("hold") 

    def stop_servo_control_sec(self):
        if self.controller_v3 is RobotType.pulse_v36b:
            self.robot_v36b.motion.realtime.stopj()
            self.robot_v36b.motion.mode.set("hold") 

    last_rtd_ts = None
    real_time_count = 0
    def servo_handler(self, target_pos):
        """
        Держит в очереди контроллера servo_queue_depth точек (по CYCLE_TIME_S): сколько точек ушло из очереди
        с прошлого вызова - столько и досылается, каждая - следующий шаг сглаживателя к цели. Так скорость
        движения не зависит от частоты этого цикла (паузы Python до ~depth*2 мс не замедляют робота),
        а задержка от очереди - всего depth*2 мс.
        """
        if not self.servo_running:
            return
        st = self.robot_v36b.motion.realtime.get_motion_queue_status()
        if st is None:
            return
        t_log = time.perf_counter()
        cap = 16
        in_flight = (self._servo_sent - st.received_count) % 256        # отправлено, но ещё не принято
        queued = (cap - st.available_slots) + in_flight
        n = min(self.servo_queue_depth - queued, st.available_slots - in_flight - 1)
        stats = self._servo_stats
        stats[2] += 1
        if queued <= 0:
            stats[3] += 1                                               # очередь пуста - робот ждал точек
        for _ in range(max(0, n)):
            sm = self.servo_direct_smoother if self.servo_direct else self.servo_smoother
            q = sm.step(target_pos, CYCLE_TIME_S, 1.0 if self.servo_direct else self.servo_speed)
            if q is None:
                break
            self._servo_q_last = tuple(q)
            if sm.v is not None:
                # отфильтрованная скорость уставки (считаем всегда, чтобы при включении упреждения не было скачка)
                if self._servo_ff_v is None or len(self._servo_ff_v) != len(sm.v):
                    self._servo_ff_v = [0.0] * len(sm.v)
                kf = min(1.0, CYCLE_TIME_S / max(self.servo_ff_filter, 1e-6))
                self._servo_ff_v = [vf + (vi - vf) * kf for vf, vi in zip(self._servo_ff_v, sm.v)]
            if self.servo_ff_tau > 0 and self._servo_ff_v is not None:
                m = self.servo_ff_max
                q = tuple(qi + max(-m, min(m, self.servo_ff_tau * vi)) for qi, vi in zip(q, self._servo_ff_v))
            self._servo_cmd_last = tuple(q)
            self.robot_v36b.motion.realtime.servoj(q, time=CYCLE_TIME_S, units='deg')
            self._servo_sent = (self._servo_sent + 1) % 256
            stats[1] += 1
        if self.servo_log_enabled and target_pos is not None and self._servo_q_last is not None:
            # цель, последняя отправленная уставка, фактические углы (cur_angles обновлены перед вызовом)
            # "set" - то, что реально ушло в servoj (с упреждением)
            self._servo_log.append((t_log, int(self.servo_direct), float(self.servo_speed), int(queued), int(max(0, n)),
                                    tuple(target_pos), self._servo_cmd_last or self._servo_q_last,
                                    tuple(self.cur_angles)))
            if len(self._servo_log) >= 120000:                    # ~2 мин - пишем кусок, чтобы не копить
                self.servo_log_dump("2 минуты")
        dt = time.perf_counter() - stats[0]
        if self.servo_direct and dt > 5.0 and target_pos is not None and self._servo_q_last is not None:
            lag = max(abs(float(t) - p) for t, p in zip(target_pos, self._servo_q_last))
            print("servo direct: отставание уставки от цели %.2f град, %.0f точек/с" % (lag, stats[1] / dt))
        if dt > 5.0:
            if stats[3] > 0 or stats[1] < 0.9 * dt / CYCLE_TIME_S:
                print("servo: %.0f точек/с (нужно %.0f), цикл %.0f Гц, очередь пустела %d раз за %.0f с"
                      % (stats[1] / dt, 1.0 / CYCLE_TIME_S, stats[2] / dt, stats[3], dt))
            self._servo_stats = [time.perf_counter(), 0, 0, 0]

    def servo_handler_v1(self,target_pos):
        # Параметры flow-control
        
        if self.servo_running:
            # Опрос статуса очереди
            status = self.robot_v36b.motion.realtime.get_motion_queue_status()
            if status is None:
                return

            # Пропускаем повторный опрос, если данные не обновились
            if status.timestamp == self.last_rtd_ts:
                time.sleep(POLL_INTERVAL_S)
                return
            self.last_rtd_ts = status.timestamp

            # Рассчитываем безопасное количество точек для отправки
            usable = max(status.available_slots - SAFETY_MARGIN, 0)
            burst = min(usable, TARGET_BURST)
            if burst <= 0:
                time.sleep(POLL_INTERVAL_S)
                return
            
            # Отправляем пачку
            base_cnt = status.received_count
            for _ in range(burst):
                t_s = self.samples_sent * CYCLE_TIME_S
                #p = (36.0, -120.0, 120.0, -90.0, -90.0, 0.0)
                #print(target_pos)
                self.robot_v36b.motion.realtime.servoj(target_pos,time=CYCLE_TIME_S,units='deg')
                self.samples_sent += 1

            # Блокирующее ожидание подтверждения (flow-control)
            """self.robot_v36b.motion.realtime.wait_waypoints_received(
                base_received_count=base_cnt,
                expected_delta=burst,
                timeout=ACK_TIMEOUT_S,
            )
            time.sleep(0)  # Yield GIL после ACK"""
            print(base_cnt,burst)

            # Периодический вывод прогресса
            """now = time.monotonic()
            if now - last_log_ts >= PROGRESS_LOG_S:
                pct = (samples_sent / total_samples) * 100
                print(
                    f"  Прогресс: {samples_sent}/{total_samples} ({pct:.1f}%)"
                )
                last_log_ts = now"""

        
        

    def get_param_rc5(self):
        """aadt = [
            [1.57076,-0.00316453,0.172515,-0.00521167],
            [0.00474843,-0.405234,0.156134,-0.00815129],
            [0.00250139,-0.371217,-0.148534,0.00631864],
            [1.57062,-0.00310482,0.139763,-0.00083325],
            [-1.57085,0.00456482,0.139429,-0.00064089],
            [0,0,0.141079,0]
            ]"""

        aadt = [
        [1.56172177, 0.00000000, 0.17250000, 0.00000000],
        [0.00994119, -0.40500000, 0.15600000, -0.02014240],
        [-0.00361811, -0.37220000, -0.14850000, 0.00979100],
        [1.56906982, 0.00000000, 0.13980000, -0.02615264],
        [-1.57219749, 0.00000000, 0.13980000, -0.02510652],
        [0.00000000, 0.00000000, 0.13980000, 0.00141263],
        ]
        
        return aadt

    #def stop(self):
        #return self.robot.stop()


    
    
