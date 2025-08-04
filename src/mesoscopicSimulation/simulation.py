# -*- coding: utf-8 -*-
"""
Created on Thu Oct 22 19:18:37 2020

@author: smahmudk
"""
import numpy as np
import copy


class BrtLane(object):
    def __init__(self,id,inter_arrival_time,distant_detector,close_detector,cancellation_detector,sim_duration,time_step=1):
        self.id=id
        self.inter_arrival_time=inter_arrival_time #average time between two intering BRT's [sec]
        self.distant_detector=distant_detector # assumed travel time from far detector to stl/ if this value is negative means there is no detector
        self.close_detector=close_detector # assumed travel time from close detector to stl /if this value is negative means there is no detector
        self.cancellation_detector=cancellation_detector # assumed travel time from stl detector to cancellation detector (negative means after stl)
        self.time_step=time_step
        self.BRT_list=np.empty(20, dtype=object) # BRT vehicle list
        self.num_BRTs=0
        self.arrival_time_next_BRT=np.random.normal(self.inter_arrival_time, self.inter_arrival_time*0.2, 1)[0]
        self.signal_indication=0
        self.signal_indication_previous_time_step=None
        self.total_BRT_delay=0
        self.num_discharged_BRTs=0
        self.num_dischaeged_BRTs_in_time=0
        self.memBRT=False
        self.min_duration_to_stl=999
        self.priority_phases=[]
        self.sim_duration=sim_duration
        self.last_discharge_time=-10
        self.num_stopped_BRTs=0
        
    def runBrtLane(self,t,cycle_time):

        if cycle_time==1:
            self.memBRT=False

        if t>self.arrival_time_next_BRT:
            #print(self.arrival_time_next_BRT)
            self.BRT_list[self.num_BRTs]=BrtVehicle(self,t)
            self.num_BRTs+=1
            self.arrival_time_next_BRT=t+np.random.normal(self.inter_arrival_time, self.inter_arrival_time*0.2, 1)[0]
        
        for i in range(self.num_BRTs):
            BRT=self.BRT_list[i]

            if self.close_detector>0 and t>BRT.arrival_time_to_close_detector:
                BRT.arrival_time_to_close_detector=9999999
                BRT.anticipated_duration_to_stl=self.close_detector
            
            if t>BRT.arrival_time_to_stl and BRT.actual_dischage_time==None:
                if self.signal_indication==1:
                    add_time=0 # time add if the brt dicharched from zero
                    if self.signal_indication_previous_time_step<1:
                        add_time=0 # time add if the brt dicharched from zero
                        
                        
                    # in case if the cancellation detector after the stop line
                    if self.cancellation_detector<0:
                        #BRT.duration_to_cancellation_detector=np.abs(lane.cancellation_detector)+np.random.normal(0, np.abs(lane.close_detector)*0.1, 1)[0]
                        BRT.arrival_time_to_cancellation_detector=t+add_time+np.abs(self.cancellation_detector)+np.random.normal(0, np.abs(self.cancellation_detector)*0.1, 1)[0]
                        #BRT.arrival_time_to_stl=9999
                        BRT.actual_dischage_time=t
                        #BRT.delay=BRT.actual_dischage_time-BRT.asumed_discharge_time
                        
                        self.num_discharged_BRTs+=1
                        
                        if BRT.delay>0:
                            self.num_stopped_BRTs+=1
                        
                        
                        if BRT.detected_time<self.sim_duration: #and self.is_released_all_veh==False :
                            #print(BRT.delay)
                            self.num_dischaeged_BRTs_in_time+=1
                            #self.total_BRT_delay+=BRT.delay
                else:
                    BRT.delay+=self.time_step
                    self.total_BRT_delay+=self.time_step
                          
                        
                    

            BRT.anticipated_duration_to_stl=np.max([0,BRT.anticipated_duration_to_stl-self.time_step])
            BRT.duration_to_close_detector=np.max([0,BRT.duration_to_close_detector-self.time_step])
            BRT.duration_to_stl=np.max([0,BRT.duration_to_stl-self.time_step])
            #BRT.anticipated_arrival_to_stl=np.max([0,BRT.anticipated_arrival_to_stl-self.time_step])
        
        
        
        
        for i in range(self.num_BRTs):            
            # in case if the cancellation detector after the stop line 
            # in case if the signal indication==1
            if t>BRT.arrival_time_to_cancellation_detector:# and # if the signal indication==1:
                self.num_BRTs-=1
                self.BRT_list=shift(self.BRT_list,-1)
                self.memBRT=True
        
        if self.num_BRTs>0:    
            self.min_duration_to_stl=self.BRT_list[0].anticipated_duration_to_stl
        else:
            self.min_duration_to_stl=999
        

            
    def updateSignalIndication(self,signal_indication):
        self.signal_indication_previous_time_step=self.signal_indication
        self.signal_indication=signal_indication         
            
            
            
        

class BrtVehicle(object):
    def __init__(self,lane,t):
        
        #anticipated time stl
        if lane.distant_detector>0:
            self.anticipated_arrival_to_stl=t+lane.distant_detector # expected arrival time to stl
            self.anticipated_duration_to_stl=lane.distant_detector
        else:
            # if there is no detector in the BRT lane so they inter the system 30 sec before the stopline
            self.anticipated_arrival_to_stl=t+9999999
            self.anticipated_duration_to_stl=9999999
        
        
        #actual time to close detector
        if lane.close_detector>0:
            self.duration_to_close_detector=(lane.distant_detector-lane.close_detector)+(np.random.normal(0, (lane.distant_detector-lane.close_detector)*0.1, 1)[0])
            self.arrival_time_to_close_detector=t+self.duration_to_close_detector
        else:
             self.duration_to_close_detector=9999999
             self.arrival_time_to_close_detector=t+self.duration_to_close_detector
             
             
             
        #actual time to stl
        if lane.distant_detector>0 and lane.close_detector>0:
            self.duration_to_stl=self.duration_to_close_detector+lane.close_detector+(np.random.normal(0, (lane.close_detector)*0.1, 1)[0])
            self.arrival_time_to_stl=t+self.duration_to_stl
        elif lane.distant_detector>0:
            self.duration_to_stl=lane.distant_detector+(np.random.normal(0, (lane.distant_detector)*0.1, 1)[0])
            self.arrival_time_to_stl=t+self.duration_to_stl
        else:
            self.duration_to_stl=50 + (np.random.normal(0, 50*0.1, 1)[0])
            self.arrival_time_to_stl=t+self.duration_to_stl
            
        
        
        #actual time to cancellation detector 
        
        #self.duration_to_cancellation_detector=9999#self.duration_to_stl-lane.cancellation_detector+np.random.normal(0, np.abs(lane.close_detector)*0.1, 1)[0]
        self.arrival_time_to_cancellation_detector=9999#t+self.duration_to_cancellation_detector
        
        self.detected_time=t
        
        
        # whithout waiting in red signal
        self.asumed_discharge_time=self.arrival_time_to_stl
        self.actual_dischage_time=None
        self.delay=0
        
    def runApproach(self,t,element):
        if element.type=='S' and t!=element.visiting_time:
            element.releaseVeh(t)
            element.visiting_time=t
        elif element.type=='L' and t!=element.visiting_time:
            if element.end_node.type !='S': 
                self.runApproach(t,element.end_node) 
            element.updateLaneRunningPart()
            element.visiting_time=t
            if element.end_node.type =='S': 
                self.runApproach(t,element.end_node) 
        elif element.type=='J' and t!=element.visiting_time:
            for lane in element.outgoing_lanes:
                self.runApproach(t,lane)
            element.transferVeh(t)
            element.visiting_time=t
        elif element.type=='OV' and t!=element.visiting_time:
            for lane in element.outgoing_lanes:
                self.runApproach(t,lane)
            if t==int(t):
                t=int(t)
                element.insertVehicle2lanes(t)
                element.visiting_time=t


class Node(object):
    def __init__(self,N_coord,E_coord):

        self.N=N_coord
        self.E=E_coord

class Approach(object):
    def __init__(self,orgin_node):
        self.orgin_node=orgin_node

    def runApproach(self,t,element):
        if element.type=='S' and t!=element.visiting_time:
            element.releaseVeh(t)
            element.visiting_time=t
        elif element.type=='L' and t!=element.visiting_time:
            if element.end_node.type !='S': 
                self.runApproach(t,element.end_node) 
            element.updateLaneRunningPart()
            element.visiting_time=t
            if element.end_node.type =='S': 
                self.runApproach(t,element.end_node) 
        elif element.type=='J' and t!=element.visiting_time:
            for lane in element.outgoing_lanes:
                self.runApproach(t,lane)
            element.transferVeh(t)
            element.visiting_time=t
        elif element.type=='OV' and t!=element.visiting_time:
            for lane in element.outgoing_lanes:
                self.runApproach(t,lane)
            if t==int(t):
                t=int(t)
                element.insertVehicle2lanes(t)
                
                element.visiting_time=t
                
class PedestrianApproach(object):
    def __init__(self,orgin_node):
        self.orgin_node=orgin_node
        
    def runApproach(self,t,element):
        if t==int(t):
            t=int(t)
            if element.type=='DP':
                element.releasePed(t)
            elif element.type=='I':
                self.runApproach(t,element.outgoing_crosswalk)
                element.transferPed(t)
            elif element.type=='CW':
                self.runApproach(t,element.end_node)
                element.updateCrosswalk(t)
            elif element.type=='OP':
                self.runApproach(t,element.outgoing_crosswalk)
                element.insertPed2Crosswalk(t)


class StopLine(Node):
    def __init__(self, N_coord, E_coord,sim_duration,signal_indication=0):
        Node.__init__(self,N_coord,E_coord)
        self.type='S'
        self.visiting_time=-1
        self.incoming_lanes=None
        self.signal_indication=signal_indication
        self.num_dischaeged_veh=0
        self.num_dischaeged_veh_in_time=0 # number discharges veh that arrived in time
        self.signal_indication_previous_time_step=None
        self.sim_duration=sim_duration
        self.time_headway=None # release rate (time vector)
        self.total_delay=0
        self.total_travel_time=0
        self.is_released_all_veh=False # to check if all vehicle arrive in time simulation released
    
    def updateSignalIndication(self,signal_indication):
        self.signal_indication_previous_time_step=self.signal_indication
        self.signal_indication=signal_indication
    
    def addIncomingLane(self,lane):
        self.incoming_lanes=lane
        #np.random.seed(0)
        self.time_headway=np.random.normal(self.incoming_lanes.exit_servce_time, 0.1, self.sim_duration)
        #self.time_headway=np.random.normal(1.8, 0.05, self.sim_duration)
        #self.time_headway=np.ones(self.sim_duration)*2
    def releaseVeh(self,t):
        if self.signal_indication==1:
            lane=self.incoming_lanes
            #self.time_headway[(self.num_dischaeged_veh+1)]
            if lane.veh_list[0] !=None:
                
                if (lane.veh_list[0].location-lane.speed*lane.time_step)<=0 and t+lane.veh_list[0].location/lane.speed>=self.time_headway[(self.num_dischaeged_veh+1)]+lane.last_exit_time:
                  lane.last_exit_time=(t)+lane.veh_list[0].location/lane.speed 
                  # if self.time_headway[(self.num_dischaeged_veh+1)]+lane.last_exit_time+lane.time_step<t:
                  #     lane.last_exit_time=t
                  # else:
                  #     lane.last_exit_time=self.time_headway[(self.num_dischaeged_veh+1)]+lane.last_exit_time
                  
                  lane.veh_list[0].actual_exit_time=lane.last_exit_time
                  self.num_dischaeged_veh+=1
                  if lane.veh_list[0].intering_time<self.sim_duration: #and self.is_released_all_veh==False :
                      self.num_dischaeged_veh_in_time+=1
                      #print(lane.veh_list[0].actual_exit_time-lane.veh_list[0].expected_exit_time)
                      if np.abs(lane.veh_list[0].actual_exit_time-lane.veh_list[0].expected_exit_time)>=lane.time_step: 
                          self.total_delay+=lane.veh_list[0].actual_exit_time-lane.veh_list[0].expected_exit_time
                          self.total_travel_time+=lane.veh_list[0].actual_exit_time-lane.veh_list[0].intering_time
                          #if lane.veh_list[0].actual_exit_time-lane.veh_list[0].expected_exit_time<1:
                          #print(lane.veh_list[0].actual_exit_time-lane.veh_list[0].expected_exit_time)
                          # if self.incoming_lanes.length==15 and self.incoming_lanes.right==True:
                          #     if (lane.veh_list[0].actual_exit_time-lane.veh_list[0].expected_exit_time)>70:
                          #       x=1
                  else:
                      self.is_released_all_veh=True
                      #print ("True")
                      
                    
                  
                # remove the vehicle from the relevant lane
                  if lane.veh_list[0].stopped==True:
                      lane.num_queued_veh-=1
                  lane.num_veh-=1
                  lane.shift(-1)
                  lane.is_full=False

  
                          
class Lane(object):
    def __init__(self,start_node,end_node,u_f,k_j,left=True,through=True,right=True,time_step=1,lane_capacity=1800):
        self.type='L'
        self.visiting_time=-1
        self.start_node=start_node
        self.end_node=end_node
        self.u_f=u_f
        #self.u_min=u_min
        self.k_j=k_j
        #self.k_max=k_max
        #self.k_min=k_min
        self.time_step=time_step
        self.lane_capacity=lane_capacity
        self.length=np.sqrt(pow(self.start_node.E-self.end_node.E,2)+pow(self.start_node.N-self.end_node.N,2))
        self.is_full=False
        self.num_veh=0
        self.num_queued_veh=0
        self.storage=int(np.round(self.length*k_j/1000))
        self.veh_list=np.empty(self.storage, dtype=object)
        self.inter_servce_time=round(3600/(self.lane_capacity),int(np.log10(1/self.time_step)))
        #self.exit_servce_time=round(3600/(self.lane_capacity),int(np.log10(1/self.time_step)))
        
        if end_node.type !='S':
            self.exit_servce_time=3600/(3600)
        else:
            self.exit_servce_time=3600/(self.lane_capacity)
        self.last_enter_time=None
        self.last_exit_time=-10
        self.left=left
        self.through=through
        self.right=right
        self.speed=None #[m/sec]
        self.defult_veh_len=6
        self.headway=(1000/self.k_j)
        self.last_veh_location=0
        self.total_delay=0
        
    def updateLaneRunningPart(self):
        self.calcSpeed()
        self.total_delay+=self.num_queued_veh*self.time_step
        #if self.num_queued_veh<self.num_veh:
        if self.num_veh<self.storage:
            self.is_full=False   
        if self.num_veh==0:
            self.last_veh_location=0
        for i in range(self.num_veh):
            if i==0: 
                if self.veh_list[i].location-(self.speed*self.time_step)>=0:
                    self.veh_list[i].location-=self.speed*self.time_step
                    self.veh_list[i].total_dist+=self.speed*self.time_step
                    if self.veh_list[i].stopped==True:
                        self.veh_list[i].stopped=False
                        self.num_queued_veh-=1
                else:
                    self.veh_list[i].location=0
                    if self.veh_list[i].stopped==False:
                        self.veh_list[i].stopped=True
                        self.num_queued_veh+=1
            elif i>0 :
                new_location= self.veh_list[i].location-(self.speed*self.time_step)
                if new_location-self.headway>self.veh_list[i-1].location:
                    self.veh_list[i].location=new_location
                    if self.veh_list[i].stopped==True:
                        self.veh_list[i].stopped=False
                        self.num_queued_veh-=1
                        
                elif self.veh_list[i-1].stopped==True:
                    self.veh_list[i].location=self.veh_list[i-1].location+self.headway
                    if self.veh_list[i].stopped==False:
                        self.veh_list[i].stopped=True
                        self.num_queued_veh+=1
                else:
                    self.veh_list[i].location=self.veh_list[i-1].location+self.headway
                    if self.veh_list[i].stopped==True:
                        self.veh_list[i].stopped=False
                        self.num_queued_veh-=1
                
            if i==self.num_veh-1:
                self.last_veh_location=self.veh_list[i].location


        # first updating the speed

    def calcSpeed(self):
        self.speed=self.u_f/3.6
        
    def shift(self, n):
        e = np.empty_like(self.veh_list)
        if n >= 0:
            e[:n] = None
            e[n:] = self.veh_list[:-n]
        else:
            e[n:] = None
            e[:n] = self.veh_list[-n:]
        self.veh_list=e


class OrginVeh(Node):
    def __init__(self, N_coord, E_coord, traffic_flow_L,traffic_flow_T,traffic_flow_R, sim_duration):
        Node.__init__(self,N_coord,E_coord)
        self.type='OV'
        self.expected_travel_speed=None
        self.sim_duration=sim_duration
        self.visiting_time=-1
        self.outgoing_lanes=[]

        self.generated_vehicles_L=np.append(np.random.poisson(traffic_flow_L/3600,sim_duration),np.random.poisson(traffic_flow_L/7200,sim_duration))
        self.generated_vehicles_T=np.append(np.random.poisson(traffic_flow_T/3600,sim_duration),np.random.poisson(traffic_flow_T/7200,sim_duration))
        self.generated_vehicles_R=np.append(np.random.poisson(traffic_flow_R/3600,sim_duration),np.random.poisson(traffic_flow_R/7200,sim_duration))
        
        self.detected_veh_list=np.empty(traffic_flow_L+traffic_flow_T+traffic_flow_R, dtype=object)
        self.num_detected_veh_in_time=0 # number of detected veh in time simulation (sim_duration)
        self.num_total_detected_veh=0 # number of all detected vehicles in all period (2*sim_duration)


        self.total_delay=0
        
    def addOutgoingLane(self,lane):
        self.expected_travel_speed=lane.u_f/3.6
        return self.outgoing_lanes.append(lane)
        
    def insertVehicle2lanes(self,t):
        if t==int(t):
            t=int(t)
            #self.total_delay+=self.num_detected_veh_in_time_L+self.num_detected_veh_in_time_T+self.num_detected_veh_in_time_R
            self.total_delay+=self.num_detected_veh_in_time
            
            self.detectVeh(t)
            # self.detectVehLeftTurn(t)
            # self.detectVehThrough(t)
            # self.detectVehRightTurn(t)
            self.detected_veh_list,self.num_detected_veh_in_time,self.num_total_detected_veh=self.insertVehicleFromDirection2lane(self.detected_veh_list,self.num_detected_veh_in_time,self.num_total_detected_veh,t)
            # self.detected_veh_list_L,self.num_detected_veh_in_time_L,self.num_total_detected_veh_L=self.insertVehicleFromDirection2lane(self.detected_veh_list_L,self.num_detected_veh_in_time_L,self.num_total_detected_veh_L,t)
            # self.detected_veh_list_T,self.num_detected_veh_in_time_T,self.num_total_detected_veh_T=self.insertVehicleFromDirection2lane(self.detected_veh_list_T,self.num_detected_veh_in_time_T,self.num_total_detected_veh_T,t)
            # self.detected_veh_list_R,self.num_detected_veh_in_time_R,self.num_total_detected_veh_R=self.insertVehicleFromDirection2lane(self.detected_veh_list_R,self.num_detected_veh_in_time_R,self.num_total_detected_veh_R,t)
            
    
    def detectVeh(self,t):
        if self.generated_vehicles_L[t]>0:
            for i in range (int(self.generated_vehicles_L[t])):
                expected_exit_time=((np.sqrt(pow(self.N,2)+pow(self.E,2)))/self.expected_travel_speed)+t
                vehicle=Vehicle(t,expected_exit_time,'L')
                if self.num_total_detected_veh<len(self.detected_veh_list):
                    self.detected_veh_list[self.num_total_detected_veh]=vehicle
                else:
                    self.total_delay+=9999
                self.num_total_detected_veh+=1
                if t<=self.sim_duration:
                    self.num_detected_veh_in_time+=1
        
        if self.generated_vehicles_T[t]>0:
            for i in range (int(self.generated_vehicles_T[t])):
                expected_exit_time=((np.sqrt(pow(self.N,2)+pow(self.E,2)))/self.expected_travel_speed)+t
                vehicle=Vehicle(t,expected_exit_time,'T')
                if self.num_total_detected_veh<len(self.detected_veh_list):
                    self.detected_veh_list[self.num_total_detected_veh]=vehicle
                else:
                    self.total_delay+=9999
                    
                self.num_total_detected_veh+=1
                if t<=self.sim_duration:
                    self.num_detected_veh_in_time+=1
                    
        if self.generated_vehicles_R[t]>0:
            for i in range (int(self.generated_vehicles_R[t])):
                expected_exit_time=((np.sqrt(pow(self.N,2)+pow(self.E,2)))/self.expected_travel_speed)+t
                vehicle=Vehicle(t,expected_exit_time,'R')
                if self.num_total_detected_veh<len(self.detected_veh_list):
                    self.detected_veh_list[self.num_total_detected_veh]=vehicle
                else:
                    self.total_delay+=9999
                    
                self.num_total_detected_veh+=1
                if t<=self.sim_duration:
                    self.num_detected_veh_in_time+=1
    
    def numVehicleInDirection(self,element,direction):
        
        if element.type=='S':
            return 0,1
        elif element.type=='L':
            if ((direction=='L' and element.left==True) or (direction=='R' and element.right==True) or (direction=='T' and element.through==True)):
                
                #num stoplines that sereve the direction
                num_veh_n,num_stopline=self.numVehicleInDirection(element.end_node,direction)
                num_veh_n+=element.num_veh
            else:
                num_veh_n=999
                num_stopline=0
            return num_veh_n,num_stopline
        elif element.type=='J':
            num_veh_n=999
            num_stopline=0
            for lane in element.outgoing_lanes:
                if (direction=='L' and lane.left==True) or (direction=='R' and lane.right==True) or (direction=='T' and lane.through==True):
                    num_veh_i,num_stopline_i=self.numVehicleInDirection(lane,direction)
                    num_stopline+=num_stopline_i
                    if num_veh_i<num_veh_n and lane.is_full==False:
                        num_veh_n=num_veh_i
            return num_veh_n,num_stopline

    
    def insertVehicleFromDirection2lane(self,detected_veh_list,num_detected_veh_in_time,num_total_detected_veh,t):
        if t==int(t):
            t=int(t)
            if np.size(detected_veh_list)!=0 and detected_veh_list[0]!= None:
                for j in range(len(self.outgoing_lanes)):
                    min_veh_num_dir=999
                    lane_index=None
                    # save the lanes that can serve the vehicle (save index if lane, and number of stopline)
                    candidate_lanes=[]
                    total_stoplines=0
                    for i,lane in enumerate(self.outgoing_lanes):
                        
                        #print(self.numVehicleInDirection(lane,'T'))
                        if detected_veh_list[0].direction=='L':
                            num_veh_at_dir,num_stopline_at_dir=self.numVehicleInDirection(lane,'L')
                        
                        if detected_veh_list[0].direction=='T':
                            num_veh_at_dir,num_stopline_at_dir=self.numVehicleInDirection(lane,'T')
                        
                        if detected_veh_list[0].direction=='R':
                            num_veh_at_dir,num_stopline_at_dir=self.numVehicleInDirection(lane,'R')
                            
                            
                        
                            
                        
                        if detected_veh_list[0].direction=='L' and lane.left==True and num_veh_at_dir<=min_veh_num_dir and lane.is_full==False and lane.last_veh_location<=lane.length-lane.headway:
                            candidate_lanes.append([i,num_stopline_at_dir])
                            total_stoplines+=num_stopline_at_dir
                            min_veh_num_dir=num_veh_at_dir
                        
                        elif detected_veh_list[0].direction=='T' and lane.through==True and num_veh_at_dir<=min_veh_num_dir and lane.is_full==False and lane.last_veh_location<=lane.length-lane.headway:
                            candidate_lanes.append([i,num_stopline_at_dir])
                            total_stoplines+=num_stopline_at_dir
                            min_veh_num_dir=num_veh_at_dir
                        
                        elif detected_veh_list[0].direction=='R' and lane.right==True and num_veh_at_dir<=min_veh_num_dir and lane.is_full==False and lane.last_veh_location<=lane.length-lane.headway:
                            candidate_lanes.append([i,num_stopline_at_dir])
                            total_stoplines+=num_stopline_at_dir
                            min_veh_num_dir=num_veh_at_dir
                            
                            
                            
                        # if detected_veh_list[0].direction=='L' and lane.left==True and self.numVehicleInDirection(lane,'L')<min_veh_num and lane.is_full==False and lane.last_veh_location<=lane.length-lane.headway:
                        #     min_veh_num=lane.num_veh
                        #     lane_index=i
                        
                        # elif detected_veh_list[0].direction=='T' and lane.through==True and self.numVehicleInDirection(lane,'T')<min_veh_num and lane.is_full==False and lane.last_veh_location<=lane.length-lane.headway:
                        #     min_veh_num=lane.num_veh
                        #     lane_index=i
                        
                        # elif detected_veh_list[0].direction=='R' and lane.right==True and self.numVehicleInDirection(lane,'R')<min_veh_num and lane.is_full==False and lane.last_veh_location<=lane.length-lane.headway:
                        #     min_veh_num=lane.num_veh
                        #     lane_index=i
                        
                        
                        


                        # if detected_veh_list[0].direction=='L' and lane.left==True and lane.num_veh<min_veh_num and lane.is_full==False and lane.last_veh_location<=lane.length-lane.headway:
                        #     min_veh_num=lane.num_veh
                        #     lane_index=i
                        
                        # elif detected_veh_list[0].direction=='T' and lane.through==True and lane.num_veh<min_veh_num and lane.is_full==False and lane.last_veh_location<=lane.length-lane.headway:
                        #     min_veh_num=lane.num_veh
                        #     lane_index=i
                        
                        # elif detected_veh_list[0].direction=='R' and lane.right==True and lane.num_veh<min_veh_num and lane.is_full==False and lane.last_veh_location<=lane.length-lane.headway:
                        #     min_veh_num=lane.num_veh
                        #     lane_index=i
                    
                    # if there more than one lane that can serve the vehicle then calc the prob if choseing each lane based the number of stopline 
                    if len(candidate_lanes)>0:
                       
                        lane_probabilities=np.zeros(len(candidate_lanes))
                        for l,candidate_lane in enumerate(candidate_lanes):
                            num_stopline_i=candidate_lane[1]
                            if l>0:
                                lane_probabilities[l]=lane_probabilities[l-1]+num_stopline_i/total_stoplines
                                #lane_probabilities[l]=lane_probabilities[l-1]+1/len(candidate_lanes)
                            else:
                                lane_probabilities[l]=num_stopline_i/total_stoplines
                                #lane_probabilities[l]=1/len(candidate_lanes)
                         
                        rand=np.random.uniform(0,1,1)[0]   
                        for k,candidate_lane in enumerate(candidate_lanes): 
                             if rand <= lane_probabilities[k]:
                                 lane_index=i=candidate_lane[0]
                                 break
                        
                            

                    if len(candidate_lanes)>0:
                        detected_veh_list[0].location=self.outgoing_lanes[lane_index].length
                        min_veh_num=self.outgoing_lanes[lane_index].num_veh
                        self.outgoing_lanes[lane_index].veh_list[min_veh_num]=detected_veh_list[0]
                        num_total_detected_veh-=1
                        if detected_veh_list[0].intering_time<=self.sim_duration:
                            num_detected_veh_in_time-=1
                        detected_veh_list=shift(detected_veh_list,-1)
                        self.outgoing_lanes[lane_index].num_veh+=1
                        self.outgoing_lanes[lane_index].last_veh_location=self.outgoing_lanes[lane_index].length
                        if self.outgoing_lanes[lane_index].num_veh==self.outgoing_lanes[lane_index].storage:
                            self.outgoing_lanes[lane_index].is_full=True
                        else:
                            self.outgoing_lanes[lane_index].is_full=False
                        
                        
                    if detected_veh_list[0]==None or min_veh_num_dir==999:
                        break
            return detected_veh_list,num_detected_veh_in_time,num_total_detected_veh

class Junction(Node):
    def __init__(self, N_coord, E_coord):
        Node.__init__(self,N_coord,E_coord)
        self.type='J'
        self.visiting_time=-1
        self.incoming_lanes=[]
        self.outgoing_lanes=[]
        
    def addOutgoingLane(self,lane):
        return self.outgoing_lanes.append(lane)
    
    def addIncomingLane(self,lane):
        return self.incoming_lanes.append(lane)


    def numVehicleInDirection(self,element,direction):
        
        # if element.type=='S':
        #     return 0
        # elif element.type=='L':
        #     if (direction=='L' and element.left==True) or (direction=='R' and element.right==True) or (direction=='T' and element.through==True):
        #         num_veh_n=self.numVehicleInDirection(element.end_node,direction)
        #         num_veh_n+=element.num_veh
        #     else:
        #         num_veh_n=999
        #     return num_veh_n
        # elif element.type=='J':
        #     num_veh_n=999
        #     for lane in element.outgoing_lanes:
        #         if (direction=='L' and lane.left==True) or (direction=='R' and lane.right==True) or (direction=='T' and lane.through==True):
        #             num_veh_i=self.numVehicleInDirection(lane,direction)
        #             if num_veh_i<num_veh_n and lane.is_full==False:
        #                 num_veh_n=num_veh_i
        #     return num_veh_n
        
        
        ################################################
        if element.type=='S':
            return 0,1
        elif element.type=='L':
            if (direction=='L' and element.left==True) or (direction=='R' and element.right==True) or (direction=='T' and element.through==True):
                num_veh_n,num_stopline=self.numVehicleInDirection(element.end_node,direction)
                num_veh_n+=element.num_veh
            else:
                num_veh_n=999
                num_stopline=0
            return num_veh_n,num_stopline
        elif element.type=='J':
            num_veh_n=999
            num_stopline=0
            for lane in element.outgoing_lanes:
                if (direction=='L' and lane.left==True) or (direction=='R' and lane.right==True) or (direction=='T' and lane.through==True):
                    num_veh_i,num_stopline_i=self.numVehicleInDirection(lane,direction)
                    num_stopline+=num_stopline_i
                    if num_veh_i<num_veh_n and lane.is_full==False:
                        num_veh_n=num_veh_i
            return num_veh_n,num_stopline
 
        
    def transferVeh(self,t):
        lane_in=self.incoming_lanes[0]
        if lane_in.veh_list[0]!=None:
            if (lane_in.veh_list[0].location-lane_in.speed*lane_in.time_step)<=0 and (t-lane_in.last_exit_time)>=lane_in.exit_servce_time:
                min_veh_num_dir=999
                candidate_lanes=[]
                total_stoplines=0                
                for i,lane_out in enumerate(self.outgoing_lanes):
  
                    #print(self.numVehicleInDirection(lane,'T'))
                    if lane_in.veh_list[0].direction=='L':
                        num_veh_at_dir,num_stopline_at_dir=self.numVehicleInDirection(lane_out,'L')
                    
                    if lane_in.veh_list[0].direction=='T':
                        num_veh_at_dir,num_stopline_at_dir=self.numVehicleInDirection(lane_out,'T')
                    
                    if lane_in.veh_list[0].direction=='R':
                        num_veh_at_dir,num_stopline_at_dir=self.numVehicleInDirection(lane_out,'R')
                        
                        
                    
                        
                    
                    if lane_in.veh_list[0].direction=='L' and lane_out.left==True and num_veh_at_dir<=min_veh_num_dir and lane_out.is_full==False and lane_out.last_veh_location<=lane_out.length-lane_out.headway:
                        candidate_lanes.append([i,num_stopline_at_dir])
                        total_stoplines+=num_stopline_at_dir
                        min_veh_num_dir=num_veh_at_dir
                    elif lane_in.veh_list[0].direction=='T' and lane_out.through==True and num_veh_at_dir<=min_veh_num_dir and lane_out.is_full==False and lane_out.last_veh_location<=lane_out.length-lane_out.headway:
                        candidate_lanes.append([i,num_stopline_at_dir])
                        total_stoplines+=num_stopline_at_dir
                        min_veh_num_dir=num_veh_at_dir
                    elif lane_in.veh_list[0].direction=='R' and lane_out.right==True and num_veh_at_dir<=min_veh_num_dir and lane_out.is_full==False and lane_out.last_veh_location<=lane_out.length-lane_out.headway:
                        candidate_lanes.append([i,num_stopline_at_dir])
                        total_stoplines+=num_stopline_at_dir
                        min_veh_num_dir=num_veh_at_dir


                    if len(candidate_lanes)>0:
                        lane_probabilities=np.zeros(len(candidate_lanes))
                        for l,candidate_lane in enumerate(candidate_lanes):
                            num_stopline_i=candidate_lane[1]
                            if l>0:
                                lane_probabilities[l]=lane_probabilities[l-1]+num_stopline_i/total_stoplines
                                #lane_probabilities[l]=lane_probabilities[l-1]+1/len(candidate_lanes)
                            else:
                                lane_probabilities[l]=num_stopline_i/total_stoplines
                                #lane_probabilities[l]=1/len(candidate_lanes)
                         
                        rand=np.random.uniform(0,1,1)[0]   
                        for k,candidate_lane in enumerate(candidate_lanes): 
                             if rand <= lane_probabilities[k]:
                                 lane_index=i=candidate_lane[0]
                                 break





                    
                    # if lane_in.veh_list[0].direction=='L' and lane_out.left==True and self.numVehicleInDirection(lane_out,'L')<min_veh_num and lane_out.is_full==False\
                    #     and (lane_out.last_veh_location+lane_out.headway)<=lane_out.length :
                    #     min_veh_num=lane_out.num_veh
                    #     lane_index=i
                    
                    # if lane_in.veh_list[0].direction=='T' and lane_out.through==True and self.numVehicleInDirection(lane_out,'T')<min_veh_num and lane_out.is_full==False\
                    #     and (lane_out.last_veh_location+lane_out.headway)<=lane_out.length :
                    #     min_veh_num=lane_out.num_veh
                    #     lane_index=i
                    
                    # if lane_in.veh_list[0].direction=='R' and lane_out.right==True and self.numVehicleInDirection(lane_out,'R')<min_veh_num and lane_out.is_full==False\
                    #     and (lane_out.last_veh_location+lane_out.headway)<=lane_out.length :
                    #     min_veh_num=lane_out.num_veh
                    #     lane_index=i
                        
                    
                    
                    
                    
                    # if lane_in.veh_list[0].direction=='L' and lane_out.left==True and lane_out.num_veh<min_veh_num and lane_out.is_full==False\
                    #     and (lane_out.last_veh_location+lane_out.headway)<=lane_out.length :
                    #     min_veh_num=lane_out.num_veh
                    #     lane_index=i
                    
                    # if lane_in.veh_list[0].direction=='T' and lane_out.through==True and lane_out.num_veh<min_veh_num and lane_out.is_full==False\
                    #     and (lane_out.last_veh_location+lane_out.headway)<=lane_out.length :
                    #     min_veh_num=lane_out.num_veh
                    #     lane_index=i
                    
                    # if lane_in.veh_list[0].direction=='R' and lane_out.right==True and lane_out.num_veh<min_veh_num and lane_out.is_full==False\
                    #     and (lane_out.last_veh_location+lane_out.headway)<=lane_out.length :
                    #     min_veh_num=lane_out.num_veh
                    #     lane_index=i
 
                if len(candidate_lanes)>0:
                    vehicle=(lane_in.veh_list[0])
                    if vehicle.stopped==True:
                      lane_in.num_queued_veh-=1
                    lane_in.shift(-1)
                    lane_in.num_veh-=1
                    lane_in.last_exit_time=t
                    lane_in.is_full=False

                    vehicle.location=self.outgoing_lanes[lane_index].length-(lane_in.speed*lane_in.time_step-vehicle.location)
                    vehicle.stopped=False
                    min_veh_num=self.outgoing_lanes[lane_index].num_veh
                    self.outgoing_lanes[lane_index].veh_list[min_veh_num]=vehicle
                    self.outgoing_lanes[lane_index].num_veh+=1
                    self.outgoing_lanes[lane_index].last_veh_location=self.outgoing_lanes[lane_index].length
                    if self.outgoing_lanes[lane_index].num_veh==self.outgoing_lanes[lane_index].storage:
                        self.outgoing_lanes[lane_index].is_full=True

class Vehicle(object):
    def __init__(self,intering_time,expected_exit_time,direction,length=5):
        self.intering_time=intering_time
        self.direction=direction
        self.length=length
        self.expected_exit_time=expected_exit_time
        self.location=None
        self.actual_exit_time=None
        self.start_moving_time=None
        self.stopped=False
        self.current_link=None
        self.total_dist=0
        

class OrginPed(Node):
    def __init__(self, N_coord, E_coord, ped_flow, sim_duration):
        Node.__init__(self,N_coord,E_coord)
        self.type='OP'
        self.visiting_time=-1
        self.outgoing_crosswalk=None
        self.generated_pedestrians=np.append(np.random.poisson(ped_flow/3600,sim_duration),np.random.poisson(ped_flow/7200,sim_duration))
    
    def addOutgoingCrosswalk(self,crosswalk):
        self.outgoing_crosswalk=crosswalk
        
    def insertPed2Crosswalk(self,t):
        if self.generated_pedestrians[t]>=1:
            self.outgoing_crosswalk.num_arrived_ped+=self.generated_pedestrians[t]
    
class Crosswalk(object):
    def __init__(self,start_node,end_node,signal_indication=0):
        self.type='CW'
        self.start_node=start_node
        self.end_node=end_node
        self.ped_speed=1.2
        self.num_arrived_ped=0
        self.total_delay=0
        self.signal_indication=signal_indication
        self.length=np.sqrt(pow(self.start_node.E-self.end_node.E,2)+pow(self.start_node.N-self.end_node.N,2))
    
    def updateCrosswalk(self,t):
        if self.signal_indication==1 and self.num_arrived_ped>0:
            crossing_time=int(np.ceil(self.length/self.ped_speed)+t)
            #print(crossing_time)
            if crossing_time<len(self.end_node.arrived_pedestrian):    
                self.end_node.arrived_pedestrian[crossing_time]+=self.num_arrived_ped
            self.num_arrived_ped=0
        self.total_delay+=self.num_arrived_ped
        
    def updateSignalIndication(self,signal_indication):
        self.signal_indication=signal_indication
        
class Island(Node):
    def __init__(self, N_coord, E_coord,sim_duration):
        Node.__init__(self,N_coord,E_coord)
        self.type='I'
        self.arrived_pedestrian=np.zeros(2*sim_duration)
        self.outgoing_crosswalk=None
        self.incoming_crosswalk=None
        
    def addOutgoingCrosswalk(self,crosswalk):
        self.outgoing_crosswalk=crosswalk
        
    def addIncomingCrosswalk(self,crosswalk):
        self.incoming_crosswalk=crosswalk
        
    def transferPed(self,t):
        if self.arrived_pedestrian[t]>=1:
            self.outgoing_crosswalk.num_arrived_ped+=self.arrived_pedestrian[t]
            
class DestinationPed(Node):
    def __init__(self, N_coord, E_coord,sim_duration):
        Node.__init__(self,N_coord,E_coord)
        self.type='DP'
        self.arrived_pedestrian=np.zeros(2*sim_duration)
        self.incoming_crosswalk=None
        self.num_dischaeged_ped=0 
        
    def releasePed(self,t):
        if self.arrived_pedestrian[t]>=1:
            self.num_dischaeged_ped+=self.arrived_pedestrian[t]  
            
    def addIncomingCrosswalk(self,crosswalk):
        self.incoming_crosswalk=crosswalk
    
def updateDemandDetectorState(t, demandDetector, lane1, lane2=None, lane3=None, lane4=None, lane5=None):
        if demandDetector !=None:
            if lane1 != None:
                if lane1.veh_list[0] !=None:
                    if lane1.veh_list[0].location <=demandDetector.length and demandDetector.active==False:
                        demandDetector.active=True
                        demandDetector.last_activation_start=t
                        return 0
                    elif lane1.veh_list[0].location <=demandDetector.length:
                        demandDetector.active=True
                        return 0
            
            if lane2 != None:
                if lane2.veh_list[0] !=None:
                    if lane2.veh_list[0].location <=demandDetector.length and demandDetector.active==False:
                        demandDetector.active=True
                        demandDetector.last_activation_start=t
                        return 0
                    elif lane2.veh_list[0].location <=demandDetector.length:
                        demandDetector.active=True
                        return 0
                    
            if lane3 != None:
                if lane3.veh_list[0] !=None:
                    if lane3.veh_list[0].location <=demandDetector.length and demandDetector.active==False:
                        demandDetector.active=True
                        demandDetector.last_activation_start=t
                        return 0
                    elif lane3.veh_list[0].location <=demandDetector.length:
                        demandDetector.active=True
                        return 0
                    
            if lane4 != None:
                if lane4.veh_list[0] !=None:
                    if lane4.veh_list[0].location <=demandDetector.length and demandDetector.active==False:
                        demandDetector.active=True
                        demandDetector.last_activation_start=t
                        return 0
                    elif lane4.veh_list[0].location <=demandDetector.length:
                        demandDetector.active=True
                        return 0
                    
            if lane5 != None:
                if lane5.veh_list[0] !=None:
                    if lane5.veh_list[0].location <=demandDetector.length and demandDetector.active==False:
                        demandDetector.active=True
                        demandDetector.last_activation_start=t
                        return 0
                    elif lane5.veh_list[0].location <=demandDetector.length:
                        demandDetector.active=True
                        return 0
                    
            demandDetector.active=False
            demandDetector.last_activation_start=None
                    
def updateExtensionDetectorState(extensionDetector, lane1, lane2=None, lane3=None, lane4=None, lane5=None):
    if extensionDetector !=None:
         ######################for check detelte after###########################
        # if lane1 !=None:
        #     for i in range(lane1.num_veh):
        #         if lane1.veh_list[i].location-lane1.speed*lane1.time_step+lane1.veh_list[i].length < extensionDetector.distance_from_stl and \
        #             lane1.veh_list[i].location>extensionDetector.distance_from_stl+extensionDetector.length:
        #                 print('wtf')
        # if lane2 !=None:
        #     for i in range(lane2.num_veh):
        #         if lane2.veh_list[i].location-lane2.speed*lane2.time_step+lane2.veh_list[i].length < extensionDetector.distance_from_stl and \
        #             lane2.veh_list[i].location>extensionDetector.distance_from_stl+extensionDetector.length:
        #                 print('wtf')
                        
        # if lane3 !=None:
        #     for i in range(lane3.num_veh):
        #         if lane3.veh_list[i].location-lane3.speed*lane3.time_step+lane3.veh_list[i].length < extensionDetector.distance_from_stl and \
        #             lane3.veh_list[i].location>extensionDetector.distance_from_stl+extensionDetector.length:
        #                 print('wtf')

            
            
            
            
            
            
            
        ######################stop check###########################
        
        
        
        
        if extensionDetector.distance_from_stl+extensionDetector.length>lane1.length:
            extensionDetector.distance_from_stl=lane1.length-extensionDetector.length
        #extensionDetector.extension_time=np.max([0,extensionDetector.extension_time-lane1.time_step])
        

        extensionDetector.active=False
        if lane1 !=None:# Unnecessary question
            for i in range(lane1.num_veh):
                if lane1.time_step*lane1.speed<=extensionDetector.length+lane1.veh_list[i].length:
                    if lane1.veh_list[i].location<=extensionDetector.distance_from_stl+extensionDetector.length and \
                        lane1.veh_list[i].location>=extensionDetector.distance_from_stl-lane1.veh_list[i].length:
                        extensionDetector.extension_time=extensionDetector.extention_unit
                        extensionDetector.active=True
                        return 0
                else:
                     if lane1.veh_list[i].location <= extensionDetector.distance_from_stl+extensionDetector.length and \
                        lane1.veh_list[i].location+lane1.time_step*lane1.speed >= extensionDetector.distance_from_stl+extensionDetector.length:
                        extensionDetector.extension_time=extensionDetector.extention_unit
                        extensionDetector.active=True
                        return 0
                
        if lane2 !=None:
            for i in range(lane2.num_veh):
                if lane2.time_step*lane2.speed<=extensionDetector.length+lane2.veh_list[i].length:
                    if lane2.veh_list[i].location<=extensionDetector.distance_from_stl+extensionDetector.length and \
                        lane2.veh_list[i].location>=extensionDetector.distance_from_stl-lane2.veh_list[i].length:
                        extensionDetector.extension_time=extensionDetector.extention_unit
                        extensionDetector.active=True
                        return 0
                else:
                    if lane2.veh_list[i].location <= extensionDetector.distance_from_stl+extensionDetector.length and \
                        lane2.veh_list[i].location+lane2.time_step*lane2.speed >= extensionDetector.distance_from_stl + extensionDetector.length :
                        extensionDetector.extension_time=extensionDetector.extention_unit
                        extensionDetector.active=True
                        return 0
                
        if lane3 !=None:
            extensionDetector.extension_time=extensionDetector.extention_unit
            for i in range(lane3.num_veh):
                if lane3.time_step*lane3.speed<=extensionDetector.length+lane3.veh_list[i].length:
                    if lane3.veh_list[i].location<=extensionDetector.distance_from_stl+extensionDetector.length and \
                        lane3.veh_list[i].location>=extensionDetector.distance_from_stl-lane3.veh_list[i].length:
                        extensionDetector.extension_time=extensionDetector.extention_unit
                        extensionDetector.active=True
                        return 0
                else:
                    if lane3.veh_list[i].location <= extensionDetector.distance_from_stl+extensionDetector.length and \
                        lane3.veh_list[i].location+lane3.time_step*lane3.speed >= extensionDetector.distance_from_stl + extensionDetector.length :
                        extensionDetector.extension_time=extensionDetector.extention_unit
                        extensionDetector.active=True
                        return 0
                
        if lane4 !=None:
            for i in range(lane4.num_veh):
                if lane4.time_step*lane4.speed<=extensionDetector.length+lane4.veh_list[i].length:
                    if lane4.veh_list[i].location<=extensionDetector.distance_from_stl+extensionDetector.length and \
                        lane4.veh_list[i].location>=extensionDetector.distance_from_stl-lane4.veh_list[i].length:
                        extensionDetector.extension_time=extensionDetector.extention_unit
                        extensionDetector.active=True
                        return 0
                else:
                    if lane4.veh_list[i].location <= extensionDetector.distance_from_stl+extensionDetector.length and \
                        lane4.veh_list[i].location+lane4.time_step*lane4.speed >= extensionDetector.distance_from_stl + extensionDetector.length :
                        extensionDetector.extension_time=extensionDetector.extention_unit
                        extensionDetector.active=True
                        return 0
                
        if lane5 !=None:
            for i in range(lane5.num_veh):
                if lane5.time_step*lane5.speed<=extensionDetector.length+lane5.veh_list[i].length:
                    if lane5.veh_list[i].location<=extensionDetector.distance_from_stl+extensionDetector.length and \
                        lane5.veh_list[i].location>=extensionDetector.distance_from_stl-lane5.veh_list[i].length:
                        extensionDetector.extension_time=extensionDetector.extention_unit
                        extensionDetector.active=True
                        return 0
                else:
                    if lane5.veh_list[i].location <= extensionDetector.distance_from_stl+extensionDetector.length and \
                        lane5.veh_list[i].location+lane5.time_step*lane5.speed >= extensionDetector.distance_from_stl + extensionDetector.length :
                        extensionDetector.extension_time=extensionDetector.extention_unit
                        extensionDetector.active=True
                        return 0
                    

        # if lane1 !=None:# Unnecessary question
        #     for i in range(lane1.num_veh):
        #         if lane1.veh_list[i].location<=extensionDetector.distance_from_stl+extensionDetector.length and \
        #             lane1.veh_list[i].location>=extensionDetector.distance_from_stl-lane1.veh_list[i].length:
        #             extensionDetector.extension_time=extensionDetector.extention_unit
        #             extensionDetector.active=True
        #             return 0
                
        # if lane2 !=None:
        #     for i in range(lane2.num_veh):
        #         if lane2.veh_list[i].location<=extensionDetector.distance_from_stl+extensionDetector.length and \
        #             lane2.veh_list[i].location>=extensionDetector.distance_from_stl-lane2.veh_list[i].length:
        #             extensionDetector.extension_time=extensionDetector.extention_unit
        #             extensionDetector.active=True
        #             return 0
                
        # if lane3 !=None:
        #     for i in range(lane3.num_veh):
        #         if lane3.veh_list[i].location<=extensionDetector.distance_from_stl+extensionDetector.length and \
        #             lane3.veh_list[i].location>=extensionDetector.distance_from_stl-lane3.veh_list[i].length:
        #             extensionDetector.extension_time=extensionDetector.extention_unit
        #             extensionDetector.active=True
        #             return 0
                
        # if lane4 !=None:
        #     for i in range(lane4.num_veh):
        #         if lane4.veh_list[i].location<=extensionDetector.distance_from_stl+extensionDetector.length and \
        #             lane4.veh_list[i].location>=extensionDetector.distance_from_stl-lane4.veh_list[i].length:
        #             extensionDetector.extension_time=extensionDetector.extention_unit
        #             extensionDetector.active=True
        #             return 0
                
        # if lane5 !=None:
        #     for i in range(lane5.num_veh):
        #         if lane5.veh_list[i].location<=extensionDetector.distance_from_stl+extensionDetector.length and \
        #             lane5.veh_list[i].location>=extensionDetector.distance_from_stl-lane5.veh_list[i].length:
        #             extensionDetector.extension_time=extensionDetector.extention_unit
        #             extensionDetector.active=True
        #             return 0


def shift(veh_list, n):
   e = np.empty_like(veh_list)
   if n >= 0:
       e[:n] = None
       e[n:] = veh_list[:-n]
   else:
       e[n:] = None
       e[:n] = veh_list[-n:]
   veh_list=e
   return veh_list   
                    
def updatePushbuttonState(t, pushButton,crosswalk):
    if pushButton !=None:
        if pushButton.active==False and crosswalk.num_arrived_ped>0:
            pushButton.active=True
            pushButton.last_activation_start=t
        
        elif crosswalk.num_arrived_ped>0:
            pushButton.active=True
        else:
            pushButton.active=False
            pushButton.last_activation_start=None
            
            
def totalVehcleDelay(*argv):
    total_veh_delay=0
    for arg in argv:
        total_veh_delay+=arg.total_delay
    return total_veh_delay

def totalVehcleTravelTime(*argv):
    total_veh_travel_time=0
    for arg in argv:
        total_veh_travel_time+=arg.total_travel_time
    return total_veh_travel_time

def totalPedDelay(*argv):
    total_ped_delay=0
    for crosswalk in argv:
        total_ped_delay+=crosswalk.total_delay
    return total_ped_delay

def totalPedNumber(pedOriginList,t):
    total_ped_number=0
    for origin in pedOriginList:
        total_ped_number+=np.sum(origin.generated_pedestrians[:t])
    return total_ped_number

def totalIneringVeh(*argv):# intering in simulation duration
    total_veh_num=0
    for arg in argv:
      total_veh_num+=np.sum(arg.generated_vehicles_L[:arg.sim_duration])
      total_veh_num+=np.sum(arg.generated_vehicles_T[:arg.sim_duration])
      total_veh_num+=np.sum(arg.generated_vehicles_R[:arg.sim_duration])
    return total_veh_num
      
def totalExitingVeh(*argv):# number of exit veh (that intered in simulation duration)
    total_veh_num=0
    for arg in argv:
      #total_veh_num+=np.sum(arg.num_dischaeged_veh)
      total_veh_num+=np.sum(arg.num_dischaeged_veh_in_time)
    return total_veh_num

        
def releaseAllVehCheck(*argv):
     for arg in argv:
         if arg.is_released_all_veh==False:
             return False
       
     return True
        


    
        
        
        
        
        
        
        
