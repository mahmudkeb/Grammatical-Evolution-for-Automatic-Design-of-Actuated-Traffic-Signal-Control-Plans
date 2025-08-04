# -*- coding: utf-8 -*-
"""
Created on Thu Aug 12 16:57:54 2021

@author: smahmudk
"""

# from signalPlan.generateSignalPlan import SignalPlan as sp
import numpy as np


class Controller(object):
    def __init__(self, id, signal_plan, sim_duration):
        self.id=id
        self.signal_plan=signal_plan
        self.sim_duration=sim_duration
        self.num_movements=len(signal_plan.movements)
        self.num_crosswalks=len(signal_plan.crosswalks)
        self.signal_indications=np.zeros((self.num_movements+self.num_crosswalks,sim_duration))
        self.active_node=signal_plan.deepCopyLogic(signal_plan.logic)
        self.cycle_length=signal_plan.cycle_length
        self.BrtLane_list=[]
        self.PC_NONE=999
        
    def appendBrtApproach(self,BrtLane):
        self.BrtLane_list.append(BrtLane)

    def ArrivalTime (self):
        if len(self.BrtLane_list)==1:
            return  self.BrtLane_list[0].min_duration_to_stl
        elif len(self.BrtLane_list)==2:
            return  min(self.BrtLane_list[0].min_duration_to_stl, self.BrtLane_list[1].min_duration_to_stl)
        else:
            return self.PC_NONE

    def MoveArrivalTime (self,BrtLane):
        return BrtLane.min_duration_to_stl
  
    def NormMoveAT(self,BrtLane):
        if len(self.BrtLane_list)==1:
            return BrtLane.min_duration_to_stl
        elif len(self.BrtLane_list)==2:
            if BrtLane.id==self.BrtLane_list[0].id:
                if (BrtLane.memBRT==False or self.BrtLane_list[1].num_BRTs==0) and (self.ArrivalTime()==BrtLane.min_duration_to_stl):
                    return BrtLane.min_duration_to_stl
                else:
                    return self.PC_NONE
            if BrtLane.id==self.BrtLane_list[1].id:
                if (BrtLane.memBRT==False or self.BrtLane_list[0].num_BRTs==0) and (self.ArrivalTime()==BrtLane.min_duration_to_stl):
                    return BrtLane.min_duration_to_stl
                else:
                    return self.PC_NONE
    
    def NormAT(self):
        if len(self.BrtLane_list)==1:
            return self.NormMoveAT(self.BrtLane_list[0])
        elif len(self.BrtLane_list)==2:
            return min(self.NormMoveAT(self.BrtLane_list[0]),self.NormMoveAT(self.BrtLane_list[1]))
        else:
            return self.PC_NONE
    
    def dxArrivalTime(self,BrtLane,detector_name):
        if detector_name=='Close_detector' and BrtLane.BRT_list[0] !=None:
            return BrtLane.BRT_list[0].duration_to_close_detector
        
        if detector_name=='Stl' and BrtLane.BRT_list[0] !=None:
            return BrtLane.BRT_list[0].duration_to_stl
        elif detector_name !='Stl' and  detector_name !='Close_detector':
            return False
        else:
            return self.PC_NONE

    def IsgMoveSecond(self, interstage_ij,movement_id): # movement id starts from 1 not 0 (which means the name)
        if np.size(interstage_ij,1) !=0  and movement_id<np.size(interstage_ij,0):
            if np.sum(interstage_ij[movement_id-1][:]) == np.size(interstage_ij,1):
                return np.size(interstage_ij,1)
            elif np.sum(interstage_ij[movement_id-1][:]) == 0:
                return 0
            else:
                time_point=0
                while time_point<np.size(interstage_ij,1)-1:
                    if interstage_ij[movement_id-1][time_point] !=interstage_ij[movement_id-1][time_point+1]:
                        return time_point+1
                    time_point+=1       
        else:
            return False

    def IsgDuration(self,interstage_ij):
        return np.size(interstage_ij,1)
    
    def Time(self, TimeString): #TimeString=[ph1,ph2,'max'/'min',ph3,'max'/'min',ph4....]
        # example: vtv=[ph1,ph2,'max',ph3,'min',ph4]
        # time=controllerA.Time(vtv)
        args=TimeString
        time=0
        if len(args)%2 !=0:
            return False
        i=0
        while i<len(args):
            if i==0:
                time+=self.IsgDuration(self.signal_plan.interstages[args[0].id][args[1].id])
                i+=2
            else:
                if args[i]=='max':
                    time+=args[i-1].max_duration
                    time+=self.IsgDuration(self.signal_plan.interstages[args[i-1].id][args[i+1].id])
                    i+=2
                    
                elif args[i]=='min':
                    time+=args[i-1].min_duration
                    time+=self.IsgDuration(self.signal_plan.interstages[args[i-1].id][args[i+1].id])
                    i+=2
                else:
                    return False
        return time
    
    
    def TimeJ(self, TimeStringJ): #TimeStringJ=[ph1,ph2,'max'/'min',ph3,'max'/'min',ph4....,movement_id(מופע)]
        argsj=TimeStringJ
        movement_id=argsj[-1]
        args=argsj[:-1]
        time=self.Time(args)-self.IsgDuration(self.signal_plan.interstages[args[-3].id][args[-1].id])+self.IsgMoveSecond(self.signal_plan.interstages[args[-3].id][args[-1].id],movement_id)
        return time


    def NormCumCycleGT (self,E_detector, CumulGreenCycles,t):
        movement_id=E_detector.movement_index  # movement_id is the position of the related movement in the green vector
        if CumulGreenCycles==0:
            return False
        # condition 1 according to the loxicon
        if (CumulGreenCycles-1)*self.signal_plan.cycle_length > t:
            return 1000
        
        # condition 2 according to the loxicon
        # return 1000
        
        # condition 3 according to the loxicon
        # return 1000
        
        # condition 4 according to the loxicon
        cycle_time=int(t)%(self.signal_plan.cycle_length)+1
        for i in range (CumulGreenCycles-1):
            if i==0:
                uper_time=t
                lower_time=t-cycle_time
            else:
                uper_time=lower_time
                lower_time=lower_time-self.signal_plan.cycle_length
            if np.sum(self.signal_indications[movement_id][lower_time:uper_time])==0:
                return 1000
        
        # calc the cumulative green time
        uper_time=t
        lower_time=t-cycle_time-((CumulGreenCycles-1)*self.signal_plan.cycle_length)
        CumulGreenDuration_i=np.sum(self.signal_indications[movement_id][lower_time:uper_time])
        
        return CumulGreenDuration_i
        


    def RedTimePhase(self, detector,t):
        
        if detector.type=='Dd': 
            movement_id=detector.movement_index # movement_id is the position of the related movement in the green vector
        elif detector.type=='Pb':
            movement_id=detector.crosswalk_index # movement_id is the position of the related crosswalk in the green vector
        
        
        time_point=t
        if detector.active==True and self.signal_indications[movement_id][time_point]==0:
            red_time=0
            while (time_point>=0 and self.signal_indications[movement_id][time_point]==0 and time_point>=detector.last_activation_start):
                 red_time+=1
                 time_point-=1
            
            return red_time
        else:
            return self.PC_NONE
        
    def RedTimePhaseN(self, detector,t):
        if detector.type=='Dd': 
            movement_id=detector.movement_index # movement_id is the position of the related movement in the green vector
        elif detector.type=='Pb':
            movement_id=detector.crosswalk_index # movement_id is the position of the related crosswalk in the green vector

        time_point=t
        if detector.active==True and self.signal_indications[movement_id][time_point]==0:
            red_time=0
            while (time_point>=0 and self.signal_indications[movement_id][time_point]==0 and time_point>=detector.last_activation_start):
                 red_time+=1
                 time_point-=1
            
            return red_time
        else:
            return -1
        
    def CycleTimeOK(self, CycleSecond,TimeString, TimeAdd):
        
        if CycleSecond+ self.Time(TimeString) +TimeAdd < self.signal_plan.cycle_length:
            return True
        else:
            return False
            
    def anyBrtCloserThan(self,TimeStringJ, TimeAdd):
        if len(self.BrtLane_list)==2:
            if (self.NormMoveAT(self.BrtLane_list[0])<=(self.TimeJ(TimeStringJ)+TimeAdd)) or (self.NormMoveAT(self.BrtLane_list[1])<=(self.TimeJ(TimeStringJ)+TimeAdd)):
                return True
            else:
                return False
        elif len(self.BrtLane_list)==1:
            if (self.NormMoveAT(self.BrtLane_list[0])<=(self.TimeJ(TimeStringJ)+TimeAdd)):
                return True
            else:
                return False
        else:
            return None
        
    def allBrtFarThan(self,TimeStringJ, TimeAdd):
        if len(self.BrtLane_list)==2:
            if (self.NormMoveAT(self.BrtLane_list[0])>(self.TimeJ(TimeStringJ)+TimeAdd)) and (self.NormMoveAT(self.BrtLane_list[1])>(self.TimeJ(TimeStringJ)+TimeAdd)):
                return True
            else:
                return False
        elif len(self.BrtLane_list)==1:
            if (self.NormMoveAT(self.BrtLane_list[0])>(self.TimeJ(TimeStringJ)+TimeAdd)):
                return True
            else:
                return False
        else:
            return None
        
    def allBrtCloserThan(self,TimeStringJ, TimeAdd):
        if len(self.BrtLane_list)==2:
            if ((self.NormMoveAT(self.BrtLane_list[0])<=(self.TimeJ(TimeStringJ)+TimeAdd)) or (self.NormMoveAT(self.BrtLane_list[0])==self.PC_NONE))\
                and ((self.NormMoveAT(self.BrtLane_list[1])<=(self.TimeJ(TimeStringJ)+TimeAdd)) or (self.NormMoveAT(self.BrtLane_list[1])==self.PC_NONE)):
                return True
            else:
                return False
        elif len(self.BrtLane_list)==1:
            if (self.NormMoveAT(self.BrtLane_list[0])<=(self.TimeJ(TimeStringJ)+TimeAdd)) or (self.NormMoveAT(self.BrtLane_list[0])==self.PC_NONE):
                return True
            else:
                return False
        else:
            return None
        
    def closestBrtAtPoint(self,TimeStringJ, TimeAdd):
        if len(self.BrtLane_list)==2:
            if (self.NormMoveAT(self.BrtLane_list[0])==(self.TimeJ(TimeStringJ)+TimeAdd)) or (self.NormMoveAT(self.BrtLane_list[1])==(self.TimeJ(TimeStringJ)+TimeAdd)):
                return True
            else:
                return False
        elif len(self.BrtLane_list)==1:
            if self.NormMoveAT(self.BrtLane_list[0])==(self.TimeJ(TimeStringJ)+TimeAdd):
                return True
            else:
                return False
        else:
            return None
        
        
        
        
        
    
        
        
            
            
        
       
        
         
              
           
           
       

            
            
     
                    
                
            
       
            
            
        
            
        
                
                    
        
        
    
    
    
        
        
        
    
        
        
    