# -*- coding: utf-8 -*-
"""
Created on Sun Jun 21 16:02:29 2020

@author: smahmudk
"""
#import numpy as np
from graphviz import Digraph
import numpy as np
import copy
import math
        
class Node(object):
    def __init__(self, id=-1, data=None):
        self.id=id
        self.data=data
        self.parent=[]
        self.left=None
        self.right=None
        self.visited_for_drawing=False
        self.visited_to_update_times=False
        
class attributeName(object):
    def __init__(self, name):  
        self.name=name
        self.type='end'

class DemandDetector(object):
    def __init__(self, name, movement_index):
        self.name=name
        self.type='Dd'
        self.active=False
        self.movement_index=movement_index # the position of the related movement in the green vector
        self.length=3 # detector length 3m

class ExtensionDetector(object):
    def __init__(self, name, distance_from_stl, movement_index):
        self.name=name
        self.type='Ed'
        self.distance_from_stl = distance_from_stl
        self.active=False
        self.movement_index=movement_index
        #self.swap_gap=3
        self.extension_time=0
        self.extention_unit=3
        self.length=3 # detector length 3m
        
class PushButton(object):
    def __init__(self, name, crosswalk_index,side):
        self.name=name
        self.type='Pb'
        self.active=False
        self.crosswalk_index=crosswalk_index # the position of the related crosswalk in the green vector
        
        # the location of the crosswalk (start|end)
        self.side=side
        
class Phase(object):
    def __init__(self, name, phase_id, min_duration, duration_time, green_vector):
         self.name=name
         self.type='Ph'
         self.id=phase_id
         self.min_duration= min_duration
         self.extension_time_0=duration_time
         self.max_duration=None
         self.max_end_time=9999
         self.green_vector=green_vector
         self.demand_detectors=[]
         self.extension_detectors=[]
         self.pushbuttons_for_continues_crossing=[]
         # self.extension_time_1=None
         # self.extension_time_2=None
         # self.extension_time_3=None
         # if the phase has continue crossing crosswalks (True) else (False)
         self.continues_crossing_phase=False
         # equlas to the max crosswalk length (or two crosswalks in continues crossing) 
         #this used to update the min phase durantion
         self.max_crossing_distance=0
         # if the phase is regular phase then "overlap_phase=0" 
         # if the phase is not partial phase then (main phase) "overlap_phase=-1" 
         # if the phase is the first partial phase in the order, then "overlap_phase=1"
         # if the phase is the second partial phase in the order, then "overlap_phase=2"
         self.overlap_phase=0 
         self.time_duration=0
 
    def Add_demand_detector (self, demand_detector):
        self.demand_detectors.append(demand_detector)
        
    def Add_extension_Detector (self, extension_detector):
        self.extension_detectors.append(extension_detector)
    
    def Add_pushbutton (self, pushbutton):
        self.pushbuttons_for_continues_crossing.append(pushbutton)
        
class Crosswalk(object):
    def __init__(self, name, length, crosswalk_index, is_continues_crossing=False):
         self.name=name
         self.length=length 
         self.crosswalk_index=crosswalk_index # the position of the related crosswalk in the green vector
         self.is_served=False
         self.first_node_served_in=None
         self.is_continues_crossing=is_continues_crossing
         
        
class SignalPlan(object):
    def __init__(self, name):
        self.name=name
        self.max_cycle_length=None
        self.genome=None
        self.cycle_length=None
        self.vehicle_movements_name=[]
        self.crosswalks=[]
        self.basic_phases=[]
        self.interstages=[]
        self.fitness=None
        self.fixed_cycles=None
        self.is_use_overlap_method=False
        self.defult_phase_min_time=6#[sec]
        self.default_walking_speed=1.2 #[m/sec]
        self.graph = Digraph()
        # continues_crossing crosswalks
        self.continues_crossing=[]
        self.logic=None
        self.demand_detectors_list=None
        self.extension_detectors_list=None
        self.pushbutton_start_list=None
        self.pushbutton_end_list=None
        self.is_valid=True
        self.active_Node=None # used in running the control logic to save the last node used
        self.active_interstage=np.array([]) # used in running the control logic to save the active interstage
        self.interstage_duration=0 # used in running the control logic to save the active interstage running time
        self.last_phase_id=-1
        self.last_node_id=-1
        self.num_veh_movements=None
        self.num_ped_crosswalks=None
    
    def add_phase(self, phase):
        self.basic_phases.append(phase)

    def signal_plan_evaluation (self):
        self.fitness=999

    def build_signal_plan_by_phenotype(self,phenotype,interstages_list):
        
        #print (phenotype)
        signal_plan_in_string=phenotype.split('\n')
        
        
        # check if all phases have all parameters else the signal plan is invalid
        last_phase=signal_plan_in_string[-1]
        last_phase=last_phase[1:-1].split(',')
        if len(last_phase)<13:
            #print("\n sorry : invalid signal plan (phenotype) \n")
            self.is_valid=False
            #print (phenotype)
            return 0
        
        # identify the max cycle time
        self.max_cycle_length=int(signal_plan_in_string[0]) #int(signal_plan_in_string[0][13:17])
        
        # is fixed cycle strategy
        if int(signal_plan_in_string[1].strip()[-1])==1:
            self.fixed_cycles=True
        else:
            self.fixed_cycles=False
        
        # identify the movements name
        self.vehicle_movements_name=np.array(eval(signal_plan_in_string[2]))
        
        # initiate demand_detectors_list
        self.demand_detectors_list=[None]*len(np.array(eval(signal_plan_in_string[2])))
        
        # initiate extension_detectors_list
        self.extension_detectors_list=[None]*len(np.array(eval(signal_plan_in_string[2])))
        
        # interstages list got as an input
        self.interstages=interstages_list
        
        # identify the crosswalks and their length
        i=0
        while i<len(np.array(eval(signal_plan_in_string[3]))):
            crosswalks_list=eval(signal_plan_in_string[3])
            self.crosswalks.append(Crosswalk(crosswalks_list[i],crosswalks_list[i+1],len(self.vehicle_movements_name)+int(i/2)))
            i+=2
        
        self.pushbutton_start_list=[None]*len(self.crosswalks)
        self.pushbutton_end_list=[None]*len(self.crosswalks)

        # if to use the overlap method
        if int(signal_plan_in_string[4].strip()[-1])==1:
            self.is_use_overlap_method=True
        
        #  identify the crosswalks of the pedestrians' continues crossing
        if np.array(eval(signal_plan_in_string[5])).size !=0:
            continues_crossing_names=np.array(eval(signal_plan_in_string[5]))
            num_rows, num_cols = continues_crossing_names.shape
            for i in range(num_rows):
                for j, crosswlak in enumerate(self.crosswalks):
                    if continues_crossing_names[i][0]==crosswlak.name:
                        first_crosswlak=Crosswalk(str(crosswlak.name), crosswlak.length, len(self.vehicle_movements_name)+j, True)
                        self.crosswalks[j].is_continues_crossing=True
                    if continues_crossing_names[i][1]==crosswlak.name:
                        second_crosswlak=Crosswalk(str(crosswlak.name), crosswlak.length, len(self.vehicle_movements_name)+j, True)
                        self.crosswalks[j].is_continues_crossing=True
                self.continues_crossing.append([first_crosswlak,second_crosswlak])

        phases_srting_list=signal_plan_in_string[6:]
        
        # identify the phases in fixed cycle case
        if self.fixed_cycles:
            for index_ph,phase_i in enumerate(phases_srting_list):
            
                phase_i=phase_i.strip()
                phase_i=phase_i[1:-1].split(',')
                #print(phase_i)
                if self.basic_phases==[]:
                    phase_1_name="P_%s" %(phase_i[0])
                    phase_1_id=int(phase_i[1])
                    phase_1_min_duration=int(phase_i[2])
                    phase_1_extension_time_0=0
                    phase_1_green_vector=np.array(eval(phase_i[13].lstrip().replace(' ', ',')))
                    ph1=Phase(phase_1_name,phase_1_id,phase_1_min_duration,phase_1_extension_time_0,phase_1_green_vector)
                    self.add_phase(ph1)
                    
                    phase_2_name="P_eq%s" % (phase_i[0])
                    phase_2_id=int(phase_i[1])
                    phase_2_min_duration=0
                    phase_2_extension_time_0=int(phase_i[3])
                    phase_2_green_vector=phase_1_green_vector
                    ph=Phase(phase_2_name,phase_2_id,phase_2_min_duration,phase_2_extension_time_0,phase_2_green_vector)
                else:
                    phase_i_name="P_%s" %(phase_i[0])
                    phase_i_id=int(phase_i[1])
                    phase_i_min_duration=int(phase_i[2])
                    phase_i_extension_time_0=int(phase_i[3])
                    phase_i_green_vector=np.array(eval(phase_i[13].lstrip().replace(' ', ',')))
                    ph=Phase(phase_i_name,phase_i_id,phase_i_min_duration,phase_i_extension_time_0,phase_i_green_vector)
              
            
                # start index of demand_detectors in the phase block defined in the grammar file
                if index_ph>0:
                    j=4
                    for i in range(len(self.vehicle_movements_name)):
                        if ph.green_vector[i]==1: 
                            if (int(phase_i[j]))==1:
                                demand_detector_name="D_%d" % (self.vehicle_movements_name[i])
                                Di=DemandDetector(demand_detector_name,i)
                                ph.Add_demand_detector(Di)
                            j+=1
                        if j>6: # end index of demand detectors
                            break
                # start index of extension_detectors in the phase block defined in the grammar file
                j=7
                for i in range(len(self.vehicle_movements_name)):
                    if ph.green_vector[i]==1:
                        if (int(phase_i[j]))==1:
                            extension_detector_name="E_%d" % (self.vehicle_movements_name[i])
                            Ei=ExtensionDetector(extension_detector_name,int(phase_i[j+1]),i)
                            ph.Add_extension_Detector(Ei)
                        j+=2
                    if j>12: # end index of extension detectors
                        break
    

                self.add_phase(ph)
            ph=Phase(self.basic_phases[0].name,self.basic_phases[0].id,999,0,self.basic_phases[0].green_vector)
            self.add_phase(ph)

        # identify the phases in variable cycle case             
        if not self.fixed_cycles:
            
            for index_ph,phase_i in enumerate(phases_srting_list):
            
                phase_i=phase_i.strip()
                phase_i=phase_i[1:-1].split(',')
                phase_i_name= "P_%s" % (phase_i[0])
                phase_i_id=int(phase_i[1])
                phase_i_min_duration=int(phase_i[2])
                phase_i_extension_time_0=int(phase_i[3])
                phase_i_green_vector=np.array(eval(phase_i[13].lstrip().replace(' ', ',')))
                ph=Phase(phase_i_name,phase_i_id,phase_i_min_duration,phase_i_extension_time_0,phase_i_green_vector)
                
                # start index of demand_detectors in the phase block defined in the grammar file
                if index_ph>0:
                    j=4 
                    for i in range(len(self.vehicle_movements_name)):
                        if ph.green_vector[i]==1: 
                            if (int(phase_i[j]))==1:
                                demand_detector_name="D_%d" % (self.vehicle_movements_name[i])
                                Di=DemandDetector(demand_detector_name,i)
                                ph.Add_demand_detector(Di)
                            j+=1
                        if j>6: # end index of demand detectors
                            break
                
            
               
                # start index of extension_detectors in the phase block defined in the grammar file
                j=7
                for i in range(len(self.vehicle_movements_name)):
                    if ph.green_vector[i]==1:
                        if (int(phase_i[j]))==1:
                            extension_detector_name="E_%d" % (self.vehicle_movements_name[i])
                            Ei=ExtensionDetector(extension_detector_name,int(phase_i[j+1]),i)
                            ph.Add_extension_Detector(Ei)
                        j+=2
                    if j>12: # end index of extension detectors
                        break

                self.add_phase(ph)
        
        # update number of vehicle movements and crosswalks
        self.num_veh_movements=np.size(self.vehicle_movements_name)
        self.num_ped_crosswalks=np.size(self.crosswalks)

        # check if all movements are served by this plan
        green_vector_check=np.zeros(self.num_veh_movements+self.num_ped_crosswalks)
        for ph in  (self.basic_phases):
            green_vector_check+=ph.green_vector
            #print(green_vector_check)
        if 0 in green_vector_check:
            self.is_valid=False
        
        
        
        # delete the phases if it found more than one time
        phases_name=[]
        i=0
        if  self.fixed_cycles:
            for ph in (self.basic_phases[:-1]):
                if (ph.name in phases_name)==False:
                    phases_name.append(ph.name)
                    i+=1
                else:
                    self.basic_phases.pop(i)
        
        if not self.fixed_cycles:
            for ph in  (self.basic_phases):
                if (ph.name in phases_name)==False:
                    phases_name.append(ph.name)
                    i+=1
                else:
                    self.basic_phases.pop(i)
                    
        # ### temporary conddition (that phase 0 and 9 should be adjacents)
        # if self.is_valid==True:
        #     index=-1
        #     for i,ph in enumerate(self.basic_phases):
        #         if (ph.id==0 or ph.id==9) and index==-1:
        #             index=i
        #         if (ph.id==0 or ph.id==9) and index !=-1:
        #             temp_ph=copy.deepcopy(ph)
        #             self.basic_phases.remove(ph)
        #             self.basic_phases.insert(index+1,temp_ph)
 
        # identifying the overlap phases 
        if self.is_use_overlap_method:
            for i in range(len(self.basic_phases)):
               
                if len(self.basic_phases[i].extension_detectors)==2 and (i+2) < len(self.basic_phases):
                    if (self.basic_phases[i+1].green_vector[self.basic_phases[i].extension_detectors[0].movement_index]==1\
                        or self.basic_phases[i+2].green_vector[self.basic_phases[i].extension_detectors[0].movement_index]==1)\
                        and (self.basic_phases[i+1].green_vector[self.basic_phases[i].extension_detectors[1].movement_index]==1\
                        or self.basic_phases[i+2].green_vector[self.basic_phases[i].extension_detectors[1].movement_index]==1):
                            
                            if self.basic_phases[i+1].green_vector[self.basic_phases[i].extension_detectors[0].movement_index]==1:
                                self.basic_phases[i].overlap_phase=-1
                                self.basic_phases[i+1].overlap_phase=1
                                self.basic_phases[i+2].overlap_phase=2
                                
                            elif self.basic_phases[i+1].green_vector[self.basic_phases[i].extension_detectors[1].movement_index]==1:
                                extension_detector_0=self.basic_phases[i].extension_detectors[1]
                                self.basic_phases[i].extension_detectors[1]=self.basic_phases[i].extension_detectors[0]
                                self.basic_phases[i].extension_detectors[0]=extension_detector_0
                                self.basic_phases[i].overlap_phase=-1
                                self.basic_phases[i+1].overlap_phase=1
                                self.basic_phases[i+2].overlap_phase=2

        
        #  identify the phases that can serve the continues crossing
        if self.continues_crossing !=[]:
            # to prevent adding the same phase twice in case it serve the more than continues crossing case
            check_index=0
            for crosswlaks in self.continues_crossing:
                if self.fixed_cycles:
                    for i in range (1,len(self.basic_phases)-1):
                        if self.basic_phases[i].green_vector[crosswlaks[0].crosswalk_index]==1 and self.basic_phases[i].green_vector[crosswlaks[1].crosswalk_index]==1\
                            and self.basic_phases[i].overlap_phase <=0:
                            if i==1:
                                # crosswlaks[0].is_served=True
                                # crosswlaks[1].is_served=True
                                # used 0 insted 1 because the min duration of the main phase in fixed cycle design related to phase 0 
                                if self.basic_phases[0].max_crossing_distance<crosswlaks[0].length+crosswlaks[1].length:
                                    self.basic_phases[0].max_crossing_distance=crosswlaks[0].length+crosswlaks[1].length
                                break
                            else:
                                crosswlaks[0].is_served=True
                                crosswlaks[1].is_served=True
                                pushbutton_name_0="p_%s_s" % (crosswlaks[0].name)
                                pushbutton_name_1="p_%s_s" % (crosswlaks[1].name)
                                self.basic_phases[i].Add_pushbutton(PushButton(pushbutton_name_0,crosswlaks[0].crosswalk_index,'start'))  
                                self.basic_phases[i].Add_pushbutton(PushButton(pushbutton_name_1,crosswlaks[1].crosswalk_index,'start'))
                                if check_index !=i:
                                    self.basic_phases.insert(i+1,copy.deepcopy(self.basic_phases[i]))
                                    check_index =i
                                self.basic_phases[i].continues_crossing_phase=True
                                if self.basic_phases[i].max_crossing_distance<crosswlaks[0].length+crosswlaks[1].length:
                                    self.basic_phases[i].max_crossing_distance=crosswlaks[0].length+crosswlaks[1].length
                            break
                else:
                    for i in range (len(self.basic_phases)):
                        if self.basic_phases[i].green_vector[crosswlaks[0].crosswalk_index]==1 and self.basic_phases[i].green_vector[crosswlaks[1].crosswalk_index]==1\
                            and self.basic_phases[i].overlap_phase <=0:
                            if i==0:
                                crosswlaks[0].is_served=True
                                crosswlaks[1].is_served=True
                                if self.basic_phases[i].max_crossing_distance<crosswlaks[0].length+crosswlaks[1].length:
                                    self.basic_phases[i].max_crossing_distance=crosswlaks[0].length+crosswlaks[1].length
                                break
                            else: 
                                crosswlaks[0].is_served=True
                                crosswlaks[1].is_served=True
                                pushbutton_name_0="p_%s_s" % (crosswlaks[0].name)
                                pushbutton_name_1="p_%s_s" % (crosswlaks[1].name)
                                self.basic_phases[i].Add_pushbutton(PushButton(pushbutton_name_0,crosswlaks[0].crosswalk_index,'start'))  
                                self.basic_phases[i].Add_pushbutton(PushButton(pushbutton_name_1,crosswlaks[1].crosswalk_index,'start'))
                                if check_index !=i:
                                    self.basic_phases.insert(i+1,copy.deepcopy(self.basic_phases[i]))
                                    check_index =i
                                self.basic_phases[i].continues_crossing_phase=True
                                
                                if self.basic_phases[i].max_crossing_distance<crosswlaks[0].length+crosswlaks[1].length:
                                    self.basic_phases[i].max_crossing_distance=crosswlaks[0].length+crosswlaks[1].length
                            break
            for crosswlaks in self.continues_crossing:
                if crosswlaks[0].is_served==False or crosswlaks[1].is_served==False:
                    self.is_valid=False
                    break
        # continue is the signal plan valid        
        if self.is_valid:
            # update minimum and calculate maximum duration of each phase in order to sereved the pedestrians
            for i,ph in enumerate(self.basic_phases):
                for crosswalk in self.crosswalks:
                    if ph.green_vector[crosswalk.crosswalk_index]==1 and not(self.fixed_cycles and i==1):
                        if ph.max_crossing_distance <crosswalk.length:
                            ph.max_crossing_distance=crosswalk.length
                            
                if ph.min_duration < math.ceil(ph.max_crossing_distance/self.default_walking_speed) and ph.continues_crossing_phase:
                    ph.min_duration=math.ceil(ph.max_crossing_distance/self.default_walking_speed)
                if self.fixed_cycles and i==0 and ph.max_end_time<ph.min_duration:
                    ph.max_end_time=ph.min_duration
                    
                if ph.continues_crossing_phase==False:
                    ph.max_duration=ph.min_duration+ph.extension_time_0
                
                if self.basic_phases[i-1].continues_crossing_phase==True:
                    
                    if ph.max_duration>self.basic_phases[i-1].min_duration:
                        self.basic_phases[i-1].max_duration=ph.max_duration
                    else:
                        ph.max_duration=self.basic_phases[i-1].min_duration
                        self.basic_phases[i-1].max_duration=self.basic_phases[i-1].min_duration
                
            
            
            
            #calculate actual cycle length
            if self.is_valid:
                self.cycle_length=self.calcCycleLength()
            if self.is_valid:
                self.updateMaxEndTime()
            if self.is_valid:
                self.logic=self.createControlLogic()
            
                # used in running the control logic
                self.active_Node=copy.deepcopy(self.logic)
            
            # # update number of vehicle movements and crosswalks
            # self.num_veh_movements=np.size(self.vehicle_movements_name)
            # self.num_ped_crosswalks=np.size(self.crosswalks)

            
    def calcCycleLength(self):
        cycle_length=0
        i=0
        phases_indexes=[]
        total_interstages_length=0
        temp_iter=0
        while i<len(self.basic_phases) and temp_iter<299:
            temp_iter+=1
            if self.basic_phases[i].overlap_phase==0 and self.basic_phases[i].pushbuttons_for_continues_crossing==[] and self.basic_phases[i].continues_crossing_phase==False \
                and not (self.fixed_cycles and i==len(self.basic_phases)-1):
                phases_indexes.append(i)    
                if i+1<len(self.basic_phases):
                    add_to_cycle=self.basic_phases[i].max_duration+np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+1].id],1)
                    cycle_length+=add_to_cycle
                    total_interstages_length+=np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+1].id],1)
                else:
                    add_to_cycle=self.basic_phases[i].max_duration+np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[0].id],1)
                    cycle_length+=add_to_cycle
                    total_interstages_length+=np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[0].id],1)
                i+=1
            
            elif self.basic_phases[i].overlap_phase==-1 and self.basic_phases[i].pushbuttons_for_continues_crossing ==[] and self.basic_phases[i].continues_crossing_phase==False:
                if i+3<len(self.basic_phases):
                    path1=self.basic_phases[i].max_duration+np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+1].id],1)+self.basic_phases[i+1].max_duration\
                        +np.size(self.interstages[self.basic_phases[i+1].id][self.basic_phases[i+3].id],1)
                    path2=self.basic_phases[i].max_duration+np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+2].id],1)+self.basic_phases[i+2].max_duration\
                        +np.size(self.interstages[self.basic_phases[i+2].id][self.basic_phases[i+3].id],1)
                    if path1>path2:
                       cycle_length+=path1
                       phases_indexes.append(i)
                       phases_indexes.append(i+1)
                       total_interstages_length+=np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+1].id],1)+np.size(self.interstages[self.basic_phases[i+1].id][self.basic_phases[i+3].id],1)
                    else:
                       cycle_length+=path2
                       phases_indexes.append(i)
                       phases_indexes.append(i+2)
                       total_interstages_length+=np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+2].id],1)+np.size(self.interstages[self.basic_phases[i+2].id][self.basic_phases[i+3].id],1)
                else:
                    path1=self.basic_phases[i].max_duration+np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+1].id],1)+self.basic_phases[i+1].max_duration\
                        +np.size(self.interstages[self.basic_phases[i+1].id][self.basic_phases[0].id],1)
                    path2=self.basic_phases[i].max_duration+np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+2].id],1)+self.basic_phases[i+2].max_duration\
                        +np.size(self.interstages[self.basic_phases[i+2].id][self.basic_phases[0].id],1)
                    if path1>path2:
                       cycle_length+=path1
                       phases_indexes.append(i)
                       phases_indexes.append(i+1)
                       total_interstages_length+=np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+1].id],1)+np.size(self.interstages[self.basic_phases[i+1].id][self.basic_phases[0].id],1)
                    else:
                       cycle_length+=path2
                       phases_indexes.append(i)
                       phases_indexes.append(i+2)
                       total_interstages_length+=np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+2].id],1)+np.size(self.interstages[self.basic_phases[i+2].id][self.basic_phases[0].id],1)
                i+=3
            
            elif self.basic_phases[i].overlap_phase==-1 and self.basic_phases[i].pushbuttons_for_continues_crossing !=[] and self.basic_phases[i].continues_crossing_phase==True:
                if i+4<len(self.basic_phases):
                    path1=self.basic_phases[i].max_duration+np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+2].id],1)+self.basic_phases[i+2].max_duration\
                        +np.size(self.interstages[self.basic_phases[i+2].id][self.basic_phases[i+4].id],1)
                    path2=self.basic_phases[i].max_duration+np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+3].id],1)+self.basic_phases[i+3].max_duration\
                        +np.size(self.interstages[self.basic_phases[i+3].id][self.basic_phases[i+4].id],1)
                    if path1>path2:
                       cycle_length+=path1
                       phases_indexes.append(i)
                       phases_indexes.append(i+2)
                       total_interstages_length+=np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+2].id],1)+np.size(self.interstages[self.basic_phases[i+2].id][self.basic_phases[i+4].id],1)
                    else:
                       cycle_length+=path2
                       phases_indexes.append(i)
                       phases_indexes.append(i+3)
                       total_interstages_length+=np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+3].id],1)+np.size(self.interstages[self.basic_phases[i+3].id][self.basic_phases[i+4].id],1)
                else:
                    path1=self.basic_phases[i].max_duration+np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+2].id],1)+self.basic_phases[i+2].max_duration\
                        +np.size(self.interstages[self.basic_phases[i+2].id][self.basic_phases[0].id],1)
                    path2=self.basic_phases[i].max_duration+np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+3].id],1)+self.basic_phases[i+3].max_duration\
                        +np.size(self.interstages[self.basic_phases[i+3].id][self.basic_phases[0].id],1)
                    if path1>path2:
                       cycle_length+=path1
                       phases_indexes.append(i)
                       phases_indexes.append(i+2)
                       total_interstages_length+=np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+2].id],1)+np.size(self.interstages[self.basic_phases[i+2].id][self.basic_phases[0].id],1)
                    else:
                       cycle_length+=path2
                       phases_indexes.append(i)
                       phases_indexes.append(i+3)
                       total_interstages_length+=np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+3].id],1)+np.size(self.interstages[self.basic_phases[i+3].id][self.basic_phases[0].id],1)
                i+=4
            elif self.basic_phases[i].overlap_phase==0 and self.basic_phases[i].pushbuttons_for_continues_crossing !=[] and self.basic_phases[i].continues_crossing_phase==True:
                phases_indexes.append(i)
                if i+2<len(self.basic_phases):
                    add_to_cycle=self.basic_phases[i].max_duration+np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+2].id],1)
                    cycle_length+=add_to_cycle
                    total_interstages_length+=np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+2].id],1)
                else:
                    add_to_cycle=self.basic_phases[i].max_duration+np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[0].id],1)
                    cycle_length+=add_to_cycle
                    total_interstages_length+=np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[0].id],1)
                i+=2
            #no need just for taking care that this case not happening
            elif self.fixed_cycles and i==(len(self.basic_phases)-1):
                #self.basic_phases[i].max_end_time=cycle_length
                i+=1

        if cycle_length<=self.max_cycle_length:
            return cycle_length
        else:
            total_min_time=0
            actual_total_phases_time=cycle_length-total_interstages_length
            permitted_total_phases_time=self.max_cycle_length-total_interstages_length
            #reduction_factor=permitted_total_phases_time/actual_total_phases_time
            for i in phases_indexes:
                total_min_time+=self.basic_phases[i].min_duration
            if total_min_time>permitted_total_phases_time:
                self.is_valid=False
                return False
            else:
                for i in phases_indexes:
                    if self.basic_phases[i].max_duration==self.basic_phases[i].min_duration:
                        actual_total_phases_time-=self.basic_phases[i].min_duration
                        permitted_total_phases_time-=self.basic_phases[i].min_duration
                
                reduction_factor=permitted_total_phases_time/actual_total_phases_time
                
                for i in phases_indexes:
                    if self.basic_phases[i].max_duration*reduction_factor<self.basic_phases[i].min_duration:
                        self.basic_phases[i].max_duration=self.basic_phases[i].min_duration
                    else:
                        self.basic_phases[i].max_duration=int(self.basic_phases[i].max_duration*reduction_factor)
                return self.calcCycleLength()
    
    def updateMaxEndTime(self):
        if self.cycle_length !=False and self.cycle_length !=None:
            cumulative_time=0
            i=len(self.basic_phases)-1
            
            while i>=0:

                if self.basic_phases[i].overlap_phase==0 and self.basic_phases[i].pushbuttons_for_continues_crossing ==[]\
                    and self.basic_phases[i].continues_crossing_phase==False:

                    if i+1<len(self.basic_phases):
                        cumulative_time+=np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+1].id],1)
                    else:
                        cumulative_time+=np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[0].id],1)
                    
                    self.basic_phases[i].max_end_time=self.cycle_length-cumulative_time
                    if (not self.fixed_cycles) or i!=len(self.basic_phases)-1:
                        cumulative_time+=self.basic_phases[i].min_duration
                    i-=1

                elif self.basic_phases[i].overlap_phase==2 and self.basic_phases[i].pushbuttons_for_continues_crossing ==[]\
                    and self.basic_phases[i].continues_crossing_phase==False:  
                    if i+1<len(self.basic_phases):
                        self.basic_phases[i].max_end_time=self.cycle_length-np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+1].id],1)-cumulative_time
                    else:
                        self.basic_phases[i].max_end_time=self.cycle_length-np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[0].id],1) 
                    i-=1

                
                elif self.basic_phases[i].overlap_phase==1 and self.basic_phases[i].pushbuttons_for_continues_crossing ==[]\
                    and self.basic_phases[i].continues_crossing_phase==False:  
                    
                    if i+2<len(self.basic_phases):
                        self.basic_phases[i].max_end_time= self.cycle_length-np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+2].id],1)-cumulative_time
                    else:
                        self.basic_phases[i].max_end_time=self.cycle_length-np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[0].id],1) 
                    i-=1
               
                elif self.basic_phases[i].overlap_phase==-1 and self.basic_phases[i].pushbuttons_for_continues_crossing !=[]\
                    and self.basic_phases[i].continues_crossing_phase==False:
                    if i+3<len(self.basic_phases):
                        time1=np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+1].id],1)+ self.basic_phases[i+1].min_duration\
                            +np.size(self.interstages[self.basic_phases[i+1].id][self.basic_phases[i+3].id],1)
                        time2=np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+2].id],1)+ self.basic_phases[i+2].min_duration\
                            +np.size(self.interstages[self.basic_phases[i+2].id][self.basic_phases[i+3].id],1)
                    else:
                        time1=np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+1].id],1)+ self.basic_phases[i+1].min_duration\
                            +np.size(self.interstages[self.basic_phases[i+1].id][self.basic_phases[0].id],1)
                        time2=np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+2].id],1)+ self.basic_phases[i+2].min_duration\
                            +np.size(self.interstages[self.basic_phases[i+2].id][self.basic_phases[0].id],1)
                    if time1>time2:
                        cumulative_time+=time1
                    else:
                        cumulative_time+=time2
                    self.basic_phases[i].max_end_time=self.cycle_length-cumulative_time
                    i-=1
                
                elif self.basic_phases[i].overlap_phase<=0 and self.basic_phases[i].pushbuttons_for_continues_crossing !=[]\
                    and self.basic_phases[i].continues_crossing_phase==True:
                    self.basic_phases[i].max_end_time=self.cycle_length-cumulative_time
                    cumulative_time+=self.basic_phases[i].min_duration
                    i-=1
                
                elif self.basic_phases[i].overlap_phase==-1 and self.basic_phases[i].pushbuttons_for_continues_crossing ==[]\
                    and self.basic_phases[i].continues_crossing_phase==False:
                    if i+3<len(self.basic_phases):
                        time1=np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+1].id],1)+ self.basic_phases[i+1].min_duration\
                            +np.size(self.interstages[self.basic_phases[i+1].id][self.basic_phases[i+3].id],1)
                        time2=np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+2].id],1)+ self.basic_phases[i+2].min_duration\
                            +np.size(self.interstages[self.basic_phases[i+2].id][self.basic_phases[i+3].id],1)
                    else:
                        time1=np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+1].id],1)+ self.basic_phases[i+1].min_duration\
                            +np.size(self.interstages[self.basic_phases[i+1].id][self.basic_phases[0].id],1)
                        time2=np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+2].id],1)+ self.basic_phases[i+2].min_duration\
                            +np.size(self.interstages[self.basic_phases[i+2].id][self.basic_phases[0].id],1)
                    if time1>time2:
                        cumulative_time+=time1
                    else:
                        cumulative_time+=time2
                    self.basic_phases[i].max_end_time=self.cycle_length-cumulative_time
                    cumulative_time+=self.basic_phases[i].min_duration
                    i-=1
                    
                elif self.basic_phases[i].overlap_phase==0 and self.basic_phases[i].pushbuttons_for_continues_crossing !=[]\
                    and self.basic_phases[i].continues_crossing_phase==False:
                    if i+2<len(self.basic_phases):
                        cumulative_time+=np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+1].id],1)
                    else:
                        cumulative_time+=np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[0].id],1)

                    self.basic_phases[i].max_end_time=self.cycle_length-cumulative_time
                    i-=1


    def createControlLogic(self, i=0, index_refrence = [0] ,temp_crosswalk_list=[] ,is_continues_crossing_served=False):
        
        if self.is_valid==False:
            #print("\n sorry invalid signal plan, can't creat control logic")
            return None
        
        
        if temp_crosswalk_list==[]:
            temp_crosswalk_list=copy.deepcopy(self.crosswalks)
        
        if i>=len(self.basic_phases):
             temp=Node(777,attributeName("end"))
         
        elif self.basic_phases[i].continues_crossing_phase==True and not is_continues_crossing_served:
            temp=self.createContinuesCrossingPhase(i,index_refrence,copy.deepcopy(temp_crosswalk_list))
            
        elif self.basic_phases[i].overlap_phase==0:
            temp=self.createRegularPhase(i,index_refrence, copy.deepcopy(temp_crosswalk_list))
         
        elif self.basic_phases[i].overlap_phase==-1:
            temp=self.createOverlapPhase(i,index_refrence, copy.deepcopy(temp_crosswalk_list))
         
        elif self.basic_phases[i].overlap_phase==1:
            temp=self.createPartialPhase1(i,index_refrence, copy.deepcopy(temp_crosswalk_list))
         
        elif self.basic_phases[i].overlap_phase==2:
            temp=self.createPartialPhase2(i,index_refrence, copy.deepcopy(temp_crosswalk_list))    
        return temp
         
    def createRegularPhase(self,i,index_refrence,temp_crosswalk_list):
        if i>=len(self.basic_phases):
            return Node(777,attributeName("end"))
   
        phase_node=Node(index_refrence[0],copy.deepcopy(self.basic_phases[i]))
        index_refrence[0]+=1

        temp1=self.createDemandDettectors(phase_node,i,index_refrence,temp_crosswalk_list)
        pushbutton_list,temp_crosswalk_list=self.crosswalksToBeServed(i,temp_crosswalk_list)
        
        temp2=self.createPushbuttons(phase_node,temp1,pushbutton_list,index_refrence)
        
        suptree=self.createExtensionDettectors(phase_node,i,index_refrence,temp_crosswalk_list)
        phase_node.right=suptree
        if phase_node.right != None:
            phase_node.right.parent.append(phase_node)
        
        
        return temp2
    
    def createOverlapPhase(self,i,index_refrence,temp_crosswalk_list):
        if i>=len(self.basic_phases):
            return Node(777,attributeName("end"))
  
        phase_node=Node(index_refrence[0],copy.deepcopy(self.basic_phases[i]))
        index_refrence[0]+=1


        temp1=self.createDemandDettectorsOverlapCase(phase_node,i,index_refrence,temp_crosswalk_list)
        
        pushbutton_list,temp_crosswalk_list=self.crosswalksToBeServed(i,temp_crosswalk_list)
        
        temp2=self.createPushbuttons(phase_node,temp1,pushbutton_list,index_refrence)
        
        suptree=self.createExtensionDettectorsOverlapCase(phase_node,i,index_refrence,temp_crosswalk_list)
        phase_node.right=suptree
        if phase_node.right != None:
            phase_node.right.parent.append(phase_node)
        
        return temp2
    
    def createPartialPhase1(self,i,index_refrence,temp_crosswalk_list):
        if i>=len(self.basic_phases):
            return Node(777,attributeName("end"))
        
            
        phase_node=Node(index_refrence[0],copy.deepcopy(self.basic_phases[i]))
        index_refrence[0]+=1
        
        suptree=self.createExtensionDettectors(phase_node,i+1,index_refrence,temp_crosswalk_list)
        phase_node.right=suptree
        if phase_node.right != None:
            phase_node.right.parent.append(phase_node)
        return phase_node
    
    def createPartialPhase2(self,i,index_refrence,temp_crosswalk_list):
        if i>=len(self.basic_phases):
            return Node(777,attributeName("end"))
   
        phase_node=Node(index_refrence[0],copy.deepcopy(self.basic_phases[i]))
        index_refrence[0]+=1
        
               
        suptree=self.createExtensionDettectors(phase_node,i,index_refrence,temp_crosswalk_list)
        phase_node.right=suptree
        if phase_node.right != None:
            phase_node.right.parent.append(phase_node)
        return phase_node
    
    def createContinuesCrossingPhase(self,i,index_refrence,temp_crosswalk_list):
        if i>=len(self.basic_phases):
            return Node(777,attributeName("end"))

        phase_node=Node(index_refrence[0],copy.deepcopy(self.basic_phases[i]))
        index_refrence[0]+=1

        temp=self.createPushButtonsContinuesCrossing(phase_node,i,index_refrence,temp_crosswalk_list)
        
        pushbutton_list,temp_crosswalk_list=self.crosswalksToBeServed(i,temp_crosswalk_list)
        
        if phase_node.data.overlap_phase==0:
            suptree=self.createExtensionDettectors(phase_node,i+1,index_refrence,temp_crosswalk_list)
        elif phase_node.data.overlap_phase==-1:
            suptree=self.createExtensionDettectorsOverlapCase(phase_node,i+1,index_refrence,temp_crosswalk_list)
        phase_node.right=suptree
        if phase_node.right != None:
            phase_node.right.parent.append(phase_node)

        return temp

    def createDemandDettectors(self,phase_node,i,index_refrence,temp_crosswalk_list,j=0):
        if phase_node.data.demand_detectors==[]:
            return phase_node
        if j>=len(phase_node.data.demand_detectors):
            return Node(777,attributeName("end"))
        temp=Node(index_refrence[0],phase_node.data.demand_detectors[j])
        
        if self.demand_detectors_list[phase_node.data.demand_detectors[j].movement_index]==None:
            self.demand_detectors_list[phase_node.data.demand_detectors[j].movement_index]=phase_node.data.demand_detectors[j]
        
        index_refrence[0]+=1
        temp.right=phase_node
        temp.right.parent.append(temp)

        if j<(len(phase_node.data.demand_detectors)-1):
            temp.left=self.createDemandDettectors(phase_node,i,index_refrence,temp_crosswalk_list,j+1)
            if temp.left !=None:
                temp.left.parent.append(temp)

        if j==(len(phase_node.data.demand_detectors)-1):
            temp.left=self.createControlLogic(i+1,index_refrence,temp_crosswalk_list)
            if temp.left !=None:
                temp.left.parent.append(temp)
        return temp
    
    def createPushbuttons(self,phase_node,tree,pushbuttons_list,index_refrence,j=0):
        if pushbuttons_list==[]:
            return tree
        if j>=len(pushbuttons_list):
            return Node(777,attributeName("end"))
        temp=Node(index_refrence[0],pushbuttons_list[j])
        index_refrence[0]+=1
        temp.right=phase_node
        temp.right.parent.append(temp)
        
        index=pushbuttons_list[j].crosswalk_index-len(self.vehicle_movements_name)
        
        if self.pushbutton_start_list[index]==None and pushbuttons_list[j].side=='start' :
            self.pushbutton_start_list[index]=pushbuttons_list[j]
            
        if self.pushbutton_end_list[index]==None and pushbuttons_list[j].side=='end' :
            self.pushbutton_end_list[index]=pushbuttons_list[j]

        if j<(len(pushbuttons_list)-1):
            temp.left=self.createPushbuttons(phase_node,tree,pushbuttons_list,index_refrence,j+1)
            if temp.left !=None:
                temp.left.parent.append(temp)

        if j==(len(pushbuttons_list)-1):
            temp.left=tree
            if temp.left !=None:
                temp.left.parent.append(temp)
        return temp
    
 
    def createPushButtonsContinuesCrossing(self,phase_node,i,index_refrence,temp_crosswalk_list, j=0):
        if phase_node.data.pushbuttons_for_continues_crossing==[]:
            return phase_node
        if j>=len(phase_node.data.pushbuttons_for_continues_crossing):
            return Node(777,attributeName("end"))
        temp=Node(index_refrence[0],phase_node.data.pushbuttons_for_continues_crossing[j])
        index_refrence[0]+=1
        temp.right=phase_node
        temp.right.parent.append(temp)
        
        index=phase_node.data.pushbuttons_for_continues_crossing[j].crosswalk_index-len(self.vehicle_movements_name)
        
        if self.pushbutton_start_list[index]==None and phase_node.data.pushbuttons_for_continues_crossing[j].side=='start' :
            self.pushbutton_start_list[index]=phase_node.data.pushbuttons_for_continues_crossing[j]

        if j<(len(phase_node.data.pushbuttons_for_continues_crossing)-1):
            temp.left=self.createPushButtonsContinuesCrossing(phase_node,i,index_refrence,temp_crosswalk_list,j+1)
            if temp.left !=None:
                temp.left.parent.append(temp)

        if j==(len(phase_node.data.pushbuttons_for_continues_crossing)-1):
            temp.left=self.createControlLogic(i+1,index_refrence,temp_crosswalk_list)
            if temp.left !=None:
                temp.left.parent.append(temp)
        return temp

    def createExtensionDettectors(self,phase_node,i,index_refrence,temp_crosswalk_list,j=0):
        if j>=len(phase_node.data.extension_detectors) and i>=len(self.basic_phases):
            return  Node(777,attributeName("end"))
       
        if phase_node.data.extension_detectors==[] and i<len(self.basic_phases):
              return  self.createControlLogic(i+1,index_refrence,temp_crosswalk_list)
             
       
        temp=Node(index_refrence[0],phase_node.data.extension_detectors[j])
        if self.extension_detectors_list[phase_node.data.extension_detectors[j].movement_index]==None:
            self.extension_detectors_list[phase_node.data.extension_detectors[j].movement_index]=phase_node.data.extension_detectors[j]
        
        index_refrence[0]+=1
        temp.right=phase_node
        temp.right.parent.append(temp)


        if j<(len(phase_node.data.extension_detectors)-1):
            temp.left=self.createExtensionDettectors(phase_node,i,index_refrence,temp_crosswalk_list,j+1)
            if temp.left !=None:
                temp.left.parent.append(temp)
      
        if j==(len(phase_node.data.extension_detectors)-1):
            temp.left=self.createControlLogic(i+1,index_refrence,temp_crosswalk_list)
            if temp.left !=None:
                temp.left.parent.append(temp)
        return temp
    
    def createDemandDettectorsOverlapCase(self,phase_node,i,index_refrence,temp_crosswalk_list):
        
        if phase_node.data.demand_detectors==[]:
            return phase_node
        
        # should be corrected in case we have overlap phase with more than two movements
        if len(phase_node.data.demand_detectors)>2:
            return  self.createDemandDettectors(phase_node,i+2,index_refrence,temp_crosswalk_list)
        
        if len(phase_node.data.demand_detectors)==2:
            if self.basic_phases[i+1].green_vector[self.basic_phases[i].demand_detectors[0].movement_index]==1 and\
                self.basic_phases[i+2].green_vector[self.basic_phases[i].demand_detectors[1].movement_index]==1:
                    
                    temp=Node(index_refrence[0],phase_node.data.demand_detectors[0])
                    index_refrence[0]+=1
                    
                    if self.demand_detectors_list[phase_node.data.demand_detectors[0].movement_index]==None:
                        self.demand_detectors_list[phase_node.data.demand_detectors[0].movement_index]=phase_node.data.demand_detectors[0]
                    
                    if self.demand_detectors_list[phase_node.data.demand_detectors[1].movement_index]==None:
                        self.demand_detectors_list[phase_node.data.demand_detectors[1].movement_index]=phase_node.data.demand_detectors[1]
                    
                    temp.right=Node(index_refrence[0],phase_node.data.demand_detectors[1])
                    index_refrence[0]+=1
                    
                    temp.left=Node(index_refrence[0],phase_node.data.demand_detectors[1])
                    index_refrence[0]+=1
                    
                    temp.right.parent.append(temp)
                    temp.left.parent.append(temp)
                    
                    temp.right.right=phase_node
                    temp.right.right.parent.append(temp.right)
                    
                    temp.right.left=self.createControlLogic(i+1,index_refrence,temp_crosswalk_list)
                    if temp.right.left !=None:
                        temp.right.left.parent.append(temp.right)
                    
                    temp.left.right=self.createControlLogic(i+2,index_refrence,temp_crosswalk_list)
                    if temp.left.right !=None:
                       temp.left.right.parent.append(temp.left)
                    
                    temp.left.left=self.createControlLogic(i+3,index_refrence,temp_crosswalk_list)
                    if temp.left.left !=None:
                        temp.left.left.parent.append(temp.left)
                    return temp
                
            elif self.basic_phases[i+1].green_vector[self.basic_phases[i].demand_detectors[1].movement_index]==1 and\
                self.basic_phases[i+2].green_vector[self.basic_phases[i].demand_detectors[0].movement_index]==1:
                    
                    temp=Node(index_refrence[0],phase_node.data.demand_detectors[1])
                    index_refrence[0]+=1
                    
                    if self.demand_detectors_list[phase_node.data.demand_detectors[1].movement_index]==None:
                        self.demand_detectors_list[phase_node.data.demand_detectors[1].movement_index]=phase_node.data.demand_detectors[1]
                    
                    if self.demand_detectors_list[phase_node.data.demand_detectors[0].movement_index]==None:
                        self.demand_detectors_list[phase_node.data.demand_detectors[0].movement_index]=phase_node.data.demand_detectors[0]
                    
                    temp.right=Node(index_refrence[0],phase_node.data.demand_detectors[0])
                    index_refrence[0]+=1
                    
                    temp.left=Node(index_refrence[0],phase_node.data.demand_detectors[0])
                    index_refrence[0]+=1
                    

                    
                    temp.right.parent.append(temp)
                    temp.left.parent.append(temp)
                    
                    temp.right.right=phase_node
                    temp.right.right.parent.append(temp.right)
                    
                    temp.right.left=self.createControlLogic(i+1,index_refrence,temp_crosswalk_list)
                    if temp.right.left !=None:
                        temp.right.left.parent.append(temp.right)
                    
                    temp.left.right=self.createControlLogic(i+2,index_refrence,temp_crosswalk_list)
                    if temp.left.right !=None:
                       temp.left.right.parent.append(temp.left)
                    
                    temp.left.left=self.createControlLogic(i+3,index_refrence,temp_crosswalk_list)
                    if temp.left.left !=None:
                        temp.left.left.parent.append(temp.left)
                    return temp

            elif self.basic_phases[i+1].green_vector[self.basic_phases[i].demand_detectors[0].movement_index]==1:   
                return self.createDemandDettectors(phase_node,i+1,index_refrence,temp_crosswalk_list)
            
            elif self.basic_phases[i+1].green_vector[self.basic_phases[i].demand_detectors[1].movement_index]==1:
                return self.createDemandDettectors(phase_node,i+1,index_refrence,temp_crosswalk_list)
            
            elif self.basic_phases[i+2].green_vector[self.basic_phases[i].demand_detectors[0].movement_index]==1:
                return self.createDemandDettectors(phase_node,i,index_refrence,temp_crosswalk_list)
            
            elif self.basic_phases[i+2].green_vector[self.basic_phases[i].demand_detectors[1].movement_index]==1:
                return self.createDemandDettectors(phase_node,i,index_refrence,temp_crosswalk_list)
            
        if len(phase_node.data.demand_detectors)==1:
            if self.basic_phases[i+1].green_vector[self.basic_phases[i].demand_detectors[0].movement_index]==1:
                 temp=Node(index_refrence[0],phase_node.data.demand_detectors[0])
                 index_refrence[0]+=1
                 
                 if self.demand_detectors_list[phase_node.data.demand_detectors[0].movement_index]==None:
                        self.demand_detectors_list[phase_node.data.demand_detectors[0].movement_index]=phase_node.data.demand_detectors[0]
                 
                 temp.right=phase_node
                 temp.right.parent.append(temp)
                 
                 temp.left=self.createControlLogic(i+2,index_refrence,temp_crosswalk_list)
                 if temp.left !=None:
                     temp.left.parent.append(temp)
                     
                 return temp

            elif self.basic_phases[i+2].green_vector[self.basic_phases[i].demand_detectors[0].movement_index]==1:
                
                 temp=Node(index_refrence[0],phase_node.data.demand_detectors[0])
                 index_refrence[0]+=1
                 
                 if self.demand_detectors_list[phase_node.data.demand_detectors[0].movement_index]==None:
                        self.demand_detectors_list[phase_node.data.demand_detectors[0].movement_index]=phase_node.data.demand_detectors[0]
                 
                 temp.right=phase_node
                 temp.right.parent.append(temp)
                 
                 temp.left=self.createControlLogic(i+1,index_refrence,temp_crosswalk_list)
                 if temp.left !=None:
                     temp.left.parent.append(temp)
                 
                 return temp
            else:
                return self.createDemandDettectors(phase_node,i+2,index_refrence,temp_crosswalk_list)

    def createExtensionDettectorsOverlapCase(self,phase_node,i,index_refrence,temp_crosswalk_list):

        temp=Node(index_refrence[0],phase_node.data.extension_detectors[0])
        index_refrence[0]+=1
        
        temp.right=Node(index_refrence[0],phase_node.data.extension_detectors[1])
        index_refrence[0]+=1
        
        temp.left=Node(index_refrence[0],phase_node.data.extension_detectors[1])
        index_refrence[0]+=1
        
        if self.extension_detectors_list[phase_node.data.extension_detectors[0].movement_index]==None:
            self.extension_detectors_list[phase_node.data.extension_detectors[0].movement_index]=phase_node.data.extension_detectors[0]

        if self.extension_detectors_list[phase_node.data.extension_detectors[1].movement_index]==None:
            self.extension_detectors_list[phase_node.data.extension_detectors[1].movement_index]=phase_node.data.extension_detectors[1]
            
        temp.right.parent.append(temp)
        temp.left.parent.append(temp)
        
        temp.right.right=phase_node
        temp.right.right.parent.append(temp.right)
        
        temp.right.left=self.createControlLogic(i+1,index_refrence,temp_crosswalk_list)
        if temp.right.left !=None:
            temp.right.left.parent.append(temp.right)
        
        temp.left.right=self.createControlLogic(i+2,index_refrence,temp_crosswalk_list)
        if temp.left.right !=None:
           temp.left.right.parent.append(temp.left)
        
        temp.left.left=self.createControlLogic(i+3,index_refrence,temp_crosswalk_list)
        if temp.left.left !=None:
            temp.left.left.parent.append(temp.left)
        return temp
    
    
    def crosswalksToBeServed(self,i,temp_crosswalk_list):
        pushbutton_list=[]
        for r,crosswalk in enumerate(temp_crosswalk_list):
            if self.basic_phases[i].green_vector[temp_crosswalk_list[r].crosswalk_index]==1:
                    if self.fixed_cycles and (i==0 or i==1):
                        temp_crosswalk_list[r].is_served=True

                    elif not self.fixed_cycles and i==0:
                        temp_crosswalk_list[r].is_served=True
                    elif self.basic_phases[i].continues_crossing_phase==True:
                        temp_crosswalk_list[r].is_served=True
                    elif self.basic_phases[i].demand_detectors==[]:
                        temp_crosswalk_list[r].is_served=True
                    else:
                        can_be_served_next=False
                        for k in range(i+1,len(self.basic_phases)):
                            if self.basic_phases[k].green_vector[temp_crosswalk_list[r].crosswalk_index]==1 and self.basic_phases[k].overlap_phase<=0:
                                can_be_served_next=True

                        if temp_crosswalk_list[r].is_served==False and can_be_served_next==False and self.basic_phases[i].continues_crossing_phase==False\
                            and temp_crosswalk_list[r].is_continues_crossing==False:
                            pushbutton_start_name="p_%s_s" % (temp_crosswalk_list[r].name)
                            pushbutton_end_name="p_%s_e" % (temp_crosswalk_list[r].name)
                            pushbutton_list.append(PushButton(pushbutton_start_name, temp_crosswalk_list[r].crosswalk_index,'start'))
                            pushbutton_list.append(PushButton(pushbutton_end_name, temp_crosswalk_list[r].crosswalk_index,'end'))
                            temp_crosswalk_list[r].is_served=True
                            
                        elif temp_crosswalk_list[r].is_served==False and can_be_served_next==False and self.basic_phases[i].continues_crossing_phase==False\
                            and temp_crosswalk_list[r].is_continues_crossing==True:   
                            pushbutton_end_name="p_%s_e" % (temp_crosswalk_list[r].name)
                            pushbutton_list.append(PushButton(pushbutton_end_name, temp_crosswalk_list[r].crosswalk_index,'end'))
                            temp_crosswalk_list[r].is_served=True
                            
                        elif temp_crosswalk_list[r].is_served==False and can_be_served_next==True:
                            temp_crosswalk_list[r].is_served=True
                            
                            
        return pushbutton_list,temp_crosswalk_list
    
    # drawing the control logic
    def drawLogic(self,Logic):
        if self.is_valid==False:
            print("\n invalid signal plan \n")
            return 0
        
        if Logic.visited_for_drawing==False:
            Logic.visited_for_drawing=True
            node_name="%s_%d"  %(Logic.data.name,Logic.id)  
          
            if node_name[0]=='P' or node_name=='end_777':
                shape='circle'
            else:
                shape='diamond' 
            self.graph.node(node_name, shape=shape)
        else:
            node_name="%s_%d"  %(Logic.data.name,Logic.id)
                
        if Logic.right !=None:
            if Logic.right.visited_for_drawing==True:
                son_name="%s_%d"  %(Logic.right.data.name,Logic.right.id)
                
                if node_name[0]=='P':
                    label=' '
                else:
                    label=' +' 
                self.graph.edge(node_name, son_name, label)
            else:
                Logic.right.visited_for_drawing=True
                son_name="%s_%d"  %(Logic.right.data.name,Logic.right.id)
                    
                if son_name[0]=='P' or son_name=='end_777':
                    shape_son='circle'
                else:
                    shape_son='diamond'
                self.graph.node(son_name,shape=shape_son)
                
                if node_name[0]=='P':
                    label=' '
                else:
                    label=' +'
                self.graph.edge(node_name, son_name, label)
                self.drawLogic(Logic.right)
                
        if Logic.left !=None:
            if Logic.left.visited_for_drawing==True:
                son_name="%s_%d"  %(Logic.left.data.name,Logic.left.id)
                if node_name[0]=='P':
                    label=' '
                else:
                    label=' -' 
                self.graph.edge(node_name, son_name, label)
            else:
                Logic.left.visited_for_drawing=True
                son_name="%s_%d"  %(Logic.left.data.name,Logic.left.id)

                if son_name[0]=='P' or son_name=='end_777':
                    shape_son='circle'
                else:
                    shape_son='diamond'
                self.graph.node(son_name, shape=shape_son)
                
                if node_name[0]=='P':
                    label=' '
                else:
                    label=' -'
                self.graph.edge(node_name, son_name, label)
                self.drawLogic(Logic.left)
    
    def runlogic(self,time_in_cycle, bigger_than_max=False):
        if self.is_valid==False:
            print("signal plan is in valid")
            return 0
        #print ("%d-%d" ,self.active_Node.data.name,self.active_Node.id)
        # deal with case in which the interstage phase are active
        if np.size(self.active_interstage) != 0 and self.interstage_duration< np.size(self.active_interstage,1):
            green_vector=self.active_interstage[:,self.interstage_duration]
            #print (green_vector)
            green_vector.astype(int)
            # green_vector=np.int_(green_vector)
            self.interstage_duration+=1
            
            if np.size(self.active_interstage) != 0 and self.interstage_duration == np.size(self.active_interstage,1):
                self.active_interstage=np.array([])
                self.interstage_duration=0
                # self.last_phase_id = self.active_Node.data.id
                # self.last_node_id = self.active_Node.id
                # self.active_Node.data.time_duration=0
            return green_vector
        
        elif  self.active_Node.data.type=='Ph':
            
            if self.last_phase_id !=-1 and self.last_node_id !=self.active_Node.id:
                
                self.active_interstage=self.interstages[self.last_phase_id][self.active_Node.data.id]
                self.last_phase_id = self.active_Node.data.id
                self.last_node_id = self.active_Node.id
                self.active_Node.data.time_duration=0
                
                return self.runlogic(time_in_cycle)
            else:
                self.last_phase_id=self.active_Node.data.id
                self.last_node_id =self.active_Node.id
                self.active_Node.data.time_duration+=1
                green_vector=self.active_Node.data.green_vector
                # print(self.active_Node.data.time_duration)
                #print (self.active_Node.data.id)
                # #print (green_vector)
                
                # if self.active_Node.id==0 or self.active_Node.data.id==0:
                #     print(self.active_Node.id)
                #     print (self.active_Node.data.name)

                # if  self.active_Node.data.time_duration>=self.active_Node.data.min_duration or time_in_cycle>=(self.active_Node.data.max_end_time):
                #     self.active_Node=self.active_Node.right
                
                
                # first condition to terminate the phase
                if time_in_cycle>=(self.active_Node.data.max_end_time):
                   self.active_Node=self.active_Node.right 
                # second condition to terminate the phase if there are extension detectors
                elif self.active_Node.data.time_duration>=self.active_Node.data.min_duration and self.active_Node.right.data.type=='Ed':
                    self.active_Node=self.active_Node.right
                # third condition to terminate the phase if there are extension detectors
                elif self.active_Node.data.time_duration>=self.active_Node.data.max_duration:
                    self.active_Node=self.active_Node.right
      
                # restart the cycle in fixed cycle signal plan
                if time_in_cycle>=self.cycle_length and self.fixed_cycles:
                    self.active_Node=copy.deepcopy(self.logic)
                    self.active_Node.data.time_duration=0
                    self.last_phase_id =-1
                
                green_vector.astype(int)
                return green_vector

        elif self.active_Node.data.type=='Ed':
            if  self.active_Node.parent[0].data.type=='Ph':
                if self.active_Node.parent[0].data.time_duration>=self.active_Node.parent[0].data.max_duration or time_in_cycle>=(self.active_Node.parent[0].data.max_end_time):   
                    self.active_Node.parent[0].data.time_duration=0
                    self.active_Node=self.active_Node.left
                    return self.runlogic(time_in_cycle, bigger_than_max=True)
                elif self.extension_detectors_list[self.active_Node.data.movement_index].active==False:
                    self.active_Node=self.active_Node.left
                    return self.runlogic(time_in_cycle)
                else:
                    self.active_Node=self.active_Node.right
                    return self.runlogic(time_in_cycle)
            
            elif bigger_than_max==True:
                self.active_Node=self.active_Node.left
                return self.runlogic(time_in_cycle, bigger_than_max=True)

            elif self.extension_detectors_list[self.active_Node.data.movement_index].active==False:
                self.active_Node=self.active_Node.left
                return self.runlogic(time_in_cycle) 
            else:
                self.active_Node=self.active_Node.right
                return self.runlogic(time_in_cycle)
        
        
        elif self.active_Node.data.type=='Dd':
            
            
            if self.demand_detectors_list[self.active_Node.data.movement_index].active==False:
                self.active_Node=self.active_Node.left
                return self.runlogic(time_in_cycle)
            else:
                self.active_Node=self.active_Node.right
                return self.runlogic(time_in_cycle)
        
        elif self.active_Node.data.type=='Pb':
            if self.active_Node.data.side=='start':
                index=self.active_Node.data.crosswalk_index-len(self.vehicle_movements_name)
                if self.pushbutton_start_list[index].active==False:
                    self.active_Node=self.active_Node.left
                    return self.runlogic(time_in_cycle)
                else:
                    self.active_Node=self.active_Node.right
                    return self.runlogic(time_in_cycle)
            elif self.active_Node.data.side=='end':
                index=self.active_Node.data.crosswalk_index-len(self.vehicle_movements_name)
                if self.pushbutton_end_list[index].active==False:
                    self.active_Node=self.active_Node.left
                    return self.runlogic(time_in_cycle)
                else:
                    self.active_Node=self.active_Node.right
                    return self.runlogic(time_in_cycle)

        elif self.active_Node.data.type=='end':
            self.active_Node=copy.deepcopy(self.logic)
            self.active_Node.data.time_duration=0
            self.last_phase_id =-1
            #print(time_in_cycle)
            return self.runlogic(time_in_cycle)
    
    # this function to update the times of the base signal plan    
    def updateBasePlanTimes(self,x,logic_tree_i=None):
        if logic_tree_i==None:
            logic_tree=self.logic
            logic_tree_i=logic_tree
            self.cycle_length=x[0]

        else:
            logic_tree=logic_tree_i

        # update A
        if logic_tree.id==0 and logic_tree.visited_to_update_times==False:
            logic_tree.data.id=0
            logic_tree.data.min_duration=x[1]
            logic_tree.data.max_duration=x[1]
            logic_tree.data.max_end_time=x[1]
            
            
            logic_tree.visited_to_update_times=True
            if logic_tree.right !=None:
                self.updateBasePlanTimes(x,logic_tree.right)
            if logic_tree.left !=None:
                self.updateBasePlanTimes(x,logic_tree.left)
        # update eqA
        elif logic_tree.id==1 and logic_tree.visited_to_update_times==False:
            logic_tree.data.id=1
            logic_tree.data.min_duration=x[2]
            logic_tree.data.max_duration=x[3]
            logic_tree.data.max_end_time=x[0]
            logic_tree.visited_to_update_times=True
            if logic_tree.right !=None:
                self.updateBasePlanTimes(x,logic_tree.right)
            if logic_tree.left !=None:
                self.updateBasePlanTimes(x,logic_tree.left)
        # update E
        elif logic_tree.id==4 and logic_tree.visited_to_update_times==False:
            logic_tree.data.id=2
            logic_tree.data.min_duration=x[22]
            logic_tree.data.max_duration=x[23]
            logic_tree.data.max_end_time=x[0]
            logic_tree.visited_to_update_times=True
            if logic_tree.right !=None:
                self.updateBasePlanTimes(x,logic_tree.right)
            if logic_tree.left !=None:
                self.updateBasePlanTimes(x,logic_tree.left)
        
        # update C
        elif logic_tree.id==58 and logic_tree.visited_to_update_times==False:
            logic_tree.data.id=3
            logic_tree.data.min_duration=x[10]
            logic_tree.data.max_duration=x[11]
            logic_tree.data.max_end_time=x[0]
            logic_tree.visited_to_update_times=True
            if logic_tree.right !=None:
                self.updateBasePlanTimes(x,logic_tree.right)
            if logic_tree.left !=None:
                self.updateBasePlanTimes(x,logic_tree.left)
            
        # update C1
        elif logic_tree.id==55:
            logic_tree.data.id=4
            logic_tree.data.min_duration=x[12]
            logic_tree.data.max_duration=x[13]
            logic_tree.data.max_end_time=x[0]
            
            logic_tree.visited_to_update_times=True
            if logic_tree.right !=None:
                self.updateBasePlanTimes(x,logic_tree.right)
            if logic_tree.left !=None:
                self.updateBasePlanTimes(x,logic_tree.left)
        
        # update C2
        elif logic_tree.id==9:
            logic_tree.data.id=5
            logic_tree.data.min_duration=x[14]
            logic_tree.data.max_duration=x[15]
            logic_tree.data.max_end_time=x[0]
            
            logic_tree.visited_to_update_times=True
            if logic_tree.right !=None:
                self.updateBasePlanTimes(x,logic_tree.right)
            if logic_tree.left !=None:
                self.updateBasePlanTimes(x,logic_tree.left)
        
        # update C3
        elif logic_tree.id==6:
            logic_tree.data.id=6
            logic_tree.data.min_duration=x[16]
            logic_tree.data.max_duration=x[17]
            logic_tree.data.max_end_time=x[0]
            
            logic_tree.visited_to_update_times=True
            if logic_tree.right !=None:
                self.updateBasePlanTimes(x,logic_tree.right)
            if logic_tree.left !=None:
                self.updateBasePlanTimes(x,logic_tree.left)
        
        # update D
        elif logic_tree.id==89 or logic_tree.id==75 or logic_tree.id==41 or logic_tree.id==27:
            logic_tree.data.id=7
            logic_tree.data.min_duration=x[18]
            logic_tree.data.max_duration=x[19]
            logic_tree.data.max_end_time=x[0]
            logic_tree.visited_to_update_times=True
            
            if logic_tree.right !=None:
                self.updateBasePlanTimes(x,logic_tree.right)
            if logic_tree.left !=None:
                self.updateBasePlanTimes(x,logic_tree.left)
        
        # update D1
        elif logic_tree.id==60 or logic_tree.id==11 :
            logic_tree.data.id=8
            logic_tree.data.min_duration=x[20]
            logic_tree.data.max_duration=x[21]
            logic_tree.data.max_end_time=x[0]
            
            if logic_tree.right !=None:
                self.updateBasePlanTimes(x,logic_tree.right)
            if logic_tree.left !=None:
                self.updateBasePlanTimes(x,logic_tree.left)
            
        # update B
        elif logic_tree.id==97 or logic_tree.id==91 or logic_tree.id==83 or logic_tree.id==77 or logic_tree.id==69 \
            or logic_tree.id==49 or logic_tree.id==43 or logic_tree.id==35 or logic_tree.id==29 or logic_tree.id==20:
            logic_tree.data.id=9
            logic_tree.data.min_duration=x[4]
            logic_tree.data.max_duration=x[5]
            logic_tree.data.max_end_time=x[0]
            
            if logic_tree.right !=None:
                self.updateBasePlanTimes(x,logic_tree.right)
            if logic_tree.left !=None:
                self.updateBasePlanTimes(x,logic_tree.left)
            
        # update B1
        elif logic_tree.id==62:
            logic_tree.data.id=10
            logic_tree.data.min_duration=x[6]
            logic_tree.data.max_duration=x[7]
            logic_tree.data.max_end_time=x[0]
            
            if logic_tree.right !=None:
                self.updateBasePlanTimes(x,logic_tree.right)
            if logic_tree.left !=None:
                self.updateBasePlanTimes(x,logic_tree.left)
        
        # update B2
        elif logic_tree.id==13:
            logic_tree.data.id=11
            logic_tree.data.min_duration=x[8]
            logic_tree.data.max_duration=x[9]
            logic_tree.data.max_end_time=x[0]
            
            if logic_tree.right !=None:
                self.updateBasePlanTimes(x,logic_tree.right)
            if logic_tree.left !=None:
                self.updateBasePlanTimes(x,logic_tree.left)
        
        # update the end phase A
        elif logic_tree.id==99 or logic_tree.id==85 or logic_tree.id==71 or logic_tree.id==51 or logic_tree.id==37 or logic_tree.id==22 \
            or logic_tree.id==93 or logic_tree.id==79 or logic_tree.id==64 or logic_tree.id==45 or logic_tree.id==31 or logic_tree.id==15\
            or logic_tree.id==101 or logic_tree.id==95 or logic_tree.id==87 or logic_tree.id==81 or logic_tree.id==73 or logic_tree.id==67 \
            or logic_tree.id==53 or logic_tree.id==47 or logic_tree.id==39 or logic_tree.id==33 or logic_tree.id==24 or logic_tree.id==18:
                
                
            logic_tree.data.id=0
            #logic_tree.data.min_duration=x[8]
            #logic_tree.data.max_duration=x[9]
            logic_tree.data.max_end_time=x[0]
            
            if logic_tree.right !=None:
                self.updateBasePlanTimes(x,logic_tree.right)
            if logic_tree.left !=None:
                self.updateBasePlanTimes(x,logic_tree.left)

        elif logic_tree.visited_to_update_times==False and (logic_tree.data.type=='Ed' or logic_tree.data.type=='Dd' or logic_tree.data.type=='Pb'):
            #print("its ok")
            logic_tree.visited_to_update_times=True
            if logic_tree.right !=None:
                self.updateBasePlanTimes(x,logic_tree.right)
            if logic_tree.left !=None:
                self.updateBasePlanTimes(x,logic_tree.left) 
        
                
        # elif logic_tree.id==777 and logic_tree.visited_to_update_times==True :
        #     return 0    

            #for i,ph in enumerate(self.basic_phase):
                
                # # update A
                # if i==0:
                #     ph.id=0
                #     ph.min_duration=x[1]
                #     ph.max_duration=x[1]
                #     ph.max_end_time=x[0]
                
                # # update eqA
                # if i==1:
                #     ph.id=1
                #     ph.min_duration=x[2]
                #     ph.max_duration=x[3]
                #     ph.max_end_time=x[0]
                
                # # update E
                # if i==2:
                #     ph.id=2
                #     ph.min_duration=x[22]
                #     ph.max_duration=x[23]
                #     ph.max_end_time=x[0]
                
                # # update C
                # if i==3:
                #     ph.id=3
                #     ph.min_duration=x[10]
                #     ph.max_duration=x[11]
                #     ph.max_end_time=x[0]
                
                # # update D
                # if i==3:
                #     ph.id=7
                #     ph.min_duration=x[18]
                #     ph.max_duration=x[19]
                #     ph.max_end_time=x[0]
                              
                
                
            
                
                    
                    
        
            
        
            
        
            
        
        
            
    # def serveAllCrosswalks(self, logic, parent=[],index_refrence=[0] ,crosswalk_list=[],served_crosswalks=[]):

    #     if crosswalk_list==[]:
    #         crosswalk_list=copy(self.crosswalks)
    #         served_crosswalks=np.zeros(len(crosswalk_list))
    #     if logic.visited_to_update_pushbuttons==False:
    #         logic.visited_to_update_pushbuttons=True
        
    #     if logic.data.name[0]=='P':
    #         for i,crosswalk in enumerate(crosswalk_list):
    #             if  logic.data.green_vector[crosswalk.crosswalk_index]==1:
    #                  if served_crosswalks[i]==0:
    #                      crosswalk.first_node_served_in=logic.id
    #                      served_crosswalks[i]=1
                     
                         
    #     temp_crosswalk_list1=[]
    #     temp_crosswalk_list2=[]       

    #     if logic.right !=None and logic.right.visited_to_update_pushbuttons==False:
    #         logic.right, temp_crosswalk_list1=self.serveAllCrosswalks(logic.right,logic,index_refrence,crosswalk_list,served_crosswalks)
        
    #     if logic.left !=None and logic.left.visited_to_update_pushbuttons==False:
    #         logic.left, temp_crosswalk_list2=self.serveAllCrosswalks(logic.left,logic,index_refrence,crosswalk_list,served_crosswalks)
          
        
    #     temp=None
    #     if logic.data.name[0]=='P':
    #         pushbuttons_list=[]
    #         for i in range(len(crosswalk_list)):
    #             if logic.data.green_vector[crosswalk_list[i].crosswalk_index]==1:
    #                 if ((temp_crosswalk_list1 !=[] and temp_crosswalk_list1[i].is_served==False) or (temp_crosswalk_list2 !=[] and temp_crosswalk_list2[i].is_served==False))\
    #                     and logic.data.overlap_phase<=0:
    #                     crosswalk_list[i].is_served=True
    #                     if  logic.data.demand_detectors !=[] and crosswalk_list[i].is_continues_crossing==False and crosswalk_list[i].first_node_served_in==logic.id:
  
    #                         pushbutton_start_name="p_%s_s" % (temp_crosswalk_list1[i].name)
    #                         pushbutton_end_name="p_%s_e" % (temp_crosswalk_list1[i].name)
                            
    #                         pushbutton_start=PushButton(pushbutton_start_name,temp_crosswalk_list1[i].crosswalk_index,'start')
    #                         pushbutton_end=PushButton(pushbutton_end_name,temp_crosswalk_list1[i].crosswalk_index,'end')

    #                         pushbuttons_list.append(pushbutton_start)
    #                         pushbuttons_list.append(pushbutton_end)
    #         temp=self.createPushbuttons(logic,parent,pushbuttons_list,index_refrence)
    #     if temp !=None:
    #         print(pushbuttons_list)
    #         return temp,crosswalk_list
    #     else:
    #         return logic,crosswalk_list
       

                                

                                

                            

                                
                                
                                
                            
                                
                                
                                
                                
                            
                            
                            
            
        
          
           
           
           

           
        

        
            
            
                
                
                
                
                
           
         
           
    
        
        
            
        
        
              
           
        