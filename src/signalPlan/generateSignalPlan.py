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
import time
        
class Node(object):
    def __init__(self, id=-1, data=None):
        self.id=id
        self.data=data
        self.parent=[]
        self.left=None
        self.right=None
        self.visited_for_drawing=False
        self.visited_to_update_times=False # used in runLogic
        self.visited_for_inserting_ph=False
        self.visited_to_calc_cycle_maxEnd=False
        self.visited_for_copy=False
        self.visited_to_extract_branches=False
        self.branches_list=[]
        self.priority_phases_in_primary_branch=[]
        self.path_to_priority_phases_in_primary_branch=[]
        self.path_till_end=[] # the path from node to the end of the cycle without inserts
        # self.priority_phases_in_secondary_branch=[]
        # self.path_to_priority_phases_in_secondary_branch=[]
        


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
        self.last_activation_start=None # indicates the last activation time (related to the start activation time)

class ExtensionDetector(object):
    def __init__(self, name, distance_from_stl, movement_index,sim_duration):
        self.name=name
        self.type='Ed'
        self.distance_from_stl = distance_from_stl
        self.active=False
        self.movement_index=movement_index
        #self.swap_gap=3
        self.extension_time=0
        self.extention_unit=3
        self.length=3 # detector length 3m
        self.last_activation_start=None # indicates the last activation time (related to the start activation time)
        self.time_checked_and_not_active=np.zeros(sim_duration*2)
        self.is_found_in_the_last_ph=False # checks if this detector found in the last phase that serve this movement
    
    def IsActive(self,t):
        if self.active==False and self.is_found_in_the_last_ph==True:
            self.time_checked_and_not_active[t]=1
        return self.active
        
        
class PushButton(object):
    def __init__(self, name, crosswalk_index,side):
        self.name=name
        self.type='Pb'
        self.active=False
        self.crosswalk_index=crosswalk_index # the position of the related crosswalk in the green vector
        # the location of the crosswalk (start|end)
        self.side=side
        self.last_activation_start=None # indicates the last activation time (related to the start activation time)

class Preemption(object):
    def __init__(self, ph1_id, priority_type ,ph2_id=False):
        # in case of insert it takes the id of the adjacent phases,
        # in case of extention or early start ph1_id is the id of the main phse and
        # ph2_id not used for that it false
        self.name='D_Preemption'
        self.type='Preem'
        self.priority_type=priority_type # 'late_end' | 'insert' | 'early_start'
        self.ph1_id=ph1_id
        self.ph2_id=ph2_id
        
        
class InterStage(object):
    def __init__(self, inter_stage_matrix, ph1_id ,ph2_id):
        self.inter_stage_matrix=inter_stage_matrix
        self.ph1_id=ph1_id
        self.ph2_id=ph2_id
        self.IsActive=False


class Phase(object):
    def __init__(self, name, phase_id, min_duration, duration_time, green_vector,transit_type,term_degree):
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
         self.pushbuttons_start=[] # regular pushbuttons not for continues_crossing
         self.pushbuttons_end=[] # regular pushbuttons not for continues_crossing
         self.transit_type=transit_type # Regular phase | Transit Priority | Insert phase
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
         self.max_duration_overlap=None
         
         self.overlap_phase_1=None #if this phase is overlap=-1 (main) this parameter saves the overlap=1 phase
         self.overlap_phase_2=None #if this phase is overlap=-1 (main) this parameter saves the overlap=2 phase
         
         self.term_degree=term_degree # parameter incates if the order of termination the phases,#
         #wich means if ph1.term_degree<ph2.term_degree. that means we terminate phase 1 first 
         self.node_id=None
         self.next_phase_id=None # save the next phase Id (the current and the next phase not insert type)
         
         self.extend_first_phase=False # to identify AFA phase
         
         
         
         # these parameters used while running the logic:
         self.time_duration=0
         self.time_bigger_than_min=False #whithout considering the  detectors (for that it considered temp)
         self.time_bigger_than_max=False
         self.tremPhase_1=False # in case if the next phase don't have demand dete
         self.done=False
         self.term_to_phase=False
         self.term_to_insert=False
         self.term_to_node_id=None
         
         

    def Add_demand_detector (self, demand_detector):
        self.demand_detectors.append(demand_detector)
        
    def Add_extension_Detector (self, extension_detector):
        self.extension_detectors.append(extension_detector)
    
    def Add_pushbutton (self, pushbutton):
        self.pushbuttons_for_continues_crossing.append(pushbutton)
        
class InsertPhase(Phase):
    def __init__(self, name, phase_id, min_duration, duration_time, green_vector,transit_type, phase1_id, phase2_id, insert_degree):
        
        # Here we asume that the insert phase is with min_duration equals zero
        super().__init__(name, phase_id, 1, duration_time, green_vector,transit_type,None)
        
        # inset between phase 1 and phase 2
        self.phase1_id=phase1_id
        self.phase2_id=phase2_id
        self.early_start_time=None
        self.insert_degree=insert_degree # parameter indicates the which insert is preferred in case both can server the BRT vehicle
        # if iph1.insert_degree<iph2.insert_degree so the system will preferre iph1 for insert
        self.duplication_num=0
        
        
class Crosswalk(object):
    def __init__(self, name, length,pPedMaxRed, crosswalk_index, is_continues_crossing=False):
         self.name=name
         self.length=length
         self.pPedMaxRed=pPedMaxRed
         self.crosswalk_index=crosswalk_index # the position of the related crosswalk in the green vector
         self.is_served=False
         self.first_node_served_in=None
         self.is_continues_crossing=is_continues_crossing

class Movement(object):
    def __init__(self, name,movement_index , pCumPeriod, pReqCumDuration):
         self.name=name # the name of movements is a number that starts from 1
         self.movement_index=movement_index
         self.pCumPeriod=pCumPeriod # number of cycles to be considered in calculating the required green time
         self.pReqCumDuration=pReqCumDuration # green time required to this movement (in last  "pCumPeriod" cycles )
         self.cumulative_green_time=np.zeros(self.pCumPeriod)

class SignalPlan(object):
    def __init__(self, name,sim_duration):
        self.name=name
        self.max_cycle_length=None
        self.pPedMaxRed=None
        self.genome=None
        self.cycle_length=None
        # self.vehicle_movements_name=[]
        self.crosswalks=[]
        self.movements=[]
        self.BRT_movements=[]
        self.basic_phases=[]
        self.insert_phases=[]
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
        self.num_veh_movements=None
        self.num_ped_crosswalks=None
        self.sim_duration=sim_duration
        self.BrtLane_list=[]
        self.PC_NONE=999
        #self.current_phase=[]
        
        self.signal_indications=None
        self.active_Node=None # used in running the control logic to save the last node used
        self.active_interstage=np.array([]) # used in running the control logic to save the active interstage
        self.interstage_duration=0 # used in running the control logic to save the active interstage running time
        self.last_phase_id=-1
        self.last_active_phase=None
        self.last_node_id=-1
        self.comp=None
        self.last_running_phase=None
        #self.last_running_Node=None
        self.early_green=5
        
    def appendBrtApproach(self,BrtLane):
        self.BrtLane_list.append(BrtLane)
    
    def add_phase(self, phase):
        self.basic_phases.append(phase)
        
    def add_insert_phase(self, phase):
        self.insert_phases.append(phase)

    def signal_plan_evaluation (self):
        self.fitness=999

    def build_signal_plan_by_phenotype(self,phenotype,interstages_list,inter_green_time_matrix,genome,x_param=[]):
        self.genome=genome
        #print (phenotype)
        signal_plan_in_string=phenotype.split('\n')

        # check if all phases have all parameters else the signal plan is invalid
        last_phase=signal_plan_in_string[-1].strip()
        last_phase=last_phase[1:-1].split(',')

        
        if last_phase==['']:
            signal_plan_in_string.pop(-1)
            last_phase=signal_plan_in_string[-1]
            last_phase=last_phase[1:-1].split(',')
        
        if len(last_phase)<13:
            self.is_valid=False
            return 0
        
        # identify the max cycle time
        self.max_cycle_length=int(signal_plan_in_string[0]) #int(signal_plan_in_string[0][13:17])
        
        # is fixed cycle strategy
        if int(signal_plan_in_string[1].strip()[-1])==1:
            self.fixed_cycles=True
        else:
            self.fixed_cycles=False
        
        # identify the movements 
        #self.vehicle_movements_name=np.array(eval(signal_plan_in_string[2]))###############################
        vehicle_movements_details_list=np.array(eval(signal_plan_in_string[2]))
        for i in range(len(vehicle_movements_details_list)):
            if i%3==0:
                self.movements.append(Movement(vehicle_movements_details_list[i],int(i/3),vehicle_movements_details_list[i+1],vehicle_movements_details_list[i+2]))

        # initiate demand_detectors_list
        self.demand_detectors_list=[None]*len(self.movements)
        
        # initiate extension_detectors_list
        self.extension_detectors_list=[None]*len(self.movements)
        
        # interstages list got as an input
        self.interstages=interstages_list
        
        
        # pedestrian maximum red time
        self.pPedMaxRed=int(signal_plan_in_string[3])
        
        # identify the crosswalks and their length
        crosswalks_details_list=np.array(eval(signal_plan_in_string[4]))
        for i in range (len(crosswalks_details_list)):
            if i%2==0: 
                self.crosswalks.append(Crosswalk(str(crosswalks_details_list[i]),float(crosswalks_details_list[i+1]),self.pPedMaxRed,len(self.movements)+int(i/2)))

        
        self.pushbutton_start_list=[None]*len(self.crosswalks)
        self.pushbutton_end_list=[None]*len(self.crosswalks)

        # if to use the overlap method
        if int(signal_plan_in_string[5].strip()[-1])==1:
            self.is_use_overlap_method=True
        
        #  identify the crosswalks of the pedestrians' continues crossing
        if np.array(eval(signal_plan_in_string[6])).size !=0:
            continues_crossing_names=np.array(eval(signal_plan_in_string[6]))
            num_rows, num_cols = continues_crossing_names.shape
            for i in range(num_rows):
                for j, crosswlak in enumerate(self.crosswalks):
                    if continues_crossing_names[i][0]==crosswlak.name:
                        first_crosswlak=Crosswalk(str(crosswlak.name), crosswlak.length, crosswlak.pPedMaxRed , len(self.movements)+j, True)
                        self.crosswalks[j].is_continues_crossing=True
                    if continues_crossing_names[i][1]==crosswlak.name:
                        second_crosswlak=Crosswalk(str(crosswlak.name), crosswlak.length, crosswlak.pPedMaxRed, len(self.movements)+j, True)
                        self.crosswalks[j].is_continues_crossing=True
                self.continues_crossing.append([first_crosswlak,second_crosswlak])

        
        self.BRT_movements=np.array(eval(signal_plan_in_string[7]))###############################
        
        phases_srting_list=signal_plan_in_string[8:]
        
        # identify the phases in fixed cycle case
        if self.fixed_cycles:
            for index_ph,phase_i in enumerate(phases_srting_list):
            
                phase_i=phase_i.strip()
                # basuc phases list just include regular phases (not the insert phases)

                phase_i=phase_i[1:-1].split(',')
                if phase_i[14].strip() != 'Insert':
                    if self.basic_phases==[]:
                        phase_1_name="P_%s" %(phase_i[0])
                        phase_1_id=int(phase_i[1])
                        phase_1_min_duration=max(int(phase_i[2]),1)
                        phase_1_extension_time_0=0
                        phase_1_green_vector=np.array(eval(phase_i[13].lstrip().replace(' ', ',')))
                        phase_1_transit_type=phase_i[14].strip()
                        phase_1_term_degree=int(phase_i[15])
                        ph1=Phase(phase_1_name,phase_1_id,phase_1_min_duration,phase_1_extension_time_0,phase_1_green_vector,phase_1_transit_type,phase_1_term_degree)
                        self.add_phase(ph1)
                        
                        phase_2_name="P_eq%s" % (phase_i[0])
                        phase_2_id=int(phase_i[1])
                        phase_2_min_duration=1
                        phase_2_extension_time_0=int(phase_i[3])
                        phase_2_green_vector=phase_1_green_vector
                        phase_2_transit_type=phase_i[14].strip()
                        phase_2_term_degree=int(phase_i[15])
                        ph=Phase(phase_2_name,phase_2_id,phase_2_min_duration,phase_2_extension_time_0,phase_2_green_vector,phase_2_transit_type,phase_2_term_degree)
                    else:
                        phase_i_name="P_%s" %(phase_i[0])
                        phase_i_id=int(phase_i[1])
                        phase_i_min_duration=max(int(phase_i[2]),1)
                        phase_i_extension_time_0=int(phase_i[3])
                        phase_i_green_vector=np.array(eval(phase_i[13].lstrip().replace(' ', ',')))
                        phase_i_transit_type=phase_i[14].strip()
                        phase_i_term_degree=int(phase_i[15])
                        ph=Phase(phase_i_name,phase_i_id,phase_i_min_duration,phase_i_extension_time_0,phase_i_green_vector,phase_i_transit_type, phase_i_term_degree)
                        # ph.pushbutton_start=[None]*len(self.crosswalks)
                        # ph.pushbutton_end=[None]*len(self.crosswalks)
                
                    # start index of demand_detectors in the phase block defined in the grammar file
                    if index_ph>0:
                        j=4
                        for i in range(len(self.movements)-len(self.BRT_movements)):
                            if ph.green_vector[i]==1: 
                                if (int(phase_i[j]))==1:
                                    demand_detector_name="D_%d" % (self.movements[i].name)
                                    Di=DemandDetector(demand_detector_name,i)
                                    ph.Add_demand_detector(Di)
                                j+=1
                            if j>6: # end index of demand detectors
                                break
                    # start index of extension_detectors in the phase block defined in the grammar file
                    j=7
                    for i in range(len(self.movements)-len(self.BRT_movements)):
                        if ph.green_vector[i]==1:
                            if (int(phase_i[j]))==1:
                                extension_detector_name="E_%d" % (self.movements[i].name)
                                Ei=ExtensionDetector(extension_detector_name,int(phase_i[j+1]),i,self.sim_duration)
                                ph.Add_extension_Detector(Ei)
                            j+=2
                        if j>12: # end index of extension detectors
                            break
                    self.add_phase(ph)
            
                else:# fill the inset phases list
                    phase_i_name= "P_%s" % (phase_i[0])
                    phase_i_id=int(phase_i[1])
                    phase_i_min_duration=max(int(phase_i[2]),1)
                    phase_i_extension_time_0=int(phase_i[3])
                    phase_i_phase1_id=int(phase_i[4])
                    phase_i_phase2_id=int(phase_i[5])
                    phase_i_green_vector=np.array(eval(phase_i[13].lstrip().replace(' ', ',')))
                    phase_i_transit_type=phase_i[14].strip()
                    phase_i_insert_degree=int(phase_i[15])
                    insert_ph=InsertPhase(phase_i_name,phase_i_id,phase_i_min_duration,phase_i_extension_time_0,phase_i_green_vector,phase_i_transit_type,phase_i_phase1_id,phase_i_phase2_id,phase_i_insert_degree)
                    self.add_insert_phase(insert_ph)
                    
                    
            # adding the first phase to the end in case of fixed cycles         
            ph=Phase(self.basic_phases[0].name,self.basic_phases[0].id,1,999,self.basic_phases[0].green_vector,self.basic_phases[0].transit_type, self.basic_phases[0].term_degree)
            ph.term_degree=0
            self.add_phase(ph)

        # identify the phases in variable cycle case             
        if not self.fixed_cycles:
            for index_ph,phase_i in enumerate(phases_srting_list):
            
                phase_i=phase_i.strip()
                phase_i=phase_i[1:-1].split(',')
                
                if phase_i[14].strip() != 'Insert':
                    
                    # phase_i_name= "P_%s" % (phase_i[0])
                    # phase_i_id=int(phase_i[1])
                    # phase_i_min_duration=int(phase_i[2])
                    # phase_i_extension_time_0=int(phase_i[3])
                    # phase_i_green_vector=np.array(eval(phase_i[13].lstrip().replace(' ', ',')))
                    # phase_i_transit_type=phase_i[14].strip()
                    # phase_i_term_degree=int(phase_i[15])
                    # ph=Phase(phase_i_name,phase_i_id,phase_i_min_duration,phase_i_extension_time_0,phase_i_green_vector,phase_i_transit_type, phase_i_term_degree)
                    if self.basic_phases==[]:
                        phase_1_name="P_%s" %(phase_i[0])
                        phase_1_id=int(phase_i[1])
                        phase_1_min_duration=max(int(phase_i[2]),1)
                        phase_1_extension_time_0=0
                        phase_1_green_vector=np.array(eval(phase_i[13].lstrip().replace(' ', ',')))
                        phase_1_transit_type=phase_i[14].strip()
                        phase_1_term_degree=int(phase_i[15])
                        ph1=Phase(phase_1_name,phase_1_id,phase_1_min_duration,phase_1_extension_time_0,phase_1_green_vector,phase_1_transit_type,phase_1_term_degree)
                        self.add_phase(ph1)
                        
                        phase_2_name="P_eq%s" % (phase_i[0])
                        phase_2_id=int(phase_i[1])
                        phase_2_min_duration=1
                        phase_2_extension_time_0=int(phase_i[3])
                        phase_2_green_vector=phase_1_green_vector
                        phase_2_transit_type=phase_i[14].strip()
                        phase_2_term_degree=int(phase_i[15])
                        ph=Phase(phase_2_name,phase_2_id,phase_2_min_duration,phase_2_extension_time_0,phase_2_green_vector,phase_2_transit_type,phase_2_term_degree)
                    else:
                        phase_i_name="P_%s" %(phase_i[0])
                        phase_i_id=int(phase_i[1])
                        phase_i_min_duration=max(int(phase_i[2]),1)
                        phase_i_extension_time_0=int(phase_i[3])
                        phase_i_green_vector=np.array(eval(phase_i[13].lstrip().replace(' ', ',')))
                        phase_i_transit_type=phase_i[14].strip()
                        phase_i_term_degree=int(phase_i[15])
                        ph=Phase(phase_i_name,phase_i_id,phase_i_min_duration,phase_i_extension_time_0,phase_i_green_vector,phase_i_transit_type, phase_i_term_degree)
                        # ph.pushbutton_start=[None]*len(self.crosswalks)
                        # ph.pushbutton_end=[None]*len(self.crosswalks)
                    # start index of demand_detectors in the phase block defined in the grammar file
                    if index_ph>0:
                        j=4 
                        for i in range(len(self.movements)-len(self.BRT_movements)):
                            if ph.green_vector[i]==1: 
                                if (int(phase_i[j]))==1:
                                    demand_detector_name="D_%d" % (self.movements[i].name)
                                    Di=DemandDetector(demand_detector_name,i)
                                    ph.Add_demand_detector(Di)
                                j+=1
                            if j>6: # end index of demand detectors
                                break

                    # start index of extension_detectors in the phase block defined in the grammar file
                    j=7
                    for i in range(len(self.movements)-len(self.BRT_movements)):
                        if ph.green_vector[i]==1:
                            if (int(phase_i[j]))==1:
                                extension_detector_name="E_%d" % (self.movements[i].name)
                                Ei=ExtensionDetector(extension_detector_name,int(phase_i[j+1]),i,self.sim_duration)
                                ph.Add_extension_Detector(Ei)
                            j+=2
                        if j>12: # end index of extension detectors
                            break
                    self.add_phase(ph)
                else:# fill the inset phases list
                    phase_i_name= "P_%s" % (phase_i[0])
                    phase_i_id=int(phase_i[1])
                    phase_i_min_duration=max(int(phase_i[2]),1)
                    phase_i_extension_time_0=int(phase_i[3])
                    phase_i_phase1_id=int(phase_i[4])
                    phase_i_phase2_id=int(phase_i[5])
                    phase_i_green_vector=np.array(eval(phase_i[13].lstrip().replace(' ', ',')))
                    phase_i_transit_type=phase_i[14].strip()
                    phase_i_insert_degree=int(phase_i[15])
                    insert_ph=InsertPhase(phase_i_name,phase_i_id,phase_i_min_duration,phase_i_extension_time_0,phase_i_green_vector,phase_i_transit_type,phase_i_phase1_id,phase_i_phase2_id,phase_i_insert_degree)
                    self.add_insert_phase(insert_ph)

        
        # update number of vehicle movements and crosswalks
        self.num_veh_movements=np.size(self.movements)
        self.num_ped_crosswalks=np.size(self.crosswalks)
        self.signal_indications=np.zeros((self.num_veh_movements+self.num_ped_crosswalks,2*self.sim_duration))
        self.comp=[None]*self.num_veh_movements

        # check if all movements are served by this plan
        green_vector_check=np.zeros(self.num_veh_movements+self.num_ped_crosswalks)
        for ph in  (self.basic_phases):
            green_vector_check+=ph.green_vector
            #print(green_vector_check)
        if 0 in green_vector_check:
            self.is_valid=False
            

        #for i in range
        
   
        
        # delete the phases if it found more than one time
        phases_name=[]
        i=0
        if  self.fixed_cycles:
            while i<len(self.basic_phases)-1:
                ph=self.basic_phases[i]
                #print(ph.name)
                if (ph.name in phases_name)==False:
                    phases_name.append(ph.name)
                    i+=1
                else:
                    self.basic_phases.pop(i)
            
            # for ph in (self.basic_phases[:-1]):
            #     if (ph.name in phases_name)==False:
            #         phases_name.append(ph.name)
            #         i+=1
            #     else:
            #         self.basic_phases.pop(i)
        
        if not self.fixed_cycles:
            while i<len(self.basic_phases):
                ph=self.basic_phases[i]
                #print(ph.name)
                if (ph.name in phases_name)==False:
                    phases_name.append(ph.name)
                    i+=1
                else:
                    self.basic_phases.pop(i)
            
            # for ph in  self.basic_phases:
            #     print(ph.name)
            #     if (ph.name in phases_name)==False:
            #         phases_name.append(ph.name)
            #         i+=1
            #     else:
            #         self.basic_phases.pop(i)
                    #pass
                    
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
        # aha=copy.deepcopy(self.basic_phases[5])
        # self.basic_phases[5]=copy.deepcopy(self.basic_phases[4])
        # self.basic_phases[4]=aha
        # identifying the overlap phases 
        if self.is_use_overlap_method:
            for i in range(len(self.basic_phases)):
               
                if len(self.basic_phases[i].extension_detectors)==2 and (i+2) < len(self.basic_phases) and self.basic_phases[i].transit_type=='Regular':
                    if ((self.basic_phases[i+1].green_vector[self.basic_phases[i].extension_detectors[0].movement_index]==1 and self.basic_phases[i+1].transit_type=='Regular') \
                        or (self.basic_phases[i+2].green_vector[self.basic_phases[i].extension_detectors[0].movement_index]==1 and self.basic_phases[i+2].transit_type=='Regular' ))\
                        and ((self.basic_phases[i+1].green_vector[self.basic_phases[i].extension_detectors[1].movement_index]==1 and self.basic_phases[i+1].transit_type=='Regular')\
                        or (self.basic_phases[i+2].green_vector[self.basic_phases[i].extension_detectors[1].movement_index]==1 and self.basic_phases[i+2].transit_type=='Regular' )):
                            
                            if self.basic_phases[i+1].green_vector[self.basic_phases[i].extension_detectors[0].movement_index]==1:
                                self.basic_phases[i].overlap_phase=-1
                                self.basic_phases[i+1].overlap_phase=1
                                self.basic_phases[i+2].overlap_phase=2
                                
                                self.basic_phases[i+1].demand_detectors=[]
                                self.basic_phases[i+2].demand_detectors=[]
                                
                                
                            elif self.basic_phases[i+1].green_vector[self.basic_phases[i].extension_detectors[1].movement_index]==1:
                                extension_detector_0=self.basic_phases[i].extension_detectors[1]
                                self.basic_phases[i].extension_detectors[1]=self.basic_phases[i].extension_detectors[0]
                                self.basic_phases[i].extension_detectors[0]=extension_detector_0
                                self.basic_phases[i].overlap_phase=-1
                                self.basic_phases[i+1].overlap_phase=1
                                self.basic_phases[i+2].overlap_phase=2
                                
                                self.basic_phases[i+1].demand_detectors=[]
                                self.basic_phases[i+2].demand_detectors=[]
                            break
        


        # identefiy the extension detectors that found in the last phase that serve any movement
        if self.is_valid:
            temp_greem_vector=np.zeros(self.num_veh_movements+self.num_ped_crosswalks)
            self.basic_phases.reverse()
            for i,ph in enumerate(self.basic_phases):
                for Ed in ph.extension_detectors:
                    if temp_greem_vector[Ed.movement_index]==0:
                        Ed.is_found_in_the_last_ph=True
                if ph.overlap_phase<=0:
                   temp_greem_vector+=ph.green_vector
            self.basic_phases.reverse()
            
            
            
        #  identify the phases that can serve the continues crossing
        if self.continues_crossing !=[] and self.is_valid:
            # to prevent adding the same phase twice in case it serve the more than continues crossing case
            check_index=0
            for crosswlaks in self.continues_crossing:
                if self.fixed_cycles:
                    for i in range (1,len(self.basic_phases)-1):
                        if self.basic_phases[i].green_vector[crosswlaks[0].crosswalk_index]==1 and self.basic_phases[i].green_vector[crosswlaks[1].crosswalk_index]==1\
                            and self.basic_phases[i].overlap_phase <=0:
                            if i==1:
                                crosswlaks[0].is_served=True
                                crosswlaks[1].is_served=True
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
        
        # add the first phase to the end in case the signal plan with variable cycle length and the first phase is Priority type (equivalent BFA)
        if self.is_valid and not self.fixed_cycles and self.basic_phases[0].transit_type == 'Priority' and self.genome[0]%2==0: 
        
            ph=Phase(self.basic_phases[0].name,self.basic_phases[0].id,1,999,self.basic_phases[0].green_vector,self.basic_phases[0].transit_type, self.basic_phases[0].term_degree)
            ph.max_end_time=self.cycle_length
            ph.max_duration=999
            ph.term_degree=0
            ph.extension_detectors=copy.copy(self.basic_phases[1].extension_detectors)
            self.add_phase(ph)
        
        
        ### delete phases that part of complete phases
        if self.is_valid:
            i=0
            while i<len(self.basic_phases)-1:
                delete_phase=False
                if i>0:
                    ph=self.basic_phases[i]
                    if ph.overlap_phase !=-1 and ph.overlap_phase !=1:
                        if i+2< len(self.basic_phases) and np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+1].id],1)==0:     
                            for j in range (len(self.basic_phases[i].green_vector)):
                                if self.basic_phases[i].green_vector[j]==1 and self.basic_phases[i+1].green_vector[j]==0 and self.basic_phases[i+2].green_vector[j]==0:
                                    for k in range(len(self.basic_phases[i+2].green_vector)):    

                                        
                                        if self.basic_phases[i].green_vector[k]==0 and self.basic_phases[i+1].green_vector[k]==0 and self.basic_phases[i+2].green_vector[k]==1:
                                            if inter_green_time_matrix[j][k] > np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+1].id],1) + self.basic_phases[i+1].min_duration + np.size(self.interstages[self.basic_phases[i+1].id][self.basic_phases[i+2].id],1):
                                                self.basic_phases.pop(i+1)
                                                delete_phase=True
                                                break
                                if delete_phase==True:
                                    break

                        elif i+2==len(self.basic_phases) and np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+1].id],1)==0:
                            for j in range (len(self.basic_phases[i].green_vector)):
                                if self.basic_phases[i].green_vector[j]==1 and self.basic_phases[i+1].green_vector[j]==0 and self.basic_phases[0].green_vector[j]==0:
                                    for k in range(len(self.basic_phases[0].green_vector)):    
                                        if self.basic_phases[i].green_vector[k]==0 and self.basic_phases[i+1].green_vector[k]==0 and self.basic_phases[0].green_vector[k]==1:
                                            if inter_green_time_matrix[j][k] > np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+1].id],1) + self.basic_phases[i+1].min_duration + np.size(self.interstages[self.basic_phases[i+1].id][self.basic_phases[0].id],1):
                                                self.basic_phases.pop(i+1)
                                                delete_phase=True
                                                break
                                if delete_phase==True:
                                    break

                    elif ph.overlap_phase ==1:
                        if i+3< len(self.basic_phases) and np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+2].id],1)==0:
                            for j in range (len(self.basic_phases[i].green_vector)):
                                if self.basic_phases[i].green_vector[j]==1 and self.basic_phases[i+2].green_vector[j]==0 and self.basic_phases[i+3].green_vector[j]==0:
                                    for k in range(len(self.basic_phases[i+3].green_vector)):    
                                        if self.basic_phases[i].green_vector[k]==0 and self.basic_phases[i+2].green_vector[k]==0 and self.basic_phases[i+3].green_vector[k]==1:
                                            if inter_green_time_matrix[j][k] > np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+2].id],1) + self.basic_phases[i+2].min_duration + np.size(self.interstages[self.basic_phases[i+2].id][self.basic_phases[i+3].id],1):
                                                self.basic_phases.pop(i+2)
                                                delete_phase=True
                                                break
                                if delete_phase==True:
                                    break
                        elif i+3==len(self.basic_phases) and np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+2].id],1)==0:
                            for j in range (len(self.basic_phases[i].green_vector)):
                                if self.basic_phases[i].green_vector[j]==1 and self.basic_phases[i+2].green_vector[j]==0 and self.basic_phases[0].green_vector[j]==0:
                                    for k in range(len(self.basic_phases[0].green_vector)):    
                                        if self.basic_phases[i].green_vector[k]==0 and self.basic_phases[i+2].green_vector[k]==0 and self.basic_phases[0].green_vector[k]==1:
                                            if inter_green_time_matrix[j][k] > np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+2].id],1) + self.basic_phases[i+2].min_duration + np.size(self.interstages[self.basic_phases[i+2].id][self.basic_phases[0].id],1):
                                                self.basic_phases.pop(i+2)
                                                delete_phase=True
                                                break
                                if delete_phase==True:
                                    break
                if delete_phase==False:
                    i+=1

 
        # self.basic_phases[-1].green_vector[6]=0
        # self.basic_phases[-1].green_vector[7]=0
        # self.basic_phases[-1].transit_type='Regular'
        
        
        if self.is_valid:
            # update minimum and calculate maximum duration of each phase in order to sereved the pedestrians
            for i,ph in enumerate(self.basic_phases):
                for crosswalk in self.crosswalks:
                    if ph.green_vector[crosswalk.crosswalk_index]==1 and not(i==1) and ph.continues_crossing_phase==True:
                        if ph.max_crossing_distance <crosswalk.length:
                            ph.max_crossing_distance=crosswalk.length
                            
                if ph.min_duration < math.ceil(ph.max_crossing_distance/self.default_walking_speed):# and ph.continues_crossing_phase:
                    ph.min_duration=math.ceil(ph.max_crossing_distance/self.default_walking_speed)
                if  i==0 and ph.max_end_time<ph.min_duration:
                    ph.max_end_time=ph.min_duration
                    
                if (self.fixed_cycles or self.basic_phases[0].transit_type=='Priority')  and i==len(self.basic_phases)-1:
                    if self.basic_phases[0].min_duration>6:
                        ph.min_duration=self.basic_phases[0].min_duration-6
                        self.basic_phases[0].min_duration=6
                        self.basic_phases[0].max_duration=6
                    
                if ph.continues_crossing_phase==False:
                    ph.max_duration=ph.min_duration+ph.extension_time_0
                
                if  i>0 and self.basic_phases[i-1].continues_crossing_phase==True:
                    
                    if ph.max_duration>self.basic_phases[i-1].min_duration:
                        self.basic_phases[i-1].max_duration=ph.max_duration
                    else:
                        ph.max_duration=self.basic_phases[i-1].min_duration
                        self.basic_phases[i-1].max_duration=self.basic_phases[i-1].min_duration
                
                # if there is no extension detector there is no need for extra time (than the min)
                if self.basic_phases[i].extension_detectors==[] and  self.basic_phases[i].max_duration> self.basic_phases[i].min_duration:
                    self.basic_phases[i].max_duration=self.basic_phases[i].min_duration
                
                if ph.overlap_phase==-1:
                    ph.overlap_phase_1=self.basic_phases[i+1]
                    ph.overlap_phase_2=self.basic_phases[i+2]
            
            if self.basic_phases[-1].id==self.basic_phases[0].id:
                self.basic_phases[-1].max_duration=self.basic_phases[-1].min_duration  
            #calculate actual cycle length
            if self.is_valid:
                self.cycle_length=self.calcCycleLength()
                
            
            # update the max end time
            
            # self.basic_phases[0].min_duration=self.basic_phases[0].max_duration
            # self.basic_phases[1].min_duration=self.basic_phases[1].max_duration 
            # self.basic_phases[2].min_duration=self.basic_phases[2].max_duration 
            # self.basic_phases[3].min_duration=self.basic_phases[3].max_duration 
            # self.basic_phases[4].min_duration=self.basic_phases[4].max_duration
            # self.basic_phases[5].min_duration=self.basic_phases[5].max_duration
            
            
            
            if self.is_valid:
                self.updateMaxEndTime()
                #cycle, tt= self.clacCycleLengthMaxEndTime(self.logic)
                # cycle_check=0
                # for i,ph in enumerate(self.basic_phases):
                #     if ph.max_duration<999:
                #         cycle_check+=ph.max_duration
                #     else:
                #         cycle_check+=ph.min_duration
                #     if i<len(self.basic_phases)-1:
                #         cycle_check+=np.size(self.interstages[ph.id][self.basic_phases[i+1].id],1)
                #     else:
                #         cycle_check+=np.size(self.interstages[ph.id][self.basic_phases[0].id],1)
                # if  cycle_check !=self.cycle_length:
                #     print ('tgdfhjrsthpitjhdghidrjepgdergp[oeprfhjp')
            

                
                
            # update the next phase id for all phases and the max_duration overlap
            for i,ph in enumerate(self.basic_phases):
                if i==0:
                    ph.next_phase_id=self.basic_phases[2].id
                elif ph.overlap_phase !=1 and ph.continues_crossing_phase==False:
                    if i !=(len(self.basic_phases)-1):
                        ph.next_phase_id=self.basic_phases[i+1].id
                    else:
                        ph.next_phase_id=self.basic_phases[0].id
                        
                    if self.basic_phases[i-1].continues_crossing_phase==True:
                        self.basic_phases[i-1].next_phase_id=ph.next_phase_id
                    if ph.overlap_phase ==2:
                        self.basic_phases[i-1].next_phase_id=ph.next_phase_id
            
            # update the max_duration overlap
            for i,ph in enumerate(self.basic_phases):  
                
                if ph.overlap_phase==-1:
                   
                    try:
                        ph.max_duration_overlap=ph.max_duration+max(self.IsgDuration(self.interstages[ph.id][self.basic_phases[i+1].id]) + self.basic_phases[i+1].max_duration + self.IsgDuration(self.interstages[self.basic_phases[i+1].id][self.basic_phases[i+1].next_phase_id]),\
                                                self.IsgDuration(self.interstages[ph.id][self.basic_phases[i+2].id]) + self.basic_phases[i+2].max_duration + self.IsgDuration(self.interstages[self.basic_phases[i+2].id][self.basic_phases[i+2].next_phase_id]))-\
                                            max(self.IsgDuration(self.interstages[ph.id][self.basic_phases[i+1].id]) +  self.IsgDuration(self.interstages[self.basic_phases[i+1].id][self.basic_phases[i+1].next_phase_id]),\
                                                self.IsgDuration(self.interstages[ph.id][self.basic_phases[i+2].id]) +  self.IsgDuration(self.interstages[self.basic_phases[i+2].id][self.basic_phases[i+2].next_phase_id]))
                
                        
                    except Exception:
                         self.is_valid=False
                
                if ph.overlap_phase==1:
                   ph.max_duration_overlap=0
                if ph.overlap_phase==2:
                   ph.max_duration_overlap=0
             

                
              
            # building the logic tree (without inserts)
            if self.is_valid:
                self.logic=self.createControlLogic()
                if self.logic.parent !=[]:
                    self.logic.parent=[]
                
            # add the insert phases to the logic tree
            if self.is_valid and self.insert_phases !=[]:
                phases_id=[]
                for ph in self.basic_phases:
                    if ph.id not in phases_id and ph.overlap_phase==0:
                        phases_id.append(ph.id)
                if self.basic_phases[0].transit_type=='Priority':
                    phases_id.pop(0) # after first phase there is no insert
                #print(phases_id)
                    
                inserts_id=[]
                for i,iph in enumerate(self.insert_phases):
                    phase1_index=iph.phase1_id%len(phases_id)
                    iph.phase1_id=phases_id[phase1_index]
                    if iph.phase1_id not in inserts_id:
                        inserts_id.append(iph.phase1_id)
                        for j in range(len(self.basic_phases)-1):
                            if iph.phase1_id==self.basic_phases[j].id and self.basic_phases[j+1].id != iph.phase1_id:
                                iph.phase2_id=self.basic_phases[j+1].id
                    else:
                        self.insert_phases.pop(i)
                iph_new_list=[]
                for i,iph in enumerate(self.insert_phases):
                    for j in range(len(self.basic_phases)-1):
                        if iph.phase1_id==self.basic_phases[j].id and self.basic_phases[j].continues_crossing_phase==False and self.basic_phases[j].demand_detectors !=[]:
                            if (j>0 and self.basic_phases[j-1].continues_crossing_phase==False and not(self.basic_phases[j-1].id==self.basic_phases[0].id and self.basic_phases[j-1].transit_type=='Priority'))\
                                and self.basic_phases[j+1].id !=iph.phase1_id:
                                    iph_new=copy.deepcopy(iph)
                                    iph_new.duplication_num+=1
                                    iph_new.phase1_id=self.basic_phases[j-1].id
                                    iph_new.phase2_id=self.basic_phases[j+1+iph.duplication_num].id
                                    if iph_new.phase1_id not in inserts_id:
                                        iph_new_list.append(iph_new)
                                        self.add_insert_phase(iph_new)
                                        
                            elif (j>1 and self.basic_phases[j-1].continues_crossing_phase==True and not(self.basic_phases[j-2].id==self.basic_phases[0].id and self.basic_phases[j-2].transit_type=='Priority'))\
                                and self.basic_phases[j+1].id !=iph.phase1_id:
                                    iph_new=copy.deepcopy(iph)
                                    iph_new.duplication_num+=1
                                    iph_new.phase1_id=self.basic_phases[j-2].id
                                    iph_new.phase2_id=self.basic_phases[j+1+iph.duplication_num].id
                                    if iph_new.phase1_id not in inserts_id:
                                        iph_new_list.append(iph_new)
                                        self.add_insert_phase(iph_new)
            
                # for iph_new in iph_new_list:
                #     self.add_insert_phase(iph_new)
                                    
                                    
                    
                            
                        
                    
                    # phase2_index=iph.phase2_id%len(phases_id)
                    
                    # if phase1_index > phase2_index:
                    #     swap=phase1_index
                    #     phase1_index=phase2_index
                    #     phase2_index=swap
                    # # checks if there is an insert phase between the same phases already
                    # if phase1_index*10+phase2_index in inserts_id or phase1_index==phase2_index :
                    #     phase1_index=-999
                    #     phase2_index=-999
                    #     iph.phase1_id=-99
                    #     iph.phase2_id=-99
                    # else:
                    #     inserts_id.append(phase1_index*10+phase2_index)
                    #     iph.phase1_id=phases_id[phase1_index]
                    #     iph.phase2_id=phases_id[phase2_index]
                    

                        
                self.insertPhases(self.logic)

            # add to the logic the extension phase for transit priority (AFA)
            if self.is_valid:
                # add to the logic the extension phase for transit priority (AFA)
                
                self.addExtensionPriorityPhase(self.logic)
            
                self.updateNodeId(self.logic,[0])
                # used in running the control logic
                #self.active_Node=copy.deepcopy(self.logic)
                
                ### update signal plan parameters
                # x=np.array([0,195,130,2,0,6,0,1,1,3,1,3,1,2,1,1,6,17,62,10,10,2,16,87,10,7,130,254,20,27,254,20,1,2,3,1,2,0,0,2,34,75,35,73,22,1,0,1,1])
                if len(x_param) !=0:
                    self.updateBasePlanTimes(x_param)
                    #cycle=self.clacCycleLengthMaxEndTime(self.logic)
                    #self.cycle_length=cycle
                    #print(self.cycle_length)
                self.detectBranchesForEachPhase(self.logic)
                
                
                
                self.active_Node=copy.deepcopy(self.logic)
                

                # self.active_Node=self.deepCopyLogic(self.logic)
                # self.detectBranchesForEachPhase(self.active_Node)
                
                
                #activeNode=self.active_Node
                #self.drawLogic(activeNode)
                #self.graph.view("C:/Users/smahmudk/OneDrive - Technion/Desktop/Phd/AfterCandincyExam/Code/GE - Transit priority/results/%d" %(time.time()))
                # cycle=self.clacCycleLengthMaxEndTime(self.logic)
                # print(cycle)

            
    def calcCycleLength(self):
        cycle_length=0
        i=0
        phases_indexes=[]
        total_interstages_length=0
        temp_iter=0
        while i<len(self.basic_phases) and temp_iter<100:
            temp_iter+=1
            if self.basic_phases[i].overlap_phase==0 and self.basic_phases[i].pushbuttons_for_continues_crossing==[] and self.basic_phases[i].continues_crossing_phase==False:# \
                #and not (self.fixed_cycles and i==len(self.basic_phases)-1):
                phases_indexes.append(i)    
                if i+1<len(self.basic_phases):
                    add_to_cycle=self.basic_phases[i].max_duration+np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+1].id],1)
                    cycle_length+=add_to_cycle
                    total_interstages_length+=np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[i+1].id],1)
                else:
                    add_to_cycle=self.basic_phases[i].max_duration+np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[0].id],1)
                    cycle_length+=add_to_cycle
                    total_interstages_length+=np.size(self.interstages[self.basic_phases[i].id][self.basic_phases[0].id],1)
                # if add_to_cycle>999:
                #     print('fghfghfghfghfgh')
                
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
            if self.basic_phases[-1].id==self.basic_phases[0].id:
                self.basic_phases[-1].max_duration=999
            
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
    
    # def deepCopyList(self,baseList):
    #     copiedList=[None]*len(baseList)
    #     for i,element in enumerate(baseList):
    #         copiedList[i]=copy.deepcopy(element)
    #     return  copiedList    
         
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
        
        index=pushbuttons_list[j].crosswalk_index-len(self.movements)
        
        if self.pushbutton_start_list[index]==None and pushbuttons_list[j].side=='start':
            self.pushbutton_start_list[index]=pushbuttons_list[j]
            # temp.right.data.pushbuttons_start.append(pushbuttons_list[j])
            
        if self.pushbutton_end_list[index]==None and pushbuttons_list[j].side=='end':
            self.pushbutton_end_list[index]=pushbuttons_list[j]
            # temp.right.data.pushbuttons_end.append(pushbuttons_list[j])
            # print('yesss')
        
        if  pushbuttons_list[j].side=='start':
            phase_node.data.pushbuttons_start.append(pushbuttons_list[j])
        
        if  pushbuttons_list[j].side=='end':
            phase_node.data.pushbuttons_end.append(pushbuttons_list[j])

        if j<(len(pushbuttons_list)-1):
            temp.left=self.createPushbuttons(phase_node,tree,pushbuttons_list,index_refrence,j+1)
            index=pushbuttons_list[j].crosswalk_index-len(self.movements)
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
        
        index=phase_node.data.pushbuttons_for_continues_crossing[j].crosswalk_index-len(self.movements)
        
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
            self.extension_detectors_list[phase_node.data.extension_detectors[j].movement_index]=copy.deepcopy(phase_node.data.extension_detectors[j])
            self.extension_detectors_list[phase_node.data.extension_detectors[j].movement_index].is_found_in_the_last_ph=True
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
            self.extension_detectors_list[phase_node.data.extension_detectors[0].movement_index]=copy.deepcopy(phase_node.data.extension_detectors[0])
            self.extension_detectors_list[phase_node.data.extension_detectors[0].movement_index].is_found_in_the_last_ph=True
            
        if self.extension_detectors_list[phase_node.data.extension_detectors[1].movement_index]==None:
            self.extension_detectors_list[phase_node.data.extension_detectors[1].movement_index]=copy.copy(phase_node.data.extension_detectors[1])
            self.extension_detectors_list[phase_node.data.extension_detectors[1].movement_index].is_found_in_the_last_ph=True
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
                            #pushbutton_start_name="p_%s_s" % (temp_crosswalk_list[r].name)
                            pushbutton_end_name="p_%s_e" % (temp_crosswalk_list[r].name)
                            #pushbutton_list.append(PushButton(pushbutton_start_name, temp_crosswalk_list[r].crosswalk_index,'start'))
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
    
    # def calcBrachesDepthInLogic(self,logic, numPhasesInBranches=np.zeros(0), branch_num=0):
    #     # this function calculates the phases number in each branch in the logic
        
    #     #global numPhasesInBranches
        
    #     if len(numPhasesInBranches)==0:
    #         max_branch_num=pow(2,len(self.basic_phases))
    #         numPhasesInBranches=np.zeros(max_branch_num)
        
    #     if logic.data.type=='Ph':
    #         #print(logic.id)
    #         if logic.data.overlap_phase<=0:
    #             numPhasesInBranches[branch_num]+=1
    #             self.calcBrachesDepthInLogic(logic.right,numPhasesInBranches,branch_num)
    #         else:
    #             self.calcBrachesDepthInLogic(logic.right,numPhasesInBranches,branch_num)
        
    #     elif  logic.data.type=='Dd':
    #         if logic.right.id != logic.left.right.id:
    #             self.calcBrachesDepthInLogic(logic.right,numPhasesInBranches,branch_num)
    #             branch_num+=1
    #             self.calcBrachesDepthInLogic(logic.left,numPhasesInBranches,branch_num)
    #         else:
    #             self.calcBrachesDepthInLogic(logic.left,numPhasesInBranches,branch_num)
        
    #     elif  logic.data.type=='Pb':
    #         if logic.right.id != logic.left.right.id:
    #             self.calcBrachesDepthInLogic(logic.right,numPhasesInBranches,branch_num)
    #             branch_num+=1
    #             #print(branch_num)
    #             self.calcBrachesDepthInLogic(logic.left,numPhasesInBranches,branch_num)
    #         else:
    #             self.calcBrachesDepthInLogic(logic.left,numPhasesInBranches,branch_num)
                
    #     elif  logic.data.type=='Ed':
    #             self.calcBrachesDepthInLogic(logic.left,numPhasesInBranches,branch_num)
    #     elif  logic.data.type=='end':
    #         pass
    #         #print (branch_num)
    #         #return numPhasesInBranches
    
    def insertPhases(self,logic,ph1=None,cum_min_time=0):
        # 1) if fixed cycles or vairiable cycle case, if the first phase (for example A) 
        #  type is priority (not regular) so the system will generate new phase (AFA) to extend the first
        #  phase for the transit priority procces. for that there is no regular insert (iA) after the first phase 
        #  otherwise (if the phase type is regular) can be insert (in fixed cycle the insert after eqA)
        # 2) if the transit movement (of the related insert phase) found in the adjacent phases (ph1, ph2) don't insert
        # 3) if one of the adjacent phases type is "priority" don't insert
        # 4) to check the time gap between the two phases allows insert. if no don't inset
        temp=[]
    
        if logic.data.type=='end':
            return 0
        
        if logic.data.type=='Ph' and logic.visited_for_inserting_ph==False:
            logic.visited_for_inserting_ph=True
            if logic.data.transit_type !='Insert':
                cum_min_time+=logic.data.min_duration
                if (self.fixed_cycles==0) or (logic.parent !=[]):
                    ph1=logic.data   
                    if logic.right.data.type=='Ph' and logic.right.data.transit_type != 'Insert':
                        ph2=logic.right.data
                        for iph in self.insert_phases:
                            if iph.phase1_id==ph1.id and iph.phase2_id==ph2.id:
                                
                                check_insert=True # check if the transit movement found in ph1 and ph2 or not
                                inter_green_time_ph1_iph=self.interstages[ph1.id][iph.id].shape[1]
                                inter_green_time_iph_ph2=self.interstages[iph.id][ph2.id].shape[1]                               
                                if ph2.max_end_time-ph2.min_duration-cum_min_time < inter_green_time_ph1_iph+inter_green_time_iph_ph2+iph.min_duration:
                                    check_insert=False
                                elif ph1.transit_type=='Priority' or ph2.transit_type=='Priority' or ph1.overlap_phase ==-1:# or ph2.overlap_phase ==1 or ph2.overlap_phase ==2:
                                    check_insert=False
                                else:
                                    for BRT_movement_index in self.BRT_movements:
                                        if  iph.green_vector[BRT_movement_index-1]==1 and ph1.green_vector[BRT_movement_index-1]==1:
                                            check_insert=False
                                        if  iph.green_vector[BRT_movement_index-1]==1 and ph2.green_vector[BRT_movement_index-1]==1:
                                            check_insert=False
                                    
                                if check_insert==True:
                                    iph.early_start_time=cum_min_time+inter_green_time_ph1_iph
                                    iph.max_end_time=ph2.max_end_time-ph2.min_duration-inter_green_time_iph_ph2
                                    D_preemption=Preemption(ph1.id,'insert',ph2.id)
                                    temp=Node(logic.right.id,copy.deepcopy(D_preemption))
                                    temp.right=Node(logic.right.id,copy.deepcopy(iph))
                                    temp.right.parent.append(temp)
                                    temp.parent.append(logic)
                                    
                                    temp.left= self.deepCopyLogic(logic.right)
                                    #temp.left= copy.deepcopy(logic.right)

                                    for i,node in enumerate(logic.right.parent):
                                        if node.data.name == logic.data.name:
                                            logic.right.parent[i]=temp.right
                                            
        
                                    temp.right.right=logic.right
                                    logic.right=temp 
                        cum_min_time+=self.interstages[ph1.id][ph2.id].shape[1]
                        ph1=ph2
            self.insertPhases(logic.right,ph1,cum_min_time)
        
        if logic.data.type=='Ed' and logic.visited_for_inserting_ph==False:
            logic.visited_for_inserting_ph=True
            if logic.left.data.type=='Ph' and logic.left.data.transit_type != 'Insert':
                ph2=logic.left.data
                for iph in self.insert_phases:
                    if iph.phase1_id==ph1.id and iph.phase2_id==ph2.id:
                        
                        check_insert=True # check if the transit movement found in ph1 and ph2 or not
                        inter_green_time_ph1_iph=self.interstages[ph1.id][iph.id].shape[1]
                        inter_green_time_iph_ph2=self.interstages[iph.id][ph2.id].shape[1]                               
                        if ph2.max_end_time-ph2.min_duration-cum_min_time < inter_green_time_ph1_iph+inter_green_time_iph_ph2+iph.min_duration:
                            check_insert=False
                        elif ph1.transit_type=='Priority' or ph2.transit_type=='Priority' or ph1.overlap_phase ==-1:# or ph2.overlap_phase ==1 or ph2.overlap_phase ==2:
                            check_insert=False
                        # else:
                        #     for BRT_movement_index in self.BRT_movements:
                        #         if  iph.green_vector[BRT_movement_index-1]==1 and ph1.green_vector[BRT_movement_index-1]==1:
                        #             check_insert=False
                        #         if  iph.green_vector[BRT_movement_index-1]==1 and ph2.green_vector[BRT_movement_index-1]==1:
                        #             check_insert=False
                        if check_insert==True:
                            iph.early_start_time=cum_min_time+inter_green_time_ph1_iph
                            iph.max_end_time=ph2.max_end_time-ph2.min_duration-inter_green_time_iph_ph2
                            D_preemption=Preemption(ph1.id,'insert',ph2.id)
                            temp=Node(logic.left.id,copy.deepcopy(D_preemption))
                            temp.right=Node(logic.left.id,copy.deepcopy(iph))
                            temp.right.parent.append(temp)
                            temp.parent.append(logic)
                            
                            temp.left= self.deepCopyLogic(logic.left)
                            #temp.left= copy.deepcopy(logic.left)
                            
                            
                            for i,node in enumerate(logic.left.parent):
                                if node.data.name == logic.data.name:
                                    logic.left.parent[i]=temp.right

                            temp.right.right=logic.left
                            logic.left=temp 
                            
                cum_min_time+=self.interstages[ph1.id-1][ph2.id-1].shape[1]
                ph1=ph2
            self.insertPhases(logic.left,ph1,cum_min_time)

        if logic.data.type=='Dd' or logic.data.type=='Pb' and logic.visited_for_inserting_ph==False:
            logic.visited_for_inserting_ph=True
            if (logic.left.data.type=='Ph' and logic.left.data.transit_type != 'Insert')\
                and (logic.left.data.pushbuttons_for_continues_crossing==[] or logic.left.data.pushbuttons_for_continues_crossing !=[] and logic.left.data.continues_crossing_phase==True):
                ph2=logic.left.data
                for iph in self.insert_phases:
                    if iph.phase1_id==ph1.id and iph.phase2_id==ph2.id:
                        check_insert=True # check if the transit movement found in ph1 and ph2 or not
                        inter_green_time_ph1_iph=self.interstages[ph1.id][iph.id].shape[1]
                        inter_green_time_iph_ph2=self.interstages[iph.id][ph2.id].shape[1]                               
                        if ph2.max_end_time-ph2.min_duration-cum_min_time < inter_green_time_ph1_iph+inter_green_time_iph_ph2+iph.min_duration:
                            check_insert=False
                        elif ph1.transit_type=='Priority' or ph2.transit_type=='Priority' or ph1.overlap_phase ==-1:# or ph2.overlap_phase ==1 or ph2.overlap_phase ==2:
                            check_insert=False
                        # else:
                        #     for BRT_movement_index in self.BRT_movements:
                        #         if  iph.green_vector[BRT_movement_index-1]==1 and ph1.green_vector[BRT_movement_index-1]==1:
                        #             check_insert=False
                        #         if  iph.green_vector[BRT_movement_index-1]==1 and ph2.green_vector[BRT_movement_index-1]==1:
                        #             check_insert=False
                            
                        if check_insert==True:
                            iph.early_start_time=cum_min_time+inter_green_time_ph1_iph
                            iph.max_end_time=ph2.max_end_time-ph2.min_duration-inter_green_time_iph_ph2
                            D_preemption=Preemption(ph1.id,'insert',ph2.id)
                            temp=Node(logic.left.id,copy.deepcopy(D_preemption))
                            temp.right=Node(logic.left.id,copy.deepcopy(iph))
                            temp.right.parent.append(temp)
                            temp.parent.append(logic)
                            
                            temp.left= self.deepCopyLogic(logic.left)
                            #temp.left= copy.deepcopy(logic.left)
                            
                            temp.left.parent[0]=temp

                            for i,node in enumerate(logic.left.parent):
                                if node.data.name == logic.data.name:
                                    logic.left.parent[i]=temp.right
                                    

                            temp.right.right=logic.left
                            logic.left=temp                            
                            
                cum_min_time_left = cum_min_time+self.interstages[ph1.id][ph2.id].shape[1]
                #ph1=ph2
                self.insertPhases(logic.left,ph2,cum_min_time_left)
            else:
                self.insertPhases(logic.left,ph1,cum_min_time)


            if (logic.right.data.type=='Ph' and logic.right.data.transit_type != 'Insert' and logic.parent[0].right !=None and logic.parent[0].right.id !=logic.right.id)\
                and (logic.right.data.pushbuttons_for_continues_crossing==[] or logic.right.data.pushbuttons_for_continues_crossing !=[] and logic.right.data.continues_crossing_phase==True):
                ph2=logic.right.data
                #print(logic.right.data.name)
                flag=0
                for iph in self.insert_phases:
                    if iph.phase1_id==ph1.id and iph.phase2_id==ph2.id:
                        check_insert=True # check if the transit movement found in ph1 and ph2 or not
                        inter_green_time_ph1_iph=self.interstages[ph1.id][iph.id].shape[1]
                        inter_green_time_iph_ph2=self.interstages[iph.id][ph2.id].shape[1]                               
                        if ph2.max_end_time-ph2.min_duration-cum_min_time < inter_green_time_ph1_iph+inter_green_time_iph_ph2+iph.min_duration:
                            check_insert=False
                        elif ph1.transit_type=='Priority' or ph2.transit_type=='Priority' or ph1.overlap_phase ==-1:# or ph2.overlap_phase ==1 or ph2.overlap_phase ==2:
                            check_insert=False
                        # else:
                        #     for BRT_movement_index in self.BRT_movements:
                        #         if  iph.green_vector[BRT_movement_index-1]==1 and ph1.green_vector[BRT_movement_index-1]==1:
                        #             check_insert=False
                        #         if  iph.green_vector[BRT_movement_index-1]==1 and ph2.green_vector[BRT_movement_index-1]==1:
                        #             check_insert=False
                            
                        if check_insert==True:
                            iph.early_start_time=cum_min_time+inter_green_time_ph1_iph
                            iph.max_end_time=ph2.max_end_time-ph2.min_duration-inter_green_time_iph_ph2
                            D_preemption=Preemption(ph1.id,'insert',ph2.id)
                            temp=Node(logic.right.id,copy.deepcopy(D_preemption))
                            temp.right=Node(logic.right.id,copy.deepcopy(iph))
                            temp.right.parent.append(temp)
                            
                            temp.left= self.deepCopyLogic(logic)
                            #temp.left= copy.deepcopy(logic)
                            
                            temp.left.parent[0]=temp
                            
                            for i,node in enumerate(logic.parent):
                                if logic.parent[i].right !=None and logic.parent[i].right.data.name==logic.data.name:
                                    logic.parent[i].right=temp
                                    temp.parent.append(logic.parent[i])
                                    
                                    flag=1
                                elif logic.parent[i].left !=None and logic.parent[i].left.data.name==logic.data.name:
                                    logic.parent[i].left=temp
                                    temp.parent.append(logic.parent[i])
                                    flag=1
                            
                            temp.right.right= self.deepCopyLogic(logic)
                            #temp.right.right= copy.deepcopy(logic)
                            
                            
                            logic.parent[0]=temp.right 
                            #self.insertPhases(logic.parent[0].left.right,ph1,cum_min_time_right)                          
                cum_min_time_right=cum_min_time+self.interstages[ph1.id][ph2.id].shape[1]
                ph1=ph2
               
                if flag==0:
                    self.insertPhases(logic.right,ph1,cum_min_time_right)
                elif flag==1:
                    self.insertPhases(logic.parent[0].right.right,ph1,cum_min_time_right)
                    self.insertPhases(logic.parent[0].parent[0].left.right,ph1,cum_min_time_right)

            else:
                self.insertPhases(logic.right,ph1,cum_min_time)
        
        if logic.data.type=='Preem' and logic.visited_for_inserting_ph==False:
            logic.visited_for_inserting_ph=True
            self.insertPhases(logic.right,ph1,cum_min_time)
            self.insertPhases(logic.left,ph1,cum_min_time)
    
    # add the extention Phase for BRT vehicles 
    def addExtensionPriorityPhase(self,logic, first_phase=None):
        
        if logic.parent==None or logic.parent==[]:
            first_phase=logic.data
        if first_phase !=None and first_phase.transit_type =='Priority':
            if logic.data.type=='Ph' and logic.data.id==first_phase.id:
                if (logic.right.data.type=='Ph' and logic.right.data.id != first_phase.id) or logic.right.data.type=='Dd' or logic.right.data.type=='Pb':
                    D_preemption=Preemption(first_phase.id,'late_end')
                    extension_phase=copy.deepcopy(first_phase)
                    extension_phase.name="P_%sF%s" % (first_phase.name[-1],first_phase.name[-1])
                    extension_phase.min_duration=1
                    #extension_phase.max_duration=extension_phase.max_end_time
                    extension_phase.transit_type='Insert'
                    extension_phase.extend_first_phase=True
                    temp=Node(logic.id,D_preemption)
                    temp.right=Node(logic.id,extension_phase)
                    temp.right.parent.append(temp)
                    temp.left= logic.right
                    temp.left.parent=[]
                    temp.left.parent.append(temp)
                    temp.right.right=temp.left
                    temp.right.right.parent.append(temp.right)
                    logic.right=temp
                    logic.right.parent.append(logic)
                    return 
                else:
                    self.addExtensionPriorityPhase(logic.right, first_phase)
                    
            if logic.data.type=='Ed':
                if (logic.left.data.type=='Ph' and logic.left.data.id != first_phase.id) or logic.left.data.type=='Dd' or logic.left.data.type=='Pb':
                    D_preemption=Preemption(first_phase.id,'late_end')
                    extension_phase=copy.deepcopy(first_phase)
                    extension_phase.name="P_%sF%s" % (first_phase.name[-1],first_phase.name[-1])
                    extension_phase.min_duration=1
                    #extension_phase.max_duration=extension_phase.max_end_time
                    extension_phase.transit_type='Insert'
                    extension_phase.extend_first_phase=True
                    temp=Node(logic.id,D_preemption)
                    temp.right=Node(logic.id,extension_phase)
                    temp.right.parent.append(temp)
                    temp.left= logic.left
                    temp.left.parent=[]
                    temp.left.parent.append(temp)
                    temp.right.right=temp.left
                    temp.right.right.parent.append(temp.right)
                    logic.left=temp
                    logic.left.parent.append(logic)
                    return 
                else:
                    self.addExtensionPriorityPhase(logic.left, first_phase)

    def updateNodeId(self,logic, index_refrence = [0]):
        
        if logic== None:
            return 0
        
        
        if logic.data.type=='end' :
            return
        if logic.data.type !='Ed':
            logic.id=index_refrence[0]
            index_refrence[0]+=1
            if logic.right !=None:
                self.updateNodeId(logic.right,index_refrence)
            if logic.left !=None:
                self.updateNodeId(logic.left,index_refrence)
                
        elif logic.parent[0].data.type=='Ph' and logic.parent[0].data.overlap_phase==-1:
            logic.id=index_refrence[0]
            index_refrence[0]+=1
            if logic.left !=None:
                self.updateNodeId(logic.left,index_refrence)
                index_refrence[0]+=1
            
            if logic.right !=None:
                self.updateNodeId(logic.right,index_refrence)
            
        elif (logic.right.data.type=='Ph' and logic.right.data.overlap_phase==2) and (logic.parent[0].parent[0].data.type=='Ph' and logic.parent[0].parent[0].data.overlap_phase==-1) :# or (logic.left.data.type=='Ph' and logic.left.data.overlap_phase==2):
            
            logic.id=index_refrence[0]
            index_refrence[0]+=1
            if logic.left !=None:
                self.updateNodeId(logic.left,index_refrence)
                index_refrence[0]+=1
            
            if logic.right !=None:
                self.updateNodeId(logic.right,index_refrence)
        
        else:
            logic.id=index_refrence[0]
            index_refrence[0]+=1
            self.updateNodeId(logic.left,index_refrence)
            
            
            
    def clacCycleLengthMaxEndTime(self,logic,first_ph=None,ph_i=None, iph_i=None):
        # this function calc the cycle length and update the max end time, this function can't 
        # fix the cycle length if it great than the max cycle length
        if logic.data.type=='end':
            cycle_length=np.size(self.interstages[ph_i.id][first_ph.id],1)
            available_time_till_end=cycle_length
            return cycle_length, available_time_till_end,0

        if logic.data.type=='Ph':
            logic.visited_to_calc_cycle_maxEnd=True
            cycle_length=0
            available_time_till_end=0
            
            if first_ph==None:
                first_ph=logic.data
                ph_i=logic.data   
                
            if logic.right.visited_to_calc_cycle_maxEnd==False:
                if logic.data.transit_type != 'Insert':
                    ph_i_next=logic.data
                    iph_i_next=None
                else:
                    ph_i_next=ph_i
                    iph_i_next=logic.data

                cycle_length, available_time_till_end,available_time_till_end_after_insert =self.clacCycleLengthMaxEndTime(logic.right,first_ph,ph_i_next,iph_i_next)

            # if logic.data.max_end_time != self.cycle_length-available_time_till_end and logic.data.transit_type != 'Insert':
            #     print(logic.data.max_end_time)
            # elif logic.data.max_end_time != self.cycle_length-available_time_till_end_after_insert and logic.data.transit_type == 'Insert':
            #     print(logic.data.max_end_time)
            
                
            
            if logic.data.transit_type != 'Insert':
                logic.data.max_end_time=self.cycle_length-available_time_till_end
            else:
                logic.data.max_end_time=self.cycle_length-available_time_till_end_after_insert
                #print(logic.data.max_end_time)

            available_time_till_end_after_insert=0
            if logic.data.transit_type != 'Insert':
                cycle_length+=np.size(self.interstages[ph_i.id][logic.data.id],1)
                print(ph_i.id,logic.data.id)
                # if logic.data.max_duration!=None:
                
                
                if logic.data.max_duration<self.max_cycle_length:
                    cycle_length+=logic.data.max_duration
                
                if iph_i == None:    
                    available_time_till_end+=np.size(self.interstages[ph_i.id][logic.data.id],1)+logic.data.min_duration
                    available_time_till_end_after_insert=0
                else:
                    available_time_till_end_after_insert=available_time_till_end+np.size(self.interstages[iph_i.id][logic.data.id],1)+logic.data.min_duration
                    available_time_till_end+=np.size(self.interstages[ph_i.id][logic.data.id],1)+logic.data.min_duration

            return cycle_length, available_time_till_end, available_time_till_end_after_insert

        if logic.data.type=='Dd' or logic.data.type=='Preem' or logic.data.type=='Pb' or logic.data.type=='Ed':
            logic.visited_to_calc_cycle_maxEnd=True
            cycle_length_right=0
            cycle_length_left=0
            available_time_till_end_right=0
            available_time_till_end_left=0
            available_time_till_end_after_insert_right=0
            available_time_till_end_after_insert_left=0
            
            
            # this happens just in case of parallel braches (here called ovelap phase)
            if logic.right.visited_to_calc_cycle_maxEnd==False:
                cycle_length_right, available_time_till_end_right, available_time_till_end_after_insert_right=self.clacCycleLengthMaxEndTime(logic.right,first_ph,ph_i,iph_i)
            
            if logic.left.visited_to_calc_cycle_maxEnd==False:
                cycle_length_left, available_time_till_end_left, available_time_till_end_after_insert_left=self.clacCycleLengthMaxEndTime(logic.left,first_ph,ph_i,iph_i)
            
            cycle_length=max(cycle_length_right,cycle_length_left)
            available_time_till_end=max(available_time_till_end_right,available_time_till_end_left)
            available_time_till_end_after_insert=max(available_time_till_end_after_insert_right,available_time_till_end_after_insert_left)
            
            return cycle_length, available_time_till_end, available_time_till_end_after_insert
        
    def deepCopyLogic(self,logic,last_copied_node=None,last_copied_ph_node=None):
        
        if last_copied_node==None:
            self.updateParamVisitedForCopy(logic)
        
        if logic.data.type=='end':
            
            copied_logic=Node(777,attributeName("end"))
            copied_logic.parent=[]
            logic.visited_for_copy=True
            
            if last_copied_node==None:
                copied_logic.parent=[None]
                
            copied_logic.visited_for_drawing=False
            copied_logic.visited_to_update_times=False
            copied_logic.visited_for_inserting_ph=copy.deepcopy(logic.visited_for_inserting_ph)
            copied_logic.visited_to_calc_cycle_maxEnd=False
            copied_logic.visited_for_copy=False
                
            
            return copied_logic
        
        if logic.data.type=='Ph' and logic.data.overlap_phase !=-1:# and logic.data.overlap_phase !=1 and logic.data.overlap_phase !=2:
            
            
            logic.visited_for_copy=True
            copied_logic=Node(copy.deepcopy(logic.id),copy.deepcopy(logic.data))
            copied_logic.parent=[]
            # copied_logic.branches_list=copy.deepcopy(logic.branches_list)
            # copied_logic.priority_phases_in_primary_branch=copy.deepcopy(logic.branches_list)
            # copied_logic.path_to_priority_phases_in_primary_branch=copy.deepcopy(logic.path_to_priority_phases_in_primary_branch)
            
            copied_logic.right=self.deepCopyLogic(logic.right,copied_logic,copied_logic)
            copied_logic.right.parent.append(copied_logic)
            
            if last_copied_node==None:
                copied_logic.parent=[None]
                
                
            copied_logic.visited_for_drawing=False
            copied_logic.visited_to_update_times=False
            copied_logic.visited_for_inserting_ph=copy.deepcopy(logic.visited_for_inserting_ph)
            copied_logic.visited_to_calc_cycle_maxEnd=False
            copied_logic.visited_for_copy=False
            
            return copied_logic
        
        elif logic.data.type=='Ph':
            logic.visited_for_copy=True
            logic.right.visited_for_copy=True
            logic.right.left.visited_for_copy=True
            logic.right.right.visited_for_copy=True

            copied_logic=Node(copy.deepcopy(logic.id),copy.deepcopy(logic.data))
            copied_logic.parent=[]
            # copied_logic.branches_list=copy.deepcopy(logic.branches_list)
            # copied_logic.priority_phases_in_primary_branch=copy.deepcopy(logic.branches_list)
            # copied_logic.path_to_priority_phases_in_primary_branch=copy.deepcopy(logic.path_to_priority_phases_in_primary_branch)
            
            extension1_d_node=Node(copy.deepcopy(logic.right.id),copy.deepcopy(logic.right.data))
            extension2_1d_node=Node(copy.deepcopy(logic.right.left.id),copy.deepcopy(logic.right.left.data))
            extension2_2d_node=Node(copy.deepcopy(logic.right.right.id),copy.deepcopy(logic.right.left.data))

            copied_logic.right=extension1_d_node
            copied_logic.right.left=(extension2_1d_node)
            copied_logic.right.right=(extension2_2d_node)

            copied_logic.right.parent.append(copied_logic)
            copied_logic.right.left.parent.append(copied_logic.right)
            copied_logic.right.right.parent.append(copied_logic.right)
            
            if last_copied_node==None:
                copied_logic.parent=[None]
                
            copied_logic.visited_for_drawing=False
            copied_logic.visited_to_update_times=False
            copied_logic.visited_for_inserting_ph=copy.deepcopy(logic.visited_for_inserting_ph)
            copied_logic.visited_to_calc_cycle_maxEnd=False
            copied_logic.visited_for_copy=False
            
            copied_logic.right.visited_for_drawing=False
            copied_logic.right.visited_to_update_times=False
            copied_logic.right.visited_for_inserting_ph=copy.deepcopy(logic.right.visited_for_inserting_ph)
            copied_logic.right.visited_to_calc_cycle_maxEnd=False
            copied_logic.right.visited_for_copy=False
            
            copied_logic.right.left.visited_for_drawing=False
            copied_logic.right.left.visited_to_update_times=False
            copied_logic.right.left.visited_for_inserting_ph=copy.deepcopy(logic.right.left.visited_for_inserting_ph)
            copied_logic.right.left.visited_to_calc_cycle_maxEnd=False
            copied_logic.right.left.visited_for_copy=False
            
            copied_logic.right.right.visited_for_drawing=False
            copied_logic.right.right.visited_to_update_times=False
            copied_logic.right.right.visited_for_inserting_ph=copy.deepcopy(logic.right.right.visited_for_inserting_ph)
            copied_logic.right.right.visited_to_calc_cycle_maxEnd=False
            copied_logic.right.right.visited_for_copy=False

            copied_logic.right.right.right=copied_logic
            copied_logic.right.right.right.parent.append(copied_logic.right.right)
            
            copied_logic.right.right.left=self.deepCopyLogic(logic.right.right.left,copied_logic.right.right,copied_logic)
            copied_logic.right.right.left.parent.append(copied_logic.right.right)
            
            copied_logic.right.left.left=self.deepCopyLogic(logic.right.left.left,copied_logic.right.left,copied_logic)
            copied_logic.right.left.left.parent.append(copied_logic.right.left)
            
            copied_logic.right.left.right=self.deepCopyLogic(logic.right.left.right,copied_logic.right.left,copied_logic)
            copied_logic.right.left.right.parent.append(copied_logic.right.left)

            return copied_logic

        elif logic.data.type=='Ed' or logic.data.type=='Dd' or logic.data.type=='Preem' or logic.data.type=='Pb' or logic.data.type=='Ed':
            logic.visited_for_copy=True
            copied_logic=Node(copy.deepcopy(logic.id),copy.deepcopy(logic.data))
            copied_logic.parent=[]
            
            
            # if logic.parent[0].data.name=='P_J' and logic.parent[0].data.name :
            #     print (logic.left.visited_for_copy)
            
            if  logic.right !=None:
                if logic.right.visited_for_copy==False:
                    copied_logic.right=self.deepCopyLogic(logic.right,copied_logic,last_copied_ph_node)
                elif last_copied_node.data.type=='Ph' and last_copied_node.data.overlap_phase !=-1:
                    copied_logic.right=last_copied_node
                else:
                    copied_logic.right=last_copied_node.right
            
            
            if  logic.left !=None:
                if logic.left.visited_for_copy==False and (logic.data.type !='Preem') :
                    copied_logic.left=self.deepCopyLogic(logic.left,copied_logic,last_copied_ph_node)
                    
                elif logic.data.type=='Preem' and logic.data.priority_type=='insert':
                    copied_logic.left=self.deepCopyLogic(logic.left,copied_logic,last_copied_ph_node)
                    
                elif logic.data.type=='Preem' and logic.data.priority_type=='late_end':
                    copied_logic.left=copied_logic.right.right
                else: 
                    copied_logic.left=last_copied_node.left
            
            if  logic.right !=None:
                
                copied_logic.right.parent.append(copied_logic)
            
            if  logic.left !=None:
                if copied_logic.left==None:
                    c=1
                copied_logic.left.parent.append(copied_logic)
 
                if last_copied_node==None:
                    copied_logic.parent=[None]
            
            copied_logic.visited_for_drawing=False
            copied_logic.visited_to_update_times=False
            copied_logic.visited_for_inserting_ph=copy.deepcopy(logic.visited_for_inserting_ph)
            copied_logic.visited_to_calc_cycle_maxEnd=False
            copied_logic.visited_for_copy=False
            return copied_logic
    
    def detectBranchesForEachPhase(self,logic):
        
        if  logic.data.type=='end':
            logic.visited_to_extract_branches=True
            return []
        
        elif logic.data.type=='Ph':
            
            logic.visited_to_extract_branches=True
            logic.data.node_id=logic.id
            if logic.right.visited_to_extract_branches==False:
                
                branches_list=self.detectBranchesForEachPhase(logic.right)
                logic.branches_list=copy.copy(branches_list)
                if  logic.id !=0:
                    path=[logic.data]
                    try:
                        main_branch=branches_list[0][0]
                        main_branch=branches_list[0]
                    except Exception: 
                        main_branch=branches_list 
                    
                    for ph in  main_branch:
                        if ph.transit_type !='Insert' and ph.overlap_phase<=0:
                            path.append(ph)
                        if ph.transit_type=='Priority' or ph.transit_type=='Insert':
                            logic.priority_phases_in_primary_branch.append(ph)
                            if logic.path_to_priority_phases_in_primary_branch==[]:
                                path_i=copy.copy(path)
                                if ph.transit_type =='Insert':
                                    path_i.append(ph)
                                logic.path_to_priority_phases_in_primary_branch=[path_i]
                            else:
                                path_i=copy.copy(path)
                                if ph.transit_type =='Insert':
                                    path_i.append(ph)
                                logic.path_to_priority_phases_in_primary_branch.append(path_i)
                    path_till_end=[logic.data]
                    for ph in  main_branch:
                        if ph.transit_type !='Insert':
                            path_till_end.append(ph)
                    path_till_end.append(self.basic_phases[0])
                    logic.path_till_end=path_till_end
                    # path=[logic.data]
                    # if ((logic.id !=1) or (logic.id ==1 and logic.data.transit_type!='Priority')) and (branches_list[0][0].demand_detectors !=[] or branches_list[0][0].pushbuttons_end !=[] or branches_list[0][0].pushbuttons_start !=[] or branches_list[0][0].continues_crossing_phase==True):
                    #     for i in range(len(branches_list)):
                    #         if (branches_list[i][0].id==branches_list[0][1].id) or (branches_list[i][0].continues_crossing_phase==False and branches_list[0][0].continues_crossing_phase==True):
                    #             index=i
                    #             break
                    #     for ph in  branches_list[index]:
                    #         path.append(ph)
                    #         if ph.transit_type=='Priority' or ph.transit_type=='Insert':
                    #             logic.priority_phases_in_secondary_branch.append(ph)
                    #             if logic.path_to_priority_phases_in_secondary_branch==[]:
                    #                 logic.path_to_priority_phases_in_secondary_branch=[copy.copy(path)]
                    #             else:
                    #                 logic.path_to_priority_phases_in_secondary_branch.append(copy.copy(path))
                
                
                if len(branches_list)==0:
                    branches_list.append([copy.deepcopy(logic.data)])
                    # return current_phase_as_list
                # elif len(branches_list)==1:
                #     current_phase_as_list=[copy.deepcopy(logic.data)]
                #     current_phase_as_list.append(branches_list[:])
                #     return current_phase_as_list
 
                else:
                    for i in range (len(branches_list)):
                        current_phase_as_list=[copy.deepcopy(logic.data)]
                        branches_list[i]=current_phase_as_list+branches_list[i]
                        # current_phase_as_list=[copy.deepcopy(logic.data)]
                        # #current_phase_as_list.append(branches_list[i])
                        # branches_list[i]=[copy.deepcopy(logic.data),branches_list[i]]
                        #branches_list_i.append(copy.deepcopy(logic.data))
                       
                return branches_list
            else:
                return []
        
        elif logic.data.type=='Ed' or logic.data.type=='Dd' or logic.data.type=='Preem' or logic.data.type=='Pb' or logic.data.type=='Ed':
            branches_list_left=[]
            branches_list_right=[]
            logic.visited_to_extract_branches=True
            if logic.right !=None and logic.right.visited_to_extract_branches==False:
                branches_list_right=self.detectBranchesForEachPhase(logic.right)
            
            if (logic.left !=None and logic.left.visited_to_extract_branches==False):
                branches_list_left=self.detectBranchesForEachPhase(logic.left)
            
            # elif (logic.left !=None and logic.data.type=='Preem' and logic.data.priority_type=='late_end'):
            #    branches_list_left=[None]*len(branches_list_right)
            #    for i in range (len(branches_list_left)):
            #        branches_list_left[i]=branches_list_right[i][1:]
                
            if branches_list_left !=[] and branches_list_right !=[]:
                # if len(branches_list_right)==1:
                #     branches_list=[branches_list_right]
                #     branches_list.append(branches_list_left)
                # else:
                branches_list=branches_list_right
                branches_list.extend(branches_list_left)
                
                return branches_list
            elif branches_list_left !=[]:
                return branches_list_left
            elif branches_list_right !=[]:
                return branches_list_right
            else:
                return []
            
                
        
        # if logic.data.type=='Dd' or logic.data.type=='Preem' or logic.data.type=='Pb' or logic.data.type=='Ed':
            
        #     logic.visited_for_copy=True
        #     copied_logic=Node(copy.deepcopy(logic.id),copy.deepcopy(logic.data))
        #     copied_logic.parent=[]
        #     copied_logic.right=self.deepCopyLogic(logic.right,last_copied_ph_node)
        #     copied_logic.left=self.deepCopyLogic(logic.left,last_copied_ph_node)
        #     copied_logic.right.parent.append(copied_logic)
        #     copied_logic.left.parent.append(copied_logic)
            
        #     return copied_logic     
    
    def updateParamVisitedForCopy(self,logic):
        
        if  logic.data.type=='end':
            logic.visited_for_copy=False
        
        if logic.data.type=='Ph':
            logic.visited_for_copy=False
            self.updateParamVisitedForCopy(logic.right)
            
        if logic.data.type=='Dd' or logic.data.type=='Preem' or logic.data.type=='Pb' or logic.data.type=='Ed':
            
            logic.visited_for_copy=False
            
            if logic.right!= None and logic.right.visited_for_copy==True:
                self.updateParamVisitedForCopy(logic.right)
            
            if logic.left!= None and logic.left.visited_for_copy==True:
                self.updateParamVisitedForCopy(logic.left)
                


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
    
    def runLogic(self, cycle_second, t):
        green_vector=np.zeros(16)
        if self.is_valid==False:
            print("signal plan is in valid")
            return 0
        #dfdgfs
        # print ("%d-%d" ,self.active_Node.data.name,self.active_Node.id)
        # deal with case in which the interstage phase are active
        # try:
        #     if (self.active_Node.data.time_duration==1) and (self.active_Node.id==65 or self.active_Node.id==89):
        #         print(self.active_Node.id)
        # except:
        #     x=1
            
        if cycle_second==1:
            
            self.last_running_phase = self.active_Node.data
            #self.last_running_Node = copy.copy(self.active_Node)
            self.last_phase_id=self.active_Node.data.id
            self.last_node_id = self.active_Node.id
            self.active_Node.data.time_duration=0
            #self.active_Node.time_bigger_than_min=False #whithout considering the  detectors (for that it considered temp)
            #self.active_Node.time_bigger_than_max=False
            #self.active_Node.tremPhase_1=False # in case if the next phase don't have demand dete
            #self.active_Node.done=False
            self.active_Node.term_to_phase=False
            self.active_Node.term_to_insert=False
            self.active_Node.term_to_node_id=None
            
            # # calc the comp time for all the phases
            # for i in range(self.num_veh_movements):
            #     NormCumCycleGT_i= self.NormCumCycleGT (self.extension_detectors_list[i], self.movements[i].pCumPeriod,cycle_second,t)
            #     self.comp[i]=max(0,self.movements[i].pReqCumDuration-NormCumCycleGT_i)
            
            for BrtLane in self.BrtLane_list:
                BrtLane.memBRT=False
            
            #NormCumCycleGT (self,E_detector, CumulGreenCycles,cycle_second,t)    
    
        if np.size(self.active_interstage) != 0 and self.interstage_duration < np.size(self.active_interstage,1) and self.active_Node.data.type=='Ph' :
            
            # if cycle_second==1:
            #     print(t)
            
            green_vector=self.active_interstage[:,self.interstage_duration]
            #print (green_vector)
            green_vector.astype(int)
            # green_vector=np.int_(green_vector)
            self.interstage_duration+=1
            
            if np.size(self.active_interstage) != 0 and self.interstage_duration == np.size(self.active_interstage,1):
                self.active_interstage=np.array([])
                self.interstage_duration=0
                self.last_phase_id = self.active_Node.data.id
                self.last_node_id = self.active_Node.id
                self.active_Node.data.time_duration=0
                self.active_Node.term_to_phase=False
                self.active_Node.term_to_insert=False
                self.active_Node.term_to_node_id=None
            
            #self.current_phase.append('inter_stage')
            #current_phase=copy.copy(self.current_phase)
            
            self.signal_indications[:,t]=green_vector
            return green_vector, cycle_second
        
        
        elif  self.active_Node.data.type=='Ph':
            #self.current_phase.append(self.active_Node.data.name)
            #current_phase=copy.copy(self.current_phase)
            #current_phase=self.active_Node.data.name
            # if self.active_Node.data.name=='P_iQ':
            #     print('P_iQ')
            #     xvv=11
            if self.active_Node.data.time_duration>self.active_Node.data.max_end_time:
                print(self.active_Node.data.max_end_time)
                print(self.active_Node.data.name)
            if self.active_Node.data.min_duration==0:
                print('min_duration==0')
                print(self.active_Node.data.name)
            
            #eqA_temp
            if  self.last_node_id !=self.active_Node.id:
                
                self.active_interstage=self.interstages[self.last_phase_id][self.active_Node.data.id]
                self.last_phase_id=self.active_Node.data.id
                self.last_node_id = self.active_Node.id
                self.last_running_phase = self.active_Node.data
                #self.last_running_Node = copy.copy(self.active_Node)
                self.active_Node.data.time_duration=0
                self.active_Node.data.done=False
                self.active_Node.data.term_to_phase=False
                self.active_Node.data.term_to_insert=False
                #self.active_Node.done=False
                self.active_Node.term_to_phase=False
                self.active_Node.term_to_insert=False
                self.active_Node.term_to_node_id=None
    
                return self.runLogic(cycle_second,t)
            else:

                # eqA_temp
                # calc the comp time for all the phases
                for i in range(self.num_veh_movements):
                    NormCumCycleGT_i= self.NormCumCycleGT (self.extension_detectors_list[i], self.movements[i].pCumPeriod,cycle_second,t)
                    self.comp[i]=max(0,self.movements[i].pReqCumDuration-NormCumCycleGT_i)
                
                self.active_Node.data.time_duration+=1
                green_vector=self.active_Node.data.green_vector
                self.signal_indications[:,t]=green_vector
                                                
                # termination conddition of the main phase # no neeed
                # if self.active_Node.data.id==0 and self.active_Node.data.time_duration>=self.active_Node.data.max_duration and self.active_Node.data.time_duration>=self.active_Node.data.min_duration:
                #     self.active_Node=self.active_Node.right
                #     self.signal_indications[:,t]=green_vector
                #     return green_vector
                    
                # termination conddition of the second phase (eqA)
                # check done
                #self.active_Node.data.done=self.active_Node.data.time_duration>=self.active_Node.data.max_duration
                
                # check term # if there is a BRT
                check_term=False
                if len(self.BrtLane_list)==2:
                    BRT_lane1=self.BrtLane_list[0]
                    BRT_lane2=self.BrtLane_list[1]

                    
                elif len(self.BrtLane_list)==1:
                    BRT_lane1=self.BrtLane_list[0]
                    BRT_lane2=None
                    
                else:
                    BRT_lane1=None
                    BRT_lane2=None
                
                for BrtLane in self.BrtLane_list:
                    if self.NormMoveAT(BrtLane) !=999:
                        check_term=True
                
                if check_term and self.active_Node.id !=0 and self.active_Node.data.time_duration>=self.active_Node.data.min_duration:
                    
                    ################################### eqA is 'Priority' type ##################################
                    #################################there is AFA next to it#####################################
                    #############################################################################################
                    if self.active_Node.data.transit_type=='Priority' and self.active_Node.id==1: #this means that there is a AFA phase after the eqA and BFA
                        
                        # calc the normal end of the late end iFi_phase
                        iFi_phase=self.active_Node.priority_phases_in_primary_branch[0]
                        reduce_comp=[None]*self.num_veh_movements
                        total_comp=0
                        for j,ph in enumerate(self.basic_phases):
                            max_temp_comp_ph=0
                            index_of_max_comp_mov=None
                            for i in range(self.num_veh_movements):
                                if ph.green_vector[i]==1 and iFi_phase.green_vector[i]==0 and ph.continues_crossing_phase==False:
                                    if  self.comp[i]>max_temp_comp_ph and reduce_comp[i]==None:
                                        max_temp_comp_ph=self.comp[i]
                                        if index_of_max_comp_mov !=None:
                                            reduce_comp[index_of_max_comp_mov]=0
                                        index_of_max_comp_mov=i
                                    elif reduce_comp[i]==None:
                                        reduce_comp[i]=0
                            
                            if index_of_max_comp_mov !=None:
                                reduce_comp[index_of_max_comp_mov]=max_temp_comp_ph

                        NormEndTime_iFi=iFi_phase.max_end_time
                        for i,comp_i in enumerate (reduce_comp):
                            if comp_i !=None:
                                NormEndTime_iFi-=comp_i
                                total_comp+=comp_i
                
                        previous_priority_phase_1=None
                        previous_priority_phase_2=None
                        # after AFA phase and befor BFA
                        for i in range(1,len(self.active_Node.priority_phases_in_primary_branch)-1):
                            priority_ph=self.active_Node.priority_phases_in_primary_branch[i] # can be insert phase or priority phase without BFA
                            path_i=self.active_Node.path_to_priority_phases_in_primary_branch[i]

                            if BRT_lane1 !=None:
                                path_i_1=copy.copy(path_i)
                                path_i_1.append(BRT_lane1.id)
                            
                            if BRT_lane2 !=None:
                                path_i_2=copy.copy(path_i)
                                path_i_2.append(BRT_lane2.id)
                            
                            if priority_ph.transit_type =='Priority':
                                priority_ph_degree=priority_ph.term_degree
                                priority_ph_next_phase_id=priority_ph.next_phase_id
                            else:
                                priority_ph_degree=priority_ph.insert_degree
                                priority_ph_next_phase_id=priority_ph.phase2_id
                                
                            if self.active_Node.data.term_degree<priority_ph_degree:
                                check_any_BRT_closer_than_end_eqa=False
                                for BrtLane in self.BrtLane_list:
                                    # check if any BRT closer than max_duration eqA
                                    if self.active_Node.data.green_vector[BrtLane.id-1]==1 and\
                                        self.NormMoveAT(BrtLane) <=self.active_Node.data.max_duration-self.active_Node.data.time_duration+\
                                            self.IsgMoveSecond(self.interstages[self.active_Node.data.id][self.basic_phases[2].id],BrtLane.id):
                                        check_any_BRT_closer_than_end_eqa=True

                                if check_any_BRT_closer_than_end_eqa==False:
                                    
                                    if BRT_lane1 !=None and priority_ph.green_vector[BRT_lane1.id-1]==1 and self.NormMoveAT(BRT_lane1) !=999 and self.NormMoveAT(BRT_lane1)>= self.TimeJ(path_i_1)+self.early_green\
                                        and cycle_second+self.NormMoveAT(BRT_lane1)<=priority_ph.max_end_time+self.IsgMoveSecond(self.interstages[priority_ph.id][priority_ph_next_phase_id],BRT_lane1.id): 
                                            
                                        if (BRT_lane2 ==None) or (BRT_lane2 !=None and self.NormMoveAT(BRT_lane2)==999) or\
                                            ((BRT_lane2 !=None and self.NormMoveAT(BRT_lane2)!=999) and ((self.NormMoveAT(BRT_lane2) +cycle_second >NormEndTime_iFi+self.IsgMoveSecond(self.interstages[iFi_phase.id][self.basic_phases[2].id],BRT_lane2.id)) or (iFi_phase.green_vector[BRT_lane2.id-1]==0) or (priority_ph.green_vector[BRT_lane2.id-1]==1))):
                                            # calc the term value if Brt1 can pass in iph and iph_degree>eqA_degree
                                            self.active_Node.data.term_to_phase=True 
                                            break
                                    
                                    
                                    if BRT_lane2 !=None and priority_ph.green_vector[BRT_lane2.id-1]==1 and self.NormMoveAT(BRT_lane2) !=999 and self.NormMoveAT(BRT_lane2)>= self.TimeJ(path_i_2)+self.early_green\
                                        and cycle_second+self.NormMoveAT(BRT_lane2)<=priority_ph.max_end_time+self.IsgMoveSecond(self.interstages[priority_ph.id][priority_ph_next_phase_id],BRT_lane2.id): 
                                            
                                        if (BRT_lane1 ==None) or (BRT_lane1 !=None and self.NormMoveAT(BRT_lane1)==999) or\
                                            ((BRT_lane1 !=None and self.NormMoveAT(BRT_lane1)!=999) and ((self.NormMoveAT(BRT_lane1)+cycle_second >NormEndTime_iFi+self.IsgMoveSecond(self.interstages[iFi_phase.id][self.basic_phases[2].id],BRT_lane1.id)) or (iFi_phase.green_vector[BRT_lane1.id-1]==0) or (priority_ph.green_vector[BRT_lane1.id-1]==1))):
                                            
                                            # calc the term value if Brt2 can pass in iph and iph_degree>eqA_degree
                                            self.active_Node.data.term_to_phase=True 
                                            break
                                            
                            # check if the AFA can't serve Brt1 and BRT2  (not related to phase degree)
                            if self.active_Node.data.term_to_phase==False and self.NormAT() !=999 and ((BRT_lane1==None or (self.NormMoveAT(BRT_lane1)+cycle_second >NormEndTime_iFi+self.IsgMoveSecond(self.interstages[iFi_phase.id][self.basic_phases[2].id],BRT_lane1.id)) or (iFi_phase.green_vector[BRT_lane1.id-1]==0))\
                                and (BRT_lane2==None or (self.NormMoveAT(BRT_lane2)+cycle_second >NormEndTime_iFi+self.IsgMoveSecond(self.interstages[iFi_phase.id][self.basic_phases[2].id],BRT_lane2.id)) or (iFi_phase.green_vector[BRT_lane2.id-1]==0))):
                                
                                # BRT1 arrive befor the regular open of the iph/or arrive exactly when it closes (max_end time) and BRT1 is the closest BRT
                                if BRT_lane1 !=None and self.NormAT()==self.NormMoveAT(BRT_lane1) and priority_ph.green_vector[BRT_lane1.id-1]==1 and (self.NormMoveAT(BRT_lane1)+cycle_second<=priority_ph.max_end_time and ((self.NormMoveAT(BRT_lane1)<=self.TimeJ(path_i_1)+self.early_green) or\
                                    ((cycle_second+self.Time(path_i)+priority_ph.min_duration+1==priority_ph.max_end_time) and ((previous_priority_phase_1==None) or (previous_priority_phase_1 !=None and self.NormMoveAT(BRT_lane1)+cycle_second>previous_priority_phase_1.max_end_time))))):

                                    self.active_Node.data.term_to_phase=True 
                                    break
                                
                                # BRT1 arrive befor the regular open of the iph/or arrive exactly when it closes (max_end time) and BRT1 is the closest BRT
                                if BRT_lane2 !=None and self.NormAT()==self.NormMoveAT(BRT_lane2) and priority_ph.green_vector[BRT_lane2.id-1]==1 and (self.NormMoveAT(BRT_lane2)+cycle_second<=priority_ph.max_end_time and ((self.NormMoveAT(BRT_lane2)<=self.TimeJ(path_i_2)+self.early_green) or\
                                    ((cycle_second+self.Time(path_i)+priority_ph.min_duration+1==priority_ph.max_end_time) and ((previous_priority_phase_2==None) or (previous_priority_phase_2 !=None and self.NormMoveAT(BRT_lane2)+cycle_second>previous_priority_phase_2.max_end_time))))):
                                    
                                    self.active_Node.data.term_to_phase=True                                                          
                                    break
                            if priority_ph.green_vector[BRT_lane1.id-1]==1:
                                previous_priority_phase_1=copy.copy(priority_ph)
                            if priority_ph.green_vector[BRT_lane2.id-1]==1:
                                previous_priority_phase_2=copy.copy(priority_ph)
                                
                        #eqA##### BFA #################################################################################3
                        BFi_phase=self.active_Node.priority_phases_in_primary_branch[-1]
                        path_to_BFi=self.active_Node.path_to_priority_phases_in_primary_branch[-1]
                        #path_to_BFi_1=path_to_BFi
                        
                        # if BFA can serve BRT1 and BRT2
                        if self.active_Node.data.term_to_phase==False and BRT_lane1!=None and BRT_lane2 != None and BFi_phase.green_vector[BRT_lane1.id-1]==1 and BFi_phase.green_vector[BRT_lane2.id-1]==1:
                            path_to_BFi_1=copy.copy(path_to_BFi)
                            path_to_BFi_1.append(BRT_lane1.id)
                            path_to_BFi_2=copy.copy(path_to_BFi)
                            path_to_BFi_2.append(BRT_lane2.id)
                            
                            
                            last_iph_1=None # last iph befor BFA for BRT1
                            last_iph_2=None # last iph befor BFA for BRT2
                            for i,iph in enumerate(self.active_Node.priority_phases_in_primary_branch[:-1]):
                                if iph.green_vector[BRT_lane1.id-1]==1:
                                   last_iph_1=iph
                                if iph.green_vector[BRT_lane2.id-1]==1:
                                   last_iph_2=iph
                                   
                            
                            # check if all the BRTs arrive after the last iph befor the BFA phase
                            if ((last_iph_1==None) or (last_iph_1 !=None and cycle_second+self.NormMoveAT(BRT_lane1)>last_iph_1.max_end_time)) and \
                                ((last_iph_2==None) or (last_iph_2 !=None and cycle_second+self.NormMoveAT(BRT_lane2)>last_iph_2.max_end_time)):
                                    
                                if self.NormMoveAT(BRT_lane1)<=self.TimeJ(path_to_BFi_1)+self.early_green or self.NormMoveAT(BRT_lane2)<=self.TimeJ(path_to_BFi_2)+self.early_green:
                                    self.active_Node.data.term_to_phase=True 
                                           
                        # if BFA can serve just BRT1
                        elif self.active_Node.data.term_to_phase==False and BRT_lane1!=None and BFi_phase.green_vector[BRT_lane1.id-1]==1 and ((BRT_lane2 == None) or ((BRT_lane2 != None) and BFi_phase.green_vector[BRT_lane2.id-1]==0)):     
                            path_to_BFi_1=copy.copy(path_to_BFi)
                            path_to_BFi_1.append(BRT_lane1.id)
                            last_iph_1=None  # last iph befor BFA for BRT1
                            
                            
                            
                            
                            for i,iph in enumerate(self.active_Node.priority_phases_in_primary_branch[:-1]):
                                if iph.green_vector[BRT_lane1.id-1]==1:
                                    last_iph_1=iph
                            
                            if ((last_iph_1==None) or (last_iph_1 !=None and cycle_second+self.NormMoveAT(BRT_lane1)>last_iph_1.max_end_time)):
                                if self.NormMoveAT(BRT_lane1)<=self.TimeJ(path_to_BFi_1)+self.early_green:
                                    self.active_Node.data.term_to_phase=True 
                        
                        # if BFA can serve just BRT2
                        elif self.active_Node.data.term_to_phase==False and BRT_lane2!=None and BFi_phase.green_vector[BRT_lane2.id-1]==1 and ((BRT_lane1 == None) or ((BRT_lane1 != None) and BFi_phase.green_vector[BRT_lane1.id-1]==0)):     
                            path_to_BFi_2=copy.copy(path_to_BFi)
                            path_to_BFi_2.append(BRT_lane2.id)
                            last_iph_2=None  # last iph befor BFA for BRT2
                            
                            for i,iph in enumerate(self.active_Node.priority_phases_in_primary_branch[:-1]):
                                if iph.green_vector[BRT_lane2.id-1]==1:
                                    last_iph_2=iph
                            
                            if ((last_iph_2==None) or (last_iph_2 !=None and cycle_second+self.NormMoveAT(BRT_lane2)>last_iph_2.max_end_time)):
                                if self.NormMoveAT(BRT_lane2)<=self.TimeJ(path_to_BFi_2)+self.early_green:
                                    self.active_Node.data.term_to_phase=True 
                        
                        
                        
                        #eqA################ check if the cycle_length is ok #################################################################################3
                        if self.active_Node.data.term_to_phase==False:
                            NormMoveAT_BRT1=999
                            NormMoveAT_BRT2=999
                            if iFi_phase.green_vector[BRT_lane1.id-1]==1:
                                NormMoveAT_BRT1=self.NormMoveAT(BRT_lane1)
                            
                            if iFi_phase.green_vector[BRT_lane2.id-1]==1:
                                NormMoveAT_BRT2=self.NormMoveAT(BRT_lane2)
                            
                            NormAT=min(NormMoveAT_BRT2,NormMoveAT_BRT1)
                            if NormAT==self.NormMoveAT(BRT_lane1):
                                tail_to_iFi=self.IsgMoveSecond(self.interstages[iFi_phase.id][self.basic_phases[2].id],BRT_lane1.id)
  

                            if NormAT==self.NormMoveAT(BRT_lane2):
                                tail_to_iFi=self.IsgMoveSecond(self.interstages[iFi_phase.id][self.basic_phases[2].id],BRT_lane2.id)
                            # if self.NormAT()!=999:
                            #     path_to_the_end_of_cycle=[self.active_Node.data]
                            #     for ph in self.active_Node.branches_list[0]:
                            #         if ph.transit_type !='Insert':
                            path_to_the_end_of_cycle=self.active_Node.path_till_end
                            
                            
                            if NormAT !=999 and (cycle_second + self.Time(path_to_the_end_of_cycle,'min') + min(NormAT-tail_to_iFi-1,NormEndTime_iFi-cycle_second) >= self.cycle_length): # 1 is the min duration of BFA
                                self.active_Node.data.term_to_phase=True 
                        
                        
                        #  have to check if there is a need to open AFA (term_to insert)  
                        #  extend_AFA #################################################
                        Preem_0=False
                        if  ((BRT_lane1 ==None or (BRT_lane1 !=None and (self.NormMoveAT(BRT_lane1)+cycle_second <= NormEndTime_iFi+self.IsgMoveSecond(self.interstages[iFi_phase.id][self.basic_phases[2].id],BRT_lane1.id)) and (iFi_phase.green_vector[BRT_lane1.id-1]==1)))\
                                or (BRT_lane1 ==None or (BRT_lane2 !=None and (self.NormMoveAT(BRT_lane2)+cycle_second <= NormEndTime_iFi+self.IsgMoveSecond(self.interstages[iFi_phase.id][self.basic_phases[2].id],BRT_lane2.id)) and (iFi_phase.green_vector[BRT_lane2.id-1]==1)))):
                            
                            Preem_0=True # here probably we need to extend by using AFA
                            
                            # we don't won't to extend if the two BRTs can pass without delay in another phase
                            for i in range(1,len(self.active_Node.priority_phases_in_primary_branch)):
                                priority_ph=self.active_Node.priority_phases_in_primary_branch[i]
                                path_i=self.active_Node.path_to_priority_phases_in_primary_branch[i]
                                #path_next_iph=self.active_Node.path_to_priority_phases_in_primary_branch[i+1]
                                
                                if BRT_lane1 !=None:
                                    path_i_1=copy.copy(path_i)
                                    path_i_1.append(BRT_lane1.id)
                                    # path_next_iph_1=path_next_iph
                                    # path_next_iph_1.append(BRT_lane1.id)
                                
                                if BRT_lane2 !=None:
                                    path_i_2=copy.copy(path_i)
                                    path_i_2.append(BRT_lane2.id)
                                    # path_next_iph_2=path_next_iph
                                    # path_next_iph_2.append(BRT_lane2.id)
                                    
                                if priority_ph.transit_type =='Priority':
                                    priority_ph_degree=priority_ph.term_degree
                                    priority_ph_next_phase_id=priority_ph.next_phase_id
                                else:
                                    priority_ph_degree=priority_ph.insert_degree
                                    priority_ph_next_phase_id=priority_ph.phase2_id
                                    
                                # check if the two BRTs can pass without delay in another phase
                                if (BRT_lane1 !=None and priority_ph.green_vector[BRT_lane1.id-1]==1 and self.NormMoveAT(BRT_lane1) !=999 and self.NormMoveAT(BRT_lane1)>= self.TimeJ(path_i_1)+total_comp+self.early_green\
                                    and cycle_second+self.NormMoveAT(BRT_lane1)<=priority_ph.max_end_time+self.IsgMoveSecond(self.interstages[priority_ph.id][priority_ph_next_phase_id],BRT_lane1.id)) and\
                                    (BRT_lane2 !=None and priority_ph.green_vector[BRT_lane2.id-1]==1 and self.NormMoveAT(BRT_lane2) !=999 and self.NormMoveAT(BRT_lane2)>= self.TimeJ(path_i_2)+total_comp+self.early_green\
                                    and cycle_second+self.NormMoveAT(BRT_lane2)<=priority_ph.max_end_time+self.IsgMoveSecond(self.interstages[priority_ph.id][priority_ph_next_phase_id],BRT_lane2.id)): 
                                    Preem_0=False
                                
                                # check if the cycle legnth is ok
                                if self.active_Node.data.term_to_phase==False:
                                    NormMoveAT_BRT1=999
                                    NormMoveAT_BRT2=999
                                    if iFi_phase.green_vector[BRT_lane1.id-1]==1:
                                        NormMoveAT_BRT1=self.NormMoveAT(BRT_lane1)
                                    
                                    if iFi_phase.green_vector[BRT_lane2.id-1]==1:
                                        NormMoveAT_BRT2=self.NormMoveAT(BRT_lane2)
                                    
                                    NormAT=min(NormMoveAT_BRT2,NormMoveAT_BRT1)
                                    if NormAT==self.NormMoveAT(BRT_lane1):
                                        tail_to_iFi=self.IsgMoveSecond(self.interstages[iFi_phase.id][self.basic_phases[2].id],BRT_lane1.id)
      
    
                                    if NormAT==self.NormMoveAT(BRT_lane2):
                                        tail_to_iFi=self.IsgMoveSecond(self.interstages[iFi_phase.id][self.basic_phases[2].id],BRT_lane2.id)
                                    # if self.NormAT()!=999:
                                    #     path_to_the_end_of_cycle=[self.active_Node.data]
                                    #     for ph in self.active_Node.branches_list[0]:
                                    #         if ph.transit_type !='Insert':
                                    path_to_the_end_of_cycle=self.active_Node.path_till_end
                                    
                                    
                                    if NormAT !=999 and (cycle_second + self.Time(path_to_the_end_of_cycle,'min') + min(NormAT-tail_to_iFi-1,NormEndTime_iFi-cycle_second) >= self.cycle_length): # 1 is the min duration of BFA
                                        Preem_0=False 
                            
                            #print(self.active_Node.data.term_to_phase)

                        self.active_Node.data.term_to_insert=Preem_0
                        #eqA ###################################pedestrians##############################################################
                        # check the max_ped_red duration            
                        # calc the cumulitive red time of each crosswalk in case if Preem_0=True (here the crosswalk that not included in AFA)
                        if self.active_Node.data.term_to_phase==False:
                            NormMoveAT_BRT1=999
                            NormMoveAT_BRT2=999
                            
                            # check if the inset serve the BRT1
                            if iFi_phase.green_vector[BRT_lane1.id-1]==1:
                                NormMoveAT_BRT1=self.NormMoveAT(BRT_lane1)
                            
                            # check if the inset serve the BRT2
                            if iFi_phase.green_vector[BRT_lane2.id-1]==1:
                                NormMoveAT_BRT2=self.NormMoveAT(BRT_lane2)
                            
                            NormAT=min(NormMoveAT_BRT2,NormMoveAT_BRT1)
                            
                            for corsswalk in self.crosswalks:
                                if self.active_Node.data.green_vector[corsswalk.crosswalk_index]==0:
                                    # if didn't pass pPedMaxRed from the start
                                        #if np.sum(self.signal_indications[corsswalk.crosswalk_index][:t])==0:
                                    
                
                                    
                                    TimeStringJ=[self.active_Node.data]
                                    # if len(self.active_Node.branches_list)==1:
                                    #     main_branch=self.active_Node.branches_list
                                    # elif len(self.active_Node.branches_list)>1:
                                    #     main_branch=self.active_Node.branches_list[0]
                                    # else:
                                    #     main_branch=None
                                        
                                    if self.active_Node.branches_list !=[]:
                                        try:
                                            num_branches=self.active_Node.branches_list[0][0].id
                                            num_branches=len(self.active_Node.branches_list)
                                            main_branch=self.active_Node.branches_list[0]
                                        except Exception: 
                                            num_branches=1
                                            main_branch=self.active_Node.branches_list[0]
                                    else:
                                       num_branches=0 
                                       main_branch=None  
                                    
                                    
                                    if main_branch !=None:
                                        for ph in main_branch:
                                            if ph.transit_type !='Insert' and ph.overlap_phase<=0:
                                                TimeStringJ.append(ph)
                                                if ph.green_vector[corsswalk.crosswalk_index]==1:
                                                    TimeStringJ.append(corsswalk.crosswalk_index+1)
                                                    break
                                        if Preem_0==True:
                                            time_till_open_crossWalk=int(np.ceil(NormAT))+self.TimeJ(TimeStringJ,'max')
                                        else:
                                            time_till_open_crossWalk=self.TimeJ(TimeStringJ,'max')
                                        backward_time=max(0,corsswalk.pPedMaxRed-time_till_open_crossWalk)
                                        if t>=backward_time:
                                            if np.sum(self.signal_indications[corsswalk.crosswalk_index][(t-backward_time):t+1])==0:
                                                self.active_Node.data.term_to_phase=True 
                        # if self.active_Node.data.term_to_phase==False and Preem_0==True:
                        #     print('yes')
                        if self.active_Node.data.term_to_insert==True:
                            doneEqi=False
                            if self.active_Node.data.time_duration>=self.active_Node.data.max_duration:
                                doneEqi=True
                                
                            elif self.active_Node.data.time_duration>=self.active_Node.data.min_duration:
                                all_Ed_not_active=True
                                for Ed in self.active_Node.data.extension_detectors:
                                    if self.extension_detectors_list[Ed.movement_index].active==True or self.extension_detectors_list[Ed.movement_index].extension_time>0:
                                        all_Ed_not_active=False
                                        
                                        break
                                if all_Ed_not_active==True:
                                    doneEqi=True
                            if doneEqi==True:
                                self.active_Node.data.term_to_insert=True
                                #print('finally')
                            else:
                                self.active_Node.data.term_to_insert=False

                    ################################### regular phase ###########################################
                    #############################################################################################
                    # dealing with not overlap phase (can deal with sub overlap phases overlap=1&2)##############

                    
                    elif self.active_Node.data.overlap_phase !=-1 and self.active_Node.data.transit_type =='Regular':
                        
                        if self.active_Node.branches_list !=[]:
                            try:
                                num_branches=self.active_Node.branches_list[0][0].id
                                num_branches=len(self.active_Node.branches_list)
                                main_branch=self.active_Node.branches_list[0]
                            except Exception: 
                                num_branches=1
                                main_branch=self.active_Node.branches_list[0]
                        else:
                           num_branches=0 
                           main_branch=None
                           
                        current_branch_id=-1
                        for branch_index in range (num_branches):
                            
                            # ########## to stop this in the base design ##############################################
                            if num_branches==1:
                                main_branch=self.active_Node.branches_list[0]
                            elif num_branches>1:
                                main_branch=self.active_Node.branches_list[branch_index]
                            else:
                                main_branch=None
                             
                             
                            if main_branch !=None and main_branch[0].node_id==current_branch_id:
                                continue
                            else:
                                current_branch_id=main_branch[0].node_id
                            
                            # check if the logic will open this phase, if no pass to anothe branch 
                            if main_branch[0].transit_type!='Insert' and (main_branch[0].demand_detectors !=[] or main_branch[0].pushbuttons_end !=[] or main_branch[0].pushbuttons_start !=[] or (main_branch[0].pushbuttons_for_continues_crossing !=[] and main_branch[0].continues_crossing_phase==True)):  
                                any_detector_is_active=False
                                if main_branch[0].demand_detectors !=[] and any_detector_is_active==False:
                                    for Dd in main_branch[0].demand_detectors:
                                        if self.demand_detectors_list[Dd.movement_index].active==True:
                                            any_detector_is_active=True
                                           
                                if main_branch[0].pushbuttons_end !=[] and any_detector_is_active==False:
                                    for Pd in main_branch[0].pushbuttons_end:
                                        if self.pushbutton_end_list[Pd.crosswalk_index-self.num_veh_movements].active==True:
                                            any_detector_is_active=True
                                           
                                if main_branch[0].pushbuttons_start !=[] and any_detector_is_active==False:
                                    for Pd in main_branch[0].pushbuttons_start:
                                        if self.pushbutton_start_list[Pd.crosswalk_index-self.num_veh_movements].active==True:
                                            any_detector_is_active=True
                                         
                                if main_branch[0].pushbuttons_for_continues_crossing !=[] and any_detector_is_active==False:
                                    for Pd in main_branch[0].pushbuttons_for_continues_crossing:
                                        if self.pushbutton_start_list[Pd.crosswalk_index-self.num_veh_movements].active==True:
                                            any_detector_is_active=True
                                
                                if any_detector_is_active==False:
                                    continue
                                #########################################################################################################
                                
                            ####up datating (1):path_till_end (2):path_to_priority_phases_in_primary_branch (3):path_to_priority_phases_in_primary_branch
                            if branch_index !=0:
                                path_till_end=[self.active_Node.data]
                                for ph in  main_branch:
                                    if ph.transit_type !='Insert':
                                        path_till_end.append(ph)
                                self.active_Node.path_till_end=path_till_end
                                
                                priority_phases_in_primary_branch=[]
                                path_to_priority_phases_in_primary_branch=[]
                                path=[self.active_Node.data]
                                for ph in  main_branch:
                                    if ph.transit_type !='Insert' and ph.overlap_phase<=0:
                                        path.append(ph)
                                    if ph.transit_type=='Priority' or ph.transit_type=='Insert':
                                        priority_phases_in_primary_branch.append(ph)
                                        if path_to_priority_phases_in_primary_branch==[]:
                                            path_i=copy.copy(path)
                                            if ph.transit_type =='Insert':
                                                path_i.append(ph)
                                            path_to_priority_phases_in_primary_branch=[path_i]
                                        else:
                                            path_i=copy.copy(path)
                                            if ph.transit_type =='Insert':
                                                path_i.append(ph)
                                            path_to_priority_phases_in_primary_branch.append(path_i)
                               
                                self.active_Node.priority_phases_in_primary_branch=priority_phases_in_primary_branch
                                self.active_Node.path_to_priority_phases_in_primary_branch=path_to_priority_phases_in_primary_branch 
                            
                            
                            
                            ####### to stop till here ##############################################
                            
                            TimeString=copy.copy(self.active_Node.path_till_end)   

                            time_till_end_cycle=self.Time(TimeString)
                            next_phase=main_branch[0]
                            
                            
                            # # if len(self.active_Node.branches_list)==1:
                            # #     main_branch=self.active_Node.branches_list
                            # # elif len(self.active_Node.branches_list)>1:
                            # #     main_branch=self.active_Node.branches_list[0]
                            # # else:
                            # #     main_branch=None
    
                            ##############################calc the parameter OKcomp to insert or to regular phase ##################################################
                            OkComp_to_insert=[True]*self.num_veh_movements
                            OkComp_no_insert=[True]*self.num_veh_movements
                            
                            for i in range(self.num_veh_movements):
                                
                                # the movements without Ed are OkComp=True
                                this_movement_with_Ed=False
                                if self.active_Node.data.green_vector[i]==1:
                                    for Ed in self.active_Node.data.extension_detectors:
                                        if Ed.movement_index==i:
                                            this_movement_with_Ed=True
                                            break
                                
                                if self.active_Node.data.green_vector[i]==1 and this_movement_with_Ed==True:
                                    # assume the comp_no_insert is not ok
                                    OkComp_no_insert[i]=False
                                    NormCumCycleGT_i= self.NormCumCycleGT (self.extension_detectors_list[i], self.movements[i].pCumPeriod,cycle_second,t)
                                    cumlitave_green_time_insert=NormCumCycleGT_i
                                    cumlitave_green_time_phase=NormCumCycleGT_i
    
                                    if main_branch !=None and main_branch[0].transit_type=='Insert':
                                        # assume the the comp_to_insert is not ok
                                        OkComp_to_insert[i]=False
                                        
                                        # calc the green time of movement i during the interstage passing to insert
                                        cumlitave_green_time_insert+=self.IsgMoveSecond(self.interstages[self.active_Node.data.id][main_branch[0].id],i+1)
                                        
                                        # dealing with case that the insert can serve the movement i and adding this time to cum_greem time
                                        if main_branch[0].green_vector[i]==1:
                                            NormMoveAT_BRT1=999
                                            NormMoveAT_BRT2=999
                                            
                                            # check if the inset serve the BRT1
                                            if main_branch[0].green_vector[BRT_lane1.id-1]==1:
                                                NormMoveAT_BRT1=self.NormMoveAT(BRT_lane1)
                                            
                                            # check if the inset serve the BRT2
                                            if main_branch[0].green_vector[BRT_lane2.id-1]==1:
                                                NormMoveAT_BRT2=self.NormMoveAT(BRT_lane2)
                                            
                                            NormAT=min(NormMoveAT_BRT2,NormMoveAT_BRT1)
                                            if NormAT==self.NormMoveAT(BRT_lane1):
                                                tail_to_next_phase=self.IsgMoveSecond(self.interstages[main_branch[0].id][main_branch[1].id],BRT_lane1.id)


                                            if NormAT==self.NormMoveAT(BRT_lane2):
                                                tail_to_next_phase=self.IsgMoveSecond(self.interstages[main_branch[0].id][main_branch[1].id],BRT_lane2.id)

                                            cumlitave_green_time_insert+=min(self.NormAT()-tail_to_next_phase,main_branch[0].max_end_time-cycle_second)
                                            
                                            if len(main_branch)>=1 and main_branch[1].demand_detectors==[] and  main_branch[1].pushbuttons_end==[] and main_branch[1].pushbuttons_start==[]:
                                                cumlitave_green_time_insert+=self.IsgMoveSecond(self.interstages[main_branch[0].id][main_branch[1].id],i+1)
                                            elif len(main_branch)>=1:
                                                
                                                # calc the green time of movement i during the interstage between the insert and the next phase
                                                # if can't guess the next phase after the insert, choosing the interstage that gives min green time for movement i (worst case)
                                                add_time=self.IsgMoveSecond(self.interstages[main_branch[0].id][self.basic_phases[0].id],i+1)
                                                for j in range(1,len(main_branch)):    
                                                    if main_branch[j].transit_type !='Insert' and main_branch[j].overlap_phase<=0: 
                                                        if self.IsgMoveSecond(self.interstages[main_branch[0].id][main_branch[j].id],i+1)<add_time:
                                                            add_time=self.IsgMoveSecond(self.interstages[main_branch[0].id][main_branch[j].id],i+1)
                                                cumlitave_green_time_insert+=add_time
                                            
                                            # searching for another phase that sure can serve this movement (if it have demand detector in movement i or if if it don't have any detector/pushbutton)
                                            for j in range(1,len(main_branch)):
                                                if main_branch[j].transit_type !='Insert' and main_branch[j].overlap_phase<=0: 
                                                    if main_branch[j].green_vector[i]==1 and main_branch[j].pushbuttons_end==[] and main_branch[j].pushbuttons_start==[] and main_branch[j].overlap_phase<=0: 
                                                        if main_branch[j].demand_detectors==[]:
                                                            if main_branch[j].term_degree>self.active_Node.data.term_degree:
                                                                if main_branch[j].overlap_phase !=-1:
                                                                    cumlitave_green_time_insert+=main_branch[j].max_duration
                                                                else:
                                                                    cumlitave_green_time_insert+=main_branch[j].max_duration_overlap
 
                                                            else:
                                                                cumlitave_green_time_insert+=main_branch[j].min_duration
                                                        else:
                                                            for Dd in main_branch[j].demand_detectors:
                                                                if Dd.movement_index==i:
                                                                    if main_branch[j].term_degree>self.active_Node.data.term_degree:
                                                                        if main_branch[j].overlap_phase !=-1:
                                                                            cumlitave_green_time_insert+=main_branch[j].max_duration
                                                                        else:
                                                                            cumlitave_green_time_insert+=main_branch[j].max_duration_overlap
                                                                    else:
                                                                        cumlitave_green_time_insert+=main_branch[j].min_duration
                                        else:
                                            # if the insert can't serve movement i, just search for another phase that sure can serve this movement
                                            for j in range(1,len(main_branch)):    
                                                if main_branch[j].transit_type !='Insert' and main_branch[j].overlap_phase<=0:
                                                    if main_branch[j].green_vector[i]==1 and main_branch[j].pushbuttons_end==[] and main_branch[j].pushbuttons_start==[] and main_branch[j].overlap_phase<=0: 
                                                        if main_branch[j].demand_detectors==[]:
                                                            if main_branch[j].term_degree>self.active_Node.data.term_degree:
                                                                if main_branch[j].overlap_phase !=-1:
                                                                    cumlitave_green_time_insert+=main_branch[j].max_duration
                                                                else:
                                                                    cumlitave_green_time_insert+=main_branch[j].max_duration_overlap
                                                            else:
                                                                cumlitave_green_time_insert+=main_branch[j].min_duration
                                                        else:
                                                            for Dd in main_branch[j].demand_detectors:
                                                                if Dd.movement_index==i:
                                                                    if main_branch[j].term_degree>self.active_Node.data.term_degree:
                                                                        if main_branch[j].overlap_phase !=-1:
                                                                            cumlitave_green_time_insert+=main_branch[j].max_duration
                                                                        else:
                                                                            cumlitave_green_time_insert+=main_branch[j].max_duration_overlap
                                                                    else:
                                                                        cumlitave_green_time_insert+=main_branch[j].min_duration
                                        
                                        if cumlitave_green_time_insert>=self.movements[i].pReqCumDuration:
                                            OkComp_to_insert[i]=True
                                        
                                    pass_to_phase=None
                                    K=-1
                                    if main_branch !=None:
                                        # in case that there is no insert searching for the next phase in order to add the time in the interstage
                                        for k,ph in enumerate(main_branch):
                                            K=k
                                            if ph.transit_type != 'Insert' and main_branch[k].overlap_phase<=0:
                                                if ph.demand_detectors==[] and ph.pushbuttons_end==[] and ph.pushbuttons_start==[] and pass_to_phase==None:  
                                                    pass_to_phase=ph
     
                                                if ph.demand_detectors !=[] and pass_to_phase==None:
                                                    for Dd in ph.demand_detectors:
                                                        if self.demand_detectors_list[Dd.movement_index].active==True:
                                                            pass_to_phase=ph
                                                            break
                                                if ph.pushbuttons_end !=[] and pass_to_phase==None:
                                                    for Pd in ph.pushbuttons_end:
                                                        if self.pushbutton_end_list[Pd.crosswalk_index-self.num_veh_movements].active==True:
                                                            pass_to_phase=ph
                                                            break
                                                if ph.pushbuttons_start !=[] and pass_to_phase==None:
                                                    for Pd in ph.pushbuttons_start:
                                                        if self.pushbutton_start_list[Pd.crosswalk_index-self.num_veh_movements].active==True:
                                                            pass_to_phase=ph
                                                            break
                                                if ph.pushbuttons_for_continues_crossing !=[] and pass_to_phase==None:
                                                    for Pd in ph.pushbuttons_for_continues_crossing:
                                                        if self.pushbutton_start_list[Pd.crosswalk_index-self.num_veh_movements].active==True:
                                                            pass_to_phase=ph
                                                            break
                                                if pass_to_phase !=None:
                                                    
                                                    # after finding the next phase add the additional green time (during the interstage)
                                                    cumlitave_green_time_phase+=self.IsgMoveSecond(self.interstages[self.active_Node.data.id][ph.id],i+1)
                                                    
                                                    # the next phase can serve movement i, so add her min/max (according to phase degree) to cum green time
                                                    if ph.green_vector[i]==1 and ph.overlap_phase<=0:
                                                        if ph.term_degree>self.active_Node.data.term_degree:
                                                            if ph.overlap_phase !=-1:
                                                                cumlitave_green_time_phase+=ph.max_duration
                                                            else:
                                                                cumlitave_green_time_phase+=ph.max_duration_overlap
                                                        else:
                                                            cumlitave_green_time_phase+=ph.min_duration
                                                        
                                                        # calc the green time of movement i during the interstage between the ph (that also serve movement i) and the phase after
                                                        # if can't guess the next phase after the ph, choosing the interstage that gives min green time for movement i (worst case)
                                                        if len(main_branch)>k+1:
                                                            if main_branch[k+1].transit_type !='Insert':
                                                                next_ph=main_branch[k+1]
                                                            else:
                                                                next_ph=main_branch[k+2]
                                                                
                                                            if next_ph.demand_detectors==[] and  next_ph.pushbuttons_end==[] and next_ph.pushbuttons_start==[] and next_ph.overlap_phase<=0 :
                                                                cumlitave_green_time_phase+=self.IsgMoveSecond(self.interstages[ph.id][next_ph.id],i+1)
                                                            else:
                                                                add_time=self.IsgMoveSecond(self.interstages[main_branch[k].id][self.basic_phases[0].id],i+1)
                                                                for j in range(k+1,len(main_branch)):    
                                                                    if main_branch[j].transit_type !='Insert' and main_branch[j].overlap_phase<=0: 
                                                                        if self.IsgMoveSecond(self.interstages[main_branch[k].id][main_branch[j].id],i+1)<add_time:
                                                                            add_time=self.IsgMoveSecond(self.interstages[main_branch[k].id][main_branch[j].id],i+1)
                                                                cumlitave_green_time_phase+=add_time        
                                                            
                                                            # searching for another phase that sure can serve this movement and add it time (according to phase degree) to cum green time
                                                            for j in range(k+1,len(main_branch)):    
                                                                if main_branch[j].transit_type !='Insert' and main_branch[j].overlap_phase<=0: 
                                                                    if main_branch[j].green_vector[i]==1 and main_branch[j].pushbuttons_end==[] and main_branch[j].pushbuttons_start==[] and main_branch[j].overlap_phase<=0: 
                                                                        if main_branch[j].demand_detectors==[]:
                                                                            if main_branch[j].term_degree>self.active_Node.data.term_degree:
                                                                                if main_branch[j].overlap_phase !=-1:
                                                                                    cumlitave_green_time_phase+=main_branch[j].max_duration
                                                                                else:
                                                                                    cumlitave_green_time_phase+=main_branch[j].max_duration_overlap
                                                                            else:
                                                                                cumlitave_green_time_phase+=main_branch[j].min_duration
                                                                        else:
                                                                            for Dd in main_branch[j].demand_detectors:
                                                                                if Dd.movement_index==i:
                                                                                    if main_branch[j].term_degree>self.active_Node.data.term_degree:
                                                                                        if main_branch[j].overlap_phase !=-1:
                                                                                            cumlitave_green_time_phase+=main_branch[j].max_duration
                                                                                        else:
                                                                                            cumlitave_green_time_phase+=main_branch[j].max_duration_overlap
                                                                                    else:
                                                                                        cumlitave_green_time_phase+=main_branch[j].min_duration
                                                                
                                                    else:
                                                        # if the ph (pass_to_phase) can't serve movement i, just search for another phase that sure can serve this movement and add it time (according to phase degree) to cum green time
                                                        for j in range(k+1,len(main_branch)):    
                                                            if main_branch[j].transit_type !='Insert' and main_branch[j].overlap_phase<=0: 
                                                                if main_branch[j].green_vector[i]==1 and main_branch[j].pushbuttons_end==[] and main_branch[j].pushbuttons_start==[] and main_branch[j].overlap_phase<=0: 
                                                                    if main_branch[j].demand_detectors==[]:
                                                                        if main_branch[j].term_degree>self.active_Node.data.term_degree:
                                                                            if main_branch[j].overlap_phase !=-1:
                                                                                cumlitave_green_time_phase+=main_branch[j].max_duration
                                                                            else:
                                                                                cumlitave_green_time_phase+=main_branch[j].max_duration_overlap
                                                                        else:
                                                                            cumlitave_green_time_phase+=main_branch[j].min_duration
                                                                    else:
                                                                        for Dd in main_branch[j].demand_detectors:
                                                                            if Dd.movement_index==i:
                                                                                if main_branch[j].term_degree>self.active_Node.data.term_degree:
                                                                                    if main_branch[j].overlap_phase !=-1:
                                                                                        cumlitave_green_time_phase+=main_branch[j].max_duration
                                                                                    else:
                                                                                        cumlitave_green_time_phase+=main_branch[j].max_duration_overlap
                                                                                else:
                                                                                    cumlitave_green_time_phase+=main_branch[j].min_duration
                                                    
                                                    
                                                    break
                                    # if there no phase after the current phase (the insert not considered because here updating okcomp to phase not insert)
                                    if pass_to_phase==None and K==len(main_branch)-1:
                                        cumlitave_green_time_phase+=self.IsgMoveSecond(self.interstages[self.active_Node.data.id][self.basic_phases[0].id],i+1)
                                    if cumlitave_green_time_phase>=self.movements[i].pReqCumDuration:
                                        OkComp_no_insert[i]=True
                            
                            
                            ################################### regular phase ###########################################
                            #############################################################################################
                            ########################### deal with next phase is insert ##################################
                            #############################################################################################
                            
                            if main_branch !=None and main_branch[0].transit_type=='Insert':
                                
                                # TimeString=copy.copy(self.active_Node.path_till_end)
                                # TimeString.append(self.basic_phases[0])
                                # time_till_end_cycle=self.Time(TimeString)
                                # next_phase=main_branch[0]
                                # #time_till_end_cycle_max=self.Time(TimeString,'max')
    
                                
                                ############################check term_to_insert##################################
                                ##################################################################################
                                check1_cycle_length=True
                                check2_no_higher_degree_iph_that_can_serve_BRT=True
                                check3_no_iph_that_can_serve_two_BRTs=True
                                check4_done_current_phase_and_there_BRT=False
                                check5_closest_BRT_arrive_before_open_the_insert=False
                                
                                
                                
                                OkComp=True
                                for okComp_i in OkComp_to_insert:
                                    if okComp_i==False:
                                        OkComp=False
                                        break
                                if OkComp==True:
                                    reduce_comp=[None]*self.num_veh_movements
                                    total_comp_time=0
                                    phases_list_to_check=copy.copy(self.active_Node.path_till_end[1:-1])
                                    j=0
                                    while j < len(phases_list_to_check):
                                        ph=phases_list_to_check[j]
                                        # if there is overlap phase, add to the main branch the second onverlap phase (overlap=2)
                                        if ph.overlap_phase==1 or ph.overlap_phase==2:
                                            continue
                                        max_temp_comp_ph=0
                                        index_of_max_comp_mov=None
                                        for i in range(self.num_veh_movements):
                                            # if movement i not found in current phase and found in one of the next phase the check if there is a need to take it comp time
                                            if ph.green_vector[i]==1 and next_phase.green_vector[i]==0 and self.active_Node.data.green_vector[i]==0:
                                                # add the max comp time of each phase
                                                if  self.comp[i]>max_temp_comp_ph and reduce_comp[i]==None:
                                                    max_temp_comp_ph=self.comp[i]
                                                    if index_of_max_comp_mov !=None:
                                                        reduce_comp[index_of_max_comp_mov]=0
                                                    index_of_max_comp_mov=i
                                                elif reduce_comp[i]==None:
                                                    reduce_comp[i]=0
                                        
                                        if index_of_max_comp_mov !=None:
                                            reduce_comp[index_of_max_comp_mov]=max_temp_comp_ph
                                        j+=1
                                            
                                    for i,comp_i in enumerate (reduce_comp):
                                        if comp_i !=None:
                                            total_comp_time+=comp_i
                                
                                
                                    ############################### check1_cycle_length ###################################################
                                    # check if the time till the end less than the cycle length
                                    # here there is two cases:
                                    # case A: if the insert phase identical to the current phase so we calc the time till the end as calculated in case of AFA
                                    # case B: if the insert phase is not identical to the current phase so we calc the time till the end and check if there is BRT's befor the start of the next phase
                                    NormMoveAT_BRT1=999
                                    NormMoveAT_BRT2=999
                                    
                                    # check if the inset serve the BRT1
                                    if next_phase.green_vector[BRT_lane1.id-1]==1:
                                        NormMoveAT_BRT1=self.NormMoveAT(BRT_lane1)
                                    
                                    # check if the inset serve the BRT2
                                    if next_phase.green_vector[BRT_lane2.id-1]==1:
                                        NormMoveAT_BRT2=self.NormMoveAT(BRT_lane2)
                                    
                                    NormAT=min(NormMoveAT_BRT2,NormMoveAT_BRT1)
                                    if NormAT==self.NormMoveAT(BRT_lane1):
                                        tail_to_next_phase=self.IsgMoveSecond(self.interstages[next_phase.id][main_branch[1].id],BRT_lane1.id)
                                        if self.active_Node.data.id==next_phase.id:
                                            check_case='A'
                                        else:
                                            check_case='B'
    
                                    if NormAT==self.NormMoveAT(BRT_lane2):
                                        tail_to_next_phase=self.IsgMoveSecond(self.interstages[next_phase.id][main_branch[1].id],BRT_lane2.id)
                                        if self.active_Node.data.id==next_phase.id:
                                            check_case='A'
                                        else:
                                            check_case='B'
                                    
                                    # if self.NormAT()!=999:
                                    #     path_to_the_end_of_cycle=[self.active_Node.data]
                                    #     for ph in self.active_Node.branches_list[0]:
                                    #         if ph.transit_type !='Insert':
                                    path_to_the_end_of_cycle=self.active_Node.path_till_end
                                    if NormAT!=999 and check_case=='A' and (cycle_second + self.Time(path_to_the_end_of_cycle,'min') + min(NormAT-tail_to_next_phase-1,next_phase.max_end_time-cycle_second) + 1 + total_comp_time>= self.cycle_length): # 1 is the min duration of BFA
                                        check1_cycle_length=False
                                    elif NormAT !=999 and check_case=='B':
                                        next_priority_phase_BRT1=None
                                        path_to_next_priority_phase_BRT1=None
                                        next_priority_phase_BRT2=None
                                        path_to_next_priority_phase_BRT2=None
                                        current_priority_phase_index=None
                                        for i,iph in enumerate(self.active_Node.priority_phases_in_primary_branch):
                                            if iph.max_end_time==next_phase.max_end_time:
                                                current_priority_phase_index=i
                                                break
                                        if current_priority_phase_index !=None and current_priority_phase_index<len(self.active_Node.priority_phases_in_primary_branch):
                                            for j in range (i+1,len(self.active_Node.priority_phases_in_primary_branch)):
                                                if self.active_Node.priority_phases_in_primary_branch[j].green_vector[BRT_lane1.id-1]==1 and next_priority_phase_BRT1==None:
                                                    next_priority_phase_BRT1=self.active_Node.priority_phases_in_primary_branch[j]
                                                    path_to_next_priority_phase_BRT1=copy.copy(self.active_Node.path_to_priority_phases_in_primary_branch[j])
                                                    path_to_next_priority_phase_BRT1.append(BRT_lane1.id)
                                                
                                                if self.active_Node.priority_phases_in_primary_branch[j].green_vector[BRT_lane2.id-1]==1 and next_priority_phase_BRT2==None:
                                                    next_priority_phase_BRT2=self.active_Node.priority_phases_in_primary_branch[j]
                                                    path_to_next_priority_phase_BRT2=copy.copy(self.active_Node.path_to_priority_phases_in_primary_branch[j])
                                                    path_to_next_priority_phase_BRT2.append(BRT_lane2.id)
                                        
                                      
                                        NormMoveAT_BRT1_new=999
                                        NormMoveAT_BRT2_new=999
                                        if BRT_lane1 !=None and ((next_priority_phase_BRT1 !=None and next_phase.green_vector[BRT_lane1.id-1]==1 and (self.NormMoveAT(BRT_lane1)<=self.TimeJ(path_to_next_priority_phase_BRT1)+self.early_green)) or (self.NormMoveAT(BRT_lane1) !=999 and next_priority_phase_BRT1 ==None and next_phase.green_vector[BRT_lane1.id-1]==1 )):
                                            NormMoveAT_BRT1_new=self.NormMoveAT(BRT_lane1)
                                        if BRT_lane2 !=None and ((next_priority_phase_BRT2 !=None and next_phase.green_vector[BRT_lane2.id-1]==1 and (self.NormMoveAT(BRT_lane2)<=self.TimeJ(path_to_next_priority_phase_BRT2)+self.early_green)) or (self.NormMoveAT(BRT_lane2) !=999 and next_priority_phase_BRT2 ==None and next_phase.green_vector[BRT_lane2.id-1]==1 )):
                                            NormMoveAT_BRT2_new=self.NormMoveAT(BRT_lane2)
                                        
                                        NormAT_new=min(NormMoveAT_BRT2_new,NormMoveAT_BRT1_new)
                                        if NormAT_new<999:
                                            path_from_insert_to_end=copy.copy(path_to_the_end_of_cycle)
                                            path_from_insert_to_end[0]=next_phase
                                            add_time=max(self.IsgDuration(self.interstages[self.active_Node.data.id][next_phase.id])+next_phase.min_duration+1,NormAT_new)+total_comp_time
                                            if self.Time(path_from_insert_to_end,'min')+add_time >= self.cycle_length:
                                                check1_cycle_length=False
                                                
                                      
                                    ############################### check2_no_higher_degree_iph_that_can_serve_BRT ###################################################
                                    previous_priority_phase_1=None
                                    previous_priority_phase_2=None
                                    if next_phase.transit_type=='Priority':
                                        next_phase_degree=next_phase.term_degree
                                    else:
                                        next_phase_degree=next_phase.insert_degree
    
                                    # after iph phases after the next iph
                                    for i in range(1,len(self.active_Node.priority_phases_in_primary_branch)):
                                        priority_ph=self.active_Node.priority_phases_in_primary_branch[i] # can be insert phase or priority phase without BFA
                                        path_i=self.active_Node.path_to_priority_phases_in_primary_branch[i]
        
                                        if BRT_lane1 !=None:
                                            path_i_1=copy.copy(path_i)
                                            path_i_1.append(BRT_lane1.id)
                                        
                                        if BRT_lane2 !=None:
                                            path_i_2=copy.copy(path_i)
                                            path_i_2.append(BRT_lane2.id)
                                        
                                        if priority_ph.transit_type =='Priority':
                                            priority_ph_degree=priority_ph.term_degree
                                            priority_ph_next_phase_id=priority_ph.next_phase_id
                                        else:
                                            priority_ph_degree=priority_ph.insert_degree
                                            priority_ph_next_phase_id=priority_ph.phase2_id
                                            
                                        if next_phase_degree<priority_ph_degree:
                                            
                                            check_any_BRT_closer_than_end_current_phase=False
                                            for BrtLane in self.BrtLane_list:
                                                # check if any BRT closer than max_duration current phase
                                                if self.active_Node.data.green_vector[BrtLane.id-1]==1 and\
                                                    self.NormMoveAT(BrtLane) <=self.active_Node.data.max_duration-self.active_Node.data.time_duration+\
                                                        self.IsgMoveSecond(self.interstages[self.active_Node.data.id][self.basic_phases[2].id],BrtLane.id):
                                                    check_any_BRT_closer_than_end_current_phase=True
    
        
                                            if check_any_BRT_closer_than_end_current_phase==False:
                                                if BRT_lane1 !=None and priority_ph.green_vector[BRT_lane1.id-1]==1 and self.NormMoveAT(BRT_lane1) !=999 and self.NormMoveAT(BRT_lane1)>= self.TimeJ(path_i_1)+self.early_green\
                                                    and cycle_second+self.NormMoveAT(BRT_lane1)<=priority_ph.max_end_time+self.IsgMoveSecond(self.interstages[priority_ph.id][priority_ph_next_phase_id],BRT_lane1.id): 
                                                        
                                                    if (BRT_lane2 ==None) or (BRT_lane2 !=None and self.NormMoveAT(BRT_lane2)==999) or\
                                                        ((BRT_lane2 !=None and self.NormMoveAT(BRT_lane2)!=999) and ((self.NormMoveAT(BRT_lane2) +cycle_second > next_phase.max_end_time+self.IsgMoveSecond(self.interstages[next_phase.id][main_branch[1].id],BRT_lane2.id)) or (next_phase.green_vector[BRT_lane2.id-1]==0) or (priority_ph.green_vector[BRT_lane2.id-1]==1))):
                                                        # calc the term value if Brt1 can pass in iph and iph_degree>eqA_degree
                                                        check2_no_higher_degree_iph_that_can_serve_BRT=False
                                                        
                                                        break
                                                
                                                
                                                if BRT_lane2 !=None and priority_ph.green_vector[BRT_lane2.id-1]==1 and self.NormMoveAT(BRT_lane2) !=999 and self.NormMoveAT(BRT_lane2)>= self.TimeJ(path_i_2)+self.early_green\
                                                    and cycle_second+self.NormMoveAT(BRT_lane2)<=priority_ph.max_end_time+self.IsgMoveSecond(self.interstages[priority_ph.id][priority_ph_next_phase_id],BRT_lane2.id): 
                                                        
                                                    if (BRT_lane1 ==None) or (BRT_lane1 !=None and self.NormMoveAT(BRT_lane1)==999) or\
                                                        ((BRT_lane1 !=None and self.NormMoveAT(BRT_lane1)!=999) and ((self.NormMoveAT(BRT_lane1)+cycle_second >next_phase.max_end_time+self.IsgMoveSecond(self.interstages[next_phase.id][main_branch[1].id],BRT_lane1.id)) or (next_phase.green_vector[BRT_lane1.id-1]==0) or (priority_ph.green_vector[BRT_lane1.id-1]==1))):
                                                        # calc the term value if Brt2 can pass in iph and iph_degree>eqA_degree
                                                        check2_no_higher_degree_iph_that_can_serve_BRT=False
                                                        
                                                        break
                                                    
                                
                                    ############################### check3_no_iph_that_can_serve_two_BRTs ###################################################
                                    # we don't won't to extend if the two BRTs can pass without delay in another phase
                                    for i in range(1,len(self.active_Node.priority_phases_in_primary_branch)):
                                        priority_ph=self.active_Node.priority_phases_in_primary_branch[i]
                                        path_i=self.active_Node.path_to_priority_phases_in_primary_branch[i]
                                        #path_next_iph=self.active_Node.path_to_priority_phases_in_primary_branch[i+1]
                                        
                                        if BRT_lane1 !=None:
                                            path_i_1=copy.copy(path_i)
                                            path_i_1.append(BRT_lane1.id)
                                            # path_next_iph_1=path_next_iph
                                            # path_next_iph_1.append(BRT_lane1.id)
                                        
                                        if BRT_lane2 !=None:
                                            path_i_2=copy.copy(path_i)
                                            path_i_2.append(BRT_lane2.id)
                                            # path_next_iph_2=path_next_iph
                                            # path_next_iph_2.append(BRT_lane2.id)
                                            
                                        if priority_ph.transit_type =='Priority':
                                            priority_ph_degree=priority_ph.term_degree
                                            priority_ph_next_phase_id=priority_ph.next_phase_id
                                        else:
                                            priority_ph_degree=priority_ph.insert_degree
                                            priority_ph_next_phase_id=priority_ph.phase2_id
                                            
                                        # check if the two BRTs can pass without delay in another phase
                                        if (BRT_lane1 !=None and priority_ph.green_vector[BRT_lane1.id-1]==1 and self.NormMoveAT(BRT_lane1) !=999 and self.NormMoveAT(BRT_lane1)>= self.TimeJ(path_i_1)+self.early_green\
                                            and cycle_second+self.NormMoveAT(BRT_lane1)<=priority_ph.max_end_time+self.IsgMoveSecond(self.interstages[priority_ph.id][priority_ph_next_phase_id],BRT_lane1.id)) and\
                                            (BRT_lane2 !=None and priority_ph.green_vector[BRT_lane2.id-1]==1 and self.NormMoveAT(BRT_lane2) !=999 and self.NormMoveAT(BRT_lane2)>= self.TimeJ(path_i_2)+self.early_green\
                                            and cycle_second+self.NormMoveAT(BRT_lane2)<=priority_ph.max_end_time+self.IsgMoveSecond(self.interstages[priority_ph.id][priority_ph_next_phase_id],BRT_lane2.id)): 
                                            check3_no_iph_that_can_serve_two_BRTs=False
                                          
                                    #################################################check4_done_current_phase_and_there_BRT or the cycle time + interstage +min duration of insert equal to max end of the insert 4#######################################################################
                                    if  (((BRT_lane1 !=None and (self.NormMoveAT(BRT_lane1)+cycle_second <= next_phase.max_end_time+self.IsgMoveSecond(self.interstages[next_phase.id][next_phase.phase2_id],BRT_lane1.id)) and (next_phase.green_vector[BRT_lane1.id-1]==1)))\
                                        or ((BRT_lane2 !=None and (self.NormMoveAT(BRT_lane2)+cycle_second <= next_phase.max_end_time+self.IsgMoveSecond(self.interstages[next_phase.id][next_phase.phase2_id],BRT_lane2.id)) and (next_phase.green_vector[BRT_lane2.id-1]==1)))):   
                                        
                                        
                                        if cycle_second+self.IsgDuration(self.interstages[self.active_Node.data.id][next_phase.id])+next_phase.min_duration==next_phase.max_end_time:
                                            check4_done_current_phase_and_there_BRT=True
                                        
                                        elif self.active_Node.data.time_duration>=self.active_Node.data.max_duration:
                                            check4_done_current_phase_and_there_BRT=True
                                            
                                        else:
                                            all_Ed_not_active=True
                                            for Ed in self.active_Node.data.extension_detectors:
                                                if self.extension_detectors_list[Ed.movement_index].active==True or self.extension_detectors_list[Ed.movement_index].extension_time>0:
                                                    all_Ed_not_active=False
                                                    break
                                            if all_Ed_not_active==True:
                                                check4_done_current_phase_and_there_BRT=True 
                                    
                                    
                                    #################################################check5_closest_BRT_arrive_before_open_the_insert##################################################333
                                    if  (((BRT_lane1 !=None and (self.NormMoveAT(BRT_lane1)<= self.IsgMoveSecond(self.interstages[self.active_Node.data.id][next_phase.id],BRT_lane1.id)) and (next_phase.green_vector[BRT_lane1.id-1]==1)))\
                                        or ((BRT_lane2 !=None and (self.NormMoveAT(BRT_lane2)+cycle_second <= next_phase.max_end_time+self.IsgMoveSecond(self.interstages[self.active_Node.data.id][next_phase.id],BRT_lane2.id)) and (next_phase.green_vector[BRT_lane2.id-1]==1)))):           
                                        
                                        check5_closest_BRT_arrive_before_open_the_insert=True
                                    ######################################################################################################################################################
                                    if  check1_cycle_length==True and check2_no_higher_degree_iph_that_can_serve_BRT==True and check3_no_iph_that_can_serve_two_BRTs==True and (check4_done_current_phase_and_there_BRT==True or check5_closest_BRT_arrive_before_open_the_insert==True):
                                       
                                        # to ensure the cycle time will not exceed max end time
                                        if cycle_second+self.IsgDuration(self.interstages[self.active_Node.data.id][next_phase.id])+next_phase.min_duration<=next_phase.max_end_time:
                                            self.active_Node.data.term_to_insert=True
                                    
    
                                ############################check term_to_phase##################################
                                #################################################################################
    
                                OkComp=True
                                for okComp_i in OkComp_no_insert:
                                    if okComp_i==False:
                                        OkComp=False
                                        break
                                
                                if OkComp==True:
                                    
                                    if cycle_second+time_till_end_cycle>=self.cycle_length:
                                        self.active_Node.data.term_to_phase=True
                                    
                                    if self.active_Node.data.term_to_phase==False:
                                        
                                        #next_phase=main_branch[0] defined befor
                                        previous_priority_phase_1=None
                                        previous_priority_phase_2=None
                                        if next_phase.transit_type=='Priority':
                                            next_phase_degree=next_phase.term_degree
                                        else:
                                            next_phase_degree=next_phase.insert_degree
        
                                        # after iph phases after the next iph
                                        for i in range(1,len(self.active_Node.priority_phases_in_primary_branch)):
                                            priority_ph=self.active_Node.priority_phases_in_primary_branch[i] # can be insert phase or priority phase without BFA
                                            path_i=self.active_Node.path_to_priority_phases_in_primary_branch[i]
            
                                            if BRT_lane1 !=None:
                                                path_i_1=copy.copy(path_i)
                                                path_i_1.append(BRT_lane1.id)
                                            
                                            if BRT_lane2 !=None:
                                                path_i_2=copy.copy(path_i)
                                                path_i_2.append(BRT_lane2.id)
                                            
                                            if priority_ph.transit_type =='Priority':
                                                priority_ph_degree=priority_ph.term_degree
                                                priority_ph_next_phase_id=priority_ph.next_phase_id
                                            else:
                                                priority_ph_degree=priority_ph.insert_degree
                                                priority_ph_next_phase_id=priority_ph.phase2_id
                                                
                                            
                                            ################################# here commeted 02.02.2022#######################################    
                                            if next_phase_degree<priority_ph_degree:
                                                
                                                check_any_BRT_closer_than_end_current_phase=False
                                                for BrtLane in self.BrtLane_list:
                                                    # check if any BRT closer than max_duration current phase
                                                    if self.active_Node.data.green_vector[BrtLane.id-1]==1 and\
                                                        self.NormMoveAT(BrtLane) <=self.active_Node.data.max_duration-self.active_Node.data.time_duration+\
                                                            self.IsgMoveSecond(self.interstages[self.active_Node.data.id][self.basic_phases[2].id],BrtLane.id):
                                                        check_any_BRT_closer_than_end_current_phase=True
            
                                                if check_any_BRT_closer_than_end_current_phase==False:
  
                                                    
                                                    # if BRT_lane1 !=None and priority_ph.green_vector[BRT_lane1.id-1]==1 and self.NormMoveAT(BRT_lane1) !=999 and self.NormMoveAT(BRT_lane1)>= self.TimeJ(path_i_1)+self.early_green\
                                                    #     and cycle_second+self.NormMoveAT(BRT_lane1)<=priority_ph.max_end_time+self.IsgMoveSecond(self.interstages[priority_ph.id][priority_ph_next_phase_id],BRT_lane1.id): 
    
                                                    if BRT_lane1 !=None and priority_ph.green_vector[BRT_lane1.id-1]==1 and self.NormMoveAT(BRT_lane1) !=999 and (self.NormMoveAT(BRT_lane1)+cycle_second<=priority_ph.max_end_time+self.IsgMoveSecond(self.interstages[priority_ph.id][priority_ph_next_phase_id],BRT_lane1.id) and ((self.NormMoveAT(BRT_lane1)>=self.TimeJ(path_i_1)+self.early_green) and\
                                                        ((cycle_second+self.Time(path_i)+priority_ph.min_duration+1==priority_ph.max_end_time) and ((previous_priority_phase_1==None) or (previous_priority_phase_1 !=None and self.NormMoveAT(BRT_lane1)+cycle_second>previous_priority_phase_1.max_end_time))))):         
                                                        
                                                        if (BRT_lane2 ==None) or (BRT_lane2 !=None and self.NormMoveAT(BRT_lane2)==999) or\
                                                            ((BRT_lane2 !=None and self.NormMoveAT(BRT_lane2)!=999) and ((self.NormMoveAT(BRT_lane2) +cycle_second > next_phase.max_end_time+self.IsgMoveSecond(self.interstages[next_phase.id][main_branch[1].id],BRT_lane2.id)) or (next_phase.green_vector[BRT_lane2.id-1]==0) or (priority_ph.green_vector[BRT_lane2.id-1]==1))):
                                                            # calc the term value if Brt1 can pass in iph and iph_degree>eqA_degree
                                                            self.active_Node.data.term_to_phase=True
                                                            
                                                            break
                                                    
                                                    
                                                    # if BRT_lane2 !=None and priority_ph.green_vector[BRT_lane2.id-1]==1 and self.NormMoveAT(BRT_lane2) !=999 and self.NormMoveAT(BRT_lane2)>= self.TimeJ(path_i_2)+self.early_green\
                                                    #     and cycle_second+self.NormMoveAT(BRT_lane2)<=priority_ph.max_end_time+self.IsgMoveSecond(self.interstages[priority_ph.id][priority_ph_next_phase_id],BRT_lane2.id): 
                                                    if BRT_lane2 !=None and priority_ph.green_vector[BRT_lane2.id-1]==1 and self.NormMoveAT(BRT_lane2) !=999 and (self.NormMoveAT(BRT_lane2)+cycle_second<=priority_ph.max_end_time+self.IsgMoveSecond(self.interstages[priority_ph.id][priority_ph_next_phase_id],BRT_lane2.id) and ((self.NormMoveAT(BRT_lane2)>=self.TimeJ(path_i_2)+self.early_green) and\
                                                        ((cycle_second+self.Time(path_i)+priority_ph.min_duration+1==priority_ph.max_end_time) and ((previous_priority_phase_2==None) or (previous_priority_phase_2 !=None and self.NormMoveAT(BRT_lane2)+cycle_second>previous_priority_phase_2.max_end_time))))):         

                                                        if (BRT_lane1 ==None) or (BRT_lane1 !=None and self.NormMoveAT(BRT_lane1)==999) or\
                                                            ((BRT_lane1 !=None and self.NormMoveAT(BRT_lane1)!=999) and ((self.NormMoveAT(BRT_lane1)+cycle_second >next_phase.max_end_time+self.IsgMoveSecond(self.interstages[next_phase.id][main_branch[1].id],BRT_lane1.id)) or (next_phase.green_vector[BRT_lane1.id-1]==0) or (priority_ph.green_vector[BRT_lane1.id-1]==1))):
                                                            # calc the term value if Brt2 can pass in iph and iph_degree>eqA_degree
                                                            self.active_Node.data.term_to_phase=True
                                                            
                                                            break
                                                        
                                            ############################################################################                
                                            # check if the next iph can't serve BRT1 and BRT2  (not related to phase degree)
                                            if self.active_Node.data.term_to_phase==False and self.NormAT() !=999 and ((BRT_lane1==None or (self.NormMoveAT(BRT_lane1)+cycle_second >next_phase.max_end_time+self.IsgMoveSecond(self.interstages[next_phase.id][main_branch[1].id],BRT_lane1.id)) or (next_phase.green_vector[BRT_lane1.id-1]==0))\
                                                and (BRT_lane2==None or (self.NormMoveAT(BRT_lane2)+cycle_second >next_phase.max_end_time+self.IsgMoveSecond(self.interstages[next_phase.id][main_branch[1].id],BRT_lane2.id)) or (next_phase.green_vector[BRT_lane2.id-1]==0))):
                                                
                                                # BRT1 arrive befor the regular open of the iph/or arrive exactly when it closes (max_end time) and BRT1 is the closest BRT
                                                if BRT_lane1 !=None and self.NormAT()==self.NormMoveAT(BRT_lane1) and priority_ph.green_vector[BRT_lane1.id-1]==1 and (self.NormMoveAT(BRT_lane1)+cycle_second<=priority_ph.max_end_time and ((self.NormMoveAT(BRT_lane1)<=self.TimeJ(path_i_1)+self.early_green) or\
                                                    ((cycle_second+self.Time(path_i)+priority_ph.min_duration+1==priority_ph.max_end_time) and ((previous_priority_phase_1==None) or (previous_priority_phase_1 !=None and self.NormMoveAT(BRT_lane1)+cycle_second>previous_priority_phase_1.max_end_time))))):
                                                    #print('yes')
                                                    self.active_Node.data.term_to_phase=True  
                                                    break
                                                
                                                # BRT1 arrive befor the Regular open of the iph/or arrive exactly when it closes (max_end time) and BRT1 is the closest BRT
                                                if BRT_lane2 !=None and self.NormAT()==self.NormMoveAT(BRT_lane2) and priority_ph.green_vector[BRT_lane2.id-1]==1 and (self.NormMoveAT(BRT_lane2)+cycle_second<=priority_ph.max_end_time and ((self.NormMoveAT(BRT_lane2)<=self.TimeJ(path_i_2)+self.early_green) or\
                                                    ((cycle_second+self.Time(path_i)+priority_ph.min_duration+1==priority_ph.max_end_time) and ((previous_priority_phase_2==None) or (previous_priority_phase_2 !=None and self.NormMoveAT(BRT_lane2)+cycle_second>previous_priority_phase_2.max_end_time))))):
                                                    #print('yes')
                                                    self.active_Node.data.term_to_phase=True                                                           
                                                    break
                                            if priority_ph.green_vector[BRT_lane1.id-1]==1:
                                                previous_priority_phase_1=copy.copy(priority_ph)
                                            if priority_ph.green_vector[BRT_lane2.id-1]==1:
                                                previous_priority_phase_2=copy.copy(priority_ph)
                                           
                                    #phase################ check if the cycle_length is ok - include the insert time - here take into consideration the min time of each phase #################################################################################3
                                    # exctrat the comp time that we have to take into consideration
                                    if self.active_Node.data.term_to_phase==False and self.active_Node.data.term_to_insert==True:    
                                        reduce_comp=[None]*self.num_veh_movements
                                        total_comp_time=0
                                        phases_list_to_check=copy.copy(self.active_Node.path_till_end[1:-1])
                                        j=0
                                        while j < len(phases_list_to_check):
                                            ph=phases_list_to_check[j]
                                            # if there is overlap phase, add to the main branch the second onverlap phase (overlap=2)
                                            if ph.overlap_phase==1 or ph.overlap_phase==2:
                                                continue
                                            max_temp_comp_ph=0
                                            index_of_max_comp_mov=None
                                            for i in range(self.num_veh_movements):
                                                # if movement i not found in current phase and found in one of the next phase the check if there is a need to take it comp time
                                                if ph.green_vector[i]==1 and self.active_Node.data.green_vector[i]==0:
                                                    # add the max comp time of each phase
                                                    if  self.comp[i]>max_temp_comp_ph and reduce_comp[i]==None:
                                                        max_temp_comp_ph=self.comp[i]
                                                        if index_of_max_comp_mov !=None:
                                                            reduce_comp[index_of_max_comp_mov]=0
                                                        index_of_max_comp_mov=i
                                                    elif reduce_comp[i]==None:
                                                        reduce_comp[i]=0
                                            
                                            if index_of_max_comp_mov !=None:
                                                reduce_comp[index_of_max_comp_mov]=max_temp_comp_ph
                                            j+=1
                                                
                                        for i,comp_i in enumerate (reduce_comp):
                                            if comp_i !=None:
                                                total_comp_time+=comp_i
                                    
                                    
                                    
                                        # check if the time till the end less than the cycle length
                                        # here there is two cases:
                                        # case A: if the insert phase identical to the current phase so we calc the time till the end as calculated in case of AFA
                                        # case B: if the insert phase is not identical to the current phase so we calc the time till the end and check if there is BRT's befor the start of the next phase
                                        NormMoveAT_BRT1=999
                                        NormMoveAT_BRT2=999
                                        
                                        # check if the inset serve the BRT1
                                        if next_phase.green_vector[BRT_lane1.id-1]==1:
                                            NormMoveAT_BRT1=self.NormMoveAT(BRT_lane1)
                                        
                                        # check if the inset serve the BRT2
                                        if next_phase.green_vector[BRT_lane2.id-1]==1:
                                            NormMoveAT_BRT2=self.NormMoveAT(BRT_lane2)
                                        
                                        NormAT=min(NormMoveAT_BRT2,NormMoveAT_BRT1)
                                        
                                        if NormAT==self.NormMoveAT(BRT_lane1):
                                            tail_to_next_phase=self.IsgMoveSecond(self.interstages[next_phase.id][main_branch[1].id],BRT_lane1.id)
                                            if self.active_Node.data.id==next_phase.id:
                                                check_case='A'
                                            else:
                                                check_case='B'
    
                                        if NormAT==self.NormMoveAT(BRT_lane2):
                                            tail_to_next_phase=self.IsgMoveSecond(self.interstages[next_phase.id][main_branch[1].id],BRT_lane2.id)
                                            if self.active_Node.data.id==next_phase.id:
                                                check_case='A'
                                            else:
                                                check_case='B'
                                        
                                        # if self.NormAT()!=999:
                                        #     path_to_the_end_of_cycle=[self.active_Node.data]
                                        #     for ph in self.active_Node.branches_list[0]:
                                        #         if ph.transit_type !='Insert':
                                        path_to_the_end_of_cycle=self.active_Node.path_till_end
                                        if NormAT!=999 and check_case=='A' and (cycle_second + self.Time(path_to_the_end_of_cycle,'min') + min(NormAT-tail_to_next_phase-1,next_phase.max_end_time-cycle_second) + total_comp_time>= self.cycle_length): # 1 is the min duration of BFA
                                            self.active_Node.data.term_to_phase=True
                                        elif NormAT !=999 and check_case=='B':
                                            next_priority_phase_BRT1=None
                                            path_to_next_priority_phase_BRT1=None
                                            next_priority_phase_BRT2=None
                                            path_to_next_priority_phase_BRT2=None
                                            current_priority_phase_index=None
                                            for i,iph in enumerate(self.active_Node.priority_phases_in_primary_branch):
                                                if iph.max_end_time==next_phase.max_end_time:
                                                    current_priority_phase_index=i
                                                    break
                                            if current_priority_phase_index !=None and current_priority_phase_index<len(self.active_Node.priority_phases_in_primary_branch):
                                                for j in range (i+1,len(self.active_Node.priority_phases_in_primary_branch)):
                                                    if self.active_Node.priority_phases_in_primary_branch[j].green_vector[BRT_lane1.id-1]==1 and next_priority_phase_BRT1==None:
                                                        next_priority_phase_BRT1=self.active_Node.priority_phases_in_primary_branch[j]
                                                        path_to_next_priority_phase_BRT1=copy.copy(self.active_Node.path_to_priority_phases_in_primary_branch[j])
                                                        path_to_next_priority_phase_BRT1.append(BRT_lane1.id)
                                                    
                                                    if self.active_Node.priority_phases_in_primary_branch[j].green_vector[BRT_lane2.id-1]==1 and next_priority_phase_BRT2==None:
                                                        next_priority_phase_BRT2=self.active_Node.priority_phases_in_primary_branch[j]
                                                        path_to_next_priority_phase_BRT2=copy.copy(self.active_Node.path_to_priority_phases_in_primary_branch[j])
                                                        path_to_next_priority_phase_BRT2.append(BRT_lane2.id)
                                            
                                          
                                            NormMoveAT_BRT1_new=999
                                            NormMoveAT_BRT2_new=999
                                            if BRT_lane1 !=None and ((next_priority_phase_BRT1 !=None and next_phase.green_vector[BRT_lane1.id-1]==1 and (self.NormMoveAT(BRT_lane1)<=self.TimeJ(path_to_next_priority_phase_BRT1)+self.early_green)) or (self.NormMoveAT(BRT_lane1) !=999 and next_priority_phase_BRT1 ==None and next_phase.green_vector[BRT_lane1.id-1]==1 )):
                                                NormMoveAT_BRT1_new=self.NormMoveAT(BRT_lane1)
                                            if BRT_lane2 !=None and ((next_priority_phase_BRT2 !=None and next_phase.green_vector[BRT_lane2.id-1]==1 and (self.NormMoveAT(BRT_lane2)<=self.TimeJ(path_to_next_priority_phase_BRT2)+self.early_green)) or (self.NormMoveAT(BRT_lane2) !=999 and next_priority_phase_BRT2 ==None and next_phase.green_vector[BRT_lane2.id-1]==1 )):
                                                NormMoveAT_BRT2_new=self.NormMoveAT(BRT_lane2)
                                            
                                            NormAT_new=min(NormMoveAT_BRT2_new,NormMoveAT_BRT1_new)
                                            if NormAT_new<999:
                                                path_from_insert_to_end=copy.copy(path_to_the_end_of_cycle)
                                                path_from_insert_to_end[0]=next_phase
                                                add_time=max(self.IsgDuration(self.interstages[self.active_Node.data.id][next_phase.id])+next_phase.min_duration+1,NormAT_new)+total_comp_time
                                                if self.Time(path_from_insert_to_end,'min')+add_time + 1 >= self.cycle_length:
                                                    #pass
                                                    self.active_Node.data.term_to_phase=True
    
                                    
                                    #phase################ check if the cycle_length is ok - without the insert time - here take into consideration phase degree #################################################################################3
                                    if self.active_Node.data.term_to_phase==False:
                                        reduce_comp=[None]*self.num_veh_movements
                                        total_comp_time=0
                                        current_ph_degree=self.active_Node.path_till_end[0].term_degree
                                        phases_list_to_check=copy.copy(self.active_Node.path_till_end[1:-1])
                                        temp_comp=[0]*self.num_veh_movements
                                        j=0
                                        while j < len(phases_list_to_check): 
                                            ph=phases_list_to_check[j]
                                            if ph.overlap_phase==1 or ph.overlap_phase==2:
                                                continue
                                            if ph.term_degree<=current_ph_degree:
                                                for i in range(self.num_veh_movements):
                                                    if ph.green_vector[i]==1:
                                                        temp_comp[i]=self.comp[i]
                                            j+=1
                                        
                                        
                                        j=0
                                        while j < len(phases_list_to_check):
                                            ph=phases_list_to_check[j]
                                            if ph.overlap_phase==1 or ph.overlap_phase==2:
                                                continue
                                            max_temp_comp_ph=0
                                            index_of_max_comp_mov=None
                                            for i in range(self.num_veh_movements):
                                                if ph.green_vector[i]==1 and next_phase.green_vector[i]==0 and self.active_Node.data.green_vector[i]==0:
                                                    if  temp_comp[i]>max_temp_comp_ph and reduce_comp[i]==None:
                                                        max_temp_comp_ph=temp_comp[i]
                                                        if index_of_max_comp_mov !=None:
                                                            reduce_comp[index_of_max_comp_mov]=0
                                                        index_of_max_comp_mov=i
                                                    elif reduce_comp[i]==None:
                                                        reduce_comp[i]=0
                                            
                                            if index_of_max_comp_mov !=None:
                                                reduce_comp[index_of_max_comp_mov]=max_temp_comp_ph
                                            j+=1
                                                
                                        for i,comp_i in enumerate (reduce_comp):
                                            if comp_i !=None:
                                                total_comp_time+=comp_i
                                        
                                        if self.Time(self.active_Node.path_till_end)+total_comp_time>=self.cycle_length:
                                                    self.active_Node.data.term_to_phase=True
                                                    
                                    
                                    # check the max_ped_red duration            
                                    # calc the cumulitive red time of each crosswalk in case if Preem_0=True (here the crosswalk that not included in AFA)
                                    # if self.active_Node.data.term_to_phase==False or self.active_Node.data.term_to_insert==True:       
                                    #     for corsswalk in self.crosswalks:
                                    #         if self.active_Node.data.green_vector[corsswalk.crosswalk_index]==0:
                                    #             NormMoveAT_BRT1=999
                                    #             NormMoveAT_BRT2=999
                                                
                                    #             # check if the inset serve the BRT1
                                    #             if next_phase.green_vector[BRT_lane1.id-1]==1:
                                    #                 NormMoveAT_BRT1=self.NormMoveAT(BRT_lane1)
                                                
                                    #             # check if the inset serve the BRT2
                                    #             if next_phase.green_vector[BRT_lane2.id-1]==1:
                                    #                 NormMoveAT_BRT2=self.NormMoveAT(BRT_lane2)
                                                
                                    #             NormAT=min(NormMoveAT_BRT2,NormMoveAT_BRT1)
                                    #             TimeStringJ=[self.active_Node.data]
                                    #             if main_branch !=None:
                                    #                 for ph in main_branch:
                                    #                     if ph.transit_type !='Insert' and ph.overlap_phase<=0:
                                    #                         TimeStringJ.append(ph)
                                    #                         if ph.green_vector[corsswalk.crosswalk_index]==1:
                                    #                             TimeStringJ.append(corsswalk.crosswalk_index+1)
                                    #                             break
                                    #                 if self.active_Node.data.term_to_insert==True:
                                    #                     TimeStringJ[0]=next_phase
                                    #                     if next_phase.green_vector[corsswalk.crosswalk_index]==1:
                                    #                         time_till_open_crossWalk=self.IsgDuration(self.interstages[self.active_Node.data.id][next_phase.id])
                                    #                     else:
                                    #                         time_till_open_crossWalk= max(self.IsgDuration(self.interstages[self.active_Node.data.id][next_phase.id])+next_phase.min_duration+1,NormAT)+self.TimeJ(TimeStringJ,'max')
                                    #                 else:
                                    #                     time_till_open_crossWalk=self.TimeJ(TimeStringJ,'max')
                                    #                 backward_time=max(0,corsswalk.pPedMaxRed-time_till_open_crossWalk)
                                    #                 if t>=backward_time:
                                    #                     if np.sum(self.signal_indications[corsswalk.crosswalk_index][(t-backward_time):t])==0:
                                    #                         self.active_Node.data.term_to_phase=True
                                    #                         if next_phase.green_vector[corsswalk.crosswalk_index]==0:
                                    #                             self.active_Node.data.term_to_insert=False
                                                                               
                            elif main_branch !=None:
                                OkComp=True
                                for okComp_i in OkComp_no_insert:
                                    if okComp_i==False:
                                        OkComp=False
                                        break
                                if OkComp==True:
                                    if cycle_second+time_till_end_cycle>=self.cycle_length:
                                            self.active_Node.data.term_to_phase=True
                                        
                                    if self.active_Node.data.term_to_phase==False:
                                        # check if the BRT's arrives between Priority phases (in case and there is no AFA and BFA)
                                        previous_priority_phase_1=None
                                        previous_priority_phase_2=None
                                        for i in range(0,len(self.active_Node.priority_phases_in_primary_branch)):
                                            priority_ph=self.active_Node.priority_phases_in_primary_branch[i] # can be insert phase or priority phase without BFA
                                            path_i=self.active_Node.path_to_priority_phases_in_primary_branch[i]
            
                                            if BRT_lane1 !=None:
                                                path_i_1=copy.copy(path_i)
                                                path_i_1.append(BRT_lane1.id)
                                            
                                            if BRT_lane2 !=None:
                                                path_i_2=copy.copy(path_i)
                                                path_i_2.append(BRT_lane2.id)
                                            
                                            if priority_ph.transit_type =='Priority':
                                                priority_ph_degree=priority_ph.term_degree
                                                priority_ph_next_phase_id=priority_ph.next_phase_id
                                            else:
                                                priority_ph_degree=priority_ph.insert_degree
                                                priority_ph_next_phase_id=priority_ph.phase2_id
                                            
                                              # BRT1 arrive befor the regular open of the iph/or arrive exactly when it closes (max_end time) and BRT1 is the closest BRT
                                            if BRT_lane1 !=None and self.NormAT()==self.NormMoveAT(BRT_lane1) and priority_ph.green_vector[BRT_lane1.id-1]==1 and (self.NormMoveAT(BRT_lane1)+cycle_second<=priority_ph.max_end_time and ((self.NormMoveAT(BRT_lane1)<=self.TimeJ(path_i_1)+self.early_green) or\
                                                ((cycle_second+self.Time(path_i)+priority_ph.min_duration+1==priority_ph.max_end_time) and ((previous_priority_phase_1==None) or (previous_priority_phase_1 !=None and self.NormMoveAT(BRT_lane1)+cycle_second>previous_priority_phase_1.max_end_time))))):
            
                                                self.active_Node.data.term_to_phase=True  
                                                break
                                            
                                            # BRT1 arrive befor the regular open of the iph/or arrive exactly when it closes (max_end time) and BRT1 is the closest BRT
                                            if BRT_lane2 !=None and self.NormAT()==self.NormMoveAT(BRT_lane2) and priority_ph.green_vector[BRT_lane2.id-1]==1 and (self.NormMoveAT(BRT_lane2)+cycle_second<=priority_ph.max_end_time and ((self.NormMoveAT(BRT_lane2)<=self.TimeJ(path_i_2)+self.early_green) or\
                                                ((cycle_second+self.Time(path_i)+priority_ph.min_duration+1==priority_ph.max_end_time) and ((previous_priority_phase_2==None) or (previous_priority_phase_2 !=None and self.NormMoveAT(BRT_lane2)+cycle_second>previous_priority_phase_2.max_end_time))))):
                                                
                                                self.active_Node.data.term_to_phase=True                                                           
                                                break
                                            
                                            if priority_ph.green_vector[BRT_lane1.id-1]==1:
                                                previous_priority_phase_1=copy.copy(priority_ph)
                                            if priority_ph.green_vector[BRT_lane2.id-1]==1:
                                                previous_priority_phase_2=copy.copy(priority_ph)
                                        
                                    #phase################ check if the cycle_length is ok - here take into consideration phase degree #################################################################################3
                                    if self.active_Node.data.term_to_phase==False:
                                        reduce_comp=[None]*self.num_veh_movements
                                        total_comp_time=0
                                        current_ph_degree=self.active_Node.path_till_end[0].term_degree
                                        phases_list_to_check=copy.copy(self.active_Node.path_till_end[1:-1])
                                        temp_comp=[0]*self.num_veh_movements
                                        j=0
                                        while j < len(phases_list_to_check): 
                                            ph=phases_list_to_check[j]
                                            if ph.overlap_phase==1 or ph.overlap_phase==2:
                                                continue
                                            if ph.term_degree<=current_ph_degree:
                                                for i in range(self.num_veh_movements):
                                                    if ph.green_vector[i]==1:
                                                        temp_comp[i]=self.comp[i]
                                            j+=1
                                        
                                        
                                        j=0
                                        while j < len(phases_list_to_check):
                                            ph=phases_list_to_check[j]
                                            if ph.overlap_phase==1 or ph.overlap_phase==2:
                                                continue
                                            max_temp_comp_ph=0
                                            index_of_max_comp_mov=None
                                            for i in range(self.num_veh_movements):
                                                if ph.green_vector[i]==1 and self.active_Node.data.green_vector[i]==0:
                                                    if  temp_comp[i]>max_temp_comp_ph and reduce_comp[i]==None:
                                                        max_temp_comp_ph=temp_comp[i]
                                                        if index_of_max_comp_mov !=None:
                                                            reduce_comp[index_of_max_comp_mov]=0
                                                        index_of_max_comp_mov=i
                                                    elif reduce_comp[i]==None:
                                                        reduce_comp[i]=0
                                            
                                            if index_of_max_comp_mov !=None:
                                                reduce_comp[index_of_max_comp_mov]=max_temp_comp_ph
                                            j+=1
                                                
                                        for i,comp_i in enumerate (reduce_comp):
                                            if comp_i !=None:
                                                total_comp_time+=comp_i
                                        
                                        if self.Time(self.active_Node.path_till_end)+total_comp_time>=self.cycle_length:
                                                    self.active_Node.data.term_to_phase=True
                                        
                                        
                            if main_branch[0].transit_type =='Insert' and self.active_Node.data.term_to_insert==False and self.active_Node.data.term_to_phase==True:
                                
                                any_detector_is_active=True
                                if main_branch[1].transit_type!='Insert' and (main_branch[1].demand_detectors !=[] or main_branch[1].pushbuttons_end !=[] or main_branch[1].pushbuttons_start !=[] or (main_branch[1].pushbuttons_for_continues_crossing !=[] and main_branch[0].continues_crossing_phase==True)):  
                                    any_detector_is_active=False
                                    if main_branch[1].demand_detectors !=[] and any_detector_is_active==False:
                                        for Dd in main_branch[1].demand_detectors:
                                            if self.demand_detectors_list[Dd.movement_index].active==True:
                                                any_detector_is_active=True
                                               
                                    if main_branch[1].pushbuttons_end !=[] and any_detector_is_active==False:
                                        for Pd in main_branch[1].pushbuttons_end:
                                            if self.pushbutton_end_list[Pd.crosswalk_index-self.num_veh_movements].active==True:
                                                any_detector_is_active=True
                                               
                                    if main_branch[1].pushbuttons_start !=[] and any_detector_is_active==False:
                                        for Pd in main_branch[1].pushbuttons_start:
                                            if self.pushbutton_start_list[Pd.crosswalk_index-self.num_veh_movements].active==True:
                                                any_detector_is_active=True
                                             
                                    if main_branch[1].pushbuttons_for_continues_crossing !=[] and any_detector_is_active==False:
                                        for Pd in main_branch[1].pushbuttons_for_continues_crossing:
                                            if self.pushbutton_start_list[Pd.crosswalk_index-self.num_veh_movements].active==True:
                                                any_detector_is_active=True
                                    
                                if any_detector_is_active==True:
                                    self.active_Node.data.term_to_node_id=main_branch[1].term_to_node_id
                                    break
                            else:
                                  
                                if main_branch[0].transit_type =='Insert' and self.active_Node.data.term_to_insert==True:
                                   
                                    self.active_Node.data.term_to_node_id=main_branch[0].term_to_node_id
                                    break
                                elif main_branch[0].transit_type =='Insert' and self.active_Node.data.term_to_insert==False and self.active_Node.data.term_to_phase==False:
                                  
                                    self.active_Node.data.term_to_node_id=None
                                    break
                                
                                elif main_branch[0].transit_type !='Insert' and self.active_Node.data.term_to_insert==False and self.active_Node.data.term_to_phase==True:
                                  
                                    self.active_Node.data.term_to_node_id=main_branch[0].term_to_node_id
                                    break
                                
                                elif main_branch[0].transit_type !='Insert' and self.active_Node.data.term_to_insert==False and self.active_Node.data.term_to_phase==False:
                                   
                                    self.active_Node.data.term_to_node_id=None
                                    break
                                
                                elif main_branch[0].transit_type !='Insert' and self.active_Node.data.term_to_insert==True:# and self.active_Node.data.term_to_phase==False:
                                    print('somting wrong')
                                    break
                                
                #1  #####################################################################################################
                ######################################################################################################                
                # done eqA or done Regular phase not overlap case=-1
                if self.active_Node.data.overlap_phase !=-1 and (self.active_Node.id<=1 or self.active_Node.data.transit_type =='Regular'):                      
                    if self.active_Node.data.time_duration>=self.active_Node.data.min_duration:

                        if self.active_Node.branches_list==[] and cycle_second>=self.active_Node.data.max_end_time:
                            self.active_Node.data.term_to_phase=True

                            
                        self.last_running_phase = self.active_Node.data
                        #self.last_running_Node = copy.copy(self.active_Node)
                        self.active_Node=self.active_Node.right    
                    return green_vector, cycle_second
                
                                
                #2  #####################################################################################################
                ######################################################################################################
                # done AFA phase
                if self.active_Node.data.extend_first_phase==True and self.active_Node.data.transit_type =='Insert':                      
                    
                    # update the max end time of IFI phase
                    if self.active_Node.data.time_duration>=self.active_Node.data.min_duration:
                        iFi_phase=self.active_Node.data
                        reduce_comp=[None]*self.num_veh_movements
                        total_comp=0
                        for j,ph in enumerate(self.basic_phases):
                            max_temp_comp_ph=0
                            index_of_max_comp_mov=None
                            for i in range(self.num_veh_movements):
                                if ph.green_vector[i]==1 and iFi_phase.green_vector[i]==0 and ph.continues_crossing_phase==False:
                                    if  self.comp[i]>max_temp_comp_ph and reduce_comp[i]==None:
                                        max_temp_comp_ph=self.comp[i]
                                        if index_of_max_comp_mov !=None:
                                            reduce_comp[index_of_max_comp_mov]=0
                                        index_of_max_comp_mov=i
                                    elif reduce_comp[i]==None:
                                        reduce_comp[i]=0
                            
                            if index_of_max_comp_mov !=None:
                                reduce_comp[index_of_max_comp_mov]=max_temp_comp_ph

                        NormEndTime_iFi=iFi_phase.max_end_time
                        for i,comp_i in enumerate (reduce_comp):
                            if comp_i !=None:
                                NormEndTime_iFi-=comp_i
                                total_comp+=comp_i
                                
                        self.active_Node.data.max_end_time=NormEndTime_iFi
                        
                        # check if the runing the passed the max end time of IFI phase
                        if cycle_second>=NormEndTime_iFi:
                            self.last_running_phase = self.active_Node.data
                            #self.last_running_Node = copy.copy(self.active_Node)
                            self.active_Node=self.active_Node.right    
                            return green_vector, cycle_second
                        
                        
                        
                        # check if all the BRT's after the max end time of IFI phase
                        if  ((BRT_lane1 ==None or (iFi_phase.green_vector[BRT_lane1.id-1]==0) or (BRT_lane1 !=None and (self.NormMoveAT(BRT_lane1)+cycle_second > NormEndTime_iFi+self.IsgMoveSecond(self.interstages[iFi_phase.id][self.basic_phases[2].id],BRT_lane1.id)) and (iFi_phase.green_vector[BRT_lane1.id-1]==1)))\
                            and (BRT_lane1 ==None or (iFi_phase.green_vector[BRT_lane2.id-1]==0) or (BRT_lane2 !=None and (self.NormMoveAT(BRT_lane2)+cycle_second > NormEndTime_iFi+self.IsgMoveSecond(self.interstages[iFi_phase.id][self.basic_phases[2].id],BRT_lane2.id)) and (iFi_phase.green_vector[BRT_lane2.id-1]==1)))):
                            self.last_running_phase = self.active_Node.data
                            #self.last_running_Node = copy.copy(self.active_Node)
                            self.active_Node=self.active_Node.right    
                            return green_vector, cycle_second
                        
                        
                        # check if the cycle length is not ok
                        NormMoveAT_BRT1=999
                        NormMoveAT_BRT2=999
                        if iFi_phase.green_vector[BRT_lane1.id-1]==1:
                            NormMoveAT_BRT1=self.NormMoveAT(BRT_lane1)
                        
                        if iFi_phase.green_vector[BRT_lane2.id-1]==1:
                            NormMoveAT_BRT2=self.NormMoveAT(BRT_lane2)
                        
                        NormAT=min(NormMoveAT_BRT2,NormMoveAT_BRT1)
                        path_to_the_end_of_cycle=self.active_Node.path_till_end
                        
                        if NormAT==self.NormMoveAT(BRT_lane1):
                            tail_to_next_phase=self.IsgMoveSecond(self.interstages[iFi_phase.id][path_to_the_end_of_cycle[1].id],BRT_lane1.id)
    
                        elif NormAT==self.NormMoveAT(BRT_lane2):
                            tail_to_next_phase=self.IsgMoveSecond(self.interstages[iFi_phase.id][path_to_the_end_of_cycle[1].id],BRT_lane2.id)
    
                        if (cycle_second + self.Time(path_to_the_end_of_cycle,'min') + max(0,NormAT-tail_to_next_phase-1) >= self.cycle_length): # 1 is the min duration of BFA
                            self.last_running_phase = self.active_Node.data
                            #self.last_running_Node = copy.copy(self.active_Node)
                            self.active_Node=self.active_Node.right    
                            return green_vector, cycle_second
                    
                    return green_vector, cycle_second
                                
                #3  #####################################################################################################
                ######################################################################################################
                # done Priority phase
                
                if self.active_Node.id !=1 and self.active_Node.id !=0 and self.active_Node.data.transit_type =='Priority':
                    #print('A')                     


                    if cycle_second>self.active_Node.data.max_end_time:
                        self.active_Node.data.term_to_phase=True
                        self.last_running_phase = self.active_Node.data
                        self.active_Node=self.active_Node.right    
                        return green_vector, cycle_second
                    
                    if self.active_Node.data.time_duration>=self.active_Node.data.min_duration:
                        if self.active_Node.branches_list !=[]:
                            try:
                                num_branches=self.active_Node.branches_list[0][0].id
                                num_branches=len(self.active_Node.branches_list)
                                main_branch=self.active_Node.branches_list[0]
                            except Exception: 
                                num_branches=1
                                main_branch=self.active_Node.branches_list[0]
                        else:
                           num_branches=0 
                           main_branch=[]
                            
                        OkComp_no_insert=[True]*self.num_veh_movements
                        for i in range(self.num_veh_movements): 
                            # the movements without Ed are OkComp=True
                            this_movement_with_Ed=False
                            if self.active_Node.data.green_vector[i]==1:
                                for Ed in self.active_Node.data.extension_detectors:
                                    if Ed.movement_index==i:
                                        this_movement_with_Ed=True
                                        break
                            
                            if self.active_Node.data.green_vector[i]==1 and this_movement_with_Ed==True:
                                # assume the comp_no_insert is not ok
                                OkComp_no_insert[i]=False
                                NormCumCycleGT_i= self.NormCumCycleGT (self.extension_detectors_list[i], self.movements[i].pCumPeriod,cycle_second,t)
                                cumlitave_green_time_phase=NormCumCycleGT_i
                                pass_to_phase=None
                                K=-1
                                if main_branch !=None:
                                    # in case that there is no insert searching for the next phase in order to add the time in the interstage
                                    for k,ph in enumerate(main_branch):
                                        K=k
                                        if ph.transit_type != 'Insert' and main_branch[k].overlap_phase<=0:
                                            if ph.demand_detectors==[] and ph.pushbuttons_end==[] and ph.pushbuttons_start==[] and pass_to_phase==None:  
                                                pass_to_phase=ph
 
                                            if ph.demand_detectors !=[] and pass_to_phase==None:
                                                for Dd in ph.demand_detectors:
                                                    if self.demand_detectors_list[Dd.movement_index].active==True:
                                                        pass_to_phase=ph
                                                        break
                                            if ph.pushbuttons_end !=[] and pass_to_phase==None:
                                                for Pd in ph.pushbuttons_end:
                                                    if self.pushbutton_end_list[Pd.crosswalk_index-self.num_veh_movements].active==True:
                                                        pass_to_phase=ph
                                                        break
                                            if ph.pushbuttons_start !=[] and pass_to_phase==None:
                                                for Pd in ph.pushbuttons_start:
                                                    if self.pushbutton_start_list[Pd.crosswalk_index-self.num_veh_movements].active==True:
                                                        pass_to_phase=ph
                                                        break
                                            if ph.pushbuttons_for_continues_crossing !=[] and pass_to_phase==None:
                                                for Pd in ph.pushbuttons_for_continues_crossing:
                                                    if self.pushbutton_start_list[Pd.crosswalk_index-self.num_veh_movements].active==True:
                                                        pass_to_phase=ph
                                                        break
                                            if pass_to_phase !=None:
                                                
                                                # after finding the next phase add the additional green time (during the interstage)
                                                cumlitave_green_time_phase+=self.IsgMoveSecond(self.interstages[self.active_Node.data.id][ph.id],i+1)
                                                
                                                # the next phase can serve movement i, so add her min/max (according to phase degree) to cum green time
                                                if ph.green_vector[i]==1 and ph.overlap_phase<=0:
                                                    if ph.term_degree>self.active_Node.data.term_degree:
                                                        if ph.overlap_phase !=-1:
                                                            cumlitave_green_time_phase+=ph.max_duration
                                                        else:
                                                            cumlitave_green_time_phase+=ph.max_duration_overlap
                                                    else:
                                                        cumlitave_green_time_phase+=ph.min_duration
                                                    
                                                    # calc the green time of movement i during the interstage between the ph (that also serve movement i) and the phase after
                                                    # if can't guess the next phase after the ph, choosing the interstage that gives min green time for movement i (worst case)
                                                    if len(main_branch)>k+1:
                                                        if main_branch[k+1].transit_type !='Insert':
                                                            next_ph=main_branch[k+1]
                                                        else:
                                                            next_ph=main_branch[k+2]
                                                            
                                                        if next_ph.demand_detectors==[] and  next_ph.pushbuttons_end==[] and next_ph.pushbuttons_start==[] and next_ph.overlap_phase<=0 :
                                                            cumlitave_green_time_phase+=self.IsgMoveSecond(self.interstages[ph.id][next_ph.id],i+1)
                                                        else:
                                                            add_time=self.IsgMoveSecond(self.interstages[main_branch[k].id][self.basic_phases[0].id],i+1)
                                                            for j in range(k+1,len(main_branch)):    
                                                                if main_branch[j].transit_type !='Insert' and main_branch[j].overlap_phase<=0: 
                                                                    if self.IsgMoveSecond(self.interstages[main_branch[k].id][main_branch[j].id],i+1)<add_time:
                                                                        add_time=self.IsgMoveSecond(self.interstages[main_branch[k].id][main_branch[j].id],i+1)
                                                            cumlitave_green_time_phase+=add_time        
                                                        
                                                        # searching for another phase that sure can serve this movement and add it time (according to phase degree) to cum green time
                                                        for j in range(k+1,len(main_branch)):    
                                                            if main_branch[j].transit_type !='Insert' and main_branch[j].overlap_phase<=0: 
                                                                if main_branch[j].green_vector[i]==1 and main_branch[j].pushbuttons_end==[] and main_branch[j].pushbuttons_start==[] and main_branch[j].overlap_phase<=0: 
                                                                    if main_branch[j].demand_detectors==[]:
                                                                        if main_branch[j].term_degree>self.active_Node.data.term_degree:
                                                                            if main_branch[j].overlap_phase !=-1:
                                                                                cumlitave_green_time_phase+=main_branch[j].max_duration
                                                                            else:
                                                                                cumlitave_green_time_phase+=main_branch[j].max_duration_overlap
                                                                        else:
                                                                            cumlitave_green_time_phase+=main_branch[j].min_duration
                                                                    else:
                                                                        for Dd in main_branch[j].demand_detectors:
                                                                            if Dd.movement_index==i:
                                                                                if main_branch[j].term_degree>self.active_Node.data.term_degree:
                                                                                    if main_branch[j].overlap_phase !=-1:
                                                                                        cumlitave_green_time_phase+=main_branch[j].max_duration
                                                                                    else:
                                                                                        cumlitave_green_time_phase+=main_branch[j].max_duration_overlap
                                                                                else:
                                                                                    cumlitave_green_time_phase+=main_branch[j].min_duration
                                                            
                                                else:
                                                    # if the ph (pass_to_phase) can't serve movement i, just search for another phase that sure can serve this movement and add it time (according to phase degree) to cum green time
                                                    for j in range(k+1,len(main_branch)):    
                                                        if main_branch[j].transit_type !='Insert' and main_branch[j].overlap_phase<=0: 
                                                            if main_branch[j].green_vector[i]==1 and main_branch[j].pushbuttons_end==[] and main_branch[j].pushbuttons_start==[] and main_branch[j].overlap_phase<=0: 
                                                                if main_branch[j].demand_detectors==[]:
                                                                    if main_branch[j].term_degree>self.active_Node.data.term_degree:
                                                                        if main_branch[j].overlap_phase !=-1:
                                                                            cumlitave_green_time_phase+=main_branch[j].max_duration
                                                                        else:
                                                                            cumlitave_green_time_phase+=main_branch[j].max_duration_overlap
                                                                    else:
                                                                        cumlitave_green_time_phase+=main_branch[j].min_duration
                                                                else:
                                                                    for Dd in main_branch[j].demand_detectors:
                                                                        if Dd.movement_index==i:
                                                                            if main_branch[j].term_degree>self.active_Node.data.term_degree:
                                                                                if main_branch[j].overlap_phase !=-1:
                                                                                    cumlitave_green_time_phase+=main_branch[j].max_duration
                                                                                else:
                                                                                    cumlitave_green_time_phase+=main_branch[j].max_duration_overlap
                                                                            else:
                                                                                cumlitave_green_time_phase+=main_branch[j].min_duration
                                                
                                                
                                                break
                                # if there no phase after the current phase (the insert not considered because here updating okcomp to phase not insert)
                                if pass_to_phase==None and K==len(main_branch)-1:
                                    cumlitave_green_time_phase+=self.IsgMoveSecond(self.interstages[self.active_Node.data.id][self.logic.data.id],i+1)
                                if cumlitave_green_time_phase>=self.movements[i].pReqCumDuration:
                                    OkComp_no_insert[i]=True
                                
                                
                                
                                
                                
                        OkComp=True
                        for okComp_i in OkComp_no_insert:
                            if okComp_i==False:
                                OkComp=False
                                break
                        
                        if OkComp==True:
                            #print(self.active_Node.id)  
                            # if the time passed the max end time
                            if cycle_second>self.active_Node.data.max_end_time :
                                self.last_running_phase = self.active_Node.data
                                #self.last_running_Node = copy.copy(self.active_Node)
                                self.active_Node=self.active_Node.right    
                                return green_vector, cycle_second
                            
                            # check if the cycle length not ok
                            reduce_comp=[None]*self.num_veh_movements
                            total_comp_time=0
                            phases_list_to_check=copy.copy(self.active_Node.path_till_end[1:-1])
                            j=0
                            while j < len(phases_list_to_check):
                                ph=phases_list_to_check[j]
                                # if there is overlap phase, add to the main branch the second onverlap phase (overlap=2)
                                if ph.overlap_phase==1 or ph.overlap_phase==2:
                                    continue
                                max_temp_comp_ph=0
                                index_of_max_comp_mov=None
                                for i in range(self.num_veh_movements):
                                    # if movement i not found in current phase and found in one of the next phase the check if there is a need to take it comp time
                                    if ph.green_vector[i]==1 and self.active_Node.data.green_vector[i]==0:
                                        # add the max comp time of each phase
                                        if  self.comp[i]>max_temp_comp_ph and reduce_comp[i]==None:
                                            max_temp_comp_ph=self.comp[i]
                                            if index_of_max_comp_mov !=None:
                                                reduce_comp[index_of_max_comp_mov]=0
                                            index_of_max_comp_mov=i
                                        elif reduce_comp[i]==None:
                                            reduce_comp[i]=0
                                
                                if index_of_max_comp_mov !=None:
                                    reduce_comp[index_of_max_comp_mov]=max_temp_comp_ph
                                j+=1
                                    
                            for i,comp_i in enumerate (reduce_comp):
                                if comp_i !=None:
                                    total_comp_time+=comp_i
                            
                            NormMoveAT_BRT1=999
                            NormMoveAT_BRT2=999
                            if BRT_lane1!=None and self.active_Node.data.green_vector[BRT_lane1.id-1]==1:
                                NormMoveAT_BRT1=self.NormMoveAT(BRT_lane1)
                            
                            if BRT_lane2!=None and self.active_Node.data.green_vector[BRT_lane2.id-1]==1:
                                NormMoveAT_BRT2=self.NormMoveAT(BRT_lane2)
                            
                            NormAT=min(NormMoveAT_BRT2,NormMoveAT_BRT1)
                            path_to_the_end_of_cycle=self.active_Node.path_till_end
                            
                            if NormAT==self.NormMoveAT(BRT_lane1):
                                tail_to_next_phase=self.IsgMoveSecond(self.interstages[self.active_Node.data.id][path_to_the_end_of_cycle[1].id],BRT_lane1.id)
    
                            elif NormAT==self.NormMoveAT(BRT_lane2):
                                tail_to_next_phase=self.IsgMoveSecond(self.interstages[self.active_Node.data.id][path_to_the_end_of_cycle[1].id],BRT_lane2.id)
    
        
                            if (BRT_lane1!=None or BRT_lane2!=None) and (cycle_second + self.Time(path_to_the_end_of_cycle,'min') + max(0,NormAT-tail_to_next_phase-1) +total_comp_time >= self.cycle_length): # 1 is the min duration of BFA
                                self.active_Node.data.term_to_phase=True
                                self.last_running_phase = self.active_Node.data
                                #self.last_running_Node = copy.copy(self.active_Node)
                                self.active_Node=self.active_Node.right    
                                return green_vector, cycle_second
                            # print(self.NormMoveAT(BRT_lane1))
                            # print(cycle_second)
                            # print( (self.NormMoveAT(BRT_lane1)+cycle_second > self.active_Node.data.max_end_time+self.IsgMoveSecond(self.interstages[self.active_Node.data.id][self.active_Node.path_till_end[1].id],BRT_lane1.id)))
                            
                            #print( (self.NormMoveAT(BRT_lane2)+cycle_second > self.active_Node.data.max_end_time+self.IsgMoveSecond(self.interstages[self.active_Node.data.id][self.active_Node.path_till_end[1].id],BRT_lane2.id)))
                            # check if all the BRT's after the max end time of priority phase
                            if  ((BRT_lane1 ==None or (self.active_Node.data.green_vector[BRT_lane1.id-1]==0) or (BRT_lane1 !=None  and (self.NormMoveAT(BRT_lane1)+cycle_second > self.active_Node.data.max_end_time+self.IsgMoveSecond(self.interstages[self.active_Node.data.id][self.active_Node.path_till_end[1].id],BRT_lane1.id)) and (self.active_Node.data.green_vector[BRT_lane1.id-1]==1)))\
                                and (BRT_lane2 ==None or (self.active_Node.data.green_vector[BRT_lane2.id-1]==0) or (BRT_lane2 !=None and (self.NormMoveAT(BRT_lane2)+cycle_second > self.active_Node.data.max_end_time+self.IsgMoveSecond(self.interstages[self.active_Node.data.id][self.active_Node.path_till_end[1].id],BRT_lane2.id)) and (self.active_Node.data.green_vector[BRT_lane2.id-1]==1)))):
                                
                             
                                for i in range(0,len(self.active_Node.priority_phases_in_primary_branch)):
                                    priority_ph=self.active_Node.priority_phases_in_primary_branch[i] # can be insert phase or priority phase without BFA
                                    path_i=self.active_Node.path_to_priority_phases_in_primary_branch[i]
    
                                    if BRT_lane1 !=None:
                                        path_i_1=copy.copy(path_i)
                                        path_i_1.append(BRT_lane1.id)
                                    
                                    if BRT_lane2 !=None:
                                        path_i_2=copy.copy(path_i)
                                        path_i_2.append(BRT_lane2.id)
                                    
                                    if priority_ph.transit_type =='Priority':
                                        priority_ph_degree=priority_ph.term_degree
                                        priority_ph_next_phase_id=priority_ph.next_phase_id
                                    else:
                                        priority_ph_degree=priority_ph.insert_degree
                                        priority_ph_next_phase_id=priority_ph.phase2_id
                                    
                                    if self.NormAT() !=999:
                                        # BRT1 arrive befor the regular open of the iph/or arrive exactly when it closes (max_end time) and BRT1 is the closest BRT
                                        if BRT_lane1 !=None and self.NormAT()==self.NormMoveAT(BRT_lane1) and priority_ph.green_vector[BRT_lane1.id-1]==1 and (self.NormMoveAT(BRT_lane1)+cycle_second<=priority_ph.max_end_time and ((self.NormMoveAT(BRT_lane1)<=self.TimeJ(path_i_1)+self.early_green) or\
                                            ((cycle_second+self.Time(path_i)+priority_ph.min_duration+1==priority_ph.max_end_time) and ((previous_priority_phase_1==None) or (previous_priority_phase_1 !=None and self.NormMoveAT(BRT_lane1)+cycle_second>previous_priority_phase_1.max_end_time))))):
    
                                            self.last_running_phase.term_to_phase =True
                                            break
                                        
                                        # BRT1 arrive befor the Regular open of the iph/or arrive exactly when it closes (max_end time) and BRT1 is the closest BRT
                                        if BRT_lane2 !=None and self.NormAT()==self.NormMoveAT(BRT_lane2) and priority_ph.green_vector[BRT_lane2.id-1]==1 and (self.NormMoveAT(BRT_lane2)+cycle_second<=priority_ph.max_end_time and ((self.NormMoveAT(BRT_lane2)<=self.TimeJ(path_i_2)+self.early_green) or\
                                            ((cycle_second+self.Time(path_i)+priority_ph.min_duration+1==priority_ph.max_end_time) and ((previous_priority_phase_2==None) or (previous_priority_phase_2 !=None and self.NormMoveAT(BRT_lane2)+cycle_second>previous_priority_phase_2.max_end_time))))):
                                            
                                            self.last_running_phase.term_to_phase =True                                                       
                                            break
                                    
                                    if priority_ph.green_vector[BRT_lane1.id-1]==1:
                                        previous_priority_phase_1=copy.copy(priority_ph)
                                    if priority_ph.green_vector[BRT_lane2.id-1]==1:
                                        previous_priority_phase_2=copy.copy(priority_ph)
                                                    
                                        # self.last_running_phase.term_to_phase =True
                                        # print('yes')

      
                                self.last_running_phase = self.active_Node.data
                                #self.last_running_Node = copy.copy(self.active_Node)
                                self.active_Node=self.active_Node.right    
                                return green_vector, cycle_second
                    
                    return green_vector, cycle_second
                
                #4  #####################################################################################################
                ######################################################################################################    
                # done insert phase
                if self.active_Node.data.extend_first_phase==False and self.active_Node.data.transit_type =='Insert': 
                    
                    if self.active_Node.data.time_duration>=self.active_Node.data.min_duration:
                        
                        # if the time passed the max end time
                        if cycle_second>self.active_Node.data.max_end_time:
                            
                            self.last_running_phase = self.active_Node.data
                            #self.last_running_Node = copy.copy(self.active_Node)
                            self.active_Node=self.active_Node.right    
                            return green_vector, cycle_second
                        
                        # check if all the BRT's after the max end time of priority phase
                        if  ((BRT_lane1 ==None or (self.active_Node.data.green_vector[BRT_lane1.id-1]==0) or (BRT_lane1 !=None and (self.NormMoveAT(BRT_lane1)+cycle_second > self.active_Node.data.max_end_time+self.IsgMoveSecond(self.interstages[self.active_Node.data.id][self.active_Node.path_till_end[1].id],BRT_lane1.id)) and (self.active_Node.data.green_vector[BRT_lane1.id-1]==1)))\
                            and (BRT_lane2 ==None or (self.active_Node.data.green_vector[BRT_lane2.id-1]==0) or (BRT_lane2 !=None and (self.NormMoveAT(BRT_lane2)+cycle_second > self.active_Node.data.max_end_time+self.IsgMoveSecond(self.interstages[self.active_Node.data.id][self.active_Node.path_till_end[1].id],BRT_lane2.id)) and (self.active_Node.data.green_vector[BRT_lane2.id-1]==1)))):
                            self.last_running_phase = self.active_Node.data
                            #self.last_running_Node = copy.copy(self.active_Node)
                            self.active_Node=self.active_Node.right    
                            return green_vector, cycle_second
                        
                        ###### check if after the insert BFi phase and then if the time bigger than the minimum open directly the BFi
                        #############################################################################################################
                        if self.active_Node.branches_list !=[]:
                            try:
                                num_branches=self.active_Node.branches_list[0][0].id
                                num_branches=len(self.active_Node.branches_list)
                            except Exception: 
                                num_branches=1
                        else:
                           num_branches=0 
      
                        current_branch_id=-1
                        for branch_index in range (num_branches):
                            if num_branches==1:
                                main_branch=self.active_Node.branches_list[0]
                            elif num_branches>1:
                                main_branch=self.active_Node.branches_list[branch_index]
                            else:
                                main_branch=None
                                
                            if main_branch !=None and main_branch[0].node_id==current_branch_id:
                                continue
                            else:
                                current_branch_id=main_branch[0].node_id
                            
                            # check if the logic will open this phase, if no pass to anothe branch 
                            if main_branch[0].transit_type!='Insert' and (main_branch[0].demand_detectors !=[] or main_branch[0].pushbuttons_end !=[] or main_branch[0].pushbuttons_start !=[] or (main_branch[0].pushbuttons_for_continues_crossing !=[] and main_branch[0].continues_crossing_phase==True)):  
                                any_detector_is_active=False
                                if main_branch[0].demand_detectors !=[] and any_detector_is_active==False:
                                    for Dd in main_branch[0].demand_detectors:
                                        if self.demand_detectors_list[Dd.movement_index].active==True:
                                            any_detector_is_active=True
                                           
                                if main_branch[0].pushbuttons_end !=[] and any_detector_is_active==False:
                                    for Pd in main_branch[0].pushbuttons_end:
                                        if self.pushbutton_end_list[Pd.crosswalk_index-self.num_veh_movements].active==True:
                                            any_detector_is_active=True
                                           
                                if main_branch[0].pushbuttons_start !=[] and any_detector_is_active==False:
                                    for Pd in main_branch[0].pushbuttons_start:
                                        if self.pushbutton_start_list[Pd.crosswalk_index-self.num_veh_movements].active==True:
                                            any_detector_is_active=True
                                         
                                if main_branch[0].pushbuttons_for_continues_crossing !=[] and any_detector_is_active==False:
                                    for Pd in main_branch[0].pushbuttons_for_continues_crossing:
                                        if self.pushbutton_start_list[Pd.crosswalk_index-self.num_veh_movements].active==True:
                                            any_detector_is_active=True
                                
                                if any_detector_is_active==False:
                                    continue
                                else:
                                    break
                        if main_branch[0].id == self.active_Node.data.id and main_branch[0].transit_type == 'Priority' and self.active_Node.data.time_duration>=self.active_Node.data.min_duration:
                            self.last_running_phase = self.active_Node.data
                            #self.last_running_Node = copy.copy(self.active_Node)
                            self.active_Node=self.active_Node.right    
                            return green_vector, cycle_second

                        
                        # check if the cycle length not ok
                        reduce_comp=[None]*self.num_veh_movements
                        total_comp_time=0
                        phases_list_to_check=copy.copy(self.active_Node.path_till_end[1:-1])
                        j=0
                        while j < len(phases_list_to_check):
                            ph=phases_list_to_check[j]
                            # if there is overlap phase, add to the main branch the second onverlap phase (overlap=2)
                            if ph.overlap_phase==1 or ph.overlap_phase==2:
                                continue
                            max_temp_comp_ph=0
                            index_of_max_comp_mov=None
                            for i in range(self.num_veh_movements):
                                # if movement i not found in current phase and found in one of the next phase the check if there is a need to take it comp time
                                if ph.green_vector[i]==1 and self.active_Node.data.green_vector[i]==0:
                                    # add the max comp time of each phase
                                    if  self.comp[i]>max_temp_comp_ph and reduce_comp[i]==None:
                                        max_temp_comp_ph=self.comp[i]
                                        if index_of_max_comp_mov !=None:
                                            reduce_comp[index_of_max_comp_mov]=0
                                        index_of_max_comp_mov=i
                                    elif reduce_comp[i]==None:
                                        reduce_comp[i]=0
                            
                            if index_of_max_comp_mov !=None:
                                reduce_comp[index_of_max_comp_mov]=max_temp_comp_ph
                            j+=1
                                
                        for i,comp_i in enumerate (reduce_comp):
                            if comp_i !=None:
                                total_comp_time+=comp_i
                        
                        NormMoveAT_BRT1=999
                        NormMoveAT_BRT2=999
                        if self.active_Node.data.green_vector[BRT_lane1.id-1]==1:
                            NormMoveAT_BRT1=self.NormMoveAT(BRT_lane1)
                        
                        if self.active_Node.data.green_vector[BRT_lane2.id-1]==1:
                            NormMoveAT_BRT2=self.NormMoveAT(BRT_lane2)
                        
                        NormAT=min(NormMoveAT_BRT2,NormMoveAT_BRT1)
                        path_to_the_end_of_cycle=self.active_Node.path_till_end
                        
                        if NormAT==self.NormMoveAT(BRT_lane1):
                            tail_to_next_phase=self.IsgMoveSecond(self.interstages[self.active_Node.data.id][path_to_the_end_of_cycle[1].id],BRT_lane1.id)

                        elif NormAT==self.NormMoveAT(BRT_lane2):
                            tail_to_next_phase=self.IsgMoveSecond(self.interstages[self.active_Node.data.id][path_to_the_end_of_cycle[1].id],BRT_lane2.id)

    
                        if (cycle_second + self.Time(path_to_the_end_of_cycle,'min') + max(0,NormAT-tail_to_next_phase-1) +total_comp_time >= self.cycle_length): # 1 is the min duration of BFA
                            self.active_Node.data.term_to_phase=True
                            self.last_running_phase = self.active_Node.data
                            #self.last_running_Node = copy.copy(self.active_Node)
                            self.active_Node=self.active_Node.right    
                            return green_vector, cycle_second
                    
                    return green_vector, cycle_second
                
                #5  #####################################################################################################
                ######################################################################################################
                #done overlap phase
                if self.active_Node.data.overlap_phase==-1:
                    
                    # check term # if there is a BRT
                    check_term=False
                    if len(self.BrtLane_list)==2:
                        BRT_lane1=self.BrtLane_list[0]
                        BRT_lane2=self.BrtLane_list[1]
    
                        
                    elif len(self.BrtLane_list)==1:
                        BRT_lane1=self.BrtLane_list[0]
                        BRT_lane2=None
                        
                    else:
                        BRT_lane1=None
                        BRT_lane2=None
                    
                    for BrtLane in self.BrtLane_list:
                        if self.NormMoveAT(BrtLane) !=999:
                            check_term=True
                            
                    if check_term==True and self.active_Node.data.time_duration>=self.active_Node.data.min_duration:
                        OkComp_no_insert=[True]*self.num_veh_movements
                        for i in range(self.num_veh_movements):
                            # the movements without Ed are OkComp=True
                            this_movement_with_Ed=False
                            if self.active_Node.data.green_vector[i]==1:
                                for Ed in self.active_Node.data.extension_detectors:
                                    if Ed.movement_index==i:
                                        this_movement_with_Ed=True
                                        break
                            if self.active_Node.data.green_vector[i]==1 and this_movement_with_Ed==True:
                                # assume the comp_no_insert is not ok
                                OkComp_no_insert[i]=False
                                NormCumCycleGT_i= self.NormCumCycleGT (self.extension_detectors_list[i], self.movements[i].pCumPeriod,cycle_second,t)
                                cumlitave_green_time_phase=NormCumCycleGT_i+self.IsgMoveSecond(self.interstages[self.active_Node.data.id][self.active_Node.path_till_end[2].id],i+1)
                            if cumlitave_green_time_phase>=self.movements[i].pReqCumDuration:
                                OkComp_no_insert[i]=True
                        
                        OkComp=True
                        for okComp_i in OkComp_no_insert:
                            if okComp_i==False:
                                OkComp=False
                                break
                        
                        if OkComp==True:
                            TimeString=copy.copy(self.active_Node.path_till_end) 
                            TimeString.pop(1)
                            time_till_end_cycle=self.Time(TimeString)
                            # next_phase=main_branch[0]
                            if cycle_second+time_till_end_cycle>=self.cycle_length:
                                self.active_Node.data.term_to_phase=True
                                
                            if self.active_Node.data.term_to_phase==False:
                                # check if the BRT's arrives between Priority phases (in case and there is no AFA and BFA)
                                previous_priority_phase_1=None
                                previous_priority_phase_2=None
                                for i in range(0,len(self.active_Node.priority_phases_in_primary_branch)):
                                    priority_ph=self.active_Node.priority_phases_in_primary_branch[i] # can be insert phase or priority phase without BFA
                                    path_i=self.active_Node.path_to_priority_phases_in_primary_branch[i]
            
                                    if BRT_lane1 !=None:
                                        path_i_1=copy.copy(path_i)
                                        path_i_1.append(BRT_lane1.id)
                                    
                                    if BRT_lane2 !=None:
                                        path_i_2=copy.copy(path_i)
                                        path_i_2.append(BRT_lane2.id)
                                    
                                    if priority_ph.transit_type =='Priority':
                                        priority_ph_degree=priority_ph.term_degree
                                        priority_ph_next_phase_id=priority_ph.next_phase_id
                                    else:
                                        priority_ph_degree=priority_ph.insert_degree
                                        priority_ph_next_phase_id=priority_ph.phase2_id
                                    
                                      # BRT1 arrive befor the regular open of the iph/or arrive exactly when it closes (max_end time) and BRT1 is the closest BRT
                                    if BRT_lane1 !=None and self.NormAT()==self.NormMoveAT(BRT_lane1) and priority_ph.green_vector[BRT_lane1.id-1]==1 and (self.NormMoveAT(BRT_lane1)+cycle_second<=priority_ph.max_end_time and ((self.NormMoveAT(BRT_lane1)<=self.TimeJ(path_i_1)+self.early_green) or\
                                        ((cycle_second+self.Time(path_i)+priority_ph.min_duration+1==priority_ph.max_end_time) and ((previous_priority_phase_1==None) or (previous_priority_phase_1 !=None and self.NormMoveAT(BRT_lane1)+cycle_second>previous_priority_phase_1.max_end_time))))):
            
                                        self.active_Node.data.term_to_phase=True  
                                        break
                                    
                                    # BRT1 arrive befor the regular open of the iph/or arrive exactly when it closes (max_end time) and BRT1 is the closest BRT
                                    if BRT_lane2 !=None and self.NormAT()==self.NormMoveAT(BRT_lane2) and priority_ph.green_vector[BRT_lane2.id-1]==1 and (self.NormMoveAT(BRT_lane2)+cycle_second<=priority_ph.max_end_time and ((self.NormMoveAT(BRT_lane2)<=self.TimeJ(path_i_2)+self.early_green) or\
                                        ((cycle_second+self.Time(path_i)+priority_ph.min_duration+1==priority_ph.max_end_time) and ((previous_priority_phase_2==None) or (previous_priority_phase_2 !=None and self.NormMoveAT(BRT_lane2)+cycle_second>previous_priority_phase_2.max_end_time))))):
                                        
                                        self.active_Node.data.term_to_phase=True                                                           
                                        break
                                    
                                    if priority_ph.green_vector[BRT_lane1.id-1]==1:
                                        previous_priority_phase_1=copy.copy(priority_ph)
                                    if priority_ph.green_vector[BRT_lane2.id-1]==1:
                                        previous_priority_phase_2=copy.copy(priority_ph)
                                            
                            #phase################ check if the cycle_length is ok - here take into consideration phase degree #################################################################################3
                            if self.active_Node.data.term_to_phase==False:
                                reduce_comp=[None]*self.num_veh_movements
                                total_comp_time=0
                                current_ph_degree=self.active_Node.path_till_end[0].term_degree
                                phases_list_to_check=copy.copy(self.active_Node.path_till_end[2:-1])
                                temp_comp=[0]*self.num_veh_movements
                                j=0
                                while j < len(phases_list_to_check): 
                                    ph=phases_list_to_check[j]
                                    if ph.overlap_phase==1 or ph.overlap_phase==2:
                                        continue
                                    if ph.term_degree<=current_ph_degree:
                                        for i in range(self.num_veh_movements):
                                            if ph.green_vector[i]==1:
                                                temp_comp[i]=self.comp[i]
                                    j+=1
                                
                                
                                j=0
                                while j < len(phases_list_to_check):
                                    ph=phases_list_to_check[j]
                                    if ph.overlap_phase==1 or ph.overlap_phase==2:
                                        continue
                                    max_temp_comp_ph=0
                                    index_of_max_comp_mov=None
                                    for i in range(self.num_veh_movements):
                                        if ph.green_vector[i]==1 and self.active_Node.data.green_vector[i]==0:
                                            if  temp_comp[i]>max_temp_comp_ph and reduce_comp[i]==None:
                                                max_temp_comp_ph=temp_comp[i]
                                                if index_of_max_comp_mov !=None:
                                                    reduce_comp[index_of_max_comp_mov]=0
                                                index_of_max_comp_mov=i
                                            elif reduce_comp[i]==None:
                                                reduce_comp[i]=0
                                    
                                    if index_of_max_comp_mov !=None:
                                        reduce_comp[index_of_max_comp_mov]=max_temp_comp_ph
                                    j+=1
                                        
                                for i,comp_i in enumerate (reduce_comp):
                                    if comp_i !=None:
                                        total_comp_time+=comp_i
                                
                                if self.Time(TimeString)+total_comp_time>=self.cycle_length:
                                            self.active_Node.data.term_to_phase=True
                    
                    if self.active_Node.data.time_duration>=self.active_Node.data.min_duration:     
                        self.last_running_phase = self.active_Node.data
                        #self.last_running_Node = copy.copy(self.active_Node)
                        self.active_Node=self.active_Node.right   
                        return green_vector, cycle_second
                    
                    return green_vector, cycle_second

        elif  self.active_Node.data.type=='Dd':
            if  self.demand_detectors_list[self.active_Node.data.movement_index].active==True:
                self.active_Node=self.active_Node.right
            else:
                self.active_Node=self.active_Node.left
            
            return self.runLogic(cycle_second,t)
        
        elif self.active_Node.data.type=='Pb':
            if self.active_Node.data.side=='start':
                index=self.active_Node.data.crosswalk_index-self.num_veh_movements
                if self.pushbutton_start_list[index].active==False:
                    self.active_Node=self.active_Node.left

                else:
                    self.active_Node=self.active_Node.right
                
                return self.runLogic(cycle_second,t)
            
            elif self.active_Node.data.side=='end':
                index=self.active_Node.data.crosswalk_index-self.num_veh_movements
                if self.pushbutton_end_list[index].active==False:
                    self.active_Node=self.active_Node.left
                else:
                    self.active_Node=self.active_Node.right
                
                return self.runLogic(cycle_second,t)
        
        
        elif  self.active_Node.data.type=='Ed':

            
            
            if self.active_Node.data.is_found_in_the_last_ph==True:
                IsActive=self.extension_detectors_list[self.active_Node.data.movement_index].IsActive(t)  
                IsActive=self.extension_detectors_list[self.active_Node.data.movement_index].extension_time>0
            else:
                IsActive=self.extension_detectors_list[self.active_Node.data.movement_index].active
                IsActive=self.extension_detectors_list[self.active_Node.data.movement_index].extension_time>0
            # deal with case not overlap phase
            if  self.last_running_phase.overlap_phase !=-1: #and self.last_running_Node.branches_list !=[]:

                #if  self.last_running_phase.term_to_insert==True or self.last_running_phase.term_to_phase==True or (cycle_second>=self.last_running_phase.max_end_time and self.last_running_phase.transit_type=='Priority')  or self.last_running_phase.time_duration>=self.last_running_phase.max_duration or IsActive==False:
                if  self.last_running_phase.term_to_insert==True or self.last_running_phase.term_to_phase==True or (cycle_second>=self.last_running_phase.max_end_time)  or self.last_running_phase.time_duration>=self.last_running_phase.max_duration or IsActive==False:
                    self.active_Node=self.active_Node.left

                else:
                    self.active_Node=self.active_Node.right
                    

                    
                    # if cycle_second>=self.last_running_phase.max_end_time:
                    #     print(self.last_running_phase.name)
                    
            # elif self.last_running_Node.branches_list ==[]:
            #     if  self.last_running_phase.term_to_insert==True or self.last_running_phase.term_to_phase==True or (cycle_second>=self.last_running_phase.max_end_time and self.last_running_phase.transit_type=='Priority')  or IsActive==False:
            #         self.active_Node=self.active_Node.left
            #     else:
            #         self.active_Node=self.active_Node.right    

            # deal with case overlap phase if self.last_running_phase.overlap_phase ==-1:
            else:
                if self.last_running_phase.term_to_phase==True or  self.last_running_phase.time_duration>=self.last_running_phase.max_duration_overlap or IsActive==False:
                    if self.active_Node.left.data.type=='Ph' and (self.active_Node.left.data.overlap_phase==1 or self.active_Node.left.data.overlap_phase==2):
                        if self.last_running_phase.time_duration >= self.last_running_phase.max_duration:
                            self.active_Node.left.data.max_duration-=(self.last_running_phase.time_duration-self.last_running_phase.max_duration)
                            if self.active_Node.left.data.min_duration>self.active_Node.left.data.max_duration:
                               self.active_Node.left.data.min_duration=self.active_Node.left.data.max_duration
                    
                    self.active_Node=self.active_Node.left
                else:
                    if self.active_Node.right.data.type=='Ph' and (self.active_Node.right.data.overlap_phase==1 or self.active_Node.right.data.overlap_phase==2):
                        if self.last_running_phase.time_duration >= self.last_running_phase.max_duration:
                            self.active_Node.right.data.max_duration-=(self.last_running_phase.time_duration-self.last_running_phase.max_duration)
                            if self.active_Node.right.data.min_duration>self.active_Node.right.data.max_duration:
                               self.active_Node.right.data.min_duration=self.active_Node.right.data.max_duration
                    self.active_Node=self.active_Node.right
                        
     
            return self.runLogic(cycle_second,t)
        
        elif  self.active_Node.data.type=='Preem':
            if self.active_Node.right.data.extend_first_phase==True:
                
                doneEqi=False
                if self.last_running_phase.time_duration>=self.last_running_phase.max_duration:
                    doneEqi=True
                    
                elif self.last_running_phase.time_duration>=self.last_running_phase.min_duration:
                    all_Ed_not_active=True
                    for Ed in self.last_running_phase.extension_detectors:
                        if self.extension_detectors_list[Ed.movement_index].active==True or self.extension_detectors_list[Ed.movement_index].extension_time>0:
                            all_Ed_not_active=False
                            
                            break
                    if all_Ed_not_active==True:
                        doneEqi=True

                
                if (doneEqi==True and self.last_running_phase.term_to_phase==False) and self.last_running_phase.term_to_insert==True:
                    self.active_Node=self.active_Node.right
                    
                else:
                    self.active_Node=self.active_Node.left
                    
                
            else:
                if self.last_running_phase.term_to_insert==True:
                    #print(cycle_second)
                    #self.last_running_phase.term_to_insert=False
                    self.active_Node=self.active_Node.right
                else:
                    self.active_Node=self.active_Node.left
            
            return self.runLogic(cycle_second,t)
            
        elif self.active_Node.data.type=='end':
        
            # cycle_second=1
            # self.active_Node=(self.logic)
            # self.active_Node.data.time_duration=0
            
            # self.active_interstage=self.interstages[self.last_phase_id][self.active_Node.data.id]

            
            # self.last_phase_id =-1
            # #print(time_in_cycle)
            # return self.runLogic(cycle_second,t)

            
            if self.interstage_duration==0:

                self.active_interstage=self.interstages[self.last_phase_id][self.logic.data.id]
            
            # if cycle_second>self.cycle_length:
            #     print(cycle_second)
            
            if np.size(self.active_interstage) != 0:
                green_vector=self.active_interstage[:,self.interstage_duration]
                #print (green_vector)
                green_vector.astype(int)
                # green_vector=np.int_(green_vector)
                self.interstage_duration+=1
                
                if np.size(self.active_interstage) != 0 and self.interstage_duration == np.size(self.active_interstage,1):
                    self.active_interstage=np.array([])
                    self.interstage_duration=0
                    self.last_phase_id = self.logic.data.id
                    self.active_Node=copy.deepcopy(self.logic)
                    self.active_Node.data.time_duration=0
                    self.active_Node.term_to_phase=False
                    self.active_Node.term_to_insert=False
                    self.active_Node.term_to_node_id=None
                    #print(cycle_second)
                    #cycle_second=0
                    
                self.signal_indications[:,t]=green_vector
                return green_vector, cycle_second
            else:
                self.active_interstage=np.array([])
                self.interstage_duration=0
                self.last_phase_id = self.logic.data.id
                self.active_Node=copy.deepcopy(self.logic)
                self.active_Node.data.time_duration=0
                self.active_Node.term_to_phase=False
                self.active_Node.term_to_insert=False
                self.active_Node.term_to_node_id=None
                #print(cycle_second)
                cycle_second=1
                return self.runLogic(cycle_second,t)
             
            

            

        

    
    
    
    # this function to update the times of the base signal plan    
    def updateBasePlanTimes(self,x,logic_tree_i=None):
        if logic_tree_i==None:
            logic_tree=self.logic
            logic_tree_i=logic_tree
            

        else:
            logic_tree=logic_tree_i
        
        self.cycle_length=x[2]
        # update A
        if logic_tree.id==0 and logic_tree.visited_to_update_times==False:
            logic_tree.data.id=0
            logic_tree.data.min_duration=x[5]
            logic_tree.data.max_duration=x[16]
            logic_tree.data.max_end_time=x[18]#x[1]
            logic_tree.next_phase_id=1
            
            logic_tree.visited_to_update_times=True
            if logic_tree.right !=None:
                self.updateBasePlanTimes(x,logic_tree.right)
            if logic_tree.left !=None:
                self.updateBasePlanTimes(x,logic_tree.left)
        # update eqA
        elif logic_tree.id==1 and logic_tree.visited_to_update_times==False:
            logic_tree.data.id=1
            logic_tree.data.min_duration=x[6]
            logic_tree.data.max_duration=x[17]
            logic_tree.data.max_end_time=x[18]#x[0]
            logic_tree.next_phase_id=3
            logic_tree.visited_to_update_times=True
            if logic_tree.right !=None:
                self.updateBasePlanTimes(x,logic_tree.right)
            if logic_tree.left !=None:
                self.updateBasePlanTimes(x,logic_tree.left)
                
         # update AFA
        elif logic_tree.id==5 and logic_tree.visited_to_update_times==False:
            logic_tree.data.id=2
            logic_tree.data.min_duration=x[7]
            logic_tree.data.max_duration=999#x[18]
            logic_tree.data.max_end_time=x[18]
            
            # print(logic_tree.data.name)
            # print(logic_tree.data.max_end_time)
            
            logic_tree.next_phase_id=3
            logic_tree.visited_to_update_times=True
            if logic_tree.right !=None:
                self.updateBasePlanTimes(x,logic_tree.right)
            if logic_tree.left !=None:
                self.updateBasePlanTimes(x,logic_tree.left)
                
        # update B1
        elif logic_tree.id==58 and logic_tree.visited_to_update_times==False:
            logic_tree.data.id=3
            
            logic_tree.data.min_duration=x[8]
            logic_tree.data.max_duration=x[19]
            logic_tree.data.max_end_time=x[2]-1-14-x[13]-16-x[11]-11-x[9]-9
            logic_tree.next_phase_id=4
            logic_tree.data.green_vector[11]=0
            logic_tree.visited_to_update_times=True
            if logic_tree.right !=None:
                self.updateBasePlanTimes(x,logic_tree.right)
            if logic_tree.left !=None:
                self.updateBasePlanTimes(x,logic_tree.left)
        
        # update C1
        elif logic_tree.id==60 and logic_tree.visited_to_update_times==False:
            logic_tree.data.id=4
            logic_tree.data.min_duration=x[9]
            logic_tree.data.max_duration=x[20]
            logic_tree.data.max_end_time=x[2]-1-14-x[13]-16-x[11]-11
            logic_tree.next_phase_id=6
            logic_tree.data.green_vector[15]=0
            logic_tree.visited_to_update_times=True
            if logic_tree.right !=None:
                self.updateBasePlanTimes(x,logic_tree.right)
            if logic_tree.left !=None:
                self.updateBasePlanTimes(x,logic_tree.left)
            
        # update C2
        elif logic_tree.id==84 and logic_tree.visited_to_update_times==False:
            logic_tree.data.id=5
            logic_tree.data.min_duration=x[10]
            logic_tree.data.max_duration=x[21]
            logic_tree.data.max_end_time=x[2]-1-14-x[13]-16-x[11]-22
            logic_tree.next_phase_id=6
            
            logic_tree.visited_to_update_times=True
            if logic_tree.right !=None:
                self.updateBasePlanTimes(x,logic_tree.right)
            if logic_tree.left !=None:
                self.updateBasePlanTimes(x,logic_tree.left)
        
        # update D1 
        elif (logic_tree.id==62 or logic_tree.id==86) and logic_tree.visited_to_update_times==False:
            logic_tree.data.id=6
            logic_tree.data.min_duration=x[11]
            logic_tree.data.max_duration=x[22]
            logic_tree.data.max_end_time=x[2]-1-14-x[13]-16
            logic_tree.next_phase_id=8
            
            logic_tree.visited_to_update_times=True
            if logic_tree.right !=None:
                self.updateBasePlanTimes(x,logic_tree.right)
            if logic_tree.left !=None:
                self.updateBasePlanTimes(x,logic_tree.left)
        
        # update iA1
        elif (logic_tree.id==65 or logic_tree.id==89) and logic_tree.visited_to_update_times==False:
            logic_tree.data.id=7
            logic_tree.data.min_duration=x[12]
            logic_tree.data.max_duration=x[12]#x[23]
            logic_tree.data.max_end_time=x[23]
            logic_tree.phase1_id=6
            logic_tree.phase1_id=9
            logic_tree.visited_to_update_times=True
            if logic_tree.right !=None:
                self.updateBasePlanTimes(x,logic_tree.right)
            if logic_tree.left !=None:
                self.updateBasePlanTimes(x,logic_tree.left)
        
        # update E1
        elif (logic_tree.id==76 or logic_tree.id==100) and logic_tree.visited_to_update_times==False:
            logic_tree.data.id=8
            logic_tree.data.min_duration=x[13]
            logic_tree.data.max_duration=x[24]
            logic_tree.data.max_end_time=x[2]-1-14
            logic_tree.next_phase_id=10
            logic_tree.visited_to_update_times=True
            
            if logic_tree.right !=None:
                self.updateBasePlanTimes(x,logic_tree.right)
            if logic_tree.left !=None:
                self.updateBasePlanTimes(x,logic_tree.left)
        
        # update E2
        elif (logic_tree.id==91 or logic_tree.id==67) and logic_tree.visited_to_update_times==False:
            logic_tree.data.id=9
            logic_tree.data.min_duration=x[14]
            logic_tree.data.max_duration=x[25]
            logic_tree.data.max_end_time=x[2]-1-24
            logic_tree.next_phase_id=10
            logic_tree.visited_to_update_times=True
            if logic_tree.right !=None:
                self.updateBasePlanTimes(x,logic_tree.right)
            if logic_tree.left !=None:
                self.updateBasePlanTimes(x,logic_tree.left)
            
        # update BFA
        elif (logic_tree.id==69 or logic_tree.id==72 or logic_tree.id==78 or logic_tree.id==81 or logic_tree.id==93 \
            or logic_tree.id==96 or logic_tree.id==102 or logic_tree.id==105) and logic_tree.visited_to_update_times==False: # or logic_tree.id==29 or logic_tree.id==20:
            logic_tree.data.id=10
            #logic_tree.data.term_degree=1000
            logic_tree.data.min_duration=x[15]
            logic_tree.data.max_duration=999#x[15]#x[5]
            logic_tree.data.max_end_time=x[2]
            logic_tree.next_phase_id=0
            logic_tree.visited_to_update_times=True
            if logic_tree.right !=None:
                self.updateBasePlanTimes(x,logic_tree.right)
            if logic_tree.left !=None:
                self.updateBasePlanTimes(x,logic_tree.left)
            
        # # update B1
        # elif logic_tree.id==62:
        #     logic_tree.data.id=10
        #     logic_tree.data.min_duration=x[6]
        #     logic_tree.data.max_duration=x[7]
        #     logic_tree.data.max_end_time=x[0]
            
        #     if logic_tree.right !=None:
        #         self.updateBasePlanTimes(x,logic_tree.right)
        #     if logic_tree.left !=None:
        #         self.updateBasePlanTimes(x,logic_tree.left)
        
        # # update B2
        # elif logic_tree.id==13:
        #     logic_tree.data.id=11
        #     logic_tree.data.min_duration=x[8]
        #     logic_tree.data.max_duration=x[9]
        #     logic_tree.data.max_end_time=x[0]
            
        #     if logic_tree.right !=None:
        #         self.updateBasePlanTimes(x,logic_tree.right)
        #     if logic_tree.left !=None:
        #         self.updateBasePlanTimes(x,logic_tree.left)
        
        # # update the end phase A
        # elif logic_tree.id==99 or logic_tree.id==85 or logic_tree.id==71 or logic_tree.id==51 or logic_tree.id==37 or logic_tree.id==22 \
        #     or logic_tree.id==93 or logic_tree.id==79 or logic_tree.id==64 or logic_tree.id==45 or logic_tree.id==31 or logic_tree.id==15\
        #     or logic_tree.id==101 or logic_tree.id==95 or logic_tree.id==87 or logic_tree.id==81 or logic_tree.id==73 or logic_tree.id==67 \
        #     or logic_tree.id==53 or logic_tree.id==47 or logic_tree.id==39 or logic_tree.id==33 or logic_tree.id==24 or logic_tree.id==18:
                
                
        #     logic_tree.data.id=0
        #     #logic_tree.data.min_duration=x[8]
        #     #logic_tree.data.max_duration=x[9]
        #     logic_tree.data.max_end_time=x[0]
            
        #     if logic_tree.right !=None:
        #         self.updateBasePlanTimes(x,logic_tree.right)
        #     if logic_tree.left !=None:
        #         self.updateBasePlanTimes(x,logic_tree.left)

        elif logic_tree.visited_to_update_times==False and (logic_tree.data.type=='Ed' or logic_tree.data.type=='Dd' or logic_tree.data.type=='Pb' or logic_tree.data.type=='Preem'):
            #print("its ok")
            logic_tree.visited_to_update_times=True
            if logic_tree.right !=None:
                self.updateBasePlanTimes(x,logic_tree.right)
            if logic_tree.left !=None:
                self.updateBasePlanTimes(x,logic_tree.left) 
        
                


###########################################Functions################################################
############################################RELATED#################################################
###############################################TO###################################################
#############################################RUN####################################################
##########################################CONTROLLER################################################
                               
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
                if (BrtLane.memBRT==False or self.BrtLane_list[1].num_BRTs==0):# and (self.ArrivalTime()==BrtLane.min_duration_to_stl):
                    
                    return BrtLane.min_duration_to_stl
                else:
                    return self.PC_NONE
            if BrtLane.id==self.BrtLane_list[1].id:
                if (BrtLane.memBRT==False or self.BrtLane_list[0].num_BRTs==0):# and (self.ArrivalTime()==BrtLane.min_duration_to_stl):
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
    
    def IsgMoveSecond(self,interstage_ij,movement_id): # movement id starts from 1 not 0 (which means the name)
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
            return 0
    
    def IsgDuration(self,interstage_ij):
        return np.size(interstage_ij,1)
    
    # def Time(self, TimeString): #TimeString=[ph1,ph2,'max'/'min',ph3,'max'/'min',ph4....]
    #     # example: vtv=[ph1,ph2,'max',ph3,'min',ph4]
    #     # time=controllerA.Time(vtv)
    #     args=TimeString
    #     time=0
    #     if len(args)%2 !=0:
    #         return False
    #     i=0
    #     while i<len(args):
    #         if i==0:
    #             time+=self.IsgDuration(self.interstages[args[0].id][args[1].id])
    #             i+=2
    #         else:
    #             if args[i]=='max':
    #                 time+=args[i-1].max_duration
    #                 time+=self.IsgDuration(self.interstages[args[i-1].id][args[i+1].id])
    #                 i+=2
                    
    #             elif args[i]=='min':
    #                 time+=args[i-1].min_duration
    #                 time+=self.IsgDuration(self.interstages[args[i-1].id][args[i+1].id])
    #                 i+=2
    #             else:
    #                 return False
    #     return time
    
    def Time(self, TimeString, term_option=None): #TimeString=[ph1,ph2,ph3,ph4....]

        # if trem_degree_first_phase=None, that mean the Time calculated accroding to the term degree of the phases
        # if trem_degree_first_phase <0 (negative): that mean calculate Time using the max_duration
        # if trem_degree_first_phase >100 (negative): that mean calculate Time using the min_duration
        args=TimeString
        time=0
        
        if term_option=='max':
            trem_degree_first_phase=-10
        elif term_option=='min':
            trem_degree_first_phase=110
        else:
            if args[0].term_degree !=None:
                trem_degree_first_phase=args[0].term_degree
            else:
               trem_degree_first_phase=args[0].insert_degree
        
        i=0
        time_overlap_case=0
        while i<(len(args)-1):
            if i==0:
                time+=self.IsgDuration(self.interstages[args[0].id][args[1].id])
                i+=1
            else:
                if trem_degree_first_phase < args[i].term_degree:
                    time+=args[i].max_duration
                    time+=self.IsgDuration(self.interstages[args[i].id][args[i+1].id])
                    i+=1
                    
                elif trem_degree_first_phase >= args[i].term_degree:
                    time+=args[i].min_duration
                    time+=self.IsgDuration(self.interstages[args[i].id][args[i+1].id])
                    i+=1
                else:
                    return False
            if  args[i].overlap_phase==-1 and i+1<len(args) and args[i+1].overlap_phase==1:
                TimeString_new=TimeString
                TimeString_new[i+1]=args[i].overlap_phase_2
                time_overlap_case=self.Time(TimeString_new,term_option)
        return max(time,time_overlap_case)
    
    def TimeJ(self, TimeStringJ,term_option=None): #TimeStringJ=[ph1,ph2,ph3,ph4....,movement_id(מופע)]
        argsj=TimeStringJ
        movement_id=argsj[-1] ## movement id starts from 1 not 0 (which means the name)
        args=argsj[:-1]
        time=self.Time(args,term_option)-self.IsgDuration(self.interstages[args[-2].id][args[-1].id])+self.IsgMoveSecond(self.interstages[args[-2].id][args[-1].id],movement_id)
        return time
    
    def NormCumCycleGT (self,E_detector, CumulGreenCycles,cycle_second,t):
        
        if CumulGreenCycles==0:
            return False
        if E_detector==None:
            return 1000
        # condition 1 according to the loxicon
        if (CumulGreenCycles-1)*self.cycle_length > t:
            return 1000
        
        # condition 2 according to the loxicon
        backward_time=((CumulGreenCycles-1)*self.cycle_length)+cycle_second-1
        start_timing=max((t-backward_time),0)
        if np.sum(E_detector.time_checked_and_not_active[start_timing:t])>0:
            return 1000

        # condition 3 according to the loxicon
        if E_detector.active==False:
            return 1000
        
        movement_index=E_detector.movement_index  # movement_index is the position of the related movement in the green vector (not the name)
        # condition 4 according to the loxicon
        for i in range (CumulGreenCycles):
            if i==0:
                uper_time=t
                lower_time=t-(cycle_second-1)
            else:
                uper_time=lower_time
                lower_time=lower_time-self.cycle_length
                if np.sum(self.signal_indications[movement_index][lower_time:uper_time])==0:
                    return 1000
                
        # calc the cumulative green time
        uper_time=t
        lower_time=np.max((t-(cycle_second-1)-((CumulGreenCycles-1)*self.cycle_length)),0)
        CumulGreenDuration_i=np.sum(self.signal_indications[movement_index][lower_time:uper_time+1])
        
        return CumulGreenDuration_i
    
    
    def RedTimePhase(self, detector,t):
        if detector.type=='Dd': 
            movement_index=detector.movement_index # movement_index is the position of the related movement in the green vector
        elif detector.type=='Pb':
            movement_index=detector.crosswalk_index # movement_index is the position of the related crosswalk in the green vector
        
        
        time_point=t
        if detector.active==True and self.signal_indications[movement_index][time_point]==0:
            red_time=0
            while (time_point>=0 and self.signal_indications[movement_index][time_point]==0 and time_point>=detector.last_activation_start):
                 red_time+=1
                 time_point-=1
            
            return red_time
        else:
            return self.PC_NONE
        
    def RedTimePhaseN(self, detector,t):
        if detector.type=='Dd': 
            movement_index=detector.movement_index # movement_index is the position of the related movement in the green vector
        elif detector.type=='Pb':
            movement_index=detector.crosswalk_index # movement_index is the position of the related crosswalk in the green vector

        time_point=t
        if detector.active==True and self.signal_indications[movement_index][time_point]==0:
            red_time=0
            while (time_point>=0 and self.signal_indications[movement_index][time_point]==0 and time_point>=detector.last_activation_start):
                 red_time+=1
                 time_point-=1
            
            return red_time
        else:
            return -1
        
    def CycleTimeOK(self, CycleSecond,TimeString, TimeAdd):
        
        if CycleSecond+ self.Time(TimeString) +TimeAdd < self.cycle_length:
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
    
                                

                            

                                
                                
                                
                            
                                
                                
                                
                                
                            
                            
                            
            
        
          
           
           
           

           
        

        
            
            
                
                
                
                
                
           
         
           
    
        
        
            
        
        
              
           
        