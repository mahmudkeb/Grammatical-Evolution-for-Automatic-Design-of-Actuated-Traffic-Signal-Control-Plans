# -*- coding: utf-8 -*-
"""
Created on Tue Mar 23 21:02:19 2021

@author: smahmudk
"""

import numpy as np
import time
from mesoscopicSimulation import simulation as sim

from joblib import Parallel, delayed
import multiprocessing
import copy
import random
import sys
#from signalPlan.generateSignalPlan import SignalPlan


# ##############################parallel evaluation######################################################


# def evaluateIteration(signal_Plan_i, time_step, sim_duration,seedi):
#     #tic=time.time()
#     # total_delay_time=0
#     # total_person_number=0
#     #delay_per_stl=[]
#     #avg_travel_time=[0]*20
#     np.random.seed(seedi)
#     #random.seed()
#     f1=False
#     f2=False
#     f3=False
#     f4=False
#     f5=False
#     f6=False
#     f7=False
#     f8=False
#     f9=False
#     f10=False
    
#     stop_simulation=0
#     signal_Plan=copy.deepcopy(signal_Plan_i)
#     signal_indications=np.zeros([signal_Plan.num_veh_movements+signal_Plan.num_ped_crosswalks,2*sim_duration])
#     # west bound appoach
#     #o1=sim.OrginVeh(0,120,1,1,1,sim_duration)
#     o1=sim.OrginVeh(0,120,230,585,72,sim_duration)
#     W_b=sim.Approach(o1)
#     j1=sim.Junction(0,93.5)
#     j2=sim.Junction(0,93.5)
    
#     j3=sim.Junction(0,26.5)
#     j4=sim.Junction(0,26.5)
    
#     s1=sim.StopLine(0,0,sim_duration)
#     s2_a=sim.StopLine(0,0,sim_duration)
#     s2_b=sim.StopLine(0,0,sim_duration)
#     s3=sim.StopLine(0,0,sim_duration,1)
    
#     l1=sim.Lane(o1,j1,50,7,120,110,15,True,True,False,time_step)
#     l2=sim.Lane(o1,j2,50,7,120,110,15,False,True,True,time_step)
                                                                                                   
#     l3=sim.Lane(j1,s1,50,7,120,110,15,True,False,False,time_step)
#     l4=sim.Lane(j1,j3,50,7,120,110,15,False,True,False,time_step)
#     l5=sim.Lane(j2,j4,50,7,120,110,15,False,True,True,time_step)
    
#     l6=sim.Lane(j3,s2_a,50,7,120,110,15,False,True,False,time_step)
#     l7=sim.Lane(j4,s2_b,50,7,120,110,15,False,True,False,time_step)
    
#     l8=sim.Lane(j4,s3,50,7,120,110,15,False,False,True,time_step)
    
#     o1.addOutgoingLane(l1)
#     o1.addOutgoingLane(l2)
    
#     j1.addIncomingLane(l1)
#     j2.addIncomingLane(l2)

#     j1.addOutgoingLane(l3)
#     j1.addOutgoingLane(l4)
    
#     j2.addOutgoingLane(l5)
    
#     j3.addIncomingLane(l4)
#     j4.addIncomingLane(l5)
    
#     j3.addOutgoingLane(l6)
    
#     j4.addOutgoingLane(l7)
#     j4.addOutgoingLane(l8)
    
#     s1.addIncomingLane(l3)
    
#     s2_a.addIncomingLane(l6)
#     s2_b.addIncomingLane(l7)
    
#     s3.addIncomingLane(l8)
    
#     # East bound appoach
    
#     #o2=sim.OrginVeh(0,80,1,1,1,sim_duration)
#     o2=sim.OrginVeh(0,80,120,940,272,sim_duration)
#     E_b=sim.Approach(o2)
#     j11=sim.Junction(0,50)
#     j12=sim.Junction(0,50)
    
#     j13=sim.Junction(0,30)
#     j14=sim.Junction(0,30)
    
#     s11=sim.StopLine(0,0,sim_duration,1)
#     s12_a=sim.StopLine(0,0,sim_duration)
#     s12_b=sim.StopLine(0,0,sim_duration)
#     s13=sim.StopLine(0,0,sim_duration)
    
#     l11=sim.Lane(o2,j11,50,7,120,110,15,False,True,True,time_step)
#     l12=sim.Lane(o2,j12,50,7,120,110,15,True,True,False,time_step)
    
#     l13=sim.Lane(j11,j13,50,7,120,110,15,False,True,True,time_step)
#     l14=sim.Lane(j12,j14,50,7,120,110,15,False,True,False,time_step)
#     l15=sim.Lane(j12,s13,50,7,120,110,15,True,False,False,time_step)
    
#     l16=sim.Lane(j13,s11,50,7,120,110,15,False,False,True,time_step)
#     l17=sim.Lane(j13,s12_a,50,7,120,110,15,False,True,False,time_step)
    
#     l18=sim.Lane(j14,s12_b,50,7,120,110,15,False,True,False,time_step)
    
#     o2.addOutgoingLane(l11)
#     o2.addOutgoingLane(l12)
    
#     j11.addIncomingLane(l11)
#     j12.addIncomingLane(l12)

#     j11.addOutgoingLane(l13)
    
#     j12.addOutgoingLane(l14)
#     j12.addOutgoingLane(l15)
    
#     j13.addIncomingLane(l13)
#     j14.addIncomingLane(l14)
    
#     j13.addOutgoingLane(l16)
#     j13.addOutgoingLane(l17)
    
#     j14.addOutgoingLane(l18)
    
#     s11.addIncomingLane(l16)
    
#     s12_a.addIncomingLane(l17)
#     s12_b.addIncomingLane(l18)
    
#     s13.addIncomingLane(l15)
    
#     # North bound appoach
#     #o3=sim.OrginVeh(60,0,1,1,1,sim_duration)
#     o3=sim.OrginVeh(45,0,112,300,164,sim_duration)
#     N_b=sim.Approach(o3)
#     j21=sim.Junction(15,0)
#     j22=sim.Junction(15,0)
    
#     s21_a=sim.StopLine(0,0,sim_duration)
#     s21_b=sim.StopLine(0,0,sim_duration)
#     s22=sim.StopLine(0,0,sim_duration,1)
    
#     l21=sim.Lane(o3,j21,50,7,120,110,15,True,True,False,time_step)
#     l22=sim.Lane(o3,j22,50,7,120,110,15,False,True,True,time_step)
#     l23=sim.Lane(j21,s21_a,50,7,120,110,15,True,True,False,time_step)
#     l24=sim.Lane(j22,s21_b,50,7,120,110,15,False,True,False,time_step)
#     l25=sim.Lane(j22,s22,50,7,120,110,15,False,False,True,time_step)
   
#     o3.addOutgoingLane(l21)
#     o3.addOutgoingLane(l22)
    
#     j21.addIncomingLane(l21)
#     j22.addIncomingLane(l22)
    
#     j21.addOutgoingLane(l23)
    
#     j22.addOutgoingLane(l24)
#     j22.addOutgoingLane(l25)
    
#     s21_a.addIncomingLane(l23)
#     s21_b.addIncomingLane(l24)
#     s22.addIncomingLane(l25)
    
#     # south bound appoach
#     #o4=sim.OrginVeh(60,0,1,1,1,sim_duration)
#     o4=sim.OrginVeh(57,0,120,292,143,sim_duration)
#     S_b=sim.Approach(o4)
#     j31=sim.Junction(27,0)
#     j32=sim.Junction(27,0)
    
#     s31_a=sim.StopLine(0,0,sim_duration)
#     s31_b=sim.StopLine(0,0,sim_duration)
#     s32=sim.StopLine(0,0,sim_duration,1)
    
#     l31=sim.Lane(o4,j31,50,7,120,110,15,True,True,False,time_step)
#     l32=sim.Lane(o4,j32,50,7,120,110,15,False,True,True,time_step)
#     l33=sim.Lane(j31,s31_a,50,7,120,110,15,True,True,False,time_step)
#     l34=sim.Lane(j32,s31_b,50,7,120,110,15,False,True,False,time_step)
#     l35=sim.Lane(j32,s32,50,7,120,110,15,False,False,True,time_step)
   
#     o4.addOutgoingLane(l31)
#     o4.addOutgoingLane(l32)
    
#     j31.addIncomingLane(l31)
#     j32.addIncomingLane(l32)
    
#     j31.addOutgoingLane(l33)
    
#     j32.addOutgoingLane(l34)
#     j32.addOutgoingLane(l35)
    
#     s31_a.addIncomingLane(l33)
#     s31_b.addIncomingLane(l34)
#     s32.addIncomingLane(l35)

    
#     # define the crosswalks
#     O_i_j=sim.OrginPed(0,17.8,25,sim_duration)
#     O_j_i=sim.OrginPed(0,0,25,sim_duration)
#     O_e_f=sim.OrginPed(0,0,25,sim_duration)
#     O_f_e=sim.OrginPed(21.8,0,25,sim_duration)
#     O_g_h=sim.OrginPed(21.8,0,25,sim_duration)
#     O_h_g=sim.OrginPed(21.8,17.53,25,sim_duration)
    
#     I_i_j=sim.Island(0,8.4,sim_duration)
#     I_j_i=sim.Island(0,8.4,sim_duration)    
#     I_e_f=sim.Island(12.64,0,sim_duration)
#     I_f_e=sim.Island(12.64,0,sim_duration)
#     I_g_h=sim.Island(21.8,8.7,sim_duration)
#     I_h_g=sim.Island(21.8,8.7,sim_duration)
    
#     D_j_i=sim.DestinationPed(0,17.8,sim_duration)
#     D_i_j=sim.DestinationPed(0,0,sim_duration)
#     D_f_e=sim.DestinationPed(0,0,sim_duration)
#     D_e_f=sim.DestinationPed(21.8,0,sim_duration)
#     D_h_g=sim.DestinationPed(21.8,0,sim_duration)
#     D_g_h=sim.DestinationPed(21.8,17.53,sim_duration)
    
#     P_i1=sim.Crosswalk(O_i_j,I_i_j)
#     P_j1=sim.Crosswalk(I_i_j,D_i_j)
#     P_e1=sim.Crosswalk(O_e_f,I_e_f)
#     P_f1=sim.Crosswalk(I_e_f,D_e_f)
#     P_g1=sim.Crosswalk(O_g_h,I_g_h)
#     P_h1=sim.Crosswalk(I_g_h,D_g_h)
    
#     P_i2=sim.Crosswalk(I_j_i,D_j_i)
#     P_j2=sim.Crosswalk(O_j_i,I_j_i)
#     P_e2=sim.Crosswalk(I_f_e,D_f_e)
#     P_f2=sim.Crosswalk(O_f_e,I_f_e)
#     P_g2=sim.Crosswalk(I_h_g,D_h_g)
#     P_h2=sim.Crosswalk(O_h_g,I_h_g)
        
#     O_i_j.addOutgoingCrosswalk(P_i1)
#     O_j_i.addOutgoingCrosswalk(P_j2)
#     O_e_f.addOutgoingCrosswalk(P_e1)
#     O_f_e.addOutgoingCrosswalk(P_f2)
#     O_g_h.addOutgoingCrosswalk(P_g1)
#     O_h_g.addOutgoingCrosswalk(P_h2)
    
#     D_j_i.addIncomingCrosswalk(P_i2)
#     D_i_j.addIncomingCrosswalk(P_j1)
#     D_f_e.addIncomingCrosswalk(P_e2)
#     D_e_f.addIncomingCrosswalk(P_f1)
#     D_h_g.addIncomingCrosswalk(P_g2)
#     D_g_h.addIncomingCrosswalk(P_h1)

#     I_i_j.addIncomingCrosswalk(P_i1)
#     I_i_j.addOutgoingCrosswalk(P_j1)
#     I_j_i.addIncomingCrosswalk(P_j2)
#     I_j_i.addOutgoingCrosswalk(P_i2)
#     I_e_f.addIncomingCrosswalk(P_e1)
#     I_e_f.addOutgoingCrosswalk(P_f1)
#     I_f_e.addIncomingCrosswalk(P_f2)
#     I_f_e.addOutgoingCrosswalk(P_e2)
#     I_g_h.addIncomingCrosswalk(P_g1)
#     I_g_h.addOutgoingCrosswalk(P_h1)
#     I_h_g.addIncomingCrosswalk(P_h2)
#     I_h_g.addOutgoingCrosswalk(P_g2)
    
#     Aproach_i_j=sim.PedestrianApproach(O_i_j)
#     Aproach_j_i=sim.PedestrianApproach(O_j_i)
#     Aproach_e_f=sim.PedestrianApproach(O_e_f)
#     Aproach_f_e=sim.PedestrianApproach(O_f_e)
#     Aproach_g_h=sim.PedestrianApproach(O_g_h)
#     Aproach_h_g=sim.PedestrianApproach(O_h_g)
    
    
#     o1_L=sum(o1.generated_vehicles_L[:sim_duration])
#     o1_T=sum(o1.generated_vehicles_T[:sim_duration])
#     o1_R=sum(o1.generated_vehicles_R[:sim_duration])
    
#     o2_L=sum(o2.generated_vehicles_L[:sim_duration])
#     o2_T=sum(o2.generated_vehicles_T[:sim_duration])
#     o2_R=sum(o2.generated_vehicles_R[:sim_duration])
    
#     o3_L=sum(o3.generated_vehicles_L[:sim_duration])
#     o3_T=sum(o3.generated_vehicles_T[:sim_duration])
#     o3_R=sum(o3.generated_vehicles_R[:sim_duration])
    
#     o4_L=sum(o4.generated_vehicles_L[:sim_duration])
#     o4_T=sum(o4.generated_vehicles_T[:sim_duration])
#     o4_R=sum(o4.generated_vehicles_R[:sim_duration])
    
    
    
    
#     for t in np.arange(0,2*sim_duration,time_step):
   
#         if int(t)==t:
#             t=int(t)
#             cycle_time=int(t)%signal_Plan.cycle_length+1
#             # if cycle_time==signal_Plan.cycle_length-1 and t>1000:
#             #     b=1#print(signal_PlanA.active_Node.data.name)

#             green_vector=signal_Plan.runlogic(cycle_time)
#             signal_indications[:,t]=green_vector
#             # print(green_vector)
#             #print(signal_PlanA.active_Node.data.name)
#             #print(green_vector)
#         #print(cycle_time) 
        
#         # if signal_Plan.active_Node.data.type=='Ph':
#         #     if signal_Plan.active_Node.data.time_duration>123:
#         #         n=1
        
        
#         # update traffic light states for vehicles 
#         s21_a.updateSignalIndication(green_vector[0])
#         s21_b.updateSignalIndication(green_vector[0])
#         s2_a.updateSignalIndication(green_vector[1])
#         s2_b.updateSignalIndication(green_vector[1])
#         s1.updateSignalIndication(green_vector[2])
#         s13.updateSignalIndication(green_vector[3])
#         s12_a.updateSignalIndication(green_vector[4])
#         s12_b.updateSignalIndication(green_vector[4])
#         s31_a.updateSignalIndication(green_vector[5])
#         s31_b.updateSignalIndication(green_vector[5])
        
#         # update traffic light states for pedestrians (direction 1)
#         P_i1.updateSignalIndication(green_vector[10])
#         P_j1.updateSignalIndication(green_vector[11])
#         P_e1.updateSignalIndication(green_vector[6])
#         P_f1.updateSignalIndication(green_vector[7])
#         P_g1.updateSignalIndication(green_vector[8])
#         P_h1.updateSignalIndication(green_vector[9])
        
#         # update traffic light states for pedestrians (direction 2)
#         P_i2.updateSignalIndication(green_vector[10])
#         P_j2.updateSignalIndication(green_vector[11])
#         P_e2.updateSignalIndication(green_vector[6])
#         P_f2.updateSignalIndication(green_vector[7])
#         P_g2.updateSignalIndication(green_vector[8])
#         P_h2.updateSignalIndication(green_vector[9])
        
        
        
        
#         ## update traffic light states for vehicles 
#         # s21_a.updateSignalIndication(1)
#         # s21_b.updateSignalIndication(1)
#         # s2_a.updateSignalIndication(1)
#         # s2_b.updateSignalIndication(1)
#         # s1.updateSignalIndication(1)
#         # s13.updateSignalIndication(1)
#         # s12_a.updateSignalIndication(1)
#         # s12_b.updateSignalIndication(1)
#         # s31_a.updateSignalIndication(1)
#         # s31_b.updateSignalIndication(1)
        
#         # # update traffic light states for pedestrians (direction 1)
#         # P_i1.updateSignalIndication(1)
#         # P_j1.updateSignalIndication(1)
#         # P_e1.updateSignalIndication(1)
#         # P_f1.updateSignalIndication(1)
#         # P_g1.updateSignalIndication(1)
#         # P_h1.updateSignalIndication(1)
        
#         # # update traffic light states for pedestrians (direction 2)
#         # P_i2.updateSignalIndication(1)
#         # P_j2.updateSignalIndication(1)
#         # P_e2.updateSignalIndication(1)
#         # P_f2.updateSignalIndication(1)
#         # P_g2.updateSignalIndication(1)
#         # P_h2.updateSignalIndication(1)
            
            
        
        
        
#         # move vehicles
#         W_b.runApproach(t,W_b.orgin_node)
#         E_b.runApproach(t,E_b.orgin_node)
#         N_b.runApproach(t,N_b.orgin_node)
#         S_b.runApproach(t,S_b.orgin_node)
        
#         # move pedestrians
#         Aproach_i_j.runApproach(t,Aproach_i_j.orgin_node)
#         Aproach_j_i.runApproach(t,Aproach_j_i.orgin_node)
#         Aproach_e_f.runApproach(t,Aproach_e_f.orgin_node)
#         Aproach_f_e.runApproach(t,Aproach_f_e.orgin_node)
#         Aproach_g_h.runApproach(t,Aproach_g_h.orgin_node)
#         Aproach_h_g.runApproach(t,Aproach_h_g.orgin_node)
        
        
#         # update demand detectors
#         if green_vector[0]==0:
#             sim.updateDemandDetectorState(signal_Plan.demand_detectors_list[0],l23,l24) #D21
#         if green_vector[1]==0:
#             sim.updateDemandDetectorState(signal_Plan.demand_detectors_list[1],l6,l7) #D22
#         if green_vector[2]==0:
#             sim.updateDemandDetectorState(signal_Plan.demand_detectors_list[2],l3) #D23
#         if green_vector[3]==0:
#             sim.updateDemandDetectorState(signal_Plan.demand_detectors_list[3],l15) #D24
#         if green_vector[4]==0:
#             sim.updateDemandDetectorState(signal_Plan.demand_detectors_list[4],l17,l18) #D25
#         if green_vector[5]==0:
#             sim.updateDemandDetectorState(signal_Plan.demand_detectors_list[5],l34,l33) #D26
        
#         # update Pushbutton 
#         sim.updatePushbuttonState(signal_Plan.pushbutton_start_list[4],P_i1)
#         sim.updatePushbuttonState(signal_Plan.pushbutton_start_list[0],P_e1)
#         sim.updatePushbuttonState(signal_Plan.pushbutton_start_list[2],P_g1)
        
#         sim.updatePushbuttonState(signal_Plan.pushbutton_start_list[5],P_j2)
#         sim.updatePushbuttonState(signal_Plan.pushbutton_start_list[1],P_f2)
#         sim.updatePushbuttonState(signal_Plan.pushbutton_start_list[3],P_h2)
        
#         sim.updatePushbuttonState(signal_Plan.pushbutton_end_list[4],P_i2)
#         sim.updatePushbuttonState(signal_Plan.pushbutton_end_list[0],P_e2)
#         sim.updatePushbuttonState(signal_Plan.pushbutton_end_list[2],P_g2)
        
#         sim.updatePushbuttonState(signal_Plan.pushbutton_end_list[5],P_j1)
#         sim.updatePushbuttonState(signal_Plan.pushbutton_end_list[1],P_f1)
#         sim.updatePushbuttonState(signal_Plan.pushbutton_end_list[3],P_h1)
        
        
#         # update extension detectors
#         if green_vector[0]==1:                
#             sim.updateExtensionDetectorState(signal_Plan.extension_detectors_list[0],l23,l24) #E21
#         if green_vector[1]==1:
#             sim.updateExtensionDetectorState(signal_Plan.extension_detectors_list[1],l6,l7) #E22
#         if green_vector[2]==1:
#             sim.updateExtensionDetectorState(signal_Plan.extension_detectors_list[2],l3) #E23
#         if green_vector[3]==1:
#             sim.updateExtensionDetectorState(signal_Plan.extension_detectors_list[3],l15) #E24
#         if green_vector[4]==1:
#             sim.updateExtensionDetectorState(signal_Plan.extension_detectors_list[4],l17,l18) #E25
#         if green_vector[5]==1:
#             sim.updateExtensionDetectorState(signal_Plan.extension_detectors_list[5],l34,l33) #E26



#         if s1.num_dischaeged_veh_in_time== o1_L and f1==False:
#             stop_simulation+=1
#             f1=True
        
#         if s2_a.num_dischaeged_veh_in_time+s2_b.num_dischaeged_veh_in_time==o1_T and f2==False:
#             stop_simulation+=1
#             f2=True
            
#         if s3.num_dischaeged_veh_in_time==o1_R and f3==False:
#             stop_simulation+=1
#             f3=True
        
#         if s11.num_dischaeged_veh_in_time==o2_R and f4==False:
#             stop_simulation+=1
#             f4=True
            
#         if s12_a.num_dischaeged_veh_in_time+s12_b.num_dischaeged_veh_in_time==o2_T and f5==False:
#             stop_simulation+=1
#             f5=True
        
#         if s13.num_dischaeged_veh_in_time==o2_L and f6==False:
#             stop_simulation+=1
#             f6=True
            
#         if s22.num_dischaeged_veh_in_time==o3_R and f7==False:
#             stop_simulation+=1
#             f7=True
            
#         if s21_a.num_dischaeged_veh_in_time+s21_b.num_dischaeged_veh_in_time==o3_T+o3_L and f8==False:
#             stop_simulation+=1
#             f8=True
            
#         if s32.num_dischaeged_veh_in_time==o4_R and f9==False:
#             stop_simulation+=1
#             f9=True
            
#         if s31_a.num_dischaeged_veh_in_time+s31_b.num_dischaeged_veh_in_time==o4_T+o4_L and f10==False:
#             stop_simulation+=1
#             f10=True
            
#         if stop_simulation==10 or t>4500:
#             break
#         # if l3.is_full:# or l15.is_full:
#         #     print(i)
#         #     #print("no way")
        
        
        
        
        
 
        
        
#     if t>4500:
#         return 999
#     else:

#         total_veh_delay=sim.totalVehcleDelay(s1,s2_a,s2_b,s3,s11,s12_a,s12_b,s13,s31_a,s31_b,s32,s21_a,s21_b,s22)
#         total_exiting_veh_num=sim.totalExitingVeh(s1,s2_a,s2_b,s3,s11,s12_a,s12_b,s13,s31_a,s31_b,s32,s21_a,s21_b,s22)
#         total_ped_delay=sim.totalPedDelay(P_i1,P_j1,P_e1,P_f1,P_g1,P_h1,P_i2,P_j2,P_e2,P_f2,P_g2,P_h2)
#         total_ped_number=sim.totalPedNumber([O_i_j,O_j_i,O_e_f,O_f_e,O_g_h,O_h_g],int(t))
#         total_delay_time=(total_veh_delay*1.2+total_ped_delay)
#         total_person_number=(total_exiting_veh_num*1.2+total_ped_number)
#         avg_delay=total_delay_time/total_person_number
#         return avg_delay
        
        


# # parallel evaluation
# def evaluate(signal_Plan, time_step=1, sim_duration=3600, replications=1):
#     num_cores = multiprocessing.cpu_count()
#     signal_PlanI=copy.deepcopy(signal_Plan)
#     signal_PlanV=copy.deepcopy(signal_Plan)
#     seed=np.array([1984376652,1941104500,1983797329,1983854976,1983798564,1941107359,1983800238,1984378814,1983803394,1942548265,1983851799,1983854050,1941114500,1941115307,1942574123,1984382454,1941117588,1983806395,1942592998,1942442692,1984403411,1984405528,1984406622,1984409735,1984412601])
#     initial_delay=Parallel(n_jobs=num_cores, verbose=20)(delayed(evaluateIteration)(signal_PlanI,time_step, sim_duration,seed[i])for i in range(1))    
#     if initial_delay[0]<70:
#         avg_delay_replications=Parallel(n_jobs=num_cores, verbose=20)(delayed(evaluateIteration)(signal_PlanV,time_step, sim_duration,seed[i])for i in range(1,replications))    
#         avg_delay_replications.append(initial_delay[0])
#         mean=np.mean(avg_delay_replications)
#         std=np.std(avg_delay_replications)
#         nn=(std*1.729)/(mean*0.01)
#         np.random.seed()
#         if nn<18:
#             avg_delay=np.mean(avg_delay_replications)
#             #print(avg_delay)
#         else:
#             avg_delay=np.mean(avg_delay_replications)

#         return avg_delay
#     else:
#         return initial_delay[0]
   
    










#######################################regular evaluation ####################################################

### start
def evaluate(signalPlan_i, time_step=1, sim_duration=3600, replications=1):
    #tic=time.time()
    # total_delay_time=0
    # total_person_number=0
    avg_delay_replications=np.ones(replications)*999
    delay_per_stl=np.array([np.zeros(14)]*20)
    seed=np.array([1984376652,1941104500,1983797329,1983854976,1983798564,1941107359,1983800238,1984378814,1983803394,1942548265,1983851799,1983854050,1941114500,1941115307,1942574123,1984382454,1941117588,1983806395,1942592998,1942442692,1984403411,1984405528,1984406622,1984409735,1984412601])
    for i in range(replications):
        np.random.seed(seed[i])
        number_of_opening_time=[0]*6
        f1=False
        f2=False
        f3=False
        f4=False
        f5=False
        f6=False
        f7=False
        f8=False
        f9=False
        f10=False
        stop_simulation=0
        signal_Plan=copy.deepcopy(signalPlan_i)
        signal_indications=np.zeros([signal_Plan.num_veh_movements+signal_Plan.num_ped_crosswalks,2*sim_duration])
        
        
        
        # BRT Lane example
        BrtLane1=sim.BrtLane(1,100,81,51,-5,time_step)
        
        
        
        
        
        
        # west bound appoach
        #o1=sim.OrginVeh(0,120,1,1,1,sim_duration)
        o1=sim.OrginVeh(0,120,230,585,72,sim_duration)
        W_b=sim.Approach(o1)
        j1=sim.Junction(0,93.5)
        j2=sim.Junction(0,93.5)
        
        j3=sim.Junction(0,26.5)
        j4=sim.Junction(0,26.5)
        
        s1=sim.StopLine(0,0,sim_duration)
        s2_a=sim.StopLine(0,0,sim_duration)
        s2_b=sim.StopLine(0,0,sim_duration)
        s3=sim.StopLine(0,0,sim_duration,1)
        
        l1=sim.Lane(o1,j1,50,7,120,110,15,True,True,False,time_step)
        l2=sim.Lane(o1,j2,50,7,120,110,15,False,True,True,time_step)
                                                                                                       
        l3=sim.Lane(j1,s1,50,7,120,110,15,True,False,False,time_step)
        l4=sim.Lane(j1,j3,50,7,120,110,15,False,True,False,time_step)
        l5=sim.Lane(j2,j4,50,7,120,110,15,False,True,True,time_step)
        
        l6=sim.Lane(j3,s2_a,50,7,120,110,15,False,True,False,time_step)
        l7=sim.Lane(j4,s2_b,50,7,120,110,15,False,True,False,time_step)
        
        l8=sim.Lane(j4,s3,50,7,120,110,15,False,False,True,time_step)
        
        o1.addOutgoingLane(l1)
        o1.addOutgoingLane(l2)
        
        j1.addIncomingLane(l1)
        j2.addIncomingLane(l2)
    
        j1.addOutgoingLane(l3)
        j1.addOutgoingLane(l4)
        
        j2.addOutgoingLane(l5)
        
        j3.addIncomingLane(l4)
        j4.addIncomingLane(l5)
        
        j3.addOutgoingLane(l6)
        
        j4.addOutgoingLane(l7)
        j4.addOutgoingLane(l8)
        
        s1.addIncomingLane(l3)
        
        s2_a.addIncomingLane(l6)
        s2_b.addIncomingLane(l7)
        
        s3.addIncomingLane(l8)
        
        # East bound appoach
        
        #o2=sim.OrginVeh(0,80,1,1,1,sim_duration)
        o2=sim.OrginVeh(0,80,120,940,272,sim_duration)
        
        E_b=sim.Approach(o2)
        j11=sim.Junction(0,50)
        j12=sim.Junction(0,50)
        
        j13=sim.Junction(0,30)
        j14=sim.Junction(0,30)
        
        s11=sim.StopLine(0,0,sim_duration,1)
        s12_a=sim.StopLine(0,0,sim_duration)
        s12_b=sim.StopLine(0,0,sim_duration)
        s13=sim.StopLine(0,0,sim_duration)
        
        l11=sim.Lane(o2,j11,50,7,120,110,15,False,True,True,time_step)
        l12=sim.Lane(o2,j12,50,7,120,110,15,True,True,False,time_step)
        
        l13=sim.Lane(j11,j13,50,7,120,110,15,False,True,True,time_step)
        l14=sim.Lane(j12,j14,50,7,120,110,15,False,True,False,time_step)
        l15=sim.Lane(j12,s13,50,7,120,110,15,True,False,False,time_step)
        
        l16=sim.Lane(j13,s11,50,7,120,110,15,False,False,True,time_step)
        l17=sim.Lane(j13,s12_a,50,7,120,110,15,False,True,False,time_step)
        
        l18=sim.Lane(j14,s12_b,50,7,120,110,15,False,True,False,time_step)
        
        o2.addOutgoingLane(l11)
        o2.addOutgoingLane(l12)
        
        j11.addIncomingLane(l11)
        j12.addIncomingLane(l12)
    
        j11.addOutgoingLane(l13)
        
        j12.addOutgoingLane(l14)
        j12.addOutgoingLane(l15)
        
        j13.addIncomingLane(l13)
        j14.addIncomingLane(l14)
        
        j13.addOutgoingLane(l16)
        j13.addOutgoingLane(l17)
        
        j14.addOutgoingLane(l18)
        
        s11.addIncomingLane(l16)
        
        s12_a.addIncomingLane(l17)
        s12_b.addIncomingLane(l18)
        
        s13.addIncomingLane(l15)
        
        # North bound appoach
        #o3=sim.OrginVeh(60,0,1,1,1,sim_duration)
        o3=sim.OrginVeh(45,0,112,300,164,sim_duration)
        N_b=sim.Approach(o3)
        j21=sim.Junction(15,0)
        j22=sim.Junction(15,0)
        
        s21_a=sim.StopLine(0,0,sim_duration)
        s21_b=sim.StopLine(0,0,sim_duration)
        s22=sim.StopLine(0,0,sim_duration,1)
        
        l21=sim.Lane(o3,j21,50,7,120,110,15,True,True,False,time_step)
        l22=sim.Lane(o3,j22,50,7,120,110,15,False,True,True,time_step)
        l23=sim.Lane(j21,s21_a,50,7,120,110,15,True,True,False,time_step)
        l24=sim.Lane(j22,s21_b,50,7,120,110,15,False,True,False,time_step)
        l25=sim.Lane(j22,s22,50,7,120,110,15,False,False,True,time_step)
       
        o3.addOutgoingLane(l21)
        o3.addOutgoingLane(l22)
        
        j21.addIncomingLane(l21)
        j22.addIncomingLane(l22)
        
        j21.addOutgoingLane(l23)
        
        j22.addOutgoingLane(l24)
        j22.addOutgoingLane(l25)
        
        s21_a.addIncomingLane(l23)
        s21_b.addIncomingLane(l24)
        s22.addIncomingLane(l25)
        
        # south bound appoach
        #o4=sim.OrginVeh(60,0,1,1,1,sim_duration)
        o4=sim.OrginVeh(57,0,120,292,143,sim_duration)
        S_b=sim.Approach(o4)
        j31=sim.Junction(27,0)
        j32=sim.Junction(27,0)
        
        s31_a=sim.StopLine(0,0,sim_duration)
        s31_b=sim.StopLine(0,0,sim_duration)
        s32=sim.StopLine(0,0,sim_duration,1)
        
        l31=sim.Lane(o4,j31,50,7,120,110,15,True,True,False,time_step)
        l32=sim.Lane(o4,j32,50,7,120,110,15,False,True,True,time_step)
        l33=sim.Lane(j31,s31_a,50,7,120,110,15,True,True,False,time_step)
        l34=sim.Lane(j32,s31_b,50,7,120,110,15,False,True,False,time_step)
        l35=sim.Lane(j32,s32,50,7,120,110,15,False,False,True,time_step)
       
        o4.addOutgoingLane(l31)
        o4.addOutgoingLane(l32)
        
        j31.addIncomingLane(l31)
        j32.addIncomingLane(l32)
        
        j31.addOutgoingLane(l33)
        
        j32.addOutgoingLane(l34)
        j32.addOutgoingLane(l35)
        
        s31_a.addIncomingLane(l33)
        s31_b.addIncomingLane(l34)
        s32.addIncomingLane(l35)
    
        
        # define the crosswalks
        O_i_j=sim.OrginPed(0,17.8,25,sim_duration)
        O_j_i=sim.OrginPed(0,0,25,sim_duration)
        O_e_f=sim.OrginPed(0,0,25,sim_duration)
        O_f_e=sim.OrginPed(21.8,0,25,sim_duration)
        O_g_h=sim.OrginPed(21.8,0,25,sim_duration)
        O_h_g=sim.OrginPed(21.8,17.53,25,sim_duration)
        
        I_i_j=sim.Island(0,8.4,sim_duration)
        I_j_i=sim.Island(0,8.4,sim_duration)    
        I_e_f=sim.Island(12.64,0,sim_duration)
        I_f_e=sim.Island(12.64,0,sim_duration)
        I_g_h=sim.Island(21.8,8.7,sim_duration)
        I_h_g=sim.Island(21.8,8.7,sim_duration)
        
        D_j_i=sim.DestinationPed(0,17.8,sim_duration)
        D_i_j=sim.DestinationPed(0,0,sim_duration)
        D_f_e=sim.DestinationPed(0,0,sim_duration)
        D_e_f=sim.DestinationPed(21.8,0,sim_duration)
        D_h_g=sim.DestinationPed(21.8,0,sim_duration)
        D_g_h=sim.DestinationPed(21.8,17.53,sim_duration)
        
        P_i1=sim.Crosswalk(O_i_j,I_i_j)
        P_j1=sim.Crosswalk(I_i_j,D_i_j)
        P_e1=sim.Crosswalk(O_e_f,I_e_f)
        P_f1=sim.Crosswalk(I_e_f,D_e_f)
        P_g1=sim.Crosswalk(O_g_h,I_g_h)
        P_h1=sim.Crosswalk(I_g_h,D_g_h)
        
        P_i2=sim.Crosswalk(I_j_i,D_j_i)
        P_j2=sim.Crosswalk(O_j_i,I_j_i)
        P_e2=sim.Crosswalk(I_f_e,D_f_e)
        P_f2=sim.Crosswalk(O_f_e,I_f_e)
        P_g2=sim.Crosswalk(I_h_g,D_h_g)
        P_h2=sim.Crosswalk(O_h_g,I_h_g)
            
        O_i_j.addOutgoingCrosswalk(P_i1)
        O_j_i.addOutgoingCrosswalk(P_j2)
        O_e_f.addOutgoingCrosswalk(P_e1)
        O_f_e.addOutgoingCrosswalk(P_f2)
        O_g_h.addOutgoingCrosswalk(P_g1)
        O_h_g.addOutgoingCrosswalk(P_h2)
        
        D_j_i.addIncomingCrosswalk(P_i2)
        D_i_j.addIncomingCrosswalk(P_j1)
        D_f_e.addIncomingCrosswalk(P_e2)
        D_e_f.addIncomingCrosswalk(P_f1)
        D_h_g.addIncomingCrosswalk(P_g2)
        D_g_h.addIncomingCrosswalk(P_h1)
    
        I_i_j.addIncomingCrosswalk(P_i1)
        I_i_j.addOutgoingCrosswalk(P_j1)
        I_j_i.addIncomingCrosswalk(P_j2)
        I_j_i.addOutgoingCrosswalk(P_i2)
        I_e_f.addIncomingCrosswalk(P_e1)
        I_e_f.addOutgoingCrosswalk(P_f1)
        I_f_e.addIncomingCrosswalk(P_f2)
        I_f_e.addOutgoingCrosswalk(P_e2)
        I_g_h.addIncomingCrosswalk(P_g1)
        I_g_h.addOutgoingCrosswalk(P_h1)
        I_h_g.addIncomingCrosswalk(P_h2)
        I_h_g.addOutgoingCrosswalk(P_g2)
        
        Aproach_i_j=sim.PedestrianApproach(O_i_j)
        Aproach_j_i=sim.PedestrianApproach(O_j_i)
        Aproach_e_f=sim.PedestrianApproach(O_e_f)
        Aproach_f_e=sim.PedestrianApproach(O_f_e)
        Aproach_g_h=sim.PedestrianApproach(O_g_h)
        Aproach_h_g=sim.PedestrianApproach(O_h_g)
        
        
        o1_L=sum(o1.generated_vehicles_L[:sim_duration])
        o1_T=sum(o1.generated_vehicles_T[:sim_duration])
        o1_R=sum(o1.generated_vehicles_R[:sim_duration])
        
        o2_L=sum(o2.generated_vehicles_L[:sim_duration])
        o2_T=sum(o2.generated_vehicles_T[:sim_duration])
        o2_R=sum(o2.generated_vehicles_R[:sim_duration])
        
        o3_L=sum(o3.generated_vehicles_L[:sim_duration])
        o3_T=sum(o3.generated_vehicles_T[:sim_duration])
        o3_R=sum(o3.generated_vehicles_R[:sim_duration])
        
        o4_L=sum(o4.generated_vehicles_L[:sim_duration])
        o4_T=sum(o4.generated_vehicles_T[:sim_duration])
        o4_R=sum(o4.generated_vehicles_R[:sim_duration])
        
        
        
        
        for t in np.arange(0,2*sim_duration,time_step):
   
            if int(t)==t:
                t=int(t)
                cycle_time=int(t)%signal_Plan.cycle_length+1
                # if cycle_time==signal_Plan.cycle_length-1 and t>1000:
                #     b=1#print(signal_PlanA.active_Node.data.name)

                green_vector=signal_Plan.runlogic(cycle_time)
                #print(green_vector)
                #print(signal_Plan.active_Node.data.name)
                signal_indications[:,t]=green_vector
                # if cycle_time==102:
                #     print(int(t/102))
                
                #print(signal_Plan.active_Node.data.name)
                
                
                
                # if t==0:
                #     number_of_opening_time[1]+=1
                #     number_of_opening_time[4]+=1
                # else:
                #     for k in range (6):
                #         if signal_indications[k,t-1]==0 and signal_indications[k,t]==1:
                #             number_of_opening_time[k]+=1
  
                #print(green_vector)
                #print(signal_PlanA.active_Node.data.name)
                #print(green_vector)
                # print(cycle_time) 
                # print(green_vector)
                # if signal_Plan.active_Node.data.type=='Ph':
                #     print(signal_Plan.active_Node.data.time_duration)
            #     if signal_Plan.active_Node.data.time_duration>123:
                
            # update traffic light states for BRT vehicles 
            BrtLane1.updateSignalIndication(1)
            
            # update traffic light states for vehicles 
            s21_a.updateSignalIndication(green_vector[0])
            s21_b.updateSignalIndication(green_vector[0])
            s2_a.updateSignalIndication(green_vector[1])
            s2_b.updateSignalIndication(green_vector[1])
            s1.updateSignalIndication(green_vector[2])
            s13.updateSignalIndication(green_vector[3])
            s12_a.updateSignalIndication(green_vector[4])
            s12_b.updateSignalIndication(green_vector[4])
            s31_a.updateSignalIndication(green_vector[5])
            s31_b.updateSignalIndication(green_vector[5])
            
            # update traffic light states for pedestrians (direction 1)
            P_i1.updateSignalIndication(green_vector[10])
            P_j1.updateSignalIndication(green_vector[11])
            P_e1.updateSignalIndication(green_vector[6])
            P_f1.updateSignalIndication(green_vector[7])
            P_g1.updateSignalIndication(green_vector[8])
            P_h1.updateSignalIndication(green_vector[9])
            
            # update traffic light states for pedestrians (direction 2)
            P_i2.updateSignalIndication(green_vector[10])
            P_j2.updateSignalIndication(green_vector[11])
            P_e2.updateSignalIndication(green_vector[6])
            P_f2.updateSignalIndication(green_vector[7])
            P_g2.updateSignalIndication(green_vector[8])
            P_h2.updateSignalIndication(green_vector[9])
            
            
            
            
            ## update traffic light states for vehicles 
            # s21_a.updateSignalIndication(1)
            # s21_b.updateSignalIndication(1)
            # s2_a.updateSignalIndication(1)
            # s2_b.updateSignalIndication(1)
            # s1.updateSignalIndication(1)
            # s13.updateSignalIndication(1)
            # s12_a.updateSignalIndication(1)
            # s12_b.updateSignalIndication(1)
            # s31_a.updateSignalIndication(1)
            # s31_b.updateSignalIndication(1)
            
            # # update traffic light states for pedestrians (direction 1)
            # P_i1.updateSignalIndication(1)
            # P_j1.updateSignalIndication(1)
            # P_e1.updateSignalIndication(1)
            # P_f1.updateSignalIndication(1)
            # P_g1.updateSignalIndication(1)
            # P_h1.updateSignalIndication(1)
            
            # # update traffic light states for pedestrians (direction 2)
            # P_i2.updateSignalIndication(1)
            # P_j2.updateSignalIndication(1)
            # P_e2.updateSignalIndication(1)
            # P_f2.updateSignalIndication(1)
            # P_g2.updateSignalIndication(1)
            # P_h2.updateSignalIndication(1)
                
                
            
            # move BRTs
            if t>3599:
                x=1
                
            BrtLane1.runBrtLane(t,cycle_time)
            
            # move vehicles
            W_b.runApproach(t,W_b.orgin_node)
            E_b.runApproach(t,E_b.orgin_node)
            N_b.runApproach(t,N_b.orgin_node)
            S_b.runApproach(t,S_b.orgin_node)
            
            # move pedestrians
            Aproach_i_j.runApproach(t,Aproach_i_j.orgin_node)
            Aproach_j_i.runApproach(t,Aproach_j_i.orgin_node)
            Aproach_e_f.runApproach(t,Aproach_e_f.orgin_node)
            Aproach_f_e.runApproach(t,Aproach_f_e.orgin_node)
            Aproach_g_h.runApproach(t,Aproach_g_h.orgin_node)
            Aproach_h_g.runApproach(t,Aproach_h_g.orgin_node)
            
            
            # update demand detectors
            if green_vector[0]==0:
                sim.updateDemandDetectorState(signal_Plan.demand_detectors_list[0],l23,l24) #D21
            if green_vector[1]==0:
                sim.updateDemandDetectorState(signal_Plan.demand_detectors_list[1],l6,l7) #D22
            if green_vector[2]==0:
                sim.updateDemandDetectorState(signal_Plan.demand_detectors_list[2],l3) #D23
            if green_vector[3]==0:
                sim.updateDemandDetectorState(signal_Plan.demand_detectors_list[3],l15) #D24
            if green_vector[4]==0:
                sim.updateDemandDetectorState(signal_Plan.demand_detectors_list[4],l17,l18) #D25
            if green_vector[5]==0:
                sim.updateDemandDetectorState(signal_Plan.demand_detectors_list[5],l34,l33) #D26
            
            # update Pushbutton 
            sim.updatePushbuttonState(signal_Plan.pushbutton_start_list[4],P_i1)
            sim.updatePushbuttonState(signal_Plan.pushbutton_start_list[0],P_e1)
            sim.updatePushbuttonState(signal_Plan.pushbutton_start_list[2],P_g1)
            
            sim.updatePushbuttonState(signal_Plan.pushbutton_start_list[5],P_j2)
            sim.updatePushbuttonState(signal_Plan.pushbutton_start_list[1],P_f2)
            sim.updatePushbuttonState(signal_Plan.pushbutton_start_list[3],P_h2)
            
            sim.updatePushbuttonState(signal_Plan.pushbutton_end_list[4],P_i2)
            sim.updatePushbuttonState(signal_Plan.pushbutton_end_list[0],P_e2)
            sim.updatePushbuttonState(signal_Plan.pushbutton_end_list[2],P_g2)
            
            sim.updatePushbuttonState(signal_Plan.pushbutton_end_list[5],P_j1)
            sim.updatePushbuttonState(signal_Plan.pushbutton_end_list[1],P_f1)
            sim.updatePushbuttonState(signal_Plan.pushbutton_end_list[3],P_h1)
            
            
            # update extension detectors
            if green_vector[0]==1:                
                sim.updateExtensionDetectorState(signal_Plan.extension_detectors_list[0],l23,l24) #E21
            if green_vector[1]==1:
                sim.updateExtensionDetectorState(signal_Plan.extension_detectors_list[1],l6,l7) #E22
            if green_vector[2]==1:
                sim.updateExtensionDetectorState(signal_Plan.extension_detectors_list[2],l3) #E23
            if green_vector[3]==1:
                sim.updateExtensionDetectorState(signal_Plan.extension_detectors_list[3],l15) #E24
            if green_vector[4]==1:
                sim.updateExtensionDetectorState(signal_Plan.extension_detectors_list[4],l17,l18) #E25
            if green_vector[5]==1:
                sim.updateExtensionDetectorState(signal_Plan.extension_detectors_list[5],l34,l33) #E26

            #signal_Plan.extension_detectors_list[1].active=True 
        
        #     # if sim.releaseAllVehCheck(s1,s2_a,s2_b,s3,s11,s12_a,s12_b,s13,s31_a,s31_b,s32,s21_a,s21_b,s22):
        #     #     print (t)
            
        #     # if sim.releaseAllVehCheck(s1,s2_a,s2_b,s3,s11,s12_a,s12_b,s13,s31_a,s31_b,s32,s21_a,s21_b,s22):
        #     #     delay_per_stl.append([s1.total_delay,s2_a.total_delay+s2_b.total_delay,s3.total_delay,s13.total_delay,s12_a.total_delay+s12_b.total_delay,s11.total_delay,s31_a.total_delay+s31_b.total_delay,s32.total_delay,s21_a.total_delay+s21_b.total_delay,s22.total_delay])
            
        #     if sim.releaseAllVehCheck(s1,s2_a,s2_b,s3,s11,s12_a,s12_b,s13,s31_a,s31_b,s32,s21_a,s21_b,s22):
        #         break
        #     if t>4500:
        # #         break
        #     if l22.veh_list[0]!=None and l22.veh_list[0].location==0 and t-l22.veh_list[0].expected_exit_time>90:
        #         print(l22.veh_list[0].intering_time)
                
            
            
            if s1.num_dischaeged_veh_in_time== o1_L and f1==False:
                stop_simulation+=1
                f1=True
            
            if s2_a.num_dischaeged_veh_in_time+s2_b.num_dischaeged_veh_in_time==o1_T and f2==False:
                stop_simulation+=1
                f2=True
                
            if s3.num_dischaeged_veh_in_time==o1_R and f3==False:
                stop_simulation+=1
                f3=True
            
            if s11.num_dischaeged_veh_in_time==o2_R and f4==False:
                stop_simulation+=1
                f4=True
                
            if s12_a.num_dischaeged_veh_in_time+s12_b.num_dischaeged_veh_in_time==o2_T and f5==False:
                stop_simulation+=1
                f5=True
            
            if s13.num_dischaeged_veh_in_time==o2_L and f6==False:
                stop_simulation+=1
                f6=True
                
            if s22.num_dischaeged_veh_in_time==o3_R and f7==False:
                stop_simulation+=1
                f7=True
                
            if s21_a.num_dischaeged_veh_in_time+s21_b.num_dischaeged_veh_in_time==o3_T+o3_L and f8==False:
                stop_simulation+=1
                f8=True
                
            if s32.num_dischaeged_veh_in_time==o4_R and f9==False:
                stop_simulation+=1
                f9=True
                
            if s31_a.num_dischaeged_veh_in_time+s31_b.num_dischaeged_veh_in_time==o4_T+o4_L and f10==False:
                stop_simulation+=1
                f10=True
                
            if stop_simulation==10 or t>4500:
                delay_per_stl[i]=np.array([s1.total_delay,s2_a.total_delay,s2_b.total_delay,s3.total_delay,s11.total_delay,s12_a.total_delay,s12_b.total_delay,s13.total_delay,s31_a.total_delay,s31_b.total_delay,s32.total_delay,s21_a.total_delay,s21_b.total_delay,s22.total_delay])   
                break
            # if l3.is_full:# or l15.is_full:
            #     print(i)
            #     #print("no way")
            
            
            
            
            
 
            
            
        if t>4500:
            break
        
        total_veh_delay=sim.totalVehcleDelay(s1,s2_a,s2_b,s3,s11,s12_a,s12_b,s13,s31_a,s31_b,s32,s21_a,s21_b,s22)
        total_exiting_veh_num=sim.totalExitingVeh(s1,s2_a,s2_b,s3,s11,s12_a,s12_b,s13,s31_a,s31_b,s32,s21_a,s21_b,s22)
        total_ped_delay=sim.totalPedDelay(P_i1,P_j1,P_e1,P_f1,P_g1,P_h1,P_i2,P_j2,P_e2,P_f2,P_g2,P_h2)
        total_ped_number=sim.totalPedNumber([O_i_j,O_j_i,O_e_f,O_f_e,O_g_h,O_h_g],int(t))
        total_delay_time=(total_veh_delay*1.2+total_ped_delay)
        total_person_number=(total_exiting_veh_num*1.2+total_ped_number)
        avg_delay_replications[i]=total_delay_time/total_person_number
        #avg_delay_replications[i]=total_veh_delay/total_exiting_veh_num
        #avg_travel_time[i]=total_veh_delay/total_exiting_veh_num
        # if avg_delay_replications[i]>55:
        #     x=1
        
        # print(avg_delay_replications[i])
        # if t>4800:
        #     avg_delay_replications[i]=999

            
            
        #print (avg_delay)
    #print (avg_delay)
    #print(avg_delay_replications)
    #print(s1.total_delay,s2_a.total_delay,s2_b.total_delay,s3.total_delay,s11.total_delay,s12_a.total_delay,s12_b.total_delay,s13.total_delay,s31_a.total_delay,s31_b.total_delay,s32.total_delay,s21_a.total_delay,s21_b.total_delay,s22.total_delay)
    
    mean=np.mean(avg_delay_replications)
    std=np.std(avg_delay_replications)
    nn=(std*1.729)/(mean*0.01)
    
    if nn<15:
        avg_delay=np.mean(avg_delay_replications)
    else:
        avg_delay=max(avg_delay_replications)
    
    

    # print(s1.total_delay)
    # print(s2_a.total_delay)
    # print(s2_b.total_delay)
    # print(s3.total_delay)
    
    # print(s11.total_delay)
    # print(s12_a.total_delay)
    # print(s12_b.total_delay)
    # print(s13.total_delay)
    

    # print(s21_a.total_delay)
    # print(s21_b.total_delay)
    # print(s22.total_delay)
    
    # print(s31_a.total_delay)
    # print(s31_b.total_delay)
    # print(s32.total_delay)

    #print(avg_delay_replications)
    # #print (avg_delay)
    # toc=time.time()
    # print(toc-tic)  
    # print(avg_delay_replications)   
    #print(avg_delay_replications)
    #print(delay_per_stl)
    #print(number_of_opening_time) 
    np.random.seed()
    return avg_delay

## end    