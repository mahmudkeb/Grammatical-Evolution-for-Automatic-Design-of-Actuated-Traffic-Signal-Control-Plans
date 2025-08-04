# -*- coding: utf-8 -*-
"""
Created on Mon Oct  4 14:39:38 2021

@author: smahmudk
"""

import numpy as np

from mesoscopicSimulation import simulation as sim

from joblib import Parallel, delayed
import multiprocessing
import copy
import time
import sys
import gc
from joblib.externals.loky import set_loky_pickler
set_loky_pickler("dill")

SITEPACKAGES = r"C:\Users\smahmudk\AppData\Local\Continuum\anaconda3\Lib\site-packages" 
if SITEPACKAGES not in sys.path:
 	sys.path.append(SITEPACKAGES)
#from signalPlan.generateSignalPlan import SignalPlan



###################################regular evaluation ####################################################

#### start #####
def evaluate(signalPlan_i, time_step=1, sim_duration=3600, replications=1,add_num_stopped_BRT_to_object=False):
    #tic=time.time()
    # total_delay_time=0
    # total_person_number=0
    cum_green_time=np.zeros([16,20])
    avg_cycle_time=np.zeros(replications)
    phases_list=[]
    num_cycles=0
    gc.collect()
    abc=np.zeros([replications,3])
    move4=np.zeros([replications,3])
    # seed_delay=np.zeros([replications,2])
    avg_delay_replications=np.ones(replications)*999
    #delay_per_stl=np.array([np.zeros(14)]*20)
    delay_per_mov=np.zeros([replications,8*12])
    sum_signal_indication=np.array([np.zeros(16)]*20)
    delay_right_turn_movements=np.zeros([replications,4])
    delay_per_movements_total=np.zeros([replications,6])
    travel_time_per_movements_total=np.zeros([replications,6])
    num_stopped_BRTs=np.zeros([replications,2])
    seed=np.array([1240404236,1983854050,2114257395,3733864730,1942574123,1942442692,3224520039,741474733,1984409735,1984412601,1984376652,3255381910,1983797329,2147483648,1983798564,1941107359,1983800238,1984378814,1984405528,1942548265])
    
    for i in range(replications):
        #np.random.seed(seed[i])
        interval=0
        num_cycles=0
        #np.random.seed()
        #np.random.seed(3258804727)
        # st0 = np.random.get_state()[1][0]
        # seed_delay[i][0]=st0
        # print('10')

        #print(np.random.get_state()[1][0])
        
        
        # seed = random.randrange(sys.maxsize)
        #rng = random.Random(seed)
        # print(seed)
        #np.random.seed()
        #number_of_opening_time=[0]*6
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
        
        # north to south - movement 7
        #BrtLane1=sim.BrtLane(7,300,73,34,-1,sim_duration,time_step)
        BrtLane1=sim.BrtLane(7,300,34,-999,-1,sim_duration,time_step)
        
        # south to north - movement 8
        #BrtLane2=sim.BrtLane(8,300,75,22,-1,sim_duration,time_step)
        BrtLane2=sim.BrtLane(8,300,-999,-999,-1,sim_duration,time_step)
        
        signal_Plan.appendBrtApproach(BrtLane1)
        signal_Plan.appendBrtApproach(BrtLane2) 
        
        
        # south bound appoach
        #0%
        o1=sim.OrginVeh(0,200,578,1410,364,sim_duration)
        
        #o1=sim.OrginVeh(0,200,10,10,10,sim_duration)
        
        
        #+20% 
        # o1=sim.OrginVeh(0,200,277,592,121,sim_duration)
        
        #-20% 
        #o1=sim.OrginVeh(0,200,184,395,80,sim_duration)
    
        S_b=sim.Approach(o1)
        j1=sim.Junction(0,174)
        j2=sim.Junction(0,174)
        
        j3=sim.Junction(0,120)

        
        j5=sim.Junction(0,76)
        
        s1_a=sim.StopLine(0,0,sim_duration)
        s1_b=sim.StopLine(0,0,sim_duration)
        
        s2_a=sim.StopLine(0,0,sim_duration)
        s2_b=sim.StopLine(0,0,sim_duration)
       
        s3=sim.StopLine(0,0,sim_duration,1)
        
        l1=sim.Lane(o1,j1,50,150,True,True,False,time_step)
        l2=sim.Lane(o1,j2,50,150,False,True,True,time_step)
                                                                                                       
        l3=sim.Lane(j1,j3,50,150,True,True,False,time_step)
        l4=sim.Lane(j2,s2_b,50,150,False,True,False,time_step,1950)
        l5=sim.Lane(j2,s3,50,150,False,False,True,time_step)
        
        l6=sim.Lane(j3,j5,50,150,True,False,False,time_step)
        l7=sim.Lane(j3,s2_a,50,150,False,True,False,time_step,1950)
        
        #l8=sim.Lane(j4,s2_b,50,150,False,True,False,time_step)
        
        
        l10=sim.Lane(j5,s1_a,50,150,True,False,False,time_step,1725)
        l11=sim.Lane(j5,s1_b,50,150,True,False,False,time_step,1725)
        
        o1.addOutgoingLane(l1)
        o1.addOutgoingLane(l2)
        
        j1.addIncomingLane(l1)
        j2.addIncomingLane(l2)
    
        j1.addOutgoingLane(l3)
        
        j2.addOutgoingLane(l4)
        j2.addOutgoingLane(l5)
        
        j3.addIncomingLane(l3)
        #j4.addIncomingLane(l4)
        
        j3.addOutgoingLane(l6)
        j3.addOutgoingLane(l7)
        

        
        j5.addIncomingLane(l6)
        
        j5.addOutgoingLane(l10)
        j5.addOutgoingLane(l11)
        
        s1_a.addIncomingLane(l10)
        s1_b.addIncomingLane(l11)
        
        s2_a.addIncomingLane(l7)
        s2_b.addIncomingLane(l4)

        
        s3.addIncomingLane(l5)
        
        # North bound appoach
     
        #0%
        o2=sim.OrginVeh(0,200,229,576,94,sim_duration)
        
        #+20%
        # o2=sim.OrginVeh(0,200,258,1492,74,sim_duration)
        
        #+20%
        #o2=sim.OrginVeh(0,200,172,995,49,sim_duration)
    
    
        N_b=sim.Approach(o2)
        j21=sim.Junction(0,180)
        j22=sim.Junction(0,180)
        
        j23=sim.Junction(0,80)
        #j24=sim.Junction(0,58)
        
        j25=sim.Junction(0,80)
        
        j26=sim.Junction(0,31)
        
        s21=sim.StopLine(0,0,sim_duration,1)
        s22_a=sim.StopLine(0,0,sim_duration)
        s22_b=sim.StopLine(0,0,sim_duration)
        s22_c=sim.StopLine(0,0,sim_duration)
        s23_a=sim.StopLine(0,0,sim_duration)
        s23_b=sim.StopLine(0,0,sim_duration)
        
        l21=sim.Lane(o2,j21,50,150,False,True,True,time_step)
        l22=sim.Lane(o2,j22,50,150,True,True,False,time_step)
        
        l23=sim.Lane(j21,j26,50,150,False,True,True,time_step)
        
        l24=sim.Lane(j22,j23,50,150,False,True,False,time_step)
        l25=sim.Lane(j22,j25,50,150,True,True,False,time_step)
        
        l26=sim.Lane(j23,s22_b,50,150,False,True,False,time_step,2000)
        
        l27=sim.Lane(j25,s22_c,50,150,False,True,False,time_step,2000)
        #l28=sim.Lane(j24,j25,50,7,120,110,15,True,False,False,time_step)
        
        l29=sim.Lane(j26,s21,50,150,False,False,True,time_step)
        l30=sim.Lane(j26,s22_a,50,150,False,True,False,time_step,2000)
        
        l31=sim.Lane(j25,s23_a,50,150,True,False,False,time_step,1900)
        l32=sim.Lane(j25,s23_b,50,150,True,False,False,time_step,1900)
        

        
        o2.addOutgoingLane(l21)
        o2.addOutgoingLane(l22)
        
        j21.addIncomingLane(l21)
        j22.addIncomingLane(l22)
    
        j21.addOutgoingLane(l23)
        
        j22.addOutgoingLane(l24)
        j22.addOutgoingLane(l25)
        
        j23.addIncomingLane(l24)
        #j24.addIncomingLane(l25)
        
        j23.addOutgoingLane(l26)
        
        #j24.addOutgoingLane(l27)
        #j24.addOutgoingLane(l28)
        
        j25.addIncomingLane(l25)
        j25.addOutgoingLane(l31)
        j25.addOutgoingLane(l32)
        j25.addOutgoingLane(l27)
        
        
        j26.addIncomingLane(l23)
        j26.addOutgoingLane(l29)
        j26.addOutgoingLane(l30)
        

        
        s21.addIncomingLane(l29)
        
        s22_a.addIncomingLane(l30)
        s22_b.addIncomingLane(l26)
        s22_c.addIncomingLane(l27)
        
        s23_a.addIncomingLane(l31)
        s23_b.addIncomingLane(l32)
        
        # 'west' bound appoach
        # west
        #0%
        o3=sim.OrginVeh(90,0,77,188,246,sim_duration)
        
        #20%
        # o3=sim.OrginVeh(90,0,85,258,697,sim_duration)
        
        #-20%
        #o3=sim.OrginVeh(90,0,56,172,464,sim_duration)
        
        
        W_b=sim.Approach(o3)
        
        j41=sim.Junction(60,0)
        j42=sim.Junction(60,0)
        
        s41=sim.StopLine(0,0,sim_duration)
        s42=sim.StopLine(0,0,sim_duration)
        s43=sim.StopLine(0,0,sim_duration)
        s44=sim.StopLine(0,0,sim_duration,1)
        
        l41=sim.Lane(o3,j41,50,150,True,True,False,time_step)
        l42=sim.Lane(o3,j42,50,150,False,True,True,time_step)
        l43=sim.Lane(j41,s41,50,150,True,False,False,time_step,1720)
        l44=sim.Lane(j41,s42,50,150,True,True,False,time_step,1720)
        l45=sim.Lane(j42,s43,50,150,False,True,False,time_step,1720)
        l46=sim.Lane(j42,s44,50,150,False,False,True,time_step,1720)
       
        o3.addOutgoingLane(l41)
        o3.addOutgoingLane(l42)
        
        j41.addIncomingLane(l41)
        j42.addIncomingLane(l42)
        
        j41.addOutgoingLane(l43)
        j41.addOutgoingLane(l44)
        
        j42.addOutgoingLane(l45)
        j42.addOutgoingLane(l46)
        
        s41.addIncomingLane(l43)
        s42.addIncomingLane(l44)
        s43.addIncomingLane(l45)
        s44.addIncomingLane(l46)
        
        #0%
        o4=sim.OrginVeh(85,0,193,275,203,sim_duration)
        
        #+20%
        # o4=sim.OrginVeh(53,0,530,303,264,sim_duration)
        
        #-20%
        #o4=sim.OrginVeh(53,0,353,202,176,sim_duration)
        
        
        E_b=sim.Approach(o4)

        s51=sim.StopLine(0,0,sim_duration)
        s52=sim.StopLine(0,0,sim_duration)
        s53=sim.StopLine(0,0,sim_duration)
        s54=sim.StopLine(0,0,sim_duration,1)

        
        l51=sim.Lane(o4,s51,50,150,True,False,False,time_step,1930)
        l52=sim.Lane(o4,s52,50,150,True,True,False,time_step,1930)
        l53=sim.Lane(o4,s53,50,150,False,True,False,time_step,1930)
        l54=sim.Lane(o4,s54,50,150,False,False,True,time_step,2200)

        
        o4.addOutgoingLane(l51)
        o4.addOutgoingLane(l52)
        o4.addOutgoingLane(l53)
        o4.addOutgoingLane(l54)

        
        s51.addIncomingLane(l51)
        s52.addIncomingLane(l52)
        s53.addIncomingLane(l53)
        s54.addIncomingLane(l54)


    
        
        # define the crosswalks
        O_a_b=sim.OrginPed(0,0,25,sim_duration)
        O_b_a=sim.OrginPed(31.4,0,25,sim_duration)
        O_c_d=sim.OrginPed(31.4,0,25,sim_duration)
        O_d_c=sim.OrginPed(31.4,18.2,25,sim_duration)
        O_e_f=sim.OrginPed(31.9,18.95,25,sim_duration)
        O_f_e=sim.OrginPed(0,18.95,25,sim_duration)
        O_g_h=sim.OrginPed(0,18.95,25,sim_duration)
        O_h_g=sim.OrginPed(0,0,25,sim_duration)
        
        I_a_b=sim.Island(16,0,sim_duration)
        I_b_a=sim.Island(16,0,sim_duration)    
        I_c_d=sim.Island(31.4,10.6,sim_duration)
        I_d_c=sim.Island(31.4,10.6,sim_duration)
        I_e_f=sim.Island(12.4,18.95,sim_duration)
        I_f_e=sim.Island(12.4,18.95,sim_duration)
        I_g_h=sim.Island(0,8.55,sim_duration)
        I_h_g=sim.Island(0,8.55,sim_duration)
        
                
        D_a_b=sim.DestinationPed(31.4,0,sim_duration)
        D_b_a=sim.DestinationPed(0,0,sim_duration)    
        D_c_d=sim.DestinationPed(31.4,18.2,sim_duration)
        D_d_c=sim.DestinationPed(31.4,0,sim_duration)
        D_e_f=sim.DestinationPed(0,18.95,sim_duration)
        D_f_e=sim.DestinationPed(31.90,18.95,sim_duration)
        D_g_h=sim.DestinationPed(0,0,sim_duration)
        D_h_g=sim.DestinationPed(0,18.95,sim_duration)
        
        P_a1=sim.Crosswalk(O_a_b,I_a_b)
        P_b1=sim.Crosswalk(I_a_b,D_a_b)
        P_c1=sim.Crosswalk(O_c_d,I_c_d)
        P_d1=sim.Crosswalk(I_c_d,D_c_d)
        P_e1=sim.Crosswalk(O_e_f,I_e_f)
        P_f1=sim.Crosswalk(I_e_f,D_e_f)
        P_g1=sim.Crosswalk(I_g_h,D_g_h)
        P_h1=sim.Crosswalk(I_g_h,D_g_h)
        
        
        P_a2=sim.Crosswalk(O_b_a,I_b_a)
        P_b2=sim.Crosswalk(I_b_a,D_b_a)
        P_c2=sim.Crosswalk(O_d_c,I_d_c)
        P_d2=sim.Crosswalk(I_d_c,D_d_c)
        P_e2=sim.Crosswalk(O_f_e,I_f_e)
        P_f2=sim.Crosswalk(I_f_e,D_f_e)
        P_g2=sim.Crosswalk(I_h_g,D_h_g)
        P_h2=sim.Crosswalk(I_h_g,D_h_g)
        
        
        O_a_b.addOutgoingCrosswalk(P_a1)
        O_b_a.addOutgoingCrosswalk(P_b2)
        O_c_d.addOutgoingCrosswalk(P_c1)
        O_d_c.addOutgoingCrosswalk(P_d2)
        O_e_f.addOutgoingCrosswalk(P_e1)
        O_f_e.addOutgoingCrosswalk(P_f2)
        O_g_h.addOutgoingCrosswalk(P_g1)
        O_h_g.addOutgoingCrosswalk(P_h2)
        
        
        
        D_a_b.addIncomingCrosswalk(P_b1)
        D_b_a.addIncomingCrosswalk(P_a2)
        D_c_d.addIncomingCrosswalk(P_d1)
        D_d_c.addIncomingCrosswalk(P_c2)
        D_e_f.addIncomingCrosswalk(P_f1)
        D_f_e.addIncomingCrosswalk(P_e2)
        D_g_h.addIncomingCrosswalk(P_h1)
        D_h_g.addIncomingCrosswalk(P_g2)
    
        I_a_b.addIncomingCrosswalk(P_a1)
        I_a_b.addOutgoingCrosswalk(P_b1)
        I_b_a.addIncomingCrosswalk(P_b2)
        I_b_a.addOutgoingCrosswalk(P_a2)
        I_c_d.addIncomingCrosswalk(P_c1)
        I_c_d.addOutgoingCrosswalk(P_d1)
        I_d_c.addIncomingCrosswalk(P_d2)
        I_d_c.addOutgoingCrosswalk(P_c2)
        I_e_f.addIncomingCrosswalk(P_e1)
        I_e_f.addOutgoingCrosswalk(P_f1)
        I_f_e.addIncomingCrosswalk(P_f2)
        I_f_e.addOutgoingCrosswalk(P_e2)
        I_g_h.addIncomingCrosswalk(P_g1)
        I_g_h.addOutgoingCrosswalk(P_h1)
        I_h_g.addIncomingCrosswalk(P_h2)
        I_h_g.addOutgoingCrosswalk(P_g2)
        
        Aproach_a_b=sim.PedestrianApproach(O_a_b)
        Aproach_b_a=sim.PedestrianApproach(O_b_a)
        Aproach_c_d=sim.PedestrianApproach(O_c_d)
        Aproach_d_c=sim.PedestrianApproach(O_d_c)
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
        
        cycle_time=1
        for t in np.arange(0,2*sim_duration,time_step):
   
            if int(t)==t:
                t=int(t)


            green_vector, cycle_time =signal_Plan.runLogic(cycle_time,t)
            
            
            
            
            # if current_phase=='P_H':
            #     xvv=10
            
            #     phases_list.append(current_phase)
            # else:
            #     phases_list.append('ok')
            
            
            if cycle_time==1:
                
                num_cycles+=1
            #     print(num_cycles)
            
            signal_indications[:,t]=green_vector
            
            # if sum(green_vector)==0:
            #   print(np.size(signal_Plan.active_interstage,1))   
            
            # cccc=inter_green_time_matrix.dot(green_vector)
            # for ind in range(len(green_vector)):
            #     cccc[ind]=cccc[ind]*green_vector[ind]
            # if sum(cccc)>0:
            #     print('Noooo')

            signal_Plan.BrtLane_list[0].updateSignalIndication(green_vector[6])
            signal_Plan.BrtLane_list[1].updateSignalIndication(green_vector[7])
            # signal_Plan.BrtLane_list[0].updateSignalIndication(0)
            # signal_Plan.BrtLane_list[1].updateSignalIndication(0)
            
                
            # update traffic light states for vehicles
            s1_a.updateSignalIndication(green_vector[1])
            s1_b.updateSignalIndication(green_vector[1])
            s2_a.updateSignalIndication(green_vector[0])
            s2_b.updateSignalIndication(green_vector[0])
            
            s22_a.updateSignalIndication(green_vector[3])
            
            
            
            s22_b.updateSignalIndication(green_vector[3])
            s22_c.updateSignalIndication(green_vector[3])
            

            
            s23_a.updateSignalIndication(green_vector[4])
            s23_b.updateSignalIndication(green_vector[4])
            
            s41.updateSignalIndication(green_vector[2])
            s42.updateSignalIndication(green_vector[2])
            s43.updateSignalIndication(green_vector[2])
            
            s51.updateSignalIndication(green_vector[5])
            s52.updateSignalIndication(green_vector[5])
            s53.updateSignalIndication(green_vector[5])
           
            P_a1.updateSignalIndication(green_vector[8])
            P_b1.updateSignalIndication(green_vector[9])
            P_c1.updateSignalIndication(green_vector[10])
            P_d1.updateSignalIndication(green_vector[11])
            P_e1.updateSignalIndication(green_vector[12])
            P_f1.updateSignalIndication(green_vector[13])
            P_g1.updateSignalIndication(green_vector[14])
            P_h1.updateSignalIndication(green_vector[15])
            
            P_a2.updateSignalIndication(green_vector[8])
            P_b2.updateSignalIndication(green_vector[9])
            P_c2.updateSignalIndication(green_vector[10])
            P_d2.updateSignalIndication(green_vector[11])
            P_e2.updateSignalIndication(green_vector[12])
            P_f2.updateSignalIndication(green_vector[13])
            P_g2.updateSignalIndication(green_vector[14])
            P_h2.updateSignalIndication(green_vector[15])

            # if signal_Plan.BrtLane_list[0].min_duration_to_stl!=999:
            #     print(signal_Plan.BrtLane_list[0].min_duration_to_stl)
                
            signal_Plan.BrtLane_list[0].runBrtLane(t,cycle_time)
            
            
            signal_Plan.BrtLane_list[1].runBrtLane(t,cycle_time)
                
            if cycle_time==0:
                print('No')
            
            
            # move vehicles
            W_b.runApproach(t,W_b.orgin_node)
            E_b.runApproach(t,E_b.orgin_node)
            N_b.runApproach(t,N_b.orgin_node)
            S_b.runApproach(t,S_b.orgin_node)
            
            # move pedestrians
            
            Aproach_a_b.runApproach(t,Aproach_a_b.orgin_node)
            Aproach_b_a.runApproach(t,Aproach_b_a.orgin_node)
            Aproach_c_d.runApproach(t,Aproach_c_d.orgin_node)
            Aproach_d_c.runApproach(t,Aproach_d_c.orgin_node)
            Aproach_e_f.runApproach(t,Aproach_e_f.orgin_node)
            Aproach_f_e.runApproach(t,Aproach_f_e.orgin_node)
            Aproach_g_h.runApproach(t,Aproach_g_h.orgin_node)
            Aproach_h_g.runApproach(t,Aproach_h_g.orgin_node)



            # update demand detectors
            if green_vector[0]==0:
                sim.updateDemandDetectorState(t,signal_Plan.demand_detectors_list[0],l7,l4) #D1
            if green_vector[1]==0:
                sim.updateDemandDetectorState(t,signal_Plan.demand_detectors_list[1],l10,l11) #D2
            if green_vector[2]==0:
                sim.updateDemandDetectorState(t,signal_Plan.demand_detectors_list[2],l43,l44,l45) #D3
            if green_vector[3]==0:
                sim.updateDemandDetectorState(t,signal_Plan.demand_detectors_list[3],l30,l26,l27) #D4
            if green_vector[4]==0:
                sim.updateDemandDetectorState(t,signal_Plan.demand_detectors_list[4],l31,l32) #D5
            if green_vector[5]==0:
                sim.updateDemandDetectorState(t,signal_Plan.demand_detectors_list[5],l51,l52,l53) #D6
            
            # update Pushbutton 
            sim.updatePushbuttonState(t,signal_Plan.pushbutton_start_list[0],P_a1)
            sim.updatePushbuttonState(t,signal_Plan.pushbutton_start_list[2],P_c1)
            sim.updatePushbuttonState(t,signal_Plan.pushbutton_start_list[4],P_e1)
            sim.updatePushbuttonState(t,signal_Plan.pushbutton_start_list[6],P_g1)
            
            sim.updatePushbuttonState(t,signal_Plan.pushbutton_end_list[0],P_a2)
            sim.updatePushbuttonState(t,signal_Plan.pushbutton_end_list[2],P_c2)
            sim.updatePushbuttonState(t,signal_Plan.pushbutton_end_list[4],P_e2)
            sim.updatePushbuttonState(t,signal_Plan.pushbutton_end_list[6],P_g2)

            sim.updatePushbuttonState(t,signal_Plan.pushbutton_start_list[1],P_b2)
            sim.updatePushbuttonState(t,signal_Plan.pushbutton_start_list[3],P_d2)
            sim.updatePushbuttonState(t,signal_Plan.pushbutton_start_list[5],P_f2)
            sim.updatePushbuttonState(t,signal_Plan.pushbutton_start_list[7],P_h2)
            
            sim.updatePushbuttonState(t,signal_Plan.pushbutton_end_list[1],P_b1)
            sim.updatePushbuttonState(t,signal_Plan.pushbutton_end_list[3],P_d1)
            sim.updatePushbuttonState(t,signal_Plan.pushbutton_end_list[5],P_f1)
            sim.updatePushbuttonState(t,signal_Plan.pushbutton_end_list[7],P_h1)
            # ###########################################################################################
            # if t==0:
            #     num_dicharge_vehicle_movement_1=0
            #     num_dicharge_vehicle_movement_2=0
            #     num_dicharge_vehicle_movement_3=0
            #     num_dicharge_vehicle_movement_4=0
            #     num_dicharge_vehicle_movement_5=0
            #     num_dicharge_vehicle_movement_6=0
                
            #     delay_previous_m1=0
            #     delay_previous_m2=0
            #     delay_previous_m3=0
            #     delay_previous_m4=0
            #     delay_previous_m5=0
            #     delay_previous_m6=0
            
            
            # if t%300==0 and t>0 and t<=3600 :

            # #     delay_mov_1=(sim.totalVehcleDelay(s2_a,s2_b)-delay_previous_m1)/(sim.totalExitingVeh(s2_a,s2_b)-num_dicharge_vehicle_movement_1)
            # #     delay_mov_2=(sim.totalVehcleDelay(s1_a,s1_b)-delay_previous_m2)/(sim.totalExitingVeh(s1_a,s1_b)-num_dicharge_vehicle_movement_2)
            # #     delay_mov_3=(sim.totalVehcleDelay(s41,s42,s43)-delay_previous_m3)/(sim.totalExitingVeh(s41,s42,s43)-num_dicharge_vehicle_movement_3)
            # #     delay_mov_4=(sim.totalVehcleDelay(s22_a,s22_b,s22_c)-delay_previous_m4)/(sim.totalExitingVeh(s22_a,s22_b,s22_c)-num_dicharge_vehicle_movement_4)
            # #     delay_mov_5=(sim.totalVehcleDelay(s23_a,s23_b)-delay_previous_m5)/(sim.totalExitingVeh(s23_a,s23_b)-num_dicharge_vehicle_movement_5)
            # #     delay_mov_6=(sim.totalVehcleDelay(s51,s52,s53)-delay_previous_m6)/(sim.totalExitingVeh(s51,s52,s53)-num_dicharge_vehicle_movement_6)
            # #     delay_mov_7=0
            # #     delay_mov_8=0
                
                
            # #     delay_per_mov[i][0+interval*8]=delay_mov_1
            # #     delay_per_mov[i][1+interval*8]=delay_mov_2
            # #     delay_per_mov[i][2+interval*8]=delay_mov_3
            # #     delay_per_mov[i][3+interval*8]=delay_mov_4
            # #     delay_per_mov[i][4+interval*8]=delay_mov_5
            # #     delay_per_mov[i][5+interval*8]=delay_mov_6
            # #     delay_per_mov[i][6+interval*8]=delay_mov_7
            # #     delay_per_mov[i][7+interval*8]=delay_mov_8
                
                
            # #     delay_previous_m1=sim.totalVehcleDelay(s2_a,s2_b)
            # #     num_dicharge_vehicle_movement_1=sim.totalExitingVeh(s2_a,s2_b)
                
                
            # #     delay_previous_m2=sim.totalVehcleDelay(s1_a,s1_b)
            # #     num_dicharge_vehicle_movement_2=sim.totalExitingVeh(s1_a,s1_b)
                
                
                
            # #     delay_previous_m3=sim.totalVehcleDelay(s41,s42,s43)
            # #     num_dicharge_vehicle_movement_3=sim.totalExitingVeh(s41,s42,s43)
                
                
            # #     delay_previous_m4=sim.totalVehcleDelay(s22_a,s22_b,s22_c)
            # #     num_dicharge_vehicle_movement_4=sim.totalExitingVeh(s22_a,s22_b,s22_c)
                
                
            
            # #     delay_previous_m5=sim.totalVehcleDelay(s23_a,s23_b)
            # #     num_dicharge_vehicle_movement_5=sim.totalExitingVeh(s23_a,s23_b)
                
                
                
            # #     delay_previous_m6=sim.totalVehcleDelay(s51,s52,s53)
            # #     num_dicharge_vehicle_movement_6=sim.totalExitingVeh(s51,s52,s53)
                
                
            # # # #     ##### flow
                

            #     flow_mov_1=sim.totalExitingVeh(s2_a,s2_b)
            #     flow_mov_2=sim.totalExitingVeh(s1_a,s1_b)
            #     flow_mov_3=sim.totalExitingVeh(s41,s42,s43)
            #     flow_mov_4=sim.totalExitingVeh(s22_a,s22_b,s22_c)
            #     flow_mov_5=sim.totalExitingVeh(s23_a,s23_b)
            #     flow_mov_6=sim.totalExitingVeh(s51,s52,s53)
                
            #     delay_per_mov[i][0+interval*6]=flow_mov_1
            #     delay_per_mov[i][1+interval*6]=flow_mov_2
            #     delay_per_mov[i][2+interval*6]=flow_mov_3
            #     delay_per_mov[i][3+interval*6]=flow_mov_4
            #     delay_per_mov[i][4+interval*6]=flow_mov_5
            #     delay_per_mov[i][5+interval*6]=flow_mov_6
 
            #     s2_a.num_dischaeged_veh_in_time=0
            #     #s2_a.total_delay=0
            #     s2_b.num_dischaeged_veh_in_time=0
            #     #s2_b.total_delay=0
                
            #     s1_a.num_dischaeged_veh_in_time=0
            #     #s1_a.total_delay=0
            #     s1_b.num_dischaeged_veh_in_time=0
            #     #s1_b.total_delay=0
                
            #     s41.num_dischaeged_veh_in_time=0
            #     #s41.total_delay=0
            #     s42.num_dischaeged_veh_in_time=0
            #     #s42.total_delay=0
            #     s43.num_dischaeged_veh_in_time=0
            #     #s43.total_delay=0
                
            #     s22_a.num_dischaeged_veh_in_time=0
            #     #s22_a.total_delay=0
            #     s22_b.num_dischaeged_veh_in_time=0
            #     #s22_b.total_delay=0
            #     s22_c.num_dischaeged_veh_in_time=0
            #     #s22_c.total_delay=0
                
            #     s23_a.num_dischaeged_veh_in_time=0
            #     #s23_a.total_delay=0
            #     s23_b.num_dischaeged_veh_in_time=0
            #     #s23_b.total_delay=0
                
            #     s51.num_dischaeged_veh_in_time=0
            #     #s51.total_delay=0
            #     s52.num_dischaeged_veh_in_time=0
            #     #s52.total_delay=0
            #     s53.num_dischaeged_veh_in_time=0
            #     #s53.total_delay=0

            #     interval+=1

            
            ###########################################################################################
            
            
            for extension_detector in signal_Plan.extension_detectors_list:
                if extension_detector !=None:
                    extension_detector.extension_time=np.max([0,extension_detector.extension_time-time_step])
                    if extension_detector.extension_time>0:
                        extension_detector.active=True
                        #print("yeah")
                    else:
                        extension_detector.active=False
                
            # update extension detectors
            if green_vector[0]==1:                
                sim.updateExtensionDetectorState(signal_Plan.extension_detectors_list[0],l7,l4) #E1
            if green_vector[1]==1:
                sim.updateExtensionDetectorState(signal_Plan.extension_detectors_list[1],l10,l11) #E2
            if green_vector[2]==1:
                sim.updateExtensionDetectorState(signal_Plan.extension_detectors_list[2],l43,l44,l45) #E3
            if green_vector[3]==1:
                sim.updateExtensionDetectorState(signal_Plan.extension_detectors_list[3],l30,l26,l27) #E4
            if green_vector[4]==1:
                sim.updateExtensionDetectorState(signal_Plan.extension_detectors_list[4],l31,l32) #E5
            if green_vector[5]==1:
                sim.updateExtensionDetectorState(signal_Plan.extension_detectors_list[5],l51,l52,l53) #E6
                
                
            
            if s1_a.num_dischaeged_veh_in_time+s1_b.num_dischaeged_veh_in_time == o1_L and f1==False:
                stop_simulation+=1
                f1=True
            
            if s2_a.num_dischaeged_veh_in_time+s2_b.num_dischaeged_veh_in_time==o1_T and f2==False:
                stop_simulation+=1
                f2=True
                
            if s3.num_dischaeged_veh_in_time==o1_R and f3==False:
                stop_simulation+=1
                f3=True
            
            if s21.num_dischaeged_veh_in_time==o2_R and f4==False:
                stop_simulation+=1
                f4=True
                
            if s22_a.num_dischaeged_veh_in_time+s22_b.num_dischaeged_veh_in_time+s22_c.num_dischaeged_veh_in_time==o2_T and f5==False:
                stop_simulation+=1
                f5=True
            
            if s23_a.num_dischaeged_veh_in_time+s23_b.num_dischaeged_veh_in_time==o2_L and f6==False:
                stop_simulation+=1
                f6=True
                
            if s44.num_dischaeged_veh_in_time==o3_R and f7==False:
                stop_simulation+=1
                f7=True
                
            if s41.num_dischaeged_veh_in_time+s42.num_dischaeged_veh_in_time+s43.num_dischaeged_veh_in_time==o3_T+o3_L and f8==False:
                stop_simulation+=1
                f8=True
                
            if s54.num_dischaeged_veh_in_time==o4_R and f9==False:
                stop_simulation+=1
                f9=True
                
            if s53.num_dischaeged_veh_in_time+s52.num_dischaeged_veh_in_time+s51.num_dischaeged_veh_in_time==o4_T+o4_L and f10==False:
                stop_simulation+=1
                f10=True
           
            
            # if s1_a.num_dischaeged_veh+s1_b.num_dischaeged_veh >= o1_L and f1==False:
            #     stop_simulation+=1
            #     f1=True

            # if s2_a.num_dischaeged_veh+s2_b.num_dischaeged_veh>=o1_T and f2==False:
            #     stop_simulation+=1
            #     f2=True

            # if s3.num_dischaeged_veh>=o1_R and f3==False:
            #     stop_simulation+=1
            #     f3=True

            # if s21.num_dischaeged_veh>=o2_R and f4==False:
            #     stop_simulation+=1
            #     f4=True

            # if s22_a.num_dischaeged_veh+s22_b.num_dischaeged_veh+s22_c.num_dischaeged_veh>=o2_T and f5==False:
            #     stop_simulation+=1
            #     f5=True

            # if s23_a.num_dischaeged_veh+s23_b.num_dischaeged_veh>=o2_L and f6==False:
            #     stop_simulation+=1
            #     f6=True

            # if s44.num_dischaeged_veh>=o3_R and f7==False:
            #     stop_simulation+=1
            #     f7=True

            # if s41.num_dischaeged_veh+s42.num_dischaeged_veh+s43.num_dischaeged_veh>=o3_T+o3_L and f8==False:
            #     stop_simulation+=1
            #     f8=True

            # if s54.num_dischaeged_veh>=o4_R and f9==False:
            #     stop_simulation+=1
            #     f9=True

            # if s53.num_dischaeged_veh+s52.num_dischaeged_veh+s51.num_dischaeged_veh>=o4_T+o4_L and f10==False:
            #     stop_simulation+=1
            #     f10=True

            
            if t>45000:
                print('999 no')
                return 999
                
            if stop_simulation==10 or t>45000:
                #print(t)
                #delay_per_stl[i]=np.array([s1.total_delay,s2_a.total_delay,s2_b.total_delay,s3.total_delay,s11.total_delay,s12_a.total_delay,s12_b.total_delay,s13.total_delay,s31_a.total_delay,s31_b.total_delay,s32.total_delay,s21_a.total_delay,s21_b.total_delay,s22.total_delay])   
                if t>45000:
                    print('999 no')
                    return 999 
                
                break

            #print(cycle_time)
            cycle_time+=1
            if signal_Plan.active_Node.id==signal_Plan.logic.id and signal_Plan.active_Node.data.time_duration==0:
                cycle_time=1
                #print('time_duration')
            
 

          
        if t>45000:
            print('999 no')
            return 999
            #break
        total_veh_delay=sim.totalVehcleDelay(s1_a,s1_b,s2_a,s2_b,s3,s21,s22_a,s22_b,s22_c,s23_a,s23_b,s41,s42,s43,s44,s51,s52,s53,s54)
        #total_veh_delay=sim.totalVehcleDelay(s1_a,s1_b,s2_a,s2_b,s22_a,s22_b,s22_c,s23_a,s23_b,s41,s42,s43,s51,s52,s53)
        delay_right_turn_movements[i,:]=[sim.totalVehcleDelay(s21)/sim.totalExitingVeh(s21),sim.totalVehcleDelay(s3)/sim.totalExitingVeh(s3),sim.totalVehcleDelay(s54)/sim.totalExitingVeh(s54),sim.totalVehcleDelay(s44)/sim.totalExitingVeh(s44)]
        #print([s1_a.total_delay,s1_b.total_delay,s2_a.total_delay,s2_b.total_delay,s3.total_delay,s21.total_delay,s22_a.total_delay,s22_b.total_delay,s22_c.total_delay,s23_a.total_delay,s23_b.total_delay,s41.total_delay,s42.total_delay,s43.total_delay,s44.total_delay,s51.total_delay,s52.total_delay,s53.total_delay,s54.total_delay])

        total_exiting_veh_num=sim.totalExitingVeh(s1_a,s1_b,s2_a,s2_b,s3,s21,s22_a,s22_b,s22_c,s23_a,s23_b,s41,s42,s43,s44,s51,s52,s53,s54)
        #total_exiting_veh_num=sim.totalExitingVeh(s1_a,s1_b,s2_a,s2_b,s22_a,s22_b,s22_c,s23_a,s23_b,s41,s42,s43,s51,s52,s53)
        delay_per_movements_total[i,:]=[sim.totalVehcleDelay(s2_a,s2_b)/sim.totalExitingVeh(s2_a,s2_b),sim.totalVehcleDelay(s1_a,s1_b)/sim.totalExitingVeh(s1_a,s1_b),sim.totalVehcleDelay(s41,s42,s43)/sim.totalExitingVeh(s41,s42,s43),sim.totalVehcleDelay(s22_a,s22_b,s22_c)/sim.totalExitingVeh(s22_a,s22_b,s22_c),sim.totalVehcleDelay(s23_a,s23_b)/sim.totalExitingVeh(s23_a,s23_b),sim.totalVehcleDelay(s51,s52,s53)/sim.totalExitingVeh(s51,s52,s53)]
        travel_time_per_movements_total[i,:]=[sim.totalVehcleTravelTime(s2_a,s2_b)/sim.totalExitingVeh(s2_a,s2_b),sim.totalVehcleTravelTime(s1_a,s1_b)/sim.totalExitingVeh(s1_a,s1_b),sim.totalVehcleTravelTime(s41,s42,s43)/sim.totalExitingVeh(s41,s42,s43),sim.totalVehcleTravelTime(s22_a,s22_b,s22_c)/sim.totalExitingVeh(s22_a,s22_b,s22_c),sim.totalVehcleTravelTime(s23_a,s23_b)/sim.totalExitingVeh(s23_a,s23_b),sim.totalVehcleTravelTime(s51,s52,s53)/sim.totalExitingVeh(s51,s52,s53)]





        #print([sim.totalExitingVeh(s52),sim.totalExitingVeh(s53),sim.totalExitingVeh(s54)])
        total_ped_delay=sim.totalPedDelay(P_a1,P_b1,P_c1,P_d1,P_e1,P_f1,P_g1,P_h1,P_a2,P_b2,P_c2,P_d2,P_e2,P_f2,P_g2,P_h2)
        total_ped_number=sim.totalPedNumber([O_a_b,O_b_a,O_c_d,O_d_c,O_e_f,O_f_e,O_g_h,O_h_g],int(t))
        total_BRT_delay=signal_Plan.BrtLane_list[0].total_BRT_delay+signal_Plan.BrtLane_list[1].total_BRT_delay
        total_BRT_number=signal_Plan.BrtLane_list[0].num_dischaeged_BRTs_in_time+signal_Plan.BrtLane_list[1].num_dischaeged_BRTs_in_time
        total_delay_time=(total_veh_delay*1.2+total_ped_delay+50*total_BRT_delay)
        total_person_number=(total_exiting_veh_num*1.2+total_ped_number+50*total_BRT_number)
        avg_delay_replications[i]=total_delay_time/total_person_number
        #print(avg_delay_replications[i])
        
        
        num_stopped_BRTs[i,:]=[BrtLane1.num_stopped_BRTs,BrtLane2.num_stopped_BRTs]
        
        
        #print(sim.totalVehcleDelay(s44))
        #print(sim.totalExitingVeh(s44))
        
        
        #avg_delay_replications[i]=total_veh_delay/total_exiting_veh_num
        #avg_travel_time[i]=total_veh_delay/total_exiting_veh_num
        # if avg_delay_replications[i]>55:
        #     x=1
        if i==0:
            stl_delay=[[s1_a.total_delay,s1_b.total_delay,s2_a.total_delay,s2_b.total_delay,s3.total_delay,s21.total_delay,s22_a.total_delay,s22_b.total_delay,s22_c.total_delay,s23_a.total_delay,s23_b.total_delay,s41.total_delay,s42.total_delay,s43.total_delay,s44.total_delay,s51.total_delay,s52.total_delay,s53.total_delay,s54.total_delay]]
        else:
            stl_delay.append([s1_a.total_delay,s1_b.total_delay,s2_a.total_delay,s2_b.total_delay,s3.total_delay,s21.total_delay,s22_a.total_delay,s22_b.total_delay,s22_c.total_delay,s23_a.total_delay,s23_b.total_delay,s41.total_delay,s42.total_delay,s43.total_delay,s44.total_delay,s51.total_delay,s52.total_delay,s53.total_delay,s54.total_delay])
        #print(t)
        # print(avg_delay_replications[i])
        # if t>4800:
        #     avg_delay_replications[i]=999
        a1=total_veh_delay/total_exiting_veh_num
        a2=total_ped_delay/total_ped_number
        a3=total_BRT_delay/(total_BRT_number)
        abc[i,:]=np.array([a1,a2,a3])
        cum_green_time[:,i]=np.sum(signal_indications[:,:3600],1)
        move4[i,:]=np.array([s22_a.num_dischaeged_veh_in_time,s22_b.num_dischaeged_veh_in_time,s22_c.num_dischaeged_veh_in_time])
        avg_cycle_time[i]=t/num_cycles

        
        # seed_delay[i][1]=avg_delay_replications[i]
        # sum_signal_indication[i,:]=np.sum(signal_indications,1)    
        #print (avg_delay)
    #print (avg_delay)
    #abc=abc.transpose()
    # print(sum_signal_indication)
    #print(avg_delay_replications)
    #print(s1_a.total_delay,s1_b.total_delay,s2_a.total_delay,s2_b.total_delay,s3.total_delay,s21.total_delay,s22_a.total_delay,s22_b.total_delay,s22_c.total_delay,s23_a.total_delay,s23_b.total_delay,s41.total_delay,s42.total_delay,s43.total_delay,s44.total_delay,s51.total_delay,s52.total_delay,s53.total_delay,s54.total_delay)
    #print(stl_delay)
    
    cum_green_time_new=np.transpose(cum_green_time)
    mean=np.mean(avg_delay_replications)
    std=np.std(avg_delay_replications)
    nn=(std*1.729)/(mean*0.01)
    #print(avg_delay_replications)
    print(nn)
    if nn<15:
        avg_delay=np.mean(avg_delay_replications)
        #print(avg_delay_replications)
    else:
        avg_delay=np.mean(avg_delay_replications)
    
    
    if add_num_stopped_BRT_to_object==True:
        avg_delay+=1*np.sum(num_stopped_BRTs)/replications
    
    
    delay_per_movements_total=np.mean(delay_per_movements_total,0)
    travel_time_per_movements_total=np.mean(travel_time_per_movements_total,0)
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
    #np.random.seed()
    #print(avg_delay)
    return avg_delay,avg_delay_replications,abc,delay_per_mov,cum_green_time_new,delay_right_turn_movements,delay_per_movements_total,travel_time_per_movements_total,num_stopped_BRTs



def evaluateIteration(signal_Plan_i, time_step, sim_duration,seedi,add_num_stopped_BRT_to_object):
    #tic=time.time()
#     # total_delay_time=0
#     # total_person_number=0
#     #delay_per_stl=[]
#     #avg_travel_time=[0]*20
    np.random.seed(seedi)
    gc.collect()
    num_cycles=0
    gc.collect()
    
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
    signal_Plan=signal_Plan_i#copy.deepcopy(signalPlan_i)
    signal_indications=np.zeros([signal_Plan.num_veh_movements+signal_Plan.num_ped_crosswalks,2*sim_duration])
    
    
     # north to south - movement 7
    #BrtLane1=sim.BrtLane(7,300,73,34,-1,sim_duration,time_step)
    BrtLane1=sim.BrtLane(7,300,34,-999,-1,sim_duration,time_step)
    
    # south to north - movement 8
    #BrtLane2=sim.BrtLane(8,300,75,22,-1,sim_duration,time_step)
    BrtLane2=sim.BrtLane(8,300,-999,-999,-1,sim_duration,time_step)
    
    signal_Plan.appendBrtApproach(BrtLane1)
    signal_Plan.appendBrtApproach(BrtLane2) 
    
    
    # south bound appoach
    #0%
    o1=sim.OrginVeh(0,200,578,1410,364,sim_duration)
    
    #+20% 
    # o1=sim.OrginVeh(0,200,277,592,121,sim_duration)
    
    #-20% 
    #o1=sim.OrginVeh(0,200,184,395,80,sim_duration)

    S_b=sim.Approach(o1)
    j1=sim.Junction(0,174)
    j2=sim.Junction(0,174)
    
    j3=sim.Junction(0,120)

    
    j5=sim.Junction(0,76)
    
    s1_a=sim.StopLine(0,0,sim_duration)
    s1_b=sim.StopLine(0,0,sim_duration)
    
    s2_a=sim.StopLine(0,0,sim_duration)
    s2_b=sim.StopLine(0,0,sim_duration)
   
    s3=sim.StopLine(0,0,sim_duration,1)
    
    l1=sim.Lane(o1,j1,50,150,True,True,False,time_step)
    l2=sim.Lane(o1,j2,50,150,False,True,True,time_step)
                                                                                                   
    l3=sim.Lane(j1,j3,50,150,True,True,False,time_step)
    l4=sim.Lane(j2,s2_b,50,150,False,True,False,time_step,1950)
    l5=sim.Lane(j2,s3,50,150,False,False,True,time_step)
    
    l6=sim.Lane(j3,j5,50,150,True,False,False,time_step)
    l7=sim.Lane(j3,s2_a,50,150,False,True,False,time_step,1950)
    
    #l8=sim.Lane(j4,s2_b,50,150,False,True,False,time_step)
    
    
    l10=sim.Lane(j5,s1_a,50,150,True,False,False,time_step,1725)
    l11=sim.Lane(j5,s1_b,50,150,True,False,False,time_step,1725)
    
    o1.addOutgoingLane(l1)
    o1.addOutgoingLane(l2)
    
    j1.addIncomingLane(l1)
    j2.addIncomingLane(l2)

    j1.addOutgoingLane(l3)
    
    j2.addOutgoingLane(l4)
    j2.addOutgoingLane(l5)
    
    j3.addIncomingLane(l3)
    #j4.addIncomingLane(l4)
    
    j3.addOutgoingLane(l6)
    j3.addOutgoingLane(l7)
    

    
    j5.addIncomingLane(l6)
    
    j5.addOutgoingLane(l10)
    j5.addOutgoingLane(l11)
    
    s1_a.addIncomingLane(l10)
    s1_b.addIncomingLane(l11)
    
    s2_a.addIncomingLane(l7)
    s2_b.addIncomingLane(l4)

    
    s3.addIncomingLane(l5)
    
    # North bound appoach
 
    #0%
    o2=sim.OrginVeh(0,200,229,576,94,sim_duration)
    
    #+20%
    # o2=sim.OrginVeh(0,200,258,1492,74,sim_duration)
    
    #+20%
    #o2=sim.OrginVeh(0,200,172,995,49,sim_duration)


    N_b=sim.Approach(o2)
    j21=sim.Junction(0,180)
    j22=sim.Junction(0,180)
    
    j23=sim.Junction(0,80)
    #j24=sim.Junction(0,58)
    
    j25=sim.Junction(0,80)
    
    j26=sim.Junction(0,31)
    
    s21=sim.StopLine(0,0,sim_duration,1)
    s22_a=sim.StopLine(0,0,sim_duration)
    s22_b=sim.StopLine(0,0,sim_duration)
    s22_c=sim.StopLine(0,0,sim_duration)
    s23_a=sim.StopLine(0,0,sim_duration)
    s23_b=sim.StopLine(0,0,sim_duration)
    
    l21=sim.Lane(o2,j21,50,150,False,True,True,time_step)
    l22=sim.Lane(o2,j22,50,150,True,True,False,time_step)
    
    l23=sim.Lane(j21,j26,50,150,False,True,True,time_step)
    
    l24=sim.Lane(j22,j23,50,150,False,True,False,time_step)
    l25=sim.Lane(j22,j25,50,150,True,True,False,time_step)
    
    l26=sim.Lane(j23,s22_b,50,150,False,True,False,time_step,2000)
    
    l27=sim.Lane(j25,s22_c,50,150,False,True,False,time_step,2000)
    #l28=sim.Lane(j24,j25,50,7,120,110,15,True,False,False,time_step)
    
    l29=sim.Lane(j26,s21,50,150,False,False,True,time_step)
    l30=sim.Lane(j26,s22_a,50,150,False,True,False,time_step,2000)
    
    l31=sim.Lane(j25,s23_a,50,150,True,False,False,time_step,1900)
    l32=sim.Lane(j25,s23_b,50,150,True,False,False,time_step,1900)
    

    
    o2.addOutgoingLane(l21)
    o2.addOutgoingLane(l22)
    
    j21.addIncomingLane(l21)
    j22.addIncomingLane(l22)

    j21.addOutgoingLane(l23)
    
    j22.addOutgoingLane(l24)
    j22.addOutgoingLane(l25)
    
    j23.addIncomingLane(l24)
    #j24.addIncomingLane(l25)
    
    j23.addOutgoingLane(l26)
    
    #j24.addOutgoingLane(l27)
    #j24.addOutgoingLane(l28)
    
    j25.addIncomingLane(l25)
    j25.addOutgoingLane(l31)
    j25.addOutgoingLane(l32)
    j25.addOutgoingLane(l27)
    
    
    j26.addIncomingLane(l23)
    j26.addOutgoingLane(l29)
    j26.addOutgoingLane(l30)
    

    
    s21.addIncomingLane(l29)
    
    s22_a.addIncomingLane(l30)
    s22_b.addIncomingLane(l26)
    s22_c.addIncomingLane(l27)
    
    s23_a.addIncomingLane(l31)
    s23_b.addIncomingLane(l32)
    
    # 'west' bound appoach
    # west
    #0%
    o3=sim.OrginVeh(90,0,77,188,246,sim_duration)
    
    #20%
    # o3=sim.OrginVeh(90,0,85,258,697,sim_duration)
    
    #-20%
    #o3=sim.OrginVeh(90,0,56,172,464,sim_duration)
    
    
    W_b=sim.Approach(o3)
    
    j41=sim.Junction(60,0)
    j42=sim.Junction(60,0)
    
    s41=sim.StopLine(0,0,sim_duration)
    s42=sim.StopLine(0,0,sim_duration)
    s43=sim.StopLine(0,0,sim_duration)
    s44=sim.StopLine(0,0,sim_duration,1)
    
    l41=sim.Lane(o3,j41,50,150,True,True,False,time_step)
    l42=sim.Lane(o3,j42,50,150,False,True,True,time_step)
    l43=sim.Lane(j41,s41,50,150,True,False,False,time_step,1720)
    l44=sim.Lane(j41,s42,50,150,True,True,False,time_step,1720)
    l45=sim.Lane(j42,s43,50,150,False,True,False,time_step,1720)
    l46=sim.Lane(j42,s44,50,150,False,False,True,time_step,1720)
   
    o3.addOutgoingLane(l41)
    o3.addOutgoingLane(l42)
    
    j41.addIncomingLane(l41)
    j42.addIncomingLane(l42)
    
    j41.addOutgoingLane(l43)
    j41.addOutgoingLane(l44)
    
    j42.addOutgoingLane(l45)
    j42.addOutgoingLane(l46)
    
    s41.addIncomingLane(l43)
    s42.addIncomingLane(l44)
    s43.addIncomingLane(l45)
    s44.addIncomingLane(l46)
    
    #0%
    o4=sim.OrginVeh(400,0,193,275,203,sim_duration)
    
    #+20%
    # o4=sim.OrginVeh(53,0,530,303,264,sim_duration)
    
    #-20%
    #o4=sim.OrginVeh(53,0,353,202,176,sim_duration)
    
    
    E_b=sim.Approach(o4)

    s51=sim.StopLine(0,0,sim_duration)
    s52=sim.StopLine(0,0,sim_duration)
    s53=sim.StopLine(0,0,sim_duration)
    s54=sim.StopLine(0,0,sim_duration,1)

    
    l51=sim.Lane(o4,s51,50,150,True,False,False,time_step,1930)
    l52=sim.Lane(o4,s52,50,150,True,True,False,time_step,1930)
    l53=sim.Lane(o4,s53,50,150,False,True,False,time_step,1930)
    l54=sim.Lane(o4,s54,50,150,False,False,True,time_step,2200)

    
    o4.addOutgoingLane(l51)
    o4.addOutgoingLane(l52)
    o4.addOutgoingLane(l53)
    o4.addOutgoingLane(l54)

    
    s51.addIncomingLane(l51)
    s52.addIncomingLane(l52)
    s53.addIncomingLane(l53)
    s54.addIncomingLane(l54)



    
    # define the crosswalks
    O_a_b=sim.OrginPed(0,0,25,sim_duration)
    O_b_a=sim.OrginPed(31.4,0,25,sim_duration)
    O_c_d=sim.OrginPed(31.4,0,25,sim_duration)
    O_d_c=sim.OrginPed(31.4,18.2,25,sim_duration)
    O_e_f=sim.OrginPed(31.9,18.95,25,sim_duration)
    O_f_e=sim.OrginPed(0,18.95,25,sim_duration)
    O_g_h=sim.OrginPed(0,18.95,25,sim_duration)
    O_h_g=sim.OrginPed(0,0,25,sim_duration)
    
    I_a_b=sim.Island(16,0,sim_duration)
    I_b_a=sim.Island(16,0,sim_duration)    
    I_c_d=sim.Island(31.4,10.6,sim_duration)
    I_d_c=sim.Island(31.4,10.6,sim_duration)
    I_e_f=sim.Island(12.4,18.95,sim_duration)
    I_f_e=sim.Island(12.4,18.95,sim_duration)
    I_g_h=sim.Island(0,8.55,sim_duration)
    I_h_g=sim.Island(0,8.55,sim_duration)
    
            
    D_a_b=sim.DestinationPed(31.4,0,sim_duration)
    D_b_a=sim.DestinationPed(0,0,sim_duration)    
    D_c_d=sim.DestinationPed(31.4,18.2,sim_duration)
    D_d_c=sim.DestinationPed(31.4,0,sim_duration)
    D_e_f=sim.DestinationPed(0,18.95,sim_duration)
    D_f_e=sim.DestinationPed(31.90,18.95,sim_duration)
    D_g_h=sim.DestinationPed(0,0,sim_duration)
    D_h_g=sim.DestinationPed(0,18.95,sim_duration)
    
    P_a1=sim.Crosswalk(O_a_b,I_a_b)
    P_b1=sim.Crosswalk(I_a_b,D_a_b)
    P_c1=sim.Crosswalk(O_c_d,I_c_d)
    P_d1=sim.Crosswalk(I_c_d,D_c_d)
    P_e1=sim.Crosswalk(O_e_f,I_e_f)
    P_f1=sim.Crosswalk(I_e_f,D_e_f)
    P_g1=sim.Crosswalk(I_g_h,D_g_h)
    P_h1=sim.Crosswalk(I_g_h,D_g_h)
    
    
    P_a2=sim.Crosswalk(O_b_a,I_b_a)
    P_b2=sim.Crosswalk(I_b_a,D_b_a)
    P_c2=sim.Crosswalk(O_d_c,I_d_c)
    P_d2=sim.Crosswalk(I_d_c,D_d_c)
    P_e2=sim.Crosswalk(O_f_e,I_f_e)
    P_f2=sim.Crosswalk(I_f_e,D_f_e)
    P_g2=sim.Crosswalk(I_h_g,D_h_g)
    P_h2=sim.Crosswalk(I_h_g,D_h_g)
    
    
    O_a_b.addOutgoingCrosswalk(P_a1)
    O_b_a.addOutgoingCrosswalk(P_b2)
    O_c_d.addOutgoingCrosswalk(P_c1)
    O_d_c.addOutgoingCrosswalk(P_d2)
    O_e_f.addOutgoingCrosswalk(P_e1)
    O_f_e.addOutgoingCrosswalk(P_f2)
    O_g_h.addOutgoingCrosswalk(P_g1)
    O_h_g.addOutgoingCrosswalk(P_h2)
    
    
    
    D_a_b.addIncomingCrosswalk(P_b1)
    D_b_a.addIncomingCrosswalk(P_a2)
    D_c_d.addIncomingCrosswalk(P_d1)
    D_d_c.addIncomingCrosswalk(P_c2)
    D_e_f.addIncomingCrosswalk(P_f1)
    D_f_e.addIncomingCrosswalk(P_e2)
    D_g_h.addIncomingCrosswalk(P_h1)
    D_h_g.addIncomingCrosswalk(P_g2)

    I_a_b.addIncomingCrosswalk(P_a1)
    I_a_b.addOutgoingCrosswalk(P_b1)
    I_b_a.addIncomingCrosswalk(P_b2)
    I_b_a.addOutgoingCrosswalk(P_a2)
    I_c_d.addIncomingCrosswalk(P_c1)
    I_c_d.addOutgoingCrosswalk(P_d1)
    I_d_c.addIncomingCrosswalk(P_d2)
    I_d_c.addOutgoingCrosswalk(P_c2)
    I_e_f.addIncomingCrosswalk(P_e1)
    I_e_f.addOutgoingCrosswalk(P_f1)
    I_f_e.addIncomingCrosswalk(P_f2)
    I_f_e.addOutgoingCrosswalk(P_e2)
    I_g_h.addIncomingCrosswalk(P_g1)
    I_g_h.addOutgoingCrosswalk(P_h1)
    I_h_g.addIncomingCrosswalk(P_h2)
    I_h_g.addOutgoingCrosswalk(P_g2)
    
    Aproach_a_b=sim.PedestrianApproach(O_a_b)
    Aproach_b_a=sim.PedestrianApproach(O_b_a)
    Aproach_c_d=sim.PedestrianApproach(O_c_d)
    Aproach_d_c=sim.PedestrianApproach(O_d_c)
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
    
    cycle_time=1
    for t in np.arange(0,2*sim_duration,time_step):
   
        if int(t)==t:
            t=int(t)


        green_vector, cycle_time =signal_Plan.runLogic(cycle_time,t)
        
        # if current_phase=='P_H':
        #     xvv=10
        
        #     phases_list.append(current_phase)
        # else:
        #     phases_list.append('ok')
        
        
        if cycle_time==1:
            num_cycles+=1
        #     print(num_cycles)
        
        signal_indications[:,t]=green_vector
        
        # if sum(green_vector)==0:
        #   print(np.size(signal_Plan.active_interstage,1))   
        
        # cccc=inter_green_time_matrix.dot(green_vector)
        # for ind in range(len(green_vector)):
        #     cccc[ind]=cccc[ind]*green_vector[ind]
        # if sum(cccc)>0:
        #     print('Noooo')

        signal_Plan.BrtLane_list[0].updateSignalIndication(green_vector[6])
        signal_Plan.BrtLane_list[1].updateSignalIndication(green_vector[7])
        # signal_Plan.BrtLane_list[0].updateSignalIndication(0)
        # signal_Plan.BrtLane_list[1].updateSignalIndication(0)
        
            
        # update traffic light states for vehicles
        s1_a.updateSignalIndication(green_vector[1])
        s1_b.updateSignalIndication(green_vector[1])
        s2_a.updateSignalIndication(green_vector[0])
        s2_b.updateSignalIndication(green_vector[0])
        
        s22_a.updateSignalIndication(green_vector[3])
        
        
        
        s22_b.updateSignalIndication(green_vector[3])
        s22_c.updateSignalIndication(green_vector[3])
        

        
        s23_a.updateSignalIndication(green_vector[4])
        s23_b.updateSignalIndication(green_vector[4])
        
        s41.updateSignalIndication(green_vector[2])
        s42.updateSignalIndication(green_vector[2])
        s43.updateSignalIndication(green_vector[2])
        
        s51.updateSignalIndication(green_vector[5])
        s52.updateSignalIndication(green_vector[5])
        s53.updateSignalIndication(green_vector[5])
       
        P_a1.updateSignalIndication(green_vector[8])
        P_b1.updateSignalIndication(green_vector[9])
        P_c1.updateSignalIndication(green_vector[10])
        P_d1.updateSignalIndication(green_vector[11])
        P_e1.updateSignalIndication(green_vector[12])
        P_f1.updateSignalIndication(green_vector[13])
        P_g1.updateSignalIndication(green_vector[14])
        P_h1.updateSignalIndication(green_vector[15])
        
        P_a2.updateSignalIndication(green_vector[8])
        P_b2.updateSignalIndication(green_vector[9])
        P_c2.updateSignalIndication(green_vector[10])
        P_d2.updateSignalIndication(green_vector[11])
        P_e2.updateSignalIndication(green_vector[12])
        P_f2.updateSignalIndication(green_vector[13])
        P_g2.updateSignalIndication(green_vector[14])
        P_h2.updateSignalIndication(green_vector[15])


        signal_Plan.BrtLane_list[0].runBrtLane(t,cycle_time)
        signal_Plan.BrtLane_list[1].runBrtLane(t,cycle_time)
        
        if cycle_time==0:
            print('No')
        
        
        
        # move vehicles
        W_b.runApproach(t,W_b.orgin_node)
        E_b.runApproach(t,E_b.orgin_node)
        N_b.runApproach(t,N_b.orgin_node)
        S_b.runApproach(t,S_b.orgin_node)
        
        # move pedestrians
        
        Aproach_a_b.runApproach(t,Aproach_a_b.orgin_node)
        Aproach_b_a.runApproach(t,Aproach_b_a.orgin_node)
        Aproach_c_d.runApproach(t,Aproach_c_d.orgin_node)
        Aproach_d_c.runApproach(t,Aproach_d_c.orgin_node)
        Aproach_e_f.runApproach(t,Aproach_e_f.orgin_node)
        Aproach_f_e.runApproach(t,Aproach_f_e.orgin_node)
        Aproach_g_h.runApproach(t,Aproach_g_h.orgin_node)
        Aproach_h_g.runApproach(t,Aproach_h_g.orgin_node)



        # update demand detectors
        if green_vector[0]==0:
            sim.updateDemandDetectorState(t,signal_Plan.demand_detectors_list[0],l7,l4) #D1
        if green_vector[1]==0:
            sim.updateDemandDetectorState(t,signal_Plan.demand_detectors_list[1],l10,l11) #D2
        if green_vector[2]==0:
            sim.updateDemandDetectorState(t,signal_Plan.demand_detectors_list[2],l43,l44,l45) #D3
        if green_vector[3]==0:
            sim.updateDemandDetectorState(t,signal_Plan.demand_detectors_list[3],l30,l26,l27) #D4
        if green_vector[4]==0:
            sim.updateDemandDetectorState(t,signal_Plan.demand_detectors_list[4],l31,l32) #D5
        if green_vector[5]==0:
            sim.updateDemandDetectorState(t,signal_Plan.demand_detectors_list[5],l51,l52,l53) #D6
        
        # update Pushbutton 
        sim.updatePushbuttonState(t,signal_Plan.pushbutton_start_list[0],P_a1)
        sim.updatePushbuttonState(t,signal_Plan.pushbutton_start_list[2],P_c1)
        sim.updatePushbuttonState(t,signal_Plan.pushbutton_start_list[4],P_e1)
        sim.updatePushbuttonState(t,signal_Plan.pushbutton_start_list[6],P_g1)
        
        sim.updatePushbuttonState(t,signal_Plan.pushbutton_end_list[0],P_a2)
        sim.updatePushbuttonState(t,signal_Plan.pushbutton_end_list[2],P_c2)
        sim.updatePushbuttonState(t,signal_Plan.pushbutton_end_list[4],P_e2)
        sim.updatePushbuttonState(t,signal_Plan.pushbutton_end_list[6],P_g2)

        sim.updatePushbuttonState(t,signal_Plan.pushbutton_start_list[1],P_b2)
        sim.updatePushbuttonState(t,signal_Plan.pushbutton_start_list[3],P_d2)
        sim.updatePushbuttonState(t,signal_Plan.pushbutton_start_list[5],P_f2)
        sim.updatePushbuttonState(t,signal_Plan.pushbutton_start_list[7],P_h2)
        
        sim.updatePushbuttonState(t,signal_Plan.pushbutton_end_list[1],P_b1)
        sim.updatePushbuttonState(t,signal_Plan.pushbutton_end_list[3],P_d1)
        sim.updatePushbuttonState(t,signal_Plan.pushbutton_end_list[5],P_f1)
        sim.updatePushbuttonState(t,signal_Plan.pushbutton_end_list[7],P_h1)
        ###########################################################################################
        # if t%300==0 and t>0 and t<=3600 :

        #     delay_mov_1=sim.totalVehcleDelay(s2_a,s2_b)/sim.totalExitingVeh(s2_a,s2_b)


        #     ## delat
        #     # delay_mov_2=sim.totalVehcleDelay(s1_a,s1_b)/sim.totalExitingVeh(s1_a,s1_b)
        #     # delay_mov_3=sim.totalVehcleDelay(s41,s42,s43)/sim.totalExitingVeh(s41,s42,s43)
        #     # delay_mov_4=sim.totalVehcleDelay(s22_a,s22_b,s22_c)/sim.totalExitingVeh(s22_a,s22_b,s22_c)
        #     # delay_mov_5=sim.totalVehcleDelay(s23_a,s23_b)/sim.totalExitingVeh(s23_a,s23_b)
        #     # delay_mov_6=sim.totalVehcleDelay(s51,s52,s53)/sim.totalExitingVeh(s51,s52,s53)
        #     # delay_mov_7=0
        #     # delay_mov_8=0
            
            
        #     # delay_per_mov[i][0+interval*8]=delay_mov_1
        #     # delay_per_mov[i][1+interval*8]=delay_mov_2
        #     # delay_per_mov[i][2+interval*8]=delay_mov_3
        #     # delay_per_mov[i][3+interval*8]=delay_mov_4
        #     # delay_per_mov[i][4+interval*8]=delay_mov_5
        #     # delay_per_mov[i][5+interval*8]=delay_mov_6
        #     # delay_per_mov[i][6+interval*8]=delay_mov_7
        #     # delay_per_mov[i][7+interval*8]=delay_mov_8
            
        #     # s2_a.num_dischaeged_veh_in_time=0
        #     # s2_a.total_delay=0
        #     # s2_b.num_dischaeged_veh_in_time=0
        #     # s2_b.total_delay=0
            
        #     # s1_a.num_dischaeged_veh_in_time=0
        #     # s1_a.total_delay=0
        #     # s1_b.num_dischaeged_veh_in_time=0
        #     # s1_b.total_delay=0
            
        #     # s41.num_dischaeged_veh_in_time=0
        #     # s41.total_delay=0
        #     # s42.num_dischaeged_veh_in_time=0
        #     # s42.total_delay=0
        #     # s43.num_dischaeged_veh_in_time=0
        #     # s43.total_delay=0
            
        #     # s22_a.num_dischaeged_veh_in_time=0
        #     # s22_a.total_delay=0
        #     # s22_b.num_dischaeged_veh_in_time=0
        #     # s22_b.total_delay=0
        #     # s22_c.num_dischaeged_veh_in_time=0
        #     # s22_c.total_delay=0
            
        #     # s23_a.num_dischaeged_veh_in_time=0
        #     # s23_a.total_delay=0
        #     # s23_b.num_dischaeged_veh_in_time=0
        #     # s23_b.total_delay=0
            
        #     # s51.num_dischaeged_veh_in_time=0
        #     # s51.total_delay=0
        #     # s52.num_dischaeged_veh_in_time=0
        #     # s52.total_delay=0
        #     # s53.num_dischaeged_veh_in_time=0
        #     # s53.total_delay=0
            
            
        #     ##### flow
            

        #     flow_mov_1=sim.totalExitingVeh(s2_a,s2_b)
        #     flow_mov_2=sim.totalExitingVeh(s1_a,s1_b)
        #     flow_mov_3=sim.totalExitingVeh(s41,s42,s43)
        #     flow_mov_4=sim.totalExitingVeh(s22_a,s22_b,s22_c)
        #     flow_mov_5=sim.totalExitingVeh(s23_a,s23_b)
        #     flow_mov_6=sim.totalExitingVeh(s51,s52,s53)
            
        #     delay_per_mov[i][0+interval*6]=flow_mov_1
        #     delay_per_mov[i][1+interval*6]=flow_mov_2
        #     delay_per_mov[i][2+interval*6]=flow_mov_3
        #     delay_per_mov[i][3+interval*6]=flow_mov_4
        #     delay_per_mov[i][4+interval*6]=flow_mov_5
        #     delay_per_mov[i][5+interval*6]=flow_mov_6

            
        #     s2_a.num_dischaeged_veh_in_time=0
        #     #s2_a.total_delay=0
        #     s2_b.num_dischaeged_veh_in_time=0
        #     #s2_b.total_delay=0
            
        #     s1_a.num_dischaeged_veh_in_time=0
        #     #s1_a.total_delay=0
        #     s1_b.num_dischaeged_veh_in_time=0
        #     #s1_b.total_delay=0
            
        #     s41.num_dischaeged_veh_in_time=0
        #     #s41.total_delay=0
        #     s42.num_dischaeged_veh_in_time=0
        #     #s42.total_delay=0
        #     s43.num_dischaeged_veh_in_time=0
        #     #s43.total_delay=0
            
        #     s22_a.num_dischaeged_veh_in_time=0
        #     #s22_a.total_delay=0
        #     s22_b.num_dischaeged_veh_in_time=0
        #     #s22_b.total_delay=0
        #     s22_c.num_dischaeged_veh_in_time=0
        #     #s22_c.total_delay=0
            
        #     s23_a.num_dischaeged_veh_in_time=0
        #     #s23_a.total_delay=0
        #     s23_b.num_dischaeged_veh_in_time=0
        #     #s23_b.total_delay=0
            
        #     s51.num_dischaeged_veh_in_time=0
        #     #s51.total_delay=0
        #     s52.num_dischaeged_veh_in_time=0
        #     #s52.total_delay=0
        #     s53.num_dischaeged_veh_in_time=0
        #     #s53.total_delay=0
            
            



        #     interval+=1

        
        ###########################################################################################
        
        
        for extension_detector in signal_Plan.extension_detectors_list:
            if extension_detector !=None:
                extension_detector.extension_time=np.max([0,extension_detector.extension_time-time_step])
                if extension_detector.extension_time>0:
                    extension_detector.active=True
                    #print("yeah")
                else:
                    extension_detector.active=False
            
        # update extension detectors
        if green_vector[0]==1:                
            sim.updateExtensionDetectorState(signal_Plan.extension_detectors_list[0],l7,l4) #E1
        if green_vector[1]==1:
            sim.updateExtensionDetectorState(signal_Plan.extension_detectors_list[1],l10,l11) #E2
        if green_vector[2]==1:
            sim.updateExtensionDetectorState(signal_Plan.extension_detectors_list[2],l43,l44,l45) #E3
        if green_vector[3]==1:
            sim.updateExtensionDetectorState(signal_Plan.extension_detectors_list[3],l30,l26,l27) #E4
        if green_vector[4]==1:
            sim.updateExtensionDetectorState(signal_Plan.extension_detectors_list[4],l31,l32) #E5
        if green_vector[5]==1:
            sim.updateExtensionDetectorState(signal_Plan.extension_detectors_list[5],l51,l52,l53) #E6
                
                
        

        
        if s1_a.num_dischaeged_veh_in_time+s1_b.num_dischaeged_veh_in_time == o1_L and f1==False:
            stop_simulation+=1
            f1=True
        
        if s2_a.num_dischaeged_veh_in_time+s2_b.num_dischaeged_veh_in_time==o1_T and f2==False:
            stop_simulation+=1
            f2=True
            
        if s3.num_dischaeged_veh_in_time==o1_R and f3==False:
            stop_simulation+=1
            f3=True
        
        if s21.num_dischaeged_veh_in_time==o2_R and f4==False:
            stop_simulation+=1
            f4=True
            
        if s22_a.num_dischaeged_veh_in_time+s22_b.num_dischaeged_veh_in_time+s22_c.num_dischaeged_veh_in_time==o2_T and f5==False:
            stop_simulation+=1
            f5=True
        
        if s23_a.num_dischaeged_veh_in_time+s23_b.num_dischaeged_veh_in_time==o2_L and f6==False:
            stop_simulation+=1
            f6=True
            
        if s44.num_dischaeged_veh_in_time==o3_R and f7==False:
            stop_simulation+=1
            f7=True
            
        if s41.num_dischaeged_veh_in_time+s42.num_dischaeged_veh_in_time+s43.num_dischaeged_veh_in_time==o3_T+o3_L and f8==False:
            stop_simulation+=1
            f8=True
            
        if s54.num_dischaeged_veh_in_time==o4_R and f9==False:
            stop_simulation+=1
            f9=True
            
        if s53.num_dischaeged_veh_in_time+s52.num_dischaeged_veh_in_time+s51.num_dischaeged_veh_in_time==o4_T+o4_L and f10==False:
            stop_simulation+=1
            f10=True
            
        if stop_simulation==10 or t>4500:
            #delay_per_stl[i]=np.array([s1.total_delay,s2_a.total_delay,s2_b.total_delay,s3.total_delay,s11.total_delay,s12_a.total_delay,s12_b.total_delay,s13.total_delay,s31_a.total_delay,s31_b.total_delay,s32.total_delay,s21_a.total_delay,s21_b.total_delay,s22.total_delay])   
            if t>4500:
                return 999
            break
        # if l3.is_full:# or l15.is_full:
        #     print(i)
        #     #print("no way")
        # toc=time.time()
        # if toc-tic>1000:
        #     return 999
        
        cycle_time+=1
        if signal_Plan.active_Node.id==signal_Plan.logic.id and signal_Plan.active_Node.data.time_duration==0:
            cycle_time=1
        
 
        
        
    if t>4500:
        return 999
    
    total_veh_delay=sim.totalVehcleDelay(s1_a,s1_b,s2_a,s2_b,s3,s21,s22_a,s22_b,s22_c,s23_a,s23_b,s41,s42,s43,s44,s51,s52,s53,s54)
    total_exiting_veh_num=sim.totalExitingVeh(s1_a,s1_b,s2_a,s2_b,s3,s21,s22_a,s22_b,s22_c,s23_a,s23_b,s41,s42,s43,s44,s51,s52,s53,s54)
    total_ped_delay=sim.totalPedDelay(P_a1,P_b1,P_c1,P_d1,P_e1,P_f1,P_g1,P_h1,P_a2,P_b2,P_c2,P_d2,P_e2,P_f2,P_g2,P_h2)
    total_ped_number=sim.totalPedNumber([O_a_b,O_b_a,O_c_d,O_d_c,O_e_f,O_f_e,O_g_h,O_h_g],int(t))
    total_BRT_delay=signal_Plan.BrtLane_list[0].total_BRT_delay+signal_Plan.BrtLane_list[1].total_BRT_delay
    total_BRT_number=signal_Plan.BrtLane_list[0].num_dischaeged_BRTs_in_time+signal_Plan.BrtLane_list[1].num_dischaeged_BRTs_in_time
    total_delay_time=(total_veh_delay*1.2+total_ped_delay+50*total_BRT_delay)
    total_person_number=(total_exiting_veh_num*1.2+total_ped_number+50*total_BRT_number)
    avg_delay=total_delay_time/total_person_number
    
    num_stopped_BRTs=np.sum([BrtLane1.num_stopped_BRTs,BrtLane2.num_stopped_BRTs])
    if add_num_stopped_BRT_to_object==True:
        avg_delay+=1*num_stopped_BRTs
    
    return avg_delay


# parallel evaluation
def evaluate_parallel(signal_Plan, time_step=1, sim_duration=3600, replications=1,add_num_stopped_BRT_to_object=False):
    
    gc.collect()
    num_cores = multiprocessing.cpu_count()
    
    #print(num_cores)
    # signal_PlanI=copy.copy(signal_Plan)
    # signal_PlanV=copy.copy(signal_Plan)
    seed=np.array([1240404236,1983854050,2114257395,3733864730,1942574123,1942442692,3224520039,741474733,1984409735,1984412601,1984376652,3255381910,1983797329,2147483648,1983798564,1941107359,1983800238,1984378814,1984405528,1942548265])
    #seed_new=np.array([362243378,1983854050,2114257395,2802628576,3515867305,1942442692,3224520039,741474733,1984409735,1984412601,1984376652,3255381910,1983797329,2147483648,3794309515,3287430030,1983800238,1984378814,1984405528,1942548265])
    initial_delay=Parallel(n_jobs=num_cores)(delayed(evaluateIteration)(signal_Plan,time_step, sim_duration,seed[i],add_num_stopped_BRT_to_object)for i in range(1))    
    
    
    ### to deal with the minor movements
    add_to_delay=0 
    if signal_Plan.basic_phases[1].id ==7:
        if signal_Plan.basic_phases[2].id !=0 and signal_Plan.basic_phases[-1].id !=0:
            add_to_delay=10
            #print('add_to_delay1')
    elif signal_Plan.basic_phases[-1].id ==7:
        if signal_Plan.basic_phases[-2].id !=0 and signal_Plan.basic_phases[0].id !=0:
            add_to_delay=10
            #print('add_to_delay2')
    else:
        for i in range(2,len(signal_Plan.basic_phases)-1):
            if (signal_Plan.basic_phases[i].id==7 and signal_Plan.basic_phases[i-1].id !=0 and signal_Plan.basic_phases[i+1].id !=0) :
                add_to_delay=10
                #print('add_to_delay3')
    
    # if signal_Plan.genome[0]%2!=0 or signal_Plan.genome[1]%54!=51 :
 
    #     add_to_delay+=10
        
  
    #########################################3
    # for ph in signal_Plan.basic_phases:
    #     if ph.transit_type=="Priority":
    #         add_to_delay+=2
           
    # if len(signal_Plan.insert_phases)<2:
    #     add_to_delay+=2
        
    
    
    
    if initial_delay[0]<70:
        avg_delay_replications=Parallel(n_jobs=num_cores)(delayed(evaluateIteration)(signal_Plan,time_step, sim_duration,seed[i],add_num_stopped_BRT_to_object)for i in range(1,replications))    
        avg_delay_replications.append(initial_delay[0])
        mean=np.mean(avg_delay_replications)
        std=np.std(avg_delay_replications)
        #nn=(std*1.729)/(mean*0.01)
        
        nn=(std*1.833113)/(mean*0.01)
        avg_delay=np.mean(avg_delay_replications)
        #np.random.seed()
        if nn<20:
            print(nn)
            
            avg_delay=np.mean(avg_delay_replications)
            #print(avg_delay)
        else:
            avg_delay=np.mean(avg_delay_replications)
        
        
        print(avg_delay+add_to_delay)
        # np.random.seed()
        return avg_delay+add_to_delay
        
    else:
        print(initial_delay[0]+add_to_delay)
        # np.random.seed()
        return initial_delay[0]+add_to_delay
    

    del signal_Plan
    
    gc.collect()




# ## end