# -*- coding: utf-8 -*-
"""
Created on Wed Sep 16 19:53:25 2020

@author: smahmudk
"""

#from initialization import generateBnfGrammar as gbg
from signalPlan.generateSignalPlan import SignalPlan
import numpy as np
from signalPlan.mapper import map_ind_from_genome
from algorithm.parameters import  set_params
from func_timeout import func_timeout, FunctionTimedOut
# vehicle_movements=[21,22,23,24,25,26]
# crosswalks=['"e2"',8,'"f2"',9,'"g2"',8,'"h2"',8,'"i2"',9,'"j2"',8]
# is_use_overlap_method=1
# continues_crossing_crosswalks=[['"e2"','"f2"'],['"g2"','"h2"']]

# inter_green_time_matrix=np.matrix([[0,    6,	5,	6,	5,	6,	0,	0,	4,	0,	0,	7],
# [4,	0,	0,	5,	0,	6,	4,	0,	0,	0,	0,	0],
# [5,	0,	0,	0,	6,	4,	4,	0,	0,	6,	0,	0],
# [4,	5,	0,	0,	0,	5,	0,	0,	0,	0,	0,	6],
# [5,	0,	5,	0,	0,	4,	0,	6,	0,	0,	0,	0],
# [6,	4,	5,	5,	6,	0,	0,	7,	0,	6,	4,	0],
# [0,	9,	9,	0,	0,	0,	0,	0,	0,	0,	0,	0],
# [0,	0,	0,	0,	5,	5,	0,	0,	0,	0,	0,	0],
# [6,	0,	0,	0,	0,	0,	0,	0,	0,	0,	0,	0],
# [0,	0,	4,	0,	0,	4,	0,	0,	0,	0,	0,	0],
# [0,	0,	0,	0,	0,	6,	0,	0,	0,	0,	0,	0],
# [4,	0,	0,	5,	0,	0,	0,	0,	0,	0,	0,	0]])

# phase_block_size=25
#all_feasible_phases=gbg.generateGrammarFile(inter_green_time_matrix,vehicle_movements,crosswalks,is_use_overlap_method,continues_crossing_crosswalks)


def generateFeasibleIndividuals(all_feasible_phases,interstages_list,inter_green_time_matrix,phase_block_size,max_n_vars,population_size,lower_bound=0, uper_bound=50):

    feasible_indiviuals_number=0
    feasible_indiviuals=[0]*population_size#np.empty((0,0),dtype=object)

    all_feasible_phases_new=np.array(all_feasible_phases)
    #all_feasible_phases_new=np.zeros(shape=(temp_all_feasible_phases.shape[0],temp_all_feasible_phases.shape[1]),dtype=int)
    
    # for i in range (2*(np.size(temp_all_feasible_phases,axis=0))):
    #     base_index=int(i/2)
    #     all_feasible_phases_new[i][:]=temp_all_feasible_phases[base_index][:]
        
    # continues_crossing_crosswalks_indexes=[]
    
    # if len(continues_crossing_crosswalks)!=0:
    #     for i, crosswalk in  enumerate(continues_crossing_crosswalks):
    #         indexes=[0,0]
    #         for j in range(0,len(crosswalks),2):
    #             if crosswalk[0]==crosswalks[j]:
    #                 indexes[0]=len(vehicle_movements)+int(j/2)
    #             if crosswalk[1]==crosswalks[j]:
    #                 indexes[1]=len(vehicle_movements)+int(j/2)
    #         continues_crossing_crosswalks_indexes.append(indexes)
    j=0
    while feasible_indiviuals_number<population_size:
        
        indv,selected_phases=generateIndividual(all_feasible_phases_new,phase_block_size,lower_bound,uper_bound)

        candidate_signalPlan=SignalPlan("Candidate",  sim_duration=3600)
        if np.size(selected_phases,0)<10:
            phenotype, genome, tree, nodes, invalid, depth, used_codons=map_ind_from_genome(indv)
            #print(indv)
            # candidate_signalPlan.build_signal_plan_by_phenotype(phenotype,interstages_list,inter_green_time_matrix)

            try:
                func_timeout(1.0,candidate_signalPlan.build_signal_plan_by_phenotype,(phenotype,interstages_list,inter_green_time_matrix,indv))
            except FunctionTimedOut:
                candidate_signalPlan.is_valid=False
            
            #is_served_continues_crossing=checkIfContinuesCrossingServed(selected_phases,continues_crossing_crosswalks_indexes)
        else:
            candidate_signalPlan.is_valid=False
        
        if candidate_signalPlan.is_valid==True and np.size(indv,0)<=max_n_vars:
            feasible_indiviuals[feasible_indiviuals_number]=indv
            feasible_indiviuals_number+=1
            j+=1
            #print(j)
    return feasible_indiviuals
            


def generateIndividual(all_feasible_phases_new,phase_block_size,lower_bound,uper_bound):

    indv=np.random.randint(lower_bound,uper_bound, size=1)
    first_phase=np.random.randint(lower_bound,uper_bound, size=phase_block_size)
    
    ### initial phase H
    #first_phase[0]=15              
    selected_phases=np.empty((0,all_feasible_phases_new.shape[1]),int)
    selected_phases_id=np.empty((0,0),int)
    if (first_phase[0]%(np.size(all_feasible_phases_new,0)))%2==0:
        first_phase[0]+=1
       
    first_phase_index=first_phase[0]%(np.size(all_feasible_phases_new,0))
    first_phase[0]=first_phase_index
    selected_phases_id=np.append(selected_phases_id,first_phase_index)

    new_phase_index=first_phase_index+1
    if new_phase_index>=0 and new_phase_index<np.size(all_feasible_phases_new,0) and not np.any(all_feasible_phases_new[first_phase_index][:]-all_feasible_phases_new[new_phase_index][:]):
        selected_phases_id=np.append(selected_phases_id,new_phase_index)
    
    new_phase_index=first_phase_index+2
    if new_phase_index>=0 and new_phase_index<np.size(all_feasible_phases_new,0) and not np.any(all_feasible_phases_new[first_phase_index][:]-all_feasible_phases_new[new_phase_index][:]):
        selected_phases_id=np.append(selected_phases_id,new_phase_index)
    
    new_phase_index=first_phase_index+3
    if new_phase_index>=0 and new_phase_index<np.size(all_feasible_phases_new,0) and not np.any(all_feasible_phases_new[first_phase_index][:]-all_feasible_phases_new[new_phase_index][:]):
        selected_phases_id=np.append(selected_phases_id,new_phase_index)
        
    new_phase_index=first_phase_index-1
    if new_phase_index>=0 and new_phase_index<np.size(all_feasible_phases_new,0) and not np.any(all_feasible_phases_new[first_phase_index][:]-all_feasible_phases_new[new_phase_index][:]):
        selected_phases_id=np.append(selected_phases_id,new_phase_index)
        
    new_phase_index=first_phase_index-2
    if new_phase_index>=0 and new_phase_index<np.size(all_feasible_phases_new,0) and not np.any(all_feasible_phases_new[first_phase_index][:]-all_feasible_phases_new[new_phase_index][:]):
        selected_phases_id=np.append(selected_phases_id,new_phase_index)
        
    new_phase_index=first_phase_index-3
    if new_phase_index>=0 and new_phase_index<np.size(all_feasible_phases_new,0) and not np.any(all_feasible_phases_new[first_phase_index][:]-all_feasible_phases_new[new_phase_index][:]):
        selected_phases_id=np.append(selected_phases_id,new_phase_index)
                  
    #selected_phases=np.append(selected_phases,all_feasible_phases_new[first_phase_index][:])
    selected_phases = np.vstack([selected_phases, all_feasible_phases_new[first_phase_index][:]])
    indv=np.append(indv,first_phase)
    
    
    while min(selected_phases.sum(axis=0))==0:
        new_phase=np.random.randint(lower_bound,uper_bound, size=phase_block_size)%(np.size(all_feasible_phases_new,0))
        phase_index=new_phase[0]
        
        while phase_index in selected_phases_id:
            new_phase[0]=np.random.randint(lower_bound,uper_bound, size=1)%(np.size(all_feasible_phases_new,0))
            phase_index=new_phase[0]%(np.size(all_feasible_phases_new,0))
            
        selected_phases_id=np.append(selected_phases_id,phase_index)
        selected_phases = np.vstack([selected_phases, all_feasible_phases_new[phase_index][:]])
        
        new_phase_index=phase_index+1
        if new_phase_index>=0 and new_phase_index<np.size(all_feasible_phases_new,0) and not np.any(all_feasible_phases_new[phase_index][:]-all_feasible_phases_new[new_phase_index][:]):
            selected_phases_id=np.append(selected_phases_id,new_phase_index)
        
        new_phase_index=phase_index+2
        if new_phase_index>=0 and new_phase_index<np.size(all_feasible_phases_new,0) and not np.any(all_feasible_phases_new[phase_index][:]-all_feasible_phases_new[new_phase_index][:]):
            selected_phases_id=np.append(selected_phases_id,new_phase_index)
        
        new_phase_index=phase_index+3
        if new_phase_index>=0 and new_phase_index<np.size(all_feasible_phases_new,0) and not np.any(all_feasible_phases_new[phase_index][:]-all_feasible_phases_new[new_phase_index][:]):
            selected_phases_id=np.append(selected_phases_id,new_phase_index)
            
        new_phase_index=phase_index-1
        if new_phase_index>=0 and new_phase_index<np.size(all_feasible_phases_new,0) and not np.any(all_feasible_phases_new[phase_index][:]-all_feasible_phases_new[new_phase_index][:]):
            selected_phases_id=np.append(selected_phases_id,new_phase_index)
            
        new_phase_index=phase_index-2
        if new_phase_index>=0 and new_phase_index<np.size(all_feasible_phases_new,0) and not np.any(all_feasible_phases_new[phase_index][:]-all_feasible_phases_new[new_phase_index][:]):
            selected_phases_id=np.append(selected_phases_id,new_phase_index)
            
        new_phase_index=phase_index-3
        if new_phase_index>=0 and new_phase_index<np.size(all_feasible_phases_new,0) and not np.any(all_feasible_phases_new[phase_index][:]-all_feasible_phases_new[new_phase_index][:]):
            selected_phases_id=np.append(selected_phases_id,new_phase_index)
        
        
        if min(selected_phases.sum(axis=0))==0 and (new_phase[0]%(np.size(all_feasible_phases_new,0)))%2==0:
            new_phase[0]+=1
        
        if min(selected_phases.sum(axis=0))>0 and (new_phase[0]%(np.size(all_feasible_phases_new,0)))%2 !=0:
            new_phase[0]-=1
        indv=np.append(indv,new_phase)
    #indv=np.append(indv,0)
    
    # adding insert to the phases
    # new_phase=np.random.randint(lower_bound,uper_bound, size=phase_block_size)%(np.size(all_feasible_phases_new,0))
    # new_phase[0]=17
    # indv=np.append(indv,new_phase)
    
    
    return indv,selected_phases

#ind,select= generateIndividual(all_feasible_phases_new,phase_block_size=25)
    
 
# def checkIfContinuesCrossingServed(selected_phases,continues_crossing_crosswalks_indexes):
#     counter=0
#     for indexes in continues_crossing_crosswalks_indexes:
#         for i in range (np.size(selected_phases,axis=0)):
#             if selected_phases[i][indexes[0]]==1 and  selected_phases[i][indexes[1]]==1:
#                 counter+=1
#                 break
#     if counter==len(continues_crossing_crosswalks_indexes):
#         return True
#     else:
#         return False
    

