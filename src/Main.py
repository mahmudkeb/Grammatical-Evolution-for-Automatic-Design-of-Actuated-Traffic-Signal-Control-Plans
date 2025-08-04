#☻# -*- coding: utf-8 -*-
"""
Created on Tue Dec  1 21:01:55 2020

@author: smahmudk
"""
import numpy as np
from signalPlan.mapper import map_ind_from_genome
from algorithm.parameters import  set_params
from signalPlan.generateSignalPlan import SignalPlan

from initialization.generateFeasibleSignalPlan import generateFeasibleIndividuals
from initialization.generateBnfGrammar import  generateGrammarFile
from initialization.generateInterstages import  generateInterstagesBetweenAllPhases
from mesoscopicSimulation import shlomo
from mesoscopicSimulation import dgania,dgania_afternoon
import sys
import time
import copy
from geneticalgorithm import geneticalgorithm as ga
from optimization.geneticAlgorithm import geneticalgorithm as ga
import pickle 
#import matlab.engine
from func_timeout import func_timeout, FunctionTimedOut
import gc

start_time=time.time()

# """
# root = tk.Tk()
# root.withdraw()
# file_path = filedialog.askopenfilename()
# df = pd.read_excel(file_path,sheet_name=0)
# arr_data = df.to_numpy()
# #inter_green_times=np.array(arr_data[3:15,2:14])

# inter_green_times=np.array(arr_data[3:23,16:36])
# vv=app.generate_all_possible_phases(inter_green_times,6)
# """

###################### regular optimization ###########################
max_cycle_length=150
is_fixed_cycles=0
vehicle_movements=[1,1,23,2,2,20,3,3,27,4,1,23,5,2,20,6,2,34,7,3,-1,8,3,-1] 
crosswalks=['"a"',16.00,'"b"',15.40 ,'"c"', 10.60,'"d"',7.60,'"e"',19.55,'"f"',12.40,'"g"',10.40,'"h"',8.55]
is_use_overlap_method=1
continues_crossing_crosswalks=[]
transit_priority_movement=[7,8]
pedMaxRedTime=195

inter_green_time_matrix=np.array([[0,0,5,0,4,6,0,0,4,0,0,0,0,7,0,0],
[0,0,6,7,6,4,5,4,4,0,0,8,0,0,0,0],
[7,6,0,4,5,6,6,6,0,0,4,0,0,8,0,8],
[0,4,6,0,0,5,0,0,0,7,0,0,5,0,0,0],
[7,7,5,0,0,5,4,6,0,0,0,0,5,0,0,8],
[4,5,6,7,6,0,5,5,0,7,0,8,0,0,5,0],
[0,6,6,0,5,5,0,0,0,8,0,0,5,0,0,0],
[0,5,5,0,5,6,0,0,5,0,0,0,0,8,0,0],
[14,14,0,0,0,0,0,14,0,0,0,0,0,0,0,0],
[0,0,0,11,0,11,11,0,0,0,0,0,0,0,0,0],
[0,0,9,0,0,0,0,0,0,0,0,0,0,0,0,0],
[0,4,0,0,0,4,0,0,0,0,0,0,0,0,0,0],
[0,0,0,16,16,0,16,0,0,0,0,0,0,0,0,0],
[9,0,9,0,0,0,0,9,0,0,0,0,0,0,0,0],
[0,0,0,0,0,9,0,0,0,0,0,0,0,0,0,0],
[0,0,5,0,6,0,0,0,0,0,0,0,0,0,0,0]])


with open(r'C:\Users\smahmudk\OneDrive - Technion\Desktop\Phd\AfterCandincyExam\Code\GE - Transit priority\src\interstages_list_obj.sav', 'rb') as input:
    interstages_list = pickle.load(input)  
    
all_feasible_phases,all_feasible_phases_at_BNF=generateGrammarFile(inter_green_time_matrix,vehicle_movements,crosswalks,max_cycle_length,is_fixed_cycles,is_use_overlap_method,continues_crossing_crosswalks,transit_priority_movement,pedMaxRedTime)
#interstages_list=generateInterstagesBetweenAllPhases(all_feasible_phases,inter_green_time_matrix,int(len(vehicle_movements)/3))
phase_block_size=19
n_vars=154 # max solution vector length



#if __name__ == "__main__":
set_params(sys.argv[1:])  # exclude the ponyge.py arg itself
    #mane()

#g10=generateFeasibleIndividuals(all_feasible_phases,interstages_list,phase_block_size,population_size=pop_size,lower_bound=0, uper_bound=50)



def fun(X):
    
    X=X.astype(int)
    #print(np.size(X))
    phenotype, genome, tree, nodes, invalid, depth, used_codons=map_ind_from_genome(X)
    
    #try:

    signalPlanA=SignalPlan("optimization",sim_duration=3600)
    
    
    signalPlanA.build_signal_plan_by_phenotype(phenotype,interstages_list,inter_green_time_matrix,X)
    # try:
    #     func_timeout(3.0,signalPlanA.build_signal_plan_by_phenotype,(phenotype,interstages_list,inter_green_time_matrix))
    #     #print('yes')
    # except FunctionTimedOut:
    #     signalPlanA.is_valid=False

    #signalPlanA_i=copy.deepcopy(signalPlanA)
    if signalPlanA.is_valid ==True:
        fitness=dgania_afternoon.evaluate_parallel(signalPlanA, time_step=1, sim_duration=3600, replications=10,add_num_stopped_BRT_to_object=False)
    else:
        fitness=99999
        
    # for ph in signalPlanA.basic_phases:
    #     if ph.transit_type=="Priority":
    #         fitness+=10000
    #         print('yes')
    # if len(signalPlanA.insert_phases)>0:
    #     fitness+=len(signalPlanA.insert_phases)
    #     print('yes')
    # except Exception:
    #     fitness=99999     
    
    #np.random.seed()

    # del signalPlanA
            
    # gc.collect()  
    
    
    
    
    return fitness

# l_b=np.zeros(120)
u_b=np.ones(n_vars)*100
varbound=np.zeros([n_vars,1])
varbound=np.insert(varbound,1,u_b,axis=1)
#varbound[1][0]=15
#varbound=np.array([[0,256]]*120)

algorithm_param = {'max_num_iteration': 100,\
                    'population_size':200,\
                    'mutation_probability':0.01,\
                    'elit_ratio': 0.025,\
                    'crossover_probability': 0.85,\
                    'parents_portion': 0.0375,\
                    'crossover_type':'two_point',\
                    'max_iteration_without_improv':30}

model=ga(start_time, function=fun,\
            dimension=n_vars,\
            variable_type='int',\
            variable_boundaries=varbound,\
            algorithm_parameters=algorithm_param)

    
if __name__ == "__main__":    
    model.run()
    
# with open('model.sav', 'wb') as config_dictionary_file:
#     pickle.dump(model, config_dictionary_file, pickle.HIGHEST_PROTOCOL)



# print (fun(np.array([3,51,36,22,23,44,40,92,70,23,40,87,49,17,51,53,33,24,9,9,53,33,4,50,67,48,31,38,30,95,62,10,39,37,43,10,14,37,78,1,29,50,0,50,3,45,14,2,14,14,24,34,30,35,98,22,88,71,21,36,2,42,52,36,13,68,0,52,86,96,86,97,96,100,79,6,0,18,9,21,89,16,20,81,35,0,15,9,15,29,76,3,27,29,17,7,74,0,2,0,2,0,2,38,30,5,26,51,39,37,85,10,14,37,51,51,36,22,23,44,40,92,70,23,40,87,49,43,51,53,33,24,2,10,21,36,81,41,52,35,13,68,0,52,86,50,86,97,96,25,79,26,35,153])))



toc=time.time()

# total_time=toc-tic
# print (total_time)



########### base plan optimization ###############################

# max_cycle_length=150
# is_fixed_cycles=0
# vehicle_movements=[1,1,23,2,2,20,3,3,27,4,1,23,5,2,20,6,2,34,7,3,-1,8,3,-1] 
# crosswalks=['"a"',16.00,'"b"',15.40 ,'"c"', 10.60,'"d"',7.60,'"e"',19.55,'"f"',12.40,'"g"',10.40,'"h"',8.55]
# is_use_overlap_method=1
# continues_crossing_crosswalks=[]
# transit_priority_movement=[7,8]
# pedMaxRedTime=195

# inter_green_time_matrix=np.array([[0,0,5,0,4,6,0,0,4,0,0,0,0,7,0,0],
# [0,0,6,7,6,4,5,4,4,0,0,8,0,0,0,0],
# [7,6,0,4,5,6,6,6,0,0,4,0,0,8,0,8],
# [0,4,6,0,0,5,0,0,0,7,0,0,5,0,0,0],
# [7,7,5,0,0,5,4,6,0,0,0,0,5,0,0,8],
# [4,5,6,7,6,0,5,5,0,7,0,8,0,0,5,0],
# [0,6,6,0,5,5,0,0,0,8,0,0,5,0,0,0],
# [0,5,5,0,5,6,0,0,5,0,0,0,0,8,0,0],
# [14,14,0,0,0,0,0,14,0,0,0,0,0,0,0,0],
# [0,0,0,11,0,11,11,0,0,0,0,0,0,0,0,0],
# [0,0,9,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,4,0,0,0,4,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,16,16,0,16,0,0,0,0,0,0,0,0,0],
# [9,0,9,0,0,0,0,9,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,9,0,0,0,0,0,0,0,0,0,0],
# [0,0,5,0,6,0,0,0,0,0,0,0,0,0,0,0]])

# #1
# inter_A_eqA=np.array([])

# #2
# inter_AFA_B1=np.array([[1,1,1,1,1,1,1,1],
# [0,0,0,0,0,0,1,1],
# [0,0,0,0,0,0,0,0],
# [1,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0],
# [1,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1],
# [1,1,0,0,0,0,0,0],
# [0,0,0,0,0,0,1,1],
# [0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1],
# [1,1,1,1,1,1,1,1]])

# #3
# inter_AFA_C2=np.array([[1,1,1,1,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0],
# [1,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0],
# [1,1,1,1,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,1],
# [0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,1],
# [0,0,0,0,0,0,1,1,1],
# [0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,1],
# [1,1,1,1,0,0,0,0,0]])

# #4
# inter_B1_C1=np.array([[1,1,1,0,0,0,0,0,0],
# [1,1,1,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,1,1],
# [1,1,1,1,1,1,1,1,1],
# [0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,1],
# [0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,1],
# [1,1,1,1,0,0,0,0,0]])


# #5
# inter_BFA_A=np.array([])


# #6
# inter_C1_D1=np.array([[0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0],
# [1,1,1,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,1,1,1],
# [0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,1,1,1,1],
# [0,0,0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,1,1,1],
# [0,0,0,0,0,0,0,0,0,0,0],
# [1,1,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0]])

# #7
# inter_C2_D1=np.array([[0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,1,1,1,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1],
# [1,1,1,1,1,1,1,1,1,1,1,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,1,1,1,1,1,1],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,1,1],
# [1,1,1,1,1,1,1,1,1,1,1,1,1,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0]])


# #8
# inter_D1_BFA=np.array([[0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [1,1,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,1,1,1,1],
# [1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1]])


# #9
# inter_D1_E1=np.array([[0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,1,1,1],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0]])


# #10
# inter_D1_IA1=np.array([[0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [1,1,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,1,1,1,1],
# [1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1]])


# #11
# inter_E1_BFA=np.array([[0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,1,1,1,1,1,1],
# [1,1,1,1,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,1,1,1,1,1,1],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,1,1,1,1,1,1],
# [1,1,1,1,1,1,1,1,1,1,1,1,1,1],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,1,1,1,1,1,1],
# [0,0,0,0,0,0,0,0,0,0,0,0,1,1]])


# #12
# inter_E2_BFA=np.array([[0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1],
# [1,1,1,1,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,1,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1],
# [1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,1,1,1,1,1,1,1,1,1,1,1]])

# #13
# inter_IA1_BFA=np.array([])


# #14
# inter_IA1_E2=np.array([[1,1,1,1,1,1,1,1,1,1,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,1],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,1,1,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,1,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,1,1],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1],
# [1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1],
# [1,1,1,1,1,1,1,1,1,0,0,0,0,0,0,0,0]])

# #15
# inter_eqA_AFA=np.array([])


# #16
# inter_eqA_B1=np.array([[1,1,1,1,1,1,1,1],
# [0,0,0,0,0,0,1,1],
# [0,0,0,0,0,0,0,0],
# [1,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0],
# [1,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1],
# [1,1,0,0,0,0,0,0],
# [0,0,0,0,0,0,1,1],
# [0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1],
# [1,1,1,1,1,1,1,1]])


# #17
# inter_eqA_C2=np.array([[1,1,1,1,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0],
# [1,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0],
# [1,1,1,1,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,1],
# [0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,1],
# [0,0,0,0,0,0,1,1,1],
# [0,0,0,0,0,0,0,0,0],
# [1,1,1,1,1,1,1,1,1],
# [1,1,1,1,0,0,0,0,0]])






# #if __name__ == "__main__":
# set_params(sys.argv[1:])  # exclude the ponyge.py arg itself
#     #mane()
    
# all_feasible_phases,all_feasible_phases_at_BNF=generateGrammarFile(inter_green_time_matrix,vehicle_movements,crosswalks,max_cycle_length,is_fixed_cycles,is_use_overlap_method,continues_crossing_crosswalks,transit_priority_movement,pedMaxRedTime)
# #interstages_list=generateInterstagesBetweenAllPhases(all_feasible_phases,inter_green_time_matrix,int(len(vehicle_movements)/3))
# with open(r'C:\Users\smahmudk\OneDrive - Technion\Desktop\Phd\AfterCandincyExam\Code\GE - Transit priority\src\interstages_list_obj.sav', 'rb') as input:
#     interstages_list = pickle.load(input)  


# phase_block_size=19
# pop_size=1


# interstages_list[0][1]=interstages_list[0][0]
# interstages_list[2][3]=inter_AFA_B1
# interstages_list[2][5]=inter_AFA_C2
# interstages_list[3][4]=inter_B1_C1
# interstages_list[10][0]=interstages_list[0][0]
# interstages_list[4][6]=inter_C1_D1
# interstages_list[5][6]=inter_C2_D1
# interstages_list[6][10]=inter_D1_BFA
# interstages_list[6][8]=inter_D1_E1
# interstages_list[6][9]=inter_D1_E1


# interstages_list[6][7]=inter_D1_IA1
# interstages_list[8][10]=inter_E1_BFA
# interstages_list[9][10]=inter_E2_BFA
# interstages_list[7][10]=interstages_list[0][0]
# interstages_list[7][9]=inter_IA1_E2
# interstages_list[1][2]=interstages_list[0][0]
# interstages_list[1][3]=inter_eqA_B1
# interstages_list[1][5]=inter_eqA_C2

# #g10=generateFeasibleIndividuals(all_feasible_phases,interstages_list,phase_block_size=18,population_size=1,lower_bound=0, uper_bound=100)

# g2=np.array([6,  51,1,0,1,0,7,1,8,1,2,4,1,1,7,8,1,5,1,2,  53,0,4,1,0,0,1,2,0,5,2,1,0,6,2,4,3,1,1,     21,0,3,0,4,0,0,4,1,1,8,2,1,9,2,8,4,0,5,       1,0,3,0,6,0,0,0,3,2,4,1,1,0,8,7,9,0,8,      18,0,4,0,8,0,1,2,0,5,2,1,1,8,2,4,3,0,6,       17,0,0,0,0,0,2,2,0,5,2,1,6,6,2,4,3,1,7,        0])
# #x=np.array([0,0,130,2,0,6,0,1,1,3,1,3,1,2,1,1,6,17,62,10,10,2,16,87,10,7,130])

# tic=time.time()
  
# phenotype, genome, tree, nodes, invalid, depth, used_codons=map_ind_from_genome(g2)

# signalPlanB=SignalPlan("Base design", sim_duration=3600)




# # # define the control logic by the genome    
# # with open(r'C:\Users\smahmudk\OneDrive - Technion\Desktop\Phd\AfterCandincyExam\Code\GE - shlomo intersection\src\base_signal_plan_object.pkl', 'rb') as input:
# #     basePlan = pickle.load(input)  

# Aineq=np.arrayAineq=np.array([[0,0,0,0,0,1,0,0,0,0,0,0,0,0,0,0,-1,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,-1,0,0,0,0,0,0,0,0,0,0,1,0,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,-1,1],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,-1,1,0,0,0,0],                            
# [0,0,0,0,0,0,1,0,0,0,0,0,0,0,0,0,0,-1,0,0,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,1,0,0,0,0,0,0,0,0,0,0,-1,0,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,1,0,0,0,0,0,0,0,0,0,0,-1,0,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,1,0,0,0,0,0,0,0,0,0,0,-1,0,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,1,0,0,0,0,0,0,0,0,0,0,-1,0,0,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,1,0,0,0,0,0,0,0,0,0,0,-1,0],
# [0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,0,0,0,0,0,0,0,0,0,0,-1],
# [0,0,-1,0,0,0,0,0,1,1,0,1,0,1,0,1,0,0,1,0,0,0,0,0,0,0],
# [0,0,1,0,0,0,0,0,-1,-1,0,-1,0,-1,0,-1,0,0,-1,0,0,0,0,0,0,0],
# [0,0,-1,0,0,0,0,0,0,0,0,0,0,0,1,1,0,0,0,0,0,0,0,1,0,0],
# [0,0,1,0,0,0,0,0,0,0,0,0,0,0,-1,-1,0,0,0,0,0,0,0,-1,0,0],
# [0,0,-1,0,0,0,0,0,0,0,0,0,0,0,0,1,1,1,0,1,1,0,1,0,1,0],
# [0,0,-1,0,0,0,0,0,0,0,0,0,0,0,0,1,1,1,0,1,1,0,1,0,0,1],
# [0,0,-1,0,0,0,0,0,0,0,0,0,0,0,0,1,1,1,0,0,0,1,1,0,1,0],
# [0,0,-1,0,0,0,0,0,0,0,0,0,0,0,0,1,1,1,0,0,0,1,1,0,0,1]])


# Bineq=np.array([0,0,0,0,0,0,0,0,0,0,0,58,-58,41,-41,58,58,61,61])







# def fs(X):
    
    
#     #X=np.array([0,0,130,2,0,6,0,1,1,3,1,3,1,2,1,1,6,17,62,10,10,2,16,87,10,7])
#     X = X.astype(int)

#     #print(X)
#     #phenotype, genome, tree, nodes, invalid, depth, used_codons=map_ind_from_genome(g2)
#     signalPlanA=SignalPlan(" design", sim_duration=3600)
#     signalPlanA.build_signal_plan_by_phenotype(phenotype,interstages_list,inter_green_time_matrix,g2,X)
    
#     signalPlanA.basic_phases[0].id=0
#     signalPlanA.basic_phases[1].id=1
#     signalPlanA.basic_phases[2].id=3
#     signalPlanA.basic_phases[3].id=4
#     signalPlanA.basic_phases[4].id=6
#     signalPlanA.basic_phases[5].id=8
#     signalPlanA.basic_phases[6].id=10
    
#     signalPlanA.basic_phases[3].green_vector[11]=0
#     signalPlanA.basic_phases[4].green_vector[15]=0


#     check=max(Aineq.dot(X)+Bineq)
#     #print(check)
#     #try:
#     if check <=0:

#         fitness=dgania.evaluate_parallel(signalPlanA, time_step=1, sim_duration=3600, replications=10)
        
#     else:
#         fitness=9999
#         #print(fitness)
#     #except Exception:
#     #    fitness=8888
#     np.random.seed()
#     return fitness

# tic=time.time()

# varbound=np.array([[1,40]]*26)
# varbound[0][1]=0
# varbound[0][0]=0

# varbound[1][1]=0
# varbound[1][0]=0

# varbound[2][1]=150
# varbound[2][0]=50


# varbound[3][1]=0
# varbound[3][0]=0

# varbound[4][1]=0
# varbound[4][0]=0


# varbound[5][0]=5

# varbound[6][1]=1
# varbound[6][0]=1


# varbound[7][1]=1
# varbound[7][0]=1

# varbound[12][1]=1
# varbound[12][0]=1

# varbound[15][1]=1
# varbound[15][0]=1

# varbound[17][0]=7

# varbound[18][0]=0
# varbound[18][1]=150

# varbound[23][0]=0
# varbound[23][1]=150

# varbound[18][0]=0
# varbound[18][1]=150
# ## for i in range(10):
# # print(fs(np.array([0,0,147,0,0,6,1,1,4,6,3,4,1,6,2,1,6,1,68,10,20,4,22,103,22,16])))


# algorithm_param = {'max_num_iteration': 100,\
#                     'population_size':80,\
#                     'mutation_probability':0.01,\
#                     'elit_ratio': 0.02,\
#                     'crossover_probability': 0.85,\
#                     'parents_portion': 0.0375,\
#                     'crossover_type':'one_point',\
#                     'max_iteration_without_improv':40}

# model=ga(start_time, function=fs,\
#             dimension=26,\
#             variable_type='int',\
#             variable_boundaries=varbound,\
#             algorithm_parameters=algorithm_param,\
#                       convergence_curve=True,\
#                           progress_bar=True)
    


# if __name__ == "__main__":
#   model.run()
# toc=time.time()
# total_time=toc-tic
# print (total_time)
    
















