# -*- coding: utf-8 -*-
"""
Created on Tue Sep 22 18:34:07 2020

@author: smahmudk
"""

import numpy as np
from initialization import generateBnfGrammar as gbg
import copy
from geneticalgorithm import geneticalgorithm as ga
from scipy.optimize import minimize, NonlinearConstraint



param={}
# param['inter_green_time_matrix'] = inter_green_time_matrix
param['num_veh_mov'] = 6
param['num_BRT_mov'] = 2
param['num_ped_mov'] = 8
# param['green_vector1'] = green_vector7
# param['green_vector2'] = green_vector8
param['flow_mov1'] = 494*1.2
param['flow_mov2'] = 231*1.2
param['flow_mov3'] = 286*1.2
param['flow_mov4'] = 1244*1.2
param['flow_mov5'] = 215*1.2
param['flow_mov6'] = 695*1.2
param['flow_mov7'] = 12*50
param['flow_mov8'] = 12*50
param['flow_ped_a'] = 25
param['flow_ped_b'] = 25
param['flow_ped_c'] = 25
param['flow_ped_d'] = 25
param['flow_ped_e'] = 25
param['flow_ped_f'] = 25
param['flow_ped_g'] = 25
param['flow_ped_h'] = 25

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

# green_vector_phase1=np.array([1,0,0,0,0,0,0,0,0,0,0,0])
# green_vector_phase2=np.array([0,1,1,0,0,0,0,1,1,1,1,1]) 

# phase_block_size=25

# all_feasible_phases=gbg.generateGrammarFile(inter_green_time_matrix,vehicle_movements,crosswalks,is_use_overlap_method,continues_crossing_crosswalks)

def generateInterstagesBetweenAllPhases(all_feasible_phases,inter_green_time_matrix,num_veh_movements):
    n=len(all_feasible_phases)
    interstages_list=[None]*n
    for i in range (n):
        interstages_phase_i=[None]*n
        for j in range(n):
            phase_i=np.asarray(all_feasible_phases[i])
            phase_j=np.asarray(all_feasible_phases[j])
            # if i==2 and j==5:
            #     print('good')
            #print('\n')
            print('i=',i,'j=',j,'T=',i*18+j)
            interstages_phase_i[j]=generateInterstage(phase_i,phase_j,inter_green_time_matrix,num_veh_movements)
        interstages_list[i]=interstages_phase_i
    return interstages_list


# def generateInterstage(green_vector_phase1,green_vector_phase2,inter_green_time_matrix , num_veh_movements):
#     green_vector_phase1_for_deleting=copy.deepcopy(green_vector_phase1)
#     initial_length=np.max(inter_green_time_matrix)*5
#     interstage=np.zeros(shape=(len(green_vector_phase1),initial_length))
    
#     interstage[:,0]=green_vector_phase1
#     interstage[:,-1]=green_vector_phase2
    
#     location_index_i=np.zeros(len(green_vector_phase1))
#     location_index_j=np.zeros(len(green_vector_phase1))
    
#     for i in range(num_veh_movements):
#         if green_vector_phase1[i]==1:
#             max_intergreen_time_movement_i=0
#             for j in range(num_veh_movements):
#                 if max_intergreen_time_movement_i<(inter_green_time_matrix[i,j]*green_vector_phase2[j]):
#                     max_intergreen_time_movement_i=inter_green_time_matrix[i,j]*green_vector_phase2[j]
            
            
#             # if max_intergreen_time_movement_i==0:
#             #     for j in range(num_veh_movements,len(green_vector_phase2)):
#             #         pass

#             location_index_i[i]=initial_length-max_intergreen_time_movement_i-2
#             interstage[i,0:(initial_length-max_intergreen_time_movement_i-1)]=1
    
#     for j in range(len(green_vector_phase2)):
#         if  green_vector_phase2[j]==1:
#             early_green=0#initial_length
#             for i in range(num_veh_movements):
#                 if green_vector_phase1[i]==1:
#                     permitted_gap_time=inter_green_time_matrix[i,j]
#                     actual_gap_time=(initial_length-2)-location_index_i[i]


#                     if permitted_gap_time !=0:
#                         early_green=max(int(initial_length-(actual_gap_time-permitted_gap_time)-1),early_green)
#                         if int(actual_gap_time-permitted_gap_time)<0:
                            
#                             w=np.size(interstage,1)
#                             c=0
#                             while interstage[j,w-1]==1:
#                                 c+=1
#                                 w-=1
#                             l=0
#                             while l<(int(permitted_gap_time-actual_gap_time)) and  c>1:
#                                 interstage[j,w]=0
#                                 w+=1
#                                 c-=1
#                                 l+=1
  
#                             for k in range(int(permitted_gap_time-actual_gap_time)-l):
#                                 if k==0:
#                                   interstage[j][-1]=0
#                                 else:
#                                     adding_vector=copy.deepcopy(green_vector_phase2)
#                                     adding_vector[j]=0
#                                     interstage = np.insert(interstage, np.size(interstage,1), adding_vector, axis=1)
#                             ####
                    
          
#             interstage[j,(early_green):-1]=1
#             location_index_j[j]=early_green
    
#     for j in range(len(green_vector_phase2)):
#          if  green_vector_phase2[j]==1 and location_index_j[j]==0:
#              green_vector_phase1_for_deleting[j]=1
#              for i in range(num_veh_movements,len(green_vector_phase1)):
#                     if inter_green_time_matrix[i,j] !=0 and green_vector_phase1[i]==1:
#                         green_vector_phase1_for_deleting[j]=0
#                         early_green=np.size(interstage,1)-1
#                         if np.array_equal(interstage[:,-1],green_vector_phase2):
#                             interstage[j,0:-1]=0
#                             location_index_j[j]=np.size(interstage,1)-1
#                         else:
#                             interstage[j,:]=0
#                             location_index_j[j]=np.size(interstage,1)

#     # late end of crosswalks
#     for i in range(num_veh_movements,len(green_vector_phase1)):
#         if  green_vector_phase1[i]==1:
#             late_green=initial_length-1
#             for j in range(len(green_vector_phase2)):
#                 if green_vector_phase2[j]==1:
#                     permitted_gap_time=inter_green_time_matrix[i,j]
#                     actual_gap_time=location_index_j[j]-location_index_i[i]
#                     #print(actual_gap_time-permitted_gap_time)
#                     if permitted_gap_time !=0:
#                         late_green=min(late_green,int(location_index_i[i]+(actual_gap_time-permitted_gap_time)))
#                     #if early_green>(actual_gap_time-permitted_gap_time):
#                     #early_green=max(int(initial_length-(actual_gap_time-permitted_gap_time)-1),early_green)
#             #print((initial_length-early_green-1))
#             interstage[i,0:(late_green)]=1
        
        
#     delete_columns=[]
#     for i in range(initial_length):
#         if np.array_equal(interstage[:,i],green_vector_phase1_for_deleting) or np.array_equal(interstage[:,i],green_vector_phase2):
#             delete_columns.append(i) 
#     interstage = np.delete(interstage, delete_columns, 1)
    
#     return interstage




def generateInterstage(green_vector_phase1,green_vector_phase2,inter_green_time_matrix , num_veh_movements):
    #green_vector_phase1_for_deleting=copy.deepcopy(green_vector_phase1)
    initial_length=0#np.max(inter_green_time_matrix)*5
    interstage=[]
    for i in range(len(green_vector_phase1)):
        for j in range(len(green_vector_phase2)):
            if green_vector_phase1[i]==1 and green_vector_phase2[j]==1:
                if inter_green_time_matrix[i,j]>initial_length:
                    initial_length=inter_green_time_matrix[i,j]
    #if  initial_length>0:   
    interstage=np.zeros(shape=(len(green_vector_phase1),initial_length))
    
    
    location_index_i=np.zeros(len(green_vector_phase1))
    location_index_j=np.zeros(len(green_vector_phase1))*initial_length 
    
    for i in range(len(green_vector_phase1)):
        if green_vector_phase1[i]==1:
            max_time_i_j=0
            for j in range(len(green_vector_phase2)):
                if green_vector_phase2[j]==1 and inter_green_time_matrix[i,j]> max_time_i_j:    
                    max_time_i_j=inter_green_time_matrix[i,j]
            interstage[i,:(initial_length-max_time_i_j)]=1
            location_index_i[i]=(initial_length-max_time_i_j)-1


    for j in range(len(green_vector_phase2)):
        if green_vector_phase2[j]==1:
            move_sec_j=initial_length
            for i in range(len(green_vector_phase1)):
                if green_vector_phase1[i]==1 and inter_green_time_matrix[i,j] !=0 and (initial_length-location_index_i[i]-int(inter_green_time_matrix[i,j])-1)<move_sec_j  :    
                    move_sec_j=int(initial_length-location_index_i[i]-inter_green_time_matrix[i,j]-1)
            if (move_sec_j)<0:
                print('jj')
            interstage[j,initial_length-move_sec_j:]=1 
    
    interstage=generateOptimInterstage(green_vector_phase1,green_vector_phase2,interstage,inter_green_time_matrix)  
    return interstage
                    


def cost(x,params=param):
    # cost for n-th cycle
    #x=np.around(x)
    inter_green_time_matrix=params['inter_green_time_matrix']
    num_veh_mov=params['num_veh_mov']
    num_BRT_mov=params['num_BRT_mov']
    num_ped_mov=params['num_ped_mov']
    green_vector1=params['green_vector1']
    green_vector2=params['green_vector2']
    
    inter_stage_len=0
    for i in range(len(green_vector1)):
        for j in range(len(green_vector2)):
            if green_vector1[i] !=0 and green_vector2[j] !=0:
                if inter_green_time_matrix[i][j]>inter_stage_len:
                    inter_stage_len=inter_green_time_matrix[i][j]
    
    
    cons=con_ineq(x,params)
    for c in cons:
        if c<0:
            return 999999
    

    total_w_g=0
    
    
    total_w_g-=params['flow_mov1']*(x[0])*green_vector1[0]
    total_w_g-=params['flow_mov2']*(x[1])*green_vector1[1]
    total_w_g-=params['flow_mov3']*(x[2])*green_vector1[2]
    total_w_g-=params['flow_mov4']*(x[3])*green_vector1[3]
    total_w_g-=params['flow_mov5']*(x[4])*green_vector1[4]
    total_w_g-=params['flow_mov6']*(x[5])*green_vector1[5]
    total_w_g-=params['flow_mov7']*(x[6])*green_vector1[6]
    total_w_g-=params['flow_mov8']*(x[7])*green_vector1[7]
    total_w_g-=params['flow_ped_a']*(x[8])*green_vector1[8]
    total_w_g-=params['flow_ped_b']*(x[9])*green_vector1[9]
    total_w_g-=params['flow_ped_c']*(x[10])*green_vector1[10]
    total_w_g-=params['flow_ped_d']*(x[11])*green_vector1[11]
    total_w_g-=params['flow_ped_e']*(x[12])*green_vector1[12]
    total_w_g-=params['flow_ped_f']*(x[13])*green_vector1[13]
    total_w_g-=params['flow_ped_g']*(x[14])*green_vector1[14]
    total_w_g-=params['flow_ped_h']*(x[15])*green_vector1[15]
    
    
    total_w_g-=params['flow_mov1']*(inter_stage_len+1-x[16])*green_vector2[0]
    total_w_g-=params['flow_mov2']*(inter_stage_len+1-x[17])*green_vector2[1]
    total_w_g-=params['flow_mov3']*(inter_stage_len+1-x[18])*green_vector2[2]
    total_w_g-=params['flow_mov4']*(inter_stage_len+1-x[19])*green_vector2[3]
    total_w_g-=params['flow_mov5']*(inter_stage_len+1-x[20])*green_vector2[4]
    total_w_g-=params['flow_mov6']*(inter_stage_len+1-x[21])*green_vector2[5]
    total_w_g-=params['flow_mov7']*(inter_stage_len+1-x[22])*green_vector2[6]
    total_w_g-=params['flow_mov8']*(inter_stage_len+1-x[23])*green_vector2[7]
    total_w_g-=params['flow_ped_a']*(inter_stage_len+1-x[24])*green_vector2[8]
    total_w_g-=params['flow_ped_b']*(inter_stage_len+1-x[25])*green_vector2[9]
    total_w_g-=params['flow_ped_c']*(inter_stage_len+1-x[26])*green_vector2[10]
    total_w_g-=params['flow_ped_d']*(inter_stage_len+1-x[27])*green_vector2[11]
    total_w_g-=params['flow_ped_e']*(inter_stage_len+1-x[28])*green_vector2[12]
    total_w_g-=params['flow_ped_f']*(inter_stage_len+1-x[29])*green_vector2[13]
    total_w_g-=params['flow_ped_g']*(inter_stage_len+1-x[30])*green_vector2[14]
    total_w_g-=params['flow_ped_h']*(inter_stage_len+1-x[31])*green_vector2[15]

    return total_w_g

def con_ineq(x,param):
    
    inter_green_time_matrix=param['inter_green_time_matrix']
    num_veh_mov=param['num_veh_mov']
    num_BRT_mov=param['num_BRT_mov']
    num_ped_mov=param['num_ped_mov']
    green_vector1=param['green_vector1']
    green_vector2=param['green_vector2']
    c = [0]*len(green_vector1)
    inter_stage_len=0
    for i in range(len(green_vector1)):
        for j in range(len(green_vector2)):
            if green_vector1[i] !=0 and green_vector2[j] !=0:
                if inter_green_time_matrix[i][j]>inter_stage_len:
                    inter_stage_len=inter_green_time_matrix[i][j]
                    
                    
    for i in range(len(green_vector1)):
        c[i]=x[i]
        #c.append(c_i)
    for i in range(len(green_vector1)):
        c_i=inter_stage_len-x[i]
        c.append(c_i)
    for i in range(len(green_vector1)):
        if green_vector1[i]==0:
            c_i=-x[i]+0.1
            c.append(c_i)
            
        
    
    for i in range(int(len(x)/2),len(x)):
        c_i=inter_stage_len+1-x[i]
        c.append(c_i)
    for i in range(int(len(x)/2),len(x)):
        j=i-int(len(x)/2)
        if green_vector2[j]==0:
            c_i=-inter_stage_len-1+x[i]
            c.append(c_i)
            # if c_i<0:
            #     print(1)
            
    for i in range(int(len(x)/2),len(x)):
        j=i-int(len(x)/2)
        c_i=x[i]-x[j]-1
        c.append(c_i)
    for i in range(len(green_vector1)):
        for j in range(len(green_vector2)):
            if green_vector1[i] !=0 and green_vector2[j] !=0 and inter_green_time_matrix[i][j] !=0 :
                c_i=x[j+num_veh_mov+num_BRT_mov+num_ped_mov]-x[i]-inter_green_time_matrix[i][j]-1
                c.append(c_i)
                # if c_i<0:
                #     print(2)
    return c

# def con_eq(x,param):
#     ceq=max(x-x.astype(int))           
    
    
#     if ceq<0:
#         x=1
#     return ceq         
  
def generateOptimInterstage(green_vector_phase1,green_vector_phase2,intersatge_i_j,inter_green_time_matrix):   
    
    param['inter_green_time_matrix']=inter_green_time_matrix
    inter_stage_len=np.size(intersatge_i_j,1)
    
    if inter_stage_len>0:
        green_vector1=green_vector_phase1
        green_vector2=green_vector_phase2
        param['green_vector1']=green_vector_phase1
        param['green_vector2']=green_vector_phase2
        n_vars=len(green_vector1)*2
        x0=np.zeros(n_vars)
        # for i in range (int(n_vars/2),n_vars):
        #     x0[i]=inter_stage_len+1
        
        for i in range (len(green_vector1)):
            if green_vector1[i]>0:
                for j in range(inter_stage_len):                  
                    if intersatge_i_j[i][inter_stage_len-1]==1:
                        x0[i]=inter_stage_len
                        break
                    elif intersatge_i_j [i][j]==0:
                        x0[i]=j
                        break
            else:
                x0[i]=0
    
            if green_vector2[i]>0 and green_vector1[i]==0:
                for j in range(inter_stage_len-1, -1, -1):
                    if intersatge_i_j[i][0]==1:
                        x0[len(green_vector1)+i]=1
                        break
                    elif intersatge_i_j [i][j]==0:

                        x0[len(green_vector1)+i]=j+2
                        break
            else:
                x0[len(green_vector1)+i]=inter_stage_len+1
                  
        x1=np.zeros(n_vars)
        for i in range (int(n_vars/2),n_vars):
            x1[i]=inter_stage_len+1          
              
        u_b=np.ones(n_vars)*(inter_stage_len+1)
        varbound=np.zeros([n_vars,1])
        varbound=np.insert(varbound,1,u_b,axis=1)
        
        algorithm_param = {'max_num_iteration': 100,\
                            'population_size':100,\
                            'mutation_probability':0.01,\
                            'elit_ratio': 0.05,\
                            'crossover_probability': 0.85,\
                            'parents_portion': 0.1,\
                            'crossover_type':'one_point',\
                            'max_iteration_without_improv':100}
        
        model=ga(function=cost,\
                    dimension=n_vars,\
                    variable_type='int',\
                    variable_boundaries=varbound,\
                    algorithm_parameters=algorithm_param)
        #c=con_ineq(x0,param)
        
        
        # #print(cost(x0))
        
            
        # #if __name__ == "__main__":
        model.run(x0,x1)
        
        x=model.best_variable.astype(int)
        
        
        # x=x0.astype(int)
        intersatge_i_j_new=np.zeros([np.size(intersatge_i_j,0),np.size(intersatge_i_j,1)])
        for i in range (len(green_vector1)):
            intersatge_i_j_new[i,0:x[i]]=1
            intersatge_i_j_new[i,x[i+len(green_vector1)]-1:np.size(intersatge_i_j,1)]=1
         
        if model.best_function>0:
            print(model.best_function)
            print('whyyyyyyyyyyyyyy')
        if model.best_function<cost(x0):
            print('\n')
            print(model.best_function-cost(x0))
            print("yeeeeeeeeeeeeeeeeeeeeeees")
            print('\n')

            return intersatge_i_j_new
        else:
            #print('No -_-')
            return intersatge_i_j
    else:
        return intersatge_i_j
        
        ###############################optim2###########################################

        
#         conineq = {'type': 'ineq',
#  				   'fun': con_ineq,
#  				   'args': (param,)}

# #         coneq = {'type': 'eq',
# # 				   'fun': con_eq,
# # 				   'args': (param,)}
#         coneq={'type':'eq','fun': lambda x : max([x[i]-int(x[i]) for i in range(len(x))])}        

#         con = [conineq, coneq]

#         con = [conineq]

#         res = minimize(cost, x0, args=(param,), method='SLSQP', constraints=con, 
# 										  options={'maxiter': 10000, 'ftol': 1e-06, 'iprint': 1, 'boolean': True})

#         x=res.x
#         ##########################################################################
#         x=np.around(x)
#         if max(x-x.astype(int))>0:
#             print('fdfsdfsdfsdfsdfsdfsdfsdfdsf')
        
#         cons=con_ineq(x0,param)
#         for c in cons:
#             if c<0:
#                 return 999999
        
        
#         x=res.x.astype(int)

            
#         intersatge_i_j_new=np.zeros([np.size(intersatge_i_j,0),np.size(intersatge_i_j,1)])
#         for i in range (len(green_vector1)):
#             intersatge_i_j_new[i,0:x[i]]=1
#             intersatge_i_j_new[i,x[i+len(green_vector1)]-1:np.size(intersatge_i_j,1)]=1
         
        
#         if res.fun>0:
#             print(res.fun)
#             print('whyyyyyyyyyyyyyy')
#         if res.fun<cost(x0):
#             print('\n')
#             print(res.fun-cost(x0))
#             print("yeeeeeeeeeeeeeeeeeeeeeees")
#             print('\n')

#             return intersatge_i_j_new
#         else:
#             #print('No -_-')
#             return intersatge_i_j
#     else:
#         return intersatge_i_j
        
        
    #     if model.best_function>0:
    #         print(model.best_function)
    #         print('whyyyyyyyyyyyyyy')
    #     if model.best_function<cost(x0):
    #         print('\n')
    #         print(model.best_function-cost(x0))
    #         print("yeeeeeeeeeeeeeeeeeeeeeees")
    #         print('\n')

    #         return intersatge_i_j_new
    #     else:
    #         #print('No -_-')
    #         return intersatge_i_j
    # else:
    #     return intersatge_i_j




















