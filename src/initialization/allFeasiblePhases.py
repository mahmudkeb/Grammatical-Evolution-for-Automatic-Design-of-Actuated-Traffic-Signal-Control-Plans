# -*- coding: utf-8 -*-
"""
Created on Tue Aug 11 17:45:05 2020

@author: smahmudk
"""
import itertools
import numpy as np
#build all possible phases
# inputs: (1)inter_green_times matrix, 
#(2)vehicles_movements_number: number of vehicle movements.
#(3)the transit priority movement that found in the intersection
#(4)if to Take into consideration the pedestrian crosswalks in the phase construction (False - no, True- yes)
def generate_all_feasible_phases(inter_green_times,vehicles_movements_number,transit_priority_movement=[],cw=False):
    if cw==True:
        a,b=np.shape(inter_green_times)
        lst = list(itertools.product([0, 1], repeat=a))
        all_possible_phases_list=[]
        for ls in lst:
            if np.matmul(np.matmul(ls,inter_green_times),ls)==0 and np.sum(ls)!=0 and  sum(ls[:(vehicles_movements_number-len(transit_priority_movement))]) !=0:
               all_possible_phases_list.append(ls)
    elif cw==False:
        lst = list(itertools.product([0, 1], repeat=vehicles_movements_number))
        all_possible_phases_list=[]
        for ls in lst:
            if np.matmul(np.matmul(ls,inter_green_times[0:vehicles_movements_number , 0:vehicles_movements_number]),ls)==0 and np.sum(ls)!=0:
                ls_new=ls
                for num in range(vehicles_movements_number+1,len(inter_green_times)+1):
                    ls_new=ls + (1,)
                    if np.matmul(np.matmul(ls_new,inter_green_times[0:num , 0:num]),ls_new)==0:
                        ls=ls_new
                    else:
                        ls=ls + (0,)
                if sum(ls[:(vehicles_movements_number-len(transit_priority_movement))]) !=0:
                    all_possible_phases_list.append(ls)
    return all_possible_phases_list