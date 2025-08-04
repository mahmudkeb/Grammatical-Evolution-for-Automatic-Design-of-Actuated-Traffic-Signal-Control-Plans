# -*- coding: utf-8 -*-
"""
Created on Wed Sep 16 14:50:26 2020

@author: smahmudk
"""
import numpy as np
#from initialization 
from initialization import allFeasiblePhases as gaf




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





def generateGrammarFile(inter_green_time_matrix,vehicle_movements,crosswalks,max_cycle_length,is_fixed_cycles,is_use_overlap_method,continues_crossing_crosswalks,transit_priority_movement,pedMaxRedTime):
    grammaras=[]   
    all_feasible_phases=gaf.generate_all_feasible_phases(inter_green_time_matrix,int(len(vehicle_movements)/3),transit_priority_movement)
    insert_phases_list=[]
    insert_phases_grammar=[]
    insert_phases_grammar.append("<insert_phase> ::= <NULL>|")
    all_feasible_phases_at_BNF=[]
    
    # for i,phase in enumerate (all_feasible_phases):
    #     for j,transit_movment_index in enumerate (transit_priority_movement):
    #         #print(transit_movment_index)
    #         if phase[transit_movment_index-1]==1:
    #             insert_phases_list.append(phase)
                
        
    
    
    grammaras.append("<initialization>::=")
    grammaras.append("%d" %(max_cycle_length))
    grammaras.append("is_fixed_cycles = %d" %(is_fixed_cycles))
    grammaras.append("%s" %(vehicle_movements))
    grammaras.append("%d" %(pedMaxRedTime))
    grammaras.append("%s" %(crosswalks))
    grammaras.append("use_overlap_method = %d" %(is_use_overlap_method))
    grammaras.append("%s" %(continues_crossing_crosswalks))
    grammaras.append("%s" %(transit_priority_movement))
    grammaras.append("<phase>")
    grammaras.append("<insert_phase>\n")
    #grammaras.append("<phase>::= <regular_phase> | <insert_phase>\n")
    grammaras.append("<phase> ::=")
    
    
    
    index_A=ord('A')
    for i, green_vector in enumerate(all_feasible_phases):
        if i<len(all_feasible_phases)-1:
            # regular phases
            grammaras.append("                  [%s, %d, <low_digit><digit> , <low_digit><digit> , <TrueOrFalse> , <TrueOrFalse> , <TrueOrFalse> , <TrueOrFalse> , <low_digit><digit> , <TrueOrFalse> , <low_digit><digit> , <TrueOrFalse> , <low_digit><digit> , %s, Regular, <digit><digit>] |\n\
                  [%s, %d, <low_digit><digit> , <low_digit><digit> , <TrueOrFalse> , <TrueOrFalse> , <TrueOrFalse> , <TrueOrFalse> , <low_digit><digit> , <TrueOrFalse> , <low_digit><digit> , <TrueOrFalse> , <low_digit><digit> , %s, Regular, <digit><digit>] \%s <phase> |"\
                                 %(chr(index_A+i),i,np.asarray(green_vector),chr(index_A+i),i,np.asarray(green_vector),"n"))       
        
            all_feasible_phases_at_BNF.append(green_vector)
            all_feasible_phases_at_BNF.append(green_vector)
        
            # insert phases
            for j,transit_movment_index in enumerate (transit_priority_movement):
            #print(transit_movment_index)
                if green_vector[transit_movment_index-1]==1:
                    insert_phases_list.append(green_vector)
                    insert_phases_grammar.append("                  [i%s, %d, <low_digit><digit> , <low_digit><digit> , <low_digit><digit> , <low_digit><digit> , <DUMMY> , <DUMMY> , <DUMMY> , <DUMMY> , <DUMMY> , <DUMMY> , <DUMMY><DUMMY> , %s, Insert, <digit><digit>] |\n\
                  [i%s, %d, <low_digit><digit> , <low_digit><digit> , <low_digit><digit> , <low_digit><digit> , <DUMMY> , <DUMMY> , <DUMMY> , <DUMMY> , <DUMMY> , <DUMMY> , <DUMMY><DUMMY> , %s, Insert, <digit><digit>] \%s <insert_phase> |"\
                                 %(chr(index_A+i),i,np.asarray(green_vector),chr(index_A+i),i,np.asarray(green_vector),"n")) 

                    grammaras.append("                  [%s, %d, <low_digit><digit> , <low_digit><digit> , <DUMMY> , <DUMMY> , <DUMMY> , <TrueOrFalse> , <low_digit><digit> , <TrueOrFalse> , <low_digit><digit> , <TrueOrFalse> , <low_digit><digit> , %s, Priority, <digit><digit>] |\n\
                  [%s, %d, <low_digit><digit> , <low_digit><digit> , <DUMMY> , <DUMMY> , <DUMMY> , <TrueOrFalse> , <low_digit><digit> , <TrueOrFalse> , <low_digit><digit> , <TrueOrFalse> , <low_digit><digit> , %s, Priority, <digit><digit>] \%s <phase> |"\
                             %(chr(index_A+i),i,np.asarray(green_vector),chr(index_A+i),i,np.asarray(green_vector),"n"))        
                    
                    all_feasible_phases_at_BNF.append(green_vector)
                    all_feasible_phases_at_BNF.append(green_vector)
                    break
                    
 
        
        
        else:

                                  
            priority_phase=False    
            # insert phases
            for j,transit_movment_index in enumerate (transit_priority_movement):
            #print(transit_movment_index)
                if green_vector[transit_movment_index-1]==1:
                    priority_phase=True
                    insert_phases_list.append(green_vector)
                    insert_phases_grammar.append("                  [i%s, %d, <low_digit><digit> , <low_digit><digit> , <low_digit><digit> , <low_digit><digit> , <DUMMY> , <DUMMY> , <DUMMY> , <DUMMY> , <DUMMY> , <DUMMY> , <DUMMY><DUMMY> , %s, Insert, <digit><digit>] |\n\
                  [i%s, %d, <low_digit><digit> , <low_digit><digit> , <low_digit><digit> , <low_digit><digit> , <DUMMY> , <DUMMY> , <DUMMY> , <DUMMY> , <DUMMY> , <DUMMY> , <DUMMY><DUMMY> , %s, Insert, <digit><digit>] \%s <insert_phase> \n"\
                                 %(chr(index_A+i),i,np.asarray(green_vector),chr(index_A+i),i,np.asarray(green_vector),"n"))  
            if priority_phase==True:
                grammaras.append("                  [%s, %d, <low_digit><digit> , <low_digit><digit> , <TrueOrFalse> , <TrueOrFalse> , <TrueOrFalse> , <TrueOrFalse> , <low_digit><digit> , <TrueOrFalse> , <low_digit><digit> , <TrueOrFalse> , <low_digit><digit> , %s, Regular, <digit><digit>] |\n\
                  [%s, %d, <low_digit><digit> , <low_digit><digit> , <TrueOrFalse> , <TrueOrFalse> , <TrueOrFalse> , <TrueOrFalse> , <low_digit><digit> , <TrueOrFalse> , <low_digit><digit> , <TrueOrFalse> , <low_digit><digit> , %s, Regular, <digit><digit>] \%s <phase> |"\
                             %(chr(index_A+i),i,np.asarray(green_vector),chr(index_A+i),i,np.asarray(green_vector),"n")) 
                
                all_feasible_phases_at_BNF.append(green_vector)
                all_feasible_phases_at_BNF.append(green_vector)
                
                grammaras.append("                  [%s, %d, <low_digit><digit> , <low_digit><digit> , <DUMMY> , <DUMMY> , <DUMMY> , <TrueOrFalse> , <low_digit><digit> , <TrueOrFalse> , <low_digit><digit> , <TrueOrFalse> , <low_digit><digit> , %s, Priority, <digit><digit>] |\n\
                  [%s, %d, <low_digit><digit> , <low_digit><digit> , <DUMMY> , <DUMMY> , <DUMMY> , <TrueOrFalse> , <low_digit><digit> , <TrueOrFalse> , <low_digit><digit> , <TrueOrFalse> , <low_digit><digit> , %s, Priority, <digit><digit>] \%s <phase> \n"\
                             %(chr(index_A+i),i,np.asarray(green_vector),chr(index_A+i),i,np.asarray(green_vector),"n")) 
            
                all_feasible_phases_at_BNF.append(green_vector)
                all_feasible_phases_at_BNF.append(green_vector)
                
            else:
                
                grammaras.append("                  [%s, %d, <low_digit><digit> , <low_digit><digit> , <TrueOrFalse> , <TrueOrFalse> , <TrueOrFalse> , <TrueOrFalse> , <low_digit><digit> , <TrueOrFalse> , <low_digit><digit> , <TrueOrFalse> , <low_digit><digit> , %s, Regular, <digit><digit>] |\n\
                  [%s, %d, <low_digit><digit> , <low_digit><digit> , <TrueOrFalse> , <TrueOrFalse> , <TrueOrFalse> , <TrueOrFalse> , <low_digit><digit> , <TrueOrFalse> , <low_digit><digit> , <TrueOrFalse> , <low_digit><digit> , %s, Regular, <digit><digit>] \%s <phase>\n"\
                      %(chr(index_A+i),i,np.asarray(green_vector),chr(index_A+i),i,np.asarray(green_vector),"n"))
                
                all_feasible_phases_at_BNF.append(green_vector)
                all_feasible_phases_at_BNF.append(green_vector)
    
    grammaras.extend(insert_phases_grammar)
    grammaras.append("<TrueOrFalse>::= 0 | 1")
    grammaras.append("<digit>::= 0|1|2|3|4|5|6|7|8|9")
    grammaras.append("<low_digit>::= 0|1|2\n")
    grammaras.append("<DUMMY>::=0")
    grammaras.append("<NULL>::=[]")

                
    
    
    text_file = open('C:/Users/smahmudk/OneDrive - Technion/Desktop/Phd/AfterCandincyExam/Code/GE - Transit priority/grammars/Traffic_signal_plan_.bnf', "w")
    for row in grammaras:
        text_file.write(row+"\n")
    text_file.close()   
    return all_feasible_phases,all_feasible_phases_at_BNF






